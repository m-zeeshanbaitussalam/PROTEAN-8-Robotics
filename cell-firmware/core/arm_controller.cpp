#include "arm_controller.hpp"

#include <cmath>

#include "../../common/joint_can.hpp"

namespace arm {

using proto::Result;
using proto::State;

namespace {
constexpr double kLimitMarginRad = 2.0 * kPi / 180.0;
constexpr double kStillStepRad = 1e-4;
constexpr uint8_t kAll = static_cast<uint8_t>((1u << kJoints) - 1);
}  // namespace

ArmController::ArmController(Drives& drives, Io& io, HostOut& host, ControllerOptions options)
    : drives_(drives), io_(io), host_(host), opt_(options) {}

void ArmController::start(uint32_t now_ms) {
  io_.set_brake_release(false);
  io_.set_gripper(false);
  drives_.begin(opt_.active_mask, now_ms);
  state_ = State::kBoot;
  last_host_ms_ = now_ms;
}

bool ArmController::all_running() const {
  for (int j = 0; j < kJoints; ++j) {
    if (active(j) && !drives_.running(j)) return false;
  }
  return true;
}

void ArmController::raise_fault(uint16_t bits) {
  faults_ |= bits;
  if (state_ != State::kFault) {
    // Healthy drives that were energised keep holding (no brakes on Rev B).
    if (state_ == State::kEnabling || state_ == State::kReady || state_ == State::kMoving) hold_mask_ = kAll;
    state_ = State::kFault;
    count_ = 0;
    io_.set_brake_release(false);
  }
}

void ArmController::tick(uint32_t now_ms) {
  ++ticks_;
  drives_.poll(now_ms);
  if (state_ == State::kBoot && drives_.ready()) state_ = State::kDisabled;

  for (int j = 0; j < kJoints; ++j) {
    if (!active(j)) {
      meas_[j] = cmd_[j];  // not wired up: pretend it does what it is told
      enc_bad_[j] = 0;
    } else if (drives_.position_valid(j)) {
      meas_[j] = drives_.position(j);
      enc_bad_[j] = 0;
    } else if (enc_bad_[j] < 255) {
      ++enc_bad_[j];
    }
  }

  check_safety(now_ms);
  if (ticks_ % kCycleTicks == 0) run_cycle(now_ms);
  if (ticks_ % kStatusTicks == 0) send_status();
}

void ArmController::check_safety(uint32_t now_ms) {
  const bool energised = state_ == State::kEnabling || state_ == State::kReady || state_ == State::kMoving;
  const bool moving = state_ == State::kReady || state_ == State::kMoving;

  if (io_.estop_pressed()) raise_fault(proto::kFaultEstop);
  if (energised && !io_.motor_power_on()) raise_fault(proto::kFaultMotorPower);

  for (int j = 0; j < kJoints; ++j) {
    if (!active(j)) continue;
    const auto& c = kJointConfig[j];
    if (!drives_.alive(j, now_ms)) raise_fault(proto::kFaultCanTimeout);
    if ((energised || ((hold_mask_ >> j) & 1)) && drives_.faulted(j)) {
      raise_fault(proto::kFaultDrive);
      if (drives_.fault_bits(j) & ijp::kFaultsBusVoltage) raise_fault(proto::kFaultBusVoltage);
    }
    const bool encoder_needed = ((homed_mask_ >> j) & 1) || energised;
    if (encoder_needed && enc_bad_[j] >= kEncoderBadCycles) raise_fault(proto::kFaultEncoder);
    if (moving) {
      if (meas_[j] < c.min_rad - kLimitMarginRad || meas_[j] > c.max_rad + kLimitMarginRad) {
        raise_fault(proto::kFaultLimit);
      }
      if (std::fabs(cmd_[j] - meas_[j]) > c.max_following_rad) raise_fault(proto::kFaultFollowing);
    }
  }
  if (state_ == State::kMoving && now_ms - last_host_ms_ > kHostTimeoutMs) raise_fault(proto::kFaultHostTimeout);
}

void ArmController::run_cycle(uint32_t now_ms) {
  if (state_ == State::kEnabling) {
    if (all_running()) {
      io_.set_brake_release(true);
      hold_mask_ = 0;
      state_ = State::kReady;
      prev_cmd_ = cmd_;
    } else if (now_ms - enable_started_ms_ > kEnableTimeoutMs) {
      raise_fault(proto::kFaultDrive);
    }
  }

  prev_cmd_ = cmd_;
  if (state_ == State::kReady || state_ == State::kMoving) {
    if (count_ > 0) {
      cmd_ = buf_[head_].q;
      head_ = (head_ + 1) % kPointCapacity;
      --count_;
      last_step_ = 0;
      for (int j = 0; j < kJoints; ++j) last_step_ = std::fmax(last_step_, std::fabs(cmd_[j] - prev_cmd_[j]));
      state_ = State::kMoving;
    } else if (state_ == State::kMoving) {
      if (last_step_ > kStillStepRad) {
        raise_fault(proto::kFaultUnderrun);  // ran out of points while still moving
      } else {
        state_ = State::kReady;
      }
    }
  }

  command_drives();
  drives_.send(now_ms);
}

void ArmController::command_drives() {
  for (int j = 0; j < kJoints; ++j) {
    if (!active(j)) continue;
    const double v = (cmd_[j] - prev_cmd_[j]) / (kCycleTicks * 1e-3);
    if (clear_cycles_ > 0) {
      drives_.command(j, DriveCommand::kClearFault, meas_[j], 0);
      continue;
    }
    switch (state_) {
      case State::kEnabling:
      case State::kReady:
      case State::kMoving:
        drives_.command(j, DriveCommand::kRun, cmd_[j], v);
        break;
      case State::kFault:
        drives_.command(j, DriveCommand::kHold, meas_[j], 0);
        break;
      default:  // boot, disabled
        drives_.command(j, ((hold_mask_ >> j) & 1) ? DriveCommand::kHold : DriveCommand::kOff, meas_[j], 0);
        break;
    }
    if (state_ != State::kEnabling && state_ != State::kReady && state_ != State::kMoving) {
      cmd_[j] = meas_[j];  // follow the arm while not driving it
    }
  }
  if (clear_cycles_ > 0) --clear_cycles_;
}

void ArmController::on_host_bytes(const uint8_t* data, size_t len, uint32_t now_ms) {
  for (size_t i = 0; i < len; ++i) {
    if (parser_.feed(data[i])) handle_frame(parser_.frame(), now_ms);
  }
}

void ArmController::ack(uint8_t type, Result r) {
  uint8_t payload[2] = {type, r};
  uint8_t out[16];
  const size_t n = proto::encode(proto::kAck, status_seq_++, payload, 2, out);
  host_.write(out, n);
}

void ArmController::handle_frame(const proto::Frame& f, uint32_t now_ms) {
  last_host_ms_ = now_ms;
  switch (f.type) {
    case proto::kPing:
      ack(f.type, Result::kOk);
      return;

    case proto::kEnable: {
      if (state_ != State::kDisabled || homed_mask_ != kAll || !io_.motor_power_on()) {
        ack(f.type, Result::kBadState);
        return;
      }
      for (int j = 0; j < kJoints; ++j) {
        if (active(j)) cmd_[j] = meas_[j];
      }
      prev_cmd_ = last_queued_ = cmd_;
      enable_started_ms_ = now_ms;
      state_ = State::kEnabling;
      ack(f.type, Result::kOk);
      return;
    }

    case proto::kDisable:
      // Explicit power-down: every drive switches off. Support the arm first.
      io_.set_brake_release(false);
      count_ = 0;
      hold_mask_ = 0;
      if (state_ == State::kEnabling || state_ == State::kReady || state_ == State::kMoving) state_ = State::kDisabled;
      ack(f.type, Result::kOk);
      return;

    case proto::kHome: {
      if (state_ != State::kDisabled || f.length != 1) {
        ack(f.type, f.length != 1 ? Result::kBadPayload : Result::kBadState);
        return;
      }
      const uint8_t mask = f.payload[0];
      bool ok = true;
      for (int j = 0; j < kJoints; ++j) {
        if (!((mask >> j) & 1)) continue;
        if (active(j) && !drives_.position_valid(j)) {
          ok = false;
          continue;
        }
        if (active(j)) cmd_[j] = meas_[j];
        homed_mask_ |= static_cast<uint8_t>(1u << j);
      }
      ack(f.type, ok ? Result::kOk : Result::kBadState);
      return;
    }

    case proto::kPoints: {
      if (state_ != State::kReady && state_ != State::kMoving) {
        ack(f.type, Result::kBadState);
        return;
      }
      const size_t n = f.length ? f.payload[0] : 0;
      if (n == 0 || n > proto::kMaxPointsPerFrame || f.length != 1 + n * kJoints * 4) {
        ack(f.type, Result::kBadPayload);
        return;
      }
      if (n > kPointCapacity - count_) {
        ack(f.type, Result::kBufferFull);
        return;
      }
      std::array<double, kJoints> prev = count_ ? last_queued_ : cmd_;
      for (size_t i = 0; i < n; ++i) {
        for (int j = 0; j < kJoints; ++j) {
          const double q = proto::get_i32(&f.payload[1 + (i * kJoints + j) * 4]) * 1e-6;
          const auto& c = kJointConfig[j];
          if (q < c.min_rad || q > c.max_rad || std::fabs(q - prev[j]) > c.max_step_rad) {
            ack(f.type, Result::kLimit);
            return;
          }
          prev[j] = q;
        }
      }
      for (size_t i = 0; i < n; ++i) {
        Point& p = buf_[(head_ + count_) % kPointCapacity];
        for (int j = 0; j < kJoints; ++j) p.q[j] = proto::get_i32(&f.payload[1 + (i * kJoints + j) * 4]) * 1e-6;
        ++count_;
      }
      last_queued_ = prev;
      ack(f.type, Result::kOk);
      return;
    }

    case proto::kStop:
      count_ = 0;
      ack(f.type, Result::kOk);
      return;

    case proto::kClearFault: {
      if (state_ != State::kFault) {
        ack(f.type, Result::kOk);
        return;
      }
      if (io_.estop_pressed()) {
        ack(f.type, Result::kBadState);
        return;
      }
      faults_ = 0;
      clear_cycles_ = 2;
      state_ = drives_.ready() ? State::kDisabled : State::kBoot;
      ack(f.type, Result::kOk);
      return;
    }

    case proto::kGripper:
      if (f.length != 1) {
        ack(f.type, Result::kBadPayload);
        return;
      }
      io_.set_gripper(f.payload[0] != 0);
      ack(f.type, Result::kOk);
      return;

    default:
      ack(f.type, Result::kBadPayload);
      return;
  }
}

void ArmController::send_status() {
  uint8_t p[96];
  p[0] = static_cast<uint8_t>(state_);
  proto::put_u16(&p[1], faults_);
  proto::put_u16(&p[3], static_cast<uint16_t>(kPointCapacity - count_));
  p[5] = homed_mask_;
  p[6] = static_cast<uint8_t>((io_.estop_pressed() ? 1 : 0) | (io_.motor_power_on() ? 2 : 0));
  uint8_t drive_faults = 0;
  for (int j = 0; j < kJoints; ++j) {
    if (active(j) && drives_.faulted(j)) drive_faults |= static_cast<uint8_t>(1u << j);
  }
  p[7] = drive_faults;
  for (int j = 0; j < kJoints; ++j) {
    proto::put_i32(&p[8 + 4 * j], static_cast<int32_t>(std::lround(meas_[j] * 1e6)));
    proto::put_i32(&p[40 + 4 * j], static_cast<int32_t>(std::lround(cmd_[j] * 1e6)));
    const double i = active(j) ? drives_.current(j) * 100 : 0;
    proto::put_u16(&p[72 + 2 * j], static_cast<uint16_t>(static_cast<int16_t>(i > 32767 ? 32767 : i < -32768 ? -32768 : i)));
    p[88 + j] = static_cast<uint8_t>(static_cast<int8_t>(active(j) ? drives_.winding_temp(j) : 0));
  }
  uint8_t out[112];
  const size_t n = proto::encode(proto::kStatus, status_seq_++, p, sizeof(p), out);
  host_.write(out, n);
}

}  // namespace arm
