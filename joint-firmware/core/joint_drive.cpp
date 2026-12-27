#include "joint_drive.hpp"

#include <cmath>

namespace jd {

using ijp::Ctrl;
using ijp::State;

namespace {
constexpr uint16_t kSoftFaults = ijp::kFaultCmdTimeout;  // drive keeps holding on these
constexpr float kLimitMargin = 0.035f;                   // 2 deg past a soft limit = fault
float sgn(float v) { return v < 0 ? -1.0f : 1.0f; }
}  // namespace

JointDrive::JointDrive(JointHw& hw, const Params& p) : hw_(hw), p_(p) {
  hw_.set_bridge(false);
  retune();
}

void JointDrive::retune() {
  const float wc = k2Pi * p_.cur_bw_hz;
  pi_d_.kp = pi_q_.kp = p_.l_phase * wc;
  pi_d_.ki = pi_q_.ki = p_.r_phase * wc;
  const float j = p_.j_rotor + p_.j_load / (p_.ratio * p_.ratio);
  const float wv = k2Pi * p_.vel_bw_hz;
  pi_v_.kp = std::fmin(j * wv, p_.j_rotor * k2Pi * p_.vel_motor_cap_hz) / p_.kt;
  const float wv_eff = pi_v_.kp * p_.kt / j;  // speed-loop crossover with the load coupled
  pi_v_.ki = pi_v_.kp * wv_eff / 4.0f;
  // keep the position loop a factor 3 below the speed loop it drives
  kp_pos_ = std::fmin(k2Pi * p_.pos_bw_hz, wv_eff / 3.0f);
  w_dual_ = k2Pi * p_.dual_hz;
}

// ---------------------------------------------------------------- 20 kHz ----
void JointDrive::on_pwm(const AdcFrame& a, PwmCmd& out) {
  vbus_ += 0.05f * (a.vbus * (kVref / kAdcFull) * kBusDivider - vbus_);
  t_board_ += 0.0005f * (ntc_celsius(a.ntc_board) - t_board_);
  t_winding_ += 0.0005f * (ntc_celsius(a.ntc_winding) - t_winding_);

  if (!offsets_done_) {
    // Bridge is off at boot: whatever the shunt amplifiers read now is offset.
    acc_a_ += a.ia;
    acc_b_ += a.ib;
    acc_c_ += a.ic;
    if (++offset_n_ >= kOffsetSamples) {
      off_a_ = acc_a_ / offset_n_;
      off_b_ = acc_b_ / offset_n_;
      off_c_ = acc_c_ / offset_n_;
      offsets_done_ = true;
    }
    out.on = false;
    return;
  }

  // ---- phase currents (positive = into the motor)
  const float ia = (a.ia - off_a_) * kAmpsPerCount;
  const float ib = (a.ib - off_b_) * kAmpsPerCount;
  const float ic = (a.ic - off_c_) * kAmpsPerCount;
  if (std::fabs(ia) > p_.i_trip || std::fabs(ib) > p_.i_trip || std::fabs(ic) > p_.i_trip) {
    fault(ijp::kFaultOvercurrent);
  }

  // ---- motor angle from the two Hall ICs
  raw_cos_ = a.hall_cos;
  raw_sin_ = a.hall_sin;
  const float c = (a.hall_cos - p_.hall_off_cos) * p_.hall_gain_cos;
  const float sm = (a.hall_sin - p_.hall_off_sin) * p_.hall_gain_sin;
  const float s = (sm - c * std::sin(p_.hall_skew)) / std::cos(p_.hall_skew);
  hall_cos_ = c;
  hall_sin_ = s;
  hall_mag_ = c * c + s * s;
  if (hall_mag_ < 0.25f || hall_mag_ > 2.25f) {  // amplitude outside 0.5 .. 1.5 of calibrated
    if (++hall_bad_ >= kHallBadLimit && !forced_) fault(ijp::kFaultMotorEncoder);
  } else {
    hall_bad_ = 0;
  }
  const float th = wrap_2pi(p_.hall_dir * std::atan2(s, c) + p_.elec_offset);
  if (!pll_started_) {
    pll_.reset(th);
    theta_meas_prev_ = th;
    elec_frac_ = th;
    elec_turns_ = 0;
    pll_started_ = true;
  }
  pll_.update(th, kPwmDt);
  const float step = wrap_pi(th - theta_meas_prev_);
  theta_meas_prev_ = th;
  elec_frac_ += step;
  if (elec_frac_ >= k2Pi) {
    elec_frac_ -= k2Pi;
    ++elec_turns_;
  } else if (elec_frac_ < 0) {
    elec_frac_ += k2Pi;
    --elec_turns_;
  }
  motor_angle_ = (static_cast<float>(elec_turns_) * k2Pi + elec_frac_) / p_.pole_pairs;
  // 1.5 samples of delay: ADC at the PWM centre, new duty applied next period
  theta_e_ = forced_ ? forced_theta_ : wrap_2pi(th + pll_.omega * 1.5f * kPwmDt);

  const float sn = std::sin(theta_e_), cs = std::cos(theta_e_);
  const Dq i = park(clarke(ia, ib, ic), sn, cs);
  id_meas_ = i.d;
  iq_meas_ = i.q;

  if (!bridge_on_) {
    out.on = false;
    pi_d_.reset();
    pi_q_.reset();
    pi_v_.reset();
    vel_div_ = 0;
    return;
  }

  // ---- references
  const float lim = current_limit();
  float id_r = 0.0f, iq_r = 0.0f;
  if (forced_) {
    id_r = forced_id_;
  } else if (bench_mode_ == 1) {
    iq_r = clampf(bench_iq_, -lim, lim);
  } else {
    if (++vel_div_ >= kVelDivider) {
      vel_div_ = 0;
      pi_v_.lo = -lim;
      pi_v_.hi = lim;
      iq_ref_ = pi_v_.update(vel_ref_ - motor_speed(), kVelDt, iq_ff_);
    }
    iq_r = iq_ref_;
  }

  // ---- d/q current PI with cross-coupling and back-EMF feed-forward
  const float vmax = vbus_ * kInvSqrt3 * 0.95f;
  pi_d_.lo = pi_q_.lo = -vmax;
  pi_d_.hi = pi_q_.hi = vmax;
  const float we = forced_ ? 0.0f : pll_.omega;
  const float flux = p_.kt / (1.5f * p_.pole_pairs);
  float vd = pi_d_.update(id_r - i.d, kPwmDt, -we * p_.l_phase * i.q);
  float vq = pi_q_.update(iq_r - i.q, kPwmDt, we * (p_.l_phase * i.d + flux));
  const float m = std::sqrt(vd * vd + vq * vq);
  if (m > vmax) {
    vd *= vmax / m;
    vq *= vmax / m;
  }
  const Abc d = svpwm(inv_park({vd, vq}, sn, cs), vbus_);
  out.a = d.a;
  out.b = d.b;
  out.c = d.c;
  out.on = true;
}

float JointDrive::current_limit() {
  float lim = (i2t_ > (p_.i_peak * p_.i_peak - p_.i_cont * p_.i_cont) * 2.0f) ? p_.i_cont : p_.i_peak;
  derated_ = false;
  if (t_winding_ > p_.winding_derate_c) {
    const float k = 1.0f - 0.7f * (t_winding_ - p_.winding_derate_c) / (p_.winding_trip_c - p_.winding_derate_c);
    lim *= clampf(k, 0.3f, 1.0f);
    derated_ = true;
  }
  return lim;
}

// ----------------------------------------------------------------- 1 kHz ----
void JointDrive::bridge(bool on) {
  if (on == bridge_on_) return;
  if (on) {
    pi_d_.reset();
    pi_q_.reset();
    pi_v_.reset();
  }
  bridge_on_ = on;
  hw_.set_bridge(on);
}

void JointDrive::enter(State s, uint32_t now_ms) {
  state_ = s;
  state_ms_ = now_ms;
}

void JointDrive::fault(uint16_t bits) {
  faults_ |= bits;
  if (bits & ~kSoftFaults) {
    forced_ = false;
    bridge(false);
    state_ = State::kFault;
  }
}

void JointDrive::read_output() {
  uint32_t raw;
  if (hw_.read_output_encoder(raw)) {
    const float full = std::ldexp(1.0f, static_cast<int>(p_.out_bits));
    const float a = static_cast<float>(raw) * (k2Pi / full);
    const float k = wrap_pi(p_.out_sign * (a - p_.out_zero));
    if (!out_started_) {
      q_out_ = k;
      out_started_ = true;
    } else {
      q_out_ += wrap_pi(k - wrap_pi(q_out_));  // keeps C (+-180 deg) continuous
    }
    out_valid_ = true;
    out_bad_ = 0;
  } else if (++out_bad_ >= kOutputBadLimit) {
    out_valid_ = false;
    if (bridge_on_ && !forced_) fault(ijp::kFaultOutputEncoder);
  }
}

void JointDrive::position_loop() {
  if (out_valid_) {
    corr_ = clampf(corr_ + w_dual_ * (q_ref_ - q_out_) * kTickDt, -p_.dual_max, p_.dual_max);
  }
  const float e = q_ref_ + corr_ - q_motor_;
  const float v = clampf(v_ff_ + kp_pos_ * e, -p_.v_max, p_.v_max);
  vel_ref_ = v * p_.ratio * p_.gear_sign;
  iq_ff_ = p_.gear_sign * (active_.torque_ff * p_.torque_ff_scale) / (p_.ratio * p_.efficiency * p_.kt);
  if (out_valid_ && std::fabs(q_motor_ - q_out_) > p_.twist_max + p_.dual_max) fault(ijp::kFaultTwist);
}

void JointDrive::tick_1khz(uint32_t now_ms) {
  now_ms_ = now_ms;

  // ---- protection that does not depend on the state
  if (offsets_done_) {
    if (t_winding_ > p_.winding_trip_c || t_winding_ < -40) fault(ijp::kFaultWindingTemp);
    if (t_board_ > p_.board_trip_c || t_board_ < -40) fault(ijp::kFaultBoardTemp);
    if (vbus_ > p_.bus_over_v) fault(ijp::kFaultBusOver);
    if (vbus_ < p_.bus_under_v && bridge_on_) fault(ijp::kFaultBusUnder);
    if (hw_.gate_fault()) fault(ijp::kFaultGateDriver);
  }
  if (vbus_ > p_.chopper_on_v) chopper_ = true;
  if (vbus_ < p_.chopper_off_v) chopper_ = false;
  hw_.set_chopper(chopper_);

  const float i2 = iq_meas_ * iq_meas_ + id_meas_ * id_meas_;
  i2t_ = clampf(i2t_ + (i2 - p_.i_cont * p_.i_cont) * kTickDt, 0.0f, 1e6f);

  read_output();
  const float motor = motor_angle_;
  q_motor_ = p_.gear_sign * motor / p_.ratio + motor_offset_;

  const Ctrl ctrl = have_cmd_ ? active_.ctrl : Ctrl::kOff;
  switch (state_) {
    case State::kBoot:
      if (offsets_done_) enter(p_.calibrated > 0.5f ? State::kOff : State::kNoCalibration, now_ms);
      break;

    case State::kNoCalibration:
      if (ctrl == Ctrl::kRun) fault(ijp::kFaultCalibration);
      q_ref_ = q_out_;
      break;

    case State::kOff:
      q_ref_ = q_out_;
      if (ctrl == Ctrl::kRun || ctrl == Ctrl::kHold) {
        if (!out_valid_ || faults_) break;
        motor_offset_ = q_out_ - p_.gear_sign * motor / p_.ratio;
        q_motor_ = q_out_;
        q_ref_ = seg_start_ = seg_end_ = q_out_;
        seg_k_ = kCycleTicks;
        v_ff_ = hold_v_ = corr_ = 0;
        vel_ref_ = iq_ff_ = iq_ref_ = 0;
        bridge(true);
        enter(State::kEnabling, now_ms);
      }
      break;

    case State::kEnabling:
      v_ff_ = 0;
      position_loop();
      if (ctrl == Ctrl::kOff) {
        bridge(false);
        enter(State::kOff, now_ms);
      } else if (now_ms - state_ms_ >= 30) {
        seg_start_ = seg_end_ = q_ref_;
        seg_k_ = kCycleTicks;
        enter(ctrl == Ctrl::kHold ? State::kHolding : State::kRunning, now_ms);
      }
      break;

    case State::kRunning: {
      if (ctrl == Ctrl::kOff) {
        bridge(false);
        enter(State::kOff, now_ms);
        break;
      }
      if (ctrl == Ctrl::kHold || now_ms - last_sync_ms_ > ijp::kCmdTimeoutMs) {
        if (ctrl != Ctrl::kHold) fault(ijp::kFaultCmdTimeout);
        hold_v_ = v_ff_;
        enter(State::kHolding, now_ms);
        break;
      }
      // Linear interpolation over the 4 ms cycle, then up to 2 ms of
      // extrapolation in case the next SYNC is a little late.
      if (seg_k_ < kCycleTicks) {
        ++seg_k_;
        v_ff_ = (seg_end_ - seg_start_) / (kCycleTicks * kTickDt);
        q_ref_ = seg_start_ + (seg_end_ - seg_start_) * static_cast<float>(seg_k_) / kCycleTicks;
      } else if (seg_k_ < kCycleTicks + 2) {
        ++seg_k_;
        q_ref_ += v_ff_ * kTickDt;
      } else {
        v_ff_ = 0;
      }
      q_ref_ = clampf(q_ref_, p_.q_min, p_.q_max);
      position_loop();
      if (std::fabs(q_ref_ - q_out_) > p_.following_max) fault(ijp::kFaultFollowing);
      if (q_out_ < p_.q_min - kLimitMargin || q_out_ > p_.q_max + kLimitMargin) fault(ijp::kFaultLimit);
      break;
    }

    case State::kHolding: {
      // Quick stop: brake the target at a_max, then hold it.
      const float dv = p_.a_max * kTickDt;
      hold_v_ = std::fabs(hold_v_) <= dv ? 0.0f : hold_v_ - sgn(hold_v_) * dv;
      q_ref_ = clampf(q_ref_ + hold_v_ * kTickDt, p_.q_min, p_.q_max);
      v_ff_ = hold_v_;
      position_loop();
      if (ctrl == Ctrl::kOff) {
        bridge(false);
        enter(State::kOff, now_ms);
      } else if (ctrl == Ctrl::kRun && hold_v_ == 0.0f && !(faults_ & ijp::kFaultCmdTimeout) &&
                 now_ms - last_sync_ms_ <= ijp::kCmdTimeoutMs) {
        seg_start_ = seg_end_ = q_ref_;
        seg_k_ = kCycleTicks;
        enter(State::kRunning, now_ms);
      }
      break;
    }

    case State::kFault:
      bridge(false);
      q_ref_ = q_out_;
      break;

    case State::kCalibrating:
      calibration_step();
      break;
  }
}

// ------------------------------------------------------------------- CAN ----
void JointDrive::on_can(uint16_t can_id, const uint8_t* d, uint8_t len, uint32_t now_ms) {
  const uint8_t node = static_cast<uint8_t>(p_.node);
  if (can_id == ijp::kSync) {
    if (have_pending_) {
      active_ = pending_;
      have_cmd_ = true;
      have_pending_ = false;
      seq_echo_ = active_.seq;
      last_sync_ms_ = now_ms;
      if (active_.ctrl == Ctrl::kClearFault) {
        if (state_ == State::kFault) {
          faults_ = 0;
          enter(p_.calibrated > 0.5f ? State::kOff : State::kNoCalibration, now_ms);
        } else {
          faults_ &= static_cast<uint16_t>(~kSoftFaults);
        }
      }
      if (state_ == State::kRunning || state_ == State::kEnabling) {
        seg_start_ = q_ref_;
        seg_end_ = clampf(static_cast<float>(active_.target_rad), p_.q_min, p_.q_max);
        seg_k_ = 0;
      }
    }
    send_status();
    if (++sync_count_ % 5 == 0) send_telem();
    return;
  }
  if (len < 8 || ijp::node_of(can_id) != node) return;
  switch (ijp::base_of(can_id)) {
    case ijp::kCmd:
      pending_ = ijp::Cmd::decode(d);
      have_pending_ = true;
      break;
    case ijp::kParam:
      handle_param(d);
      break;
    default:
      break;
  }
}

void JointDrive::send_status() {
  ijp::Status s;
  s.angle_rad = q_out_;
  s.iq_a = iq_meas_;
  s.state = state_;
  s.flags = static_cast<uint8_t>((out_valid_ ? ijp::kFlagOutputValid : 0) | (hall_bad_ == 0 ? ijp::kFlagMotorValid : 0) |
                                 ((q_out_ <= p_.q_min || q_out_ >= p_.q_max) ? ijp::kFlagLimit : 0) |
                                 (derated_ ? ijp::kFlagDerated : 0));
  s.seq_echo = seq_echo_;
  uint8_t d[8];
  s.encode(d);
  hw_.can_send(ijp::id(ijp::kStatus, static_cast<uint8_t>(p_.node)), d);
}

void JointDrive::send_telem() {
  ijp::Telem t;
  t.faults = faults_;
  t.bus_v = vbus_;
  t.winding_c = ijp::sat8(t_winding_);
  t.board_c = ijp::sat8(t_board_);
  t.twist_rad = q_motor_ - q_out_;
  uint8_t d[8];
  t.encode(d);
  hw_.can_send(ijp::id(ijp::kTelem, static_cast<uint8_t>(p_.node)), d);
}

void JointDrive::handle_param(const uint8_t* d) {
  const auto op = static_cast<ijp::ParamOp>(d[0]);
  const uint8_t idx = d[1];
  uint8_t r[8] = {d[0], idx, 0, 0, 0, 0, 0, 0};
  float* ptr = param_ptr(p_, idx);
  switch (op) {
    case ijp::ParamOp::kRead:
      if (!ptr) r[2] = 1;
      else ijp::put_f32(r + 4, *ptr);
      break;
    case ijp::ParamOp::kWrite:
      if (!ptr) r[2] = 1;
      else if (bridge_on_ && idx < 3) r[2] = 2;  // identity only while off
      else {
        *ptr = ijp::get_f32(d + 4);
        retune();
        ijp::put_f32(r + 4, *ptr);
      }
      break;
    case ijp::ParamOp::kSave: {
      if (bridge_on_) {
        r[2] = 2;
        break;
      }
      StoredParams s;
      s.p = p_;
      seal(s);
      r[2] = hw_.save(s) ? 0 : 2;
      break;
    }
    case ijp::ParamOp::kCalibrate:
      if (state_ == State::kOff || state_ == State::kNoCalibration) start_calibration();
      else r[2] = 2;
      break;
  }
  hw_.can_send(ijp::id(ijp::kParamReply, static_cast<uint8_t>(p_.node)), r);
}

// ----------------------------------------------------------- calibration ----
// Open-loop sweep with a d-axis current: the rotor follows the forced angle.
// Fits the Hall offsets and gains, finds the Hall direction and commutation
// offset (averaged forwards and backwards to cancel lag), and from the output
// encoder the gear direction and ratio. Run it with the joint supported or
// at a gravity-neutral pose (J2/J3), as the J2 guide's stage 2 says.
namespace {
constexpr uint32_t kRampMs = 500, kSweepMs = 4000;
}

void JointDrive::start_calibration() {
  cal_step_ = 0;
  cal_t0_ = now_ms_;
  forced_ = true;
  forced_theta_ = 0;
  forced_id_ = 0;
  c_min_ = s_min_ = 1e9f;
  c_max_ = s_max_ = -1e9f;
  sum_c_ = sum_s_ = sum_c2_ = sum_s2_ = 0;
  corr_dir_ = 0;
  faults_ = 0;
  bridge(true);
  enter(State::kCalibrating, now_ms_);
}

void JointDrive::calibration_step() {
  const uint32_t t = now_ms_ - cal_t0_;
  const float i_cal = 0.3f * p_.i_cont;
  const auto hall_angle = [&]() {
    const float c = (raw_cos_ - p_.hall_off_cos) * p_.hall_gain_cos;
    const float s = (raw_sin_ - p_.hall_off_sin) * p_.hall_gain_sin;
    return std::atan2(s, c);
  };
  const auto accumulate = [&](float dtheta) {
    const float h = hall_angle();
    corr_dir_ += wrap_pi(h - prev_hall_) * sgn(dtheta);
    prev_hall_ = h;
    // candidate offsets for hall_dir = +1 and -1
    sum_c_ += std::cos(forced_theta_ - h);
    sum_s_ += std::sin(forced_theta_ - h);
    sum_c2_ += std::cos(forced_theta_ + h);
    sum_s2_ += std::sin(forced_theta_ + h);
  };

  if (t < kRampMs) {  // 0: pull the rotor onto angle 0
    forced_theta_ = 0;
    forced_id_ = i_cal * static_cast<float>(t) / kRampMs;
  } else if (t < kRampMs + kSweepMs) {  // 1: two electrical turns forward, Hall min/max
    if (cal_step_ == 0) {
      cal_step_ = 1;
      q_out_cal0_ = q_out_;
      out_cal_valid_ = out_valid_;
    }
    forced_id_ = i_cal;
    forced_theta_ = 2.0f * k2Pi * static_cast<float>(t - kRampMs) / kSweepMs;
    c_min_ = std::fmin(c_min_, raw_cos_);
    c_max_ = std::fmax(c_max_, raw_cos_);
    s_min_ = std::fmin(s_min_, raw_sin_);
    s_max_ = std::fmax(s_max_, raw_sin_);
  } else if (t < kRampMs + 2 * kSweepMs) {  // 2: two more turns forward, direction + offset
    if (cal_step_ == 1) {
      cal_step_ = 2;
      if (c_max_ - c_min_ < 200 || s_max_ - s_min_ < 200) {
        fault(ijp::kFaultCalibration);  // too little signal: gap or wiring
        return;
      }
      p_.hall_off_cos = 0.5f * (c_max_ + c_min_);
      p_.hall_off_sin = 0.5f * (s_max_ + s_min_);
      p_.hall_gain_cos = 2.0f / (c_max_ - c_min_);
      p_.hall_gain_sin = 2.0f / (s_max_ - s_min_);
      p_.hall_skew = 0;
      prev_hall_ = hall_angle();
    }
    const float prev = forced_theta_;
    forced_theta_ = 2.0f * k2Pi + 2.0f * k2Pi * static_cast<float>(t - kRampMs - kSweepMs) / kSweepMs;
    accumulate(forced_theta_ - prev);
  } else if (t < kRampMs + 3 * kSweepMs) {  // 3: two turns back
    if (cal_step_ == 2) {
      cal_step_ = 3;
      // forward travel so far: 4 electrical turns
      const float motor_travel = 4.0f * k2Pi / p_.pole_pairs;
      const float dq = q_out_ - q_out_cal0_;
      if (out_cal_valid_ && out_valid_ && std::fabs(dq) > 1e-4f) {
        const float ratio = motor_travel / std::fabs(dq);
        if (std::fabs(ratio / p_.ratio - 1.0f) > 0.15f) {
          fault(ijp::kFaultCalibration);  // wrong ratio: slipping, wrong cartridge or wrong encoder scale
          return;
        }
        p_.gear_sign = sgn(dq);
      }
    }
    const float prev = forced_theta_;
    forced_theta_ = 4.0f * k2Pi - 2.0f * k2Pi * static_cast<float>(t - kRampMs - 2 * kSweepMs) / kSweepMs;
    accumulate(forced_theta_ - prev);
  } else if (t < kRampMs * 2 + 3 * kSweepMs) {  // 4: ramp the current down
    forced_id_ = i_cal * (1.0f - static_cast<float>(t - kRampMs - 3 * kSweepMs) / kRampMs);
  } else {
    const float dir = sgn(corr_dir_);
    const float sc = dir > 0 ? sum_c_ : sum_c2_;
    const float ss = dir > 0 ? sum_s_ : sum_s2_;
    const float n = static_cast<float>(2 * kSweepMs);
    const float resultant = std::sqrt(sc * sc + ss * ss) / n;
    forced_ = false;
    forced_id_ = 0;
    bridge(false);
    if (resultant < 0.95f) {  // more than ~18 deg electrical spread: noisy or slipping
      fault(ijp::kFaultCalibration);
      return;
    }
    p_.hall_dir = dir;
    p_.elec_offset = wrap_2pi(std::atan2(ss, sc));
    p_.calibrated = 1;
    pll_started_ = false;  // restart angle tracking with the new calibration
    enter(State::kOff, now_ms_);
  }
}

}  // namespace jd
