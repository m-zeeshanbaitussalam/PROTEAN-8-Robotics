#include "joint_can_drives.hpp"

namespace arm {

namespace {
int joint_of_node(uint8_t node) {
  for (int j = 0; j < kJoints; ++j) {
    if (kJointConfig[j].node_id == node) return j;
  }
  return -1;
}
}  // namespace

void JointCanDrives::begin(uint8_t active_mask, uint32_t now_ms) {
  active_ = active_mask;
  begin_ms_ = now_ms;
  for (int j = 0; j < kJoints; ++j) {
    seen_[j] = false;
    cmd_[j] = ijp::Cmd{};
  }
}

void JointCanDrives::poll(uint32_t now_ms) {
  uint16_t id;
  uint8_t d[8];
  uint8_t len;
  while (port_.receive(id, d, len)) {
    ++rx_frames_;
    if (len < 8) continue;
    const int j = joint_of_node(ijp::node_of(id));
    if (j < 0) continue;
    switch (ijp::base_of(id)) {
      case ijp::kStatus:
        status_[j] = ijp::Status::decode(d);
        seen_[j] = true;
        last_rx_ms_[j] = now_ms;
        break;
      case ijp::kTelem:
        telem_[j] = ijp::Telem::decode(d);
        break;
      default:
        break;
    }
  }
}

bool JointCanDrives::ready() const {
  for (int j = 0; j < kJoints; ++j) {
    if (((active_ >> j) & 1) && (!seen_[j] || status_[j].state == ijp::State::kBoot)) return false;
  }
  return true;
}

bool JointCanDrives::alive(int j, uint32_t now_ms) const {
  if (!seen_[j]) return now_ms - begin_ms_ < kDriveBootGraceMs;
  return now_ms - last_rx_ms_[j] <= kDriveRxTimeoutMs;
}

void JointCanDrives::command(int j, DriveCommand cmd, double target_rad, double vel_rad_s) {
  ijp::Cmd& c = cmd_[j];
  c.target_rad = target_rad;
  c.vel_rad_s = vel_rad_s;
  c.torque_ff = 0;
  switch (cmd) {
    case DriveCommand::kOff: c.ctrl = ijp::Ctrl::kOff; break;
    case DriveCommand::kRun: c.ctrl = ijp::Ctrl::kRun; break;
    case DriveCommand::kHold: c.ctrl = ijp::Ctrl::kHold; break;
    case DriveCommand::kClearFault: c.ctrl = ijp::Ctrl::kClearFault; break;
  }
}

void JointCanDrives::send(uint32_t) {
  uint8_t d[8];
  for (int j = 0; j < kJoints; ++j) {
    if (!((active_ >> j) & 1)) continue;
    cmd_[j].seq = seq_ & 0x1F;
    cmd_[j].encode(d);
    if (!port_.send(ijp::id(ijp::kCmd, kJointConfig[j].node_id), d, 8)) ++tx_errors_;
  }
  ++seq_;
  if (!port_.send(ijp::kSync, d, 0)) ++tx_errors_;  // every drive latches its CMD now
}

bool JointCanDrives::param(int j, ijp::ParamOp op, uint8_t index, float value) {
  uint8_t d[8] = {static_cast<uint8_t>(op), index, 0, 0, 0, 0, 0, 0};
  ijp::put_f32(d + 4, value);
  return port_.send(ijp::id(ijp::kParam, kJointConfig[j].node_id), d, 8);
}

}  // namespace arm
