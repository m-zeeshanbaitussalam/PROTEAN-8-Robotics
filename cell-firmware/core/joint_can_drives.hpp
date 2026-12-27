// Drives backend for the eight PROTEAN-8 joint drive boards on one CAN bus
// (1 Mbit/s, protocol in common/joint_can.hpp).
#pragma once

#include <array>
#include <cstdint>

#include "../../common/joint_can.hpp"
#include "config.hpp"
#include "drives.hpp"

namespace arm {

// The board side: FDCAN1 on the STM32H7, or the simulator's bus.
class CanPort {
 public:
  virtual ~CanPort() = default;
  virtual bool send(uint16_t id, const uint8_t* data, uint8_t len) = 0;
  virtual bool receive(uint16_t& id, uint8_t* data, uint8_t& len) = 0;  // false = nothing waiting
};

class JointCanDrives : public Drives {
 public:
  explicit JointCanDrives(CanPort& port) : port_(port) {}

  void begin(uint8_t active_mask, uint32_t now_ms) override;
  void poll(uint32_t now_ms) override;
  bool ready() const override;

  bool alive(int j, uint32_t now_ms) const override;
  double position(int j) const override { return status_[j].angle_rad; }
  bool position_valid(int j) const override { return seen_[j] && (status_[j].flags & ijp::kFlagOutputValid); }
  bool running(int j) const override { return status_[j].state == ijp::State::kRunning; }
  bool holding(int j) const override { return status_[j].state == ijp::State::kHolding; }
  bool faulted(int j) const override {
    return status_[j].state == ijp::State::kFault || status_[j].state == ijp::State::kNoCalibration;
  }
  uint16_t fault_bits(int j) const override { return telem_[j].faults; }
  double current(int j) const override { return status_[j].iq_a; }
  int winding_temp(int j) const override { return telem_[j].winding_c; }
  const ijp::Telem& telem(int j) const { return telem_[j]; }

  void command(int j, DriveCommand cmd, double target_rad, double vel_rad_s) override;
  void send(uint32_t now_ms) override;

  // Read or write one drive parameter (index into jd::Params) between cycles.
  bool param(int j, ijp::ParamOp op, uint8_t index, float value = 0);
  uint32_t rx_frames() const { return rx_frames_; }
  uint32_t tx_errors() const { return tx_errors_; }

 private:
  CanPort& port_;
  uint8_t active_ = 0;
  uint32_t begin_ms_ = 0;
  uint8_t seq_ = 0;
  std::array<ijp::Status, kJoints> status_{};
  std::array<ijp::Telem, kJoints> telem_{};
  std::array<bool, kJoints> seen_{};
  std::array<uint32_t, kJoints> last_rx_ms_{};
  std::array<ijp::Cmd, kJoints> cmd_{};
  uint32_t rx_frames_ = 0, tx_errors_ = 0;
};

}  // namespace arm
