// The Rev B cell controller: one STM32H7 drives the six-axis arm and the
// two-axis bed as one eight-axis machine. Independent of the STM32 so it runs
// in the PC tests and the simulator. The port calls:
//
//   on_host_bytes()  with bytes from the PC (USB/UART)
//   tick(now_ms)     once per millisecond
//
// What it does:
//   * waits for the eight joint drives to report on CAN
//   * HOME: takes each drive's absolute output angle (no motion)
//   * ENABLE: drives energise and hold where they are, then READY
//   * plays the PC's 8-axis trajectory points every 4 ms (CMD + SYNC on CAN)
//   * watches e-stop, motor power, drive faults and silence, encoders, limits,
//     following error, buffer underrun and the PC link; any fault -> FAULT
//
// Rev B has no holding brakes yet (mass allowance only). So on a fault the
// drives that are still healthy HOLD position with their bridges on, and keep
// holding after CLEAR_FAULT; only an explicit DISABLE switches them off.
// Support J2/J3 (and a loaded bed) before sending DISABLE.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "config.hpp"
#include "drives.hpp"
#include "protocol.hpp"

namespace arm {

// Digital inputs and outputs (24 V side, through optocouplers and relays)
class Io {
 public:
  virtual ~Io() = default;
  virtual bool estop_pressed() = 0;
  virtual bool motor_power_on() = 0;           // 48 V contactor closed
  virtual void set_brake_release(bool release) = 0;  // for the brakes still to be designed
  virtual void set_gripper(bool closed) = 0;
};

class HostOut {
 public:
  virtual ~HostOut() = default;
  virtual void write(const uint8_t* data, size_t len) = 0;
};

struct Point {
  std::array<double, kJoints> q;
};

struct ControllerOptions {
  uint8_t active_mask = kActiveJoints;  // axes wired up; others just follow commands
};

class ArmController {
 public:
  ArmController(Drives& drives, Io& io, HostOut& host, ControllerOptions options = ControllerOptions());

  void start(uint32_t now_ms);
  void tick(uint32_t now_ms);
  void on_host_bytes(const uint8_t* data, size_t len, uint32_t now_ms);

  proto::State state() const { return state_; }
  uint16_t faults() const { return faults_; }
  uint8_t homed_mask() const { return homed_mask_; }
  uint8_t hold_mask() const { return hold_mask_; }
  size_t queued_points() const { return count_; }
  const std::array<double, kJoints>& commanded() const { return cmd_; }
  const std::array<double, kJoints>& measured() const { return meas_; }

 private:
  void handle_frame(const proto::Frame& f, uint32_t now_ms);
  void ack(uint8_t type, proto::Result r);
  void send_status();
  void raise_fault(uint16_t bits);
  void run_cycle(uint32_t now_ms);
  void check_safety(uint32_t now_ms);
  bool all_running() const;
  void command_drives();
  bool active(int j) const { return (opt_.active_mask >> j) & 1; }

  Drives& drives_;
  Io& io_;
  HostOut& host_;
  ControllerOptions opt_;
  proto::Parser parser_;

  proto::State state_ = proto::State::kBoot;
  uint16_t faults_ = 0;
  uint8_t homed_mask_ = 0;
  uint8_t hold_mask_ = 0;      // drives told to keep holding after a fault
  uint8_t clear_cycles_ = 0;   // cycles left sending ClearFault to the drives
  uint32_t ticks_ = 0;
  uint32_t enable_started_ms_ = 0;
  uint32_t last_host_ms_ = 0;
  uint8_t status_seq_ = 0;

  std::array<double, kJoints> cmd_{};
  std::array<double, kJoints> prev_cmd_{};
  double last_step_ = 0;
  std::array<double, kJoints> meas_{};
  std::array<uint8_t, kJoints> enc_bad_{};

  std::array<Point, kPointCapacity> buf_{};
  size_t head_ = 0, count_ = 0;
  std::array<double, kJoints> last_queued_{};
};

}  // namespace arm
