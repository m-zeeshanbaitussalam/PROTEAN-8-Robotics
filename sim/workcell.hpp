// The whole Rev B workcell in software: the real cell controller code, the
// real joint drive code eight times, one CAN bus between them, eight motor +
// cycloid plants, the shared 48 V link and the gravity loads of the arm, the
// part in the gripper and the bed.
#pragma once

#include <array>
#include <deque>
#include <memory>
#include <vector>

#include "../cell-firmware/core/arm_controller.hpp"
#include "../cell-firmware/core/joint_can_drives.hpp"
#include "joint_plant.hpp"
#include "workcell_model.hpp"

namespace sim {

// CAN bus: delivers each frame to every other node at once, and counts bits
// for the bus-load figure (11-bit frame: 47 bits + 8 per byte, +15 % stuffing).
class SimCan : public arm::CanPort {
 public:
  std::array<jd::JointDrive*, 8> drives{};
  uint32_t now_ms = 0;
  uint64_t bits = 0;
  bool cut = false;  // simulate a broken cable

  bool send(uint16_t id, const uint8_t* d, uint8_t len) override {
    count(len);
    if (cut) return true;
    for (auto* j : drives) {
      if (j) j->on_can(id, d, len, now_ms);
    }
    return true;
  }
  bool receive(uint16_t& id, uint8_t* d, uint8_t& len) override {
    if (rx_.empty()) return false;
    const Frame& f = rx_.front();
    id = f.id;
    len = 8;
    for (int i = 0; i < 8; ++i) d[i] = f.d[i];
    rx_.pop_front();
    return true;
  }
  void from_drive(uint16_t id, const uint8_t* d) {
    count(8);
    if (cut) return;
    Frame f{id, {}};
    for (int i = 0; i < 8; ++i) f.d[i] = d[i];
    rx_.push_back(f);
  }

 private:
  struct Frame {
    uint16_t id;
    uint8_t d[8];
  };
  void count(uint8_t len) { bits += static_cast<uint64_t>((47 + 8 * len) * 1.15); }
  std::deque<Frame> rx_;
};

class SimIo : public arm::Io {
 public:
  bool estop = false, power = true, brake_released = false, gripper_closed = false;
  bool estop_pressed() override { return estop; }
  bool motor_power_on() override { return power; }
  void set_brake_release(bool r) override { brake_released = r; }
  void set_gripper(bool c) override { gripper_closed = c; }
};

class Workcell {
 public:
  explicit Workcell(arm::HostOut& host, const std::array<double, 8>& start_pose)
      : drives_(can_), ctl_(drives_, io_, host) {
    for (int j = 0; j < 8; ++j) {
      cfg_[j] = plant_for(j + 1);
      plants_[j] = std::make_unique<JointPlant>(cfg_[j], bus);
      jd::Params p = jd::defaults_for(j + 1);
      apply_true_calibration(cfg_[j], p);  // as left by the bench calibration
      drv_[j] = std::make_unique<jd::JointDrive>(*plants_[j], p);
      plants_[j]->place(start_pose[j]);
      can_.drives[j] = drv_[j].get();
      plants_[j]->on_can_send = [this](uint16_t id, const uint8_t* d) { can_.from_drive(id, d); };
    }
    ctl_.start(0);
  }

  // One millisecond of everything.
  void step_ms() {
    std::array<double, 8> q{};
    for (int j = 0; j < 8; ++j) q[j] = plants_[j]->theta_o;
    gravity_ = gravity_torques(q, io_.gripper_closed);
    for (int k = 0; k < 20; ++k) {
      for (int j = 0; j < 8; ++j) {
        jd::PwmCmd pwm;
        drv_[j]->on_pwm(plants_[j]->sample(), pwm);
        plants_[j]->step(pwm, jd::kPwmDt, supported_ ? 0.0 : gravity_[j]);
      }
      bus.step(jd::kPwmDt);
      peak_bus_ = std::max(peak_bus_, bus.v);
    }
    ++ms_;
    can_.now_ms = ms_;
    for (int j = 0; j < 8; ++j) drv_[j]->tick_1khz(ms_);
    ctl_.tick(ms_);
    // The arm rests on a stand until the drives hold it, then the stand is gone.
    if (supported_ && auto_release_ && ctl_.state() == arm::proto::State::kReady) supported_ = false;
  }

  void host_bytes(const uint8_t* d, size_t n) { ctl_.on_host_bytes(d, n, ms_); }

  uint32_t ms() const { return ms_; }
  arm::ArmController& controller() { return ctl_; }
  SimIo& io() { return io_; }
  SimCan& can() { return can_; }
  JointPlant& plant(int j) { return *plants_[j]; }
  jd::JointDrive& drive(int j) { return *drv_[j]; }
  const std::array<double, 8>& gravity() const { return gravity_; }
  double peak_bus() const { return peak_bus_; }
  void set_supported(bool s, bool auto_release = false) {  // someone holds the arm
    supported_ = s;
    auto_release_ = auto_release;
  }

  Bus bus;

 private:
  SimCan can_;
  arm::JointCanDrives drives_;
  SimIo io_;
  arm::ArmController ctl_;
  std::array<PlantConfig, 8> cfg_;
  std::array<std::unique_ptr<JointPlant>, 8> plants_;
  std::array<std::unique_ptr<jd::JointDrive>, 8> drv_;
  std::array<double, 8> gravity_{};
  uint32_t ms_ = 0;
  double peak_bus_ = 0;
  bool supported_ = true;
  bool auto_release_ = true;
};

}  // namespace sim
