// One joint drive running on its plant, with a stand-in for the cell
// controller's CAN traffic. Used by the joint tests and the J2 bench study.
#pragma once

#include <functional>
#include <vector>

#include "joint_plant.hpp"

namespace sim {

struct JointRig {
  Bus bus;
  PlantConfig cfg;
  JointPlant plant;
  jd::Params params;
  jd::JointDrive drive;
  uint32_t ms = 0;
  uint8_t seq = 0;
  std::function<double(double)> gravity = [](double) { return 0.0; };  // N*m vs output angle
  bool supported = false;  // true: someone holds the arm (gravity not applied)
  std::vector<ijp::Status> statuses;
  std::vector<ijp::Telem> telems;

  JointRig(int node, bool calibrated = true)
      : cfg(plant_for(node)), plant(cfg, bus), params(make_params(node, cfg, calibrated)), drive(plant, params) {
    plant.on_can_send = [this](uint16_t id, const uint8_t* d) {
      if (ijp::base_of(id) == ijp::kStatus) statuses.push_back(ijp::Status::decode(d));
      if (ijp::base_of(id) == ijp::kTelem) telems.push_back(ijp::Telem::decode(d));
    };
  }

  static jd::Params make_params(int node, const PlantConfig& c, bool calibrated) {
    jd::Params p = jd::defaults_for(node);
    if (calibrated) apply_true_calibration(c, p);
    return p;
  }

  uint8_t node() const { return static_cast<uint8_t>(params.node); }

  // One millisecond: 20 PWM periods, then the drive's 1 kHz tick.
  void step_ms() {
    jd::PwmCmd pwm;
    for (int k = 0; k < 20; ++k) {
      const jd::AdcFrame f = plant.sample();
      drive.on_pwm(f, pwm);
      plant.step(pwm, jd::kPwmDt, supported ? 0.0 : gravity(plant.theta_o));
      bus.step(jd::kPwmDt);
    }
    ++ms;
    drive.tick_1khz(ms);
  }

  void run_ms(int n) {
    for (int i = 0; i < n; ++i) step_ms();
  }

  // What the cell sends every 4 ms: CMD then SYNC.
  void send_cmd(ijp::Ctrl ctrl, double target, double vel = 0, int8_t tff = 0) {
    ijp::Cmd c;
    c.target_rad = target;
    c.vel_rad_s = vel;
    c.torque_ff = tff;
    c.ctrl = ctrl;
    c.seq = seq++ & 0x1F;
    uint8_t d[8];
    c.encode(d);
    drive.on_can(ijp::id(ijp::kCmd, node()), d, 8, ms);
    drive.on_can(ijp::kSync, d, 0, ms);
  }

  // Follow a target function for `seconds`, sending a CMD every 4 ms.
  // Returns the largest |target - output| seen after `settle_s`.
  double follow(const std::function<double(double)>& target, double seconds, double settle_s = 0.0,
                ijp::Ctrl ctrl = ijp::Ctrl::kRun) {
    double worst = 0;
    const int n = static_cast<int>(seconds * 1000);
    for (int i = 0; i < n; ++i) {
      if (i % 4 == 0) {
        const double t = i * 1e-3;
        send_cmd(ctrl, target(t), (target(t + 0.004) - target(t)) / 0.004);
      }
      step_ms();
      if (i * 1e-3 >= settle_s) worst = std::max(worst, std::fabs(target(i * 1e-3) - plant.theta_o));
    }
    return worst;
  }
};

}  // namespace sim
