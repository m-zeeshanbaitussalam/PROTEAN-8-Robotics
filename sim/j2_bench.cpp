// J2 shoulder bench study in simulation: the same steps the J2 guide's
// "Calibrate on the bench, then hand over control" page asks for on the real
// cartridge, run on the model first so the numbers to expect are known.
//
//   j2_bench [out_dir]      writes j2_*.csv and prints a summary
//
//   1. boot (current-sense offsets), commutation + Hall + gear calibration
//   2. current step 0 -> 10 A (bench mode, arm supported)
//   3. 1 kg and 2 kg payload: catch the arm when the support is removed,
//      then a 40 deg quintic move up and back, logging following error,
//      current and winding temperature
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

#include "joint_rig.hpp"

namespace {
constexpr double kD = sim::kPi / 180.0;

void calibration(const std::string& dir) {
  sim::JointRig rig(2, false);
  rig.run_ms(150);
  rig.drive.start_calibration();
  FILE* f = std::fopen((dir + "/j2_calibration.csv").c_str(), "w");
  std::fprintf(f, "t,electrical_forced,hall_cos,hall_sin,output_deg\n");
  for (int i = 0; i < 13600; ++i) {
    rig.step_ms();
    if (i % 5 == 0) {
      const jd::AdcFrame a = rig.plant.sample();
      std::fprintf(f, "%.3f,%.4f,%d,%d,%.5f\n", i * 1e-3, rig.drive.electrical_angle(), a.hall_cos, a.hall_sin,
                   rig.plant.theta_o / kD);
    }
  }
  std::fclose(f);
  jd::Params t = jd::defaults_for(2);
  sim::apply_true_calibration(rig.cfg, t);
  const jd::Params& p = rig.drive.params();
  std::printf("calibration: %s, Hall dir %+.0f (true %+.0f), gear sign %+.0f (true %+.0f), commutation offset %.1f deg "
              "(true %.1f), Hall offsets %.0f / %.0f counts (true %.0f / %.0f)\n",
              p.calibrated > 0.5f ? "PASSED" : "FAILED", p.hall_dir, t.hall_dir, p.gear_sign, t.gear_sign,
              p.elec_offset / kD, t.elec_offset / kD, p.hall_off_cos, p.hall_off_sin, rig.cfg.c_off, rig.cfg.s_off);
}

void current_step(const std::string& dir) {
  sim::JointRig rig(2);
  rig.run_ms(150);
  const double q0 = rig.plant.theta_o;
  rig.follow([&](double) { return q0; }, 0.05);
  FILE* f = std::fopen((dir + "/j2_current_step.csv").c_str(), "w");
  std::fprintf(f, "t_us,iq_ref,iq,id\n");
  rig.drive.bench_current(10.0f);
  rig.send_cmd(ijp::Ctrl::kRun, q0);
  jd::PwmCmd pwm;
  for (int k = 0; k < 60; ++k) {  // 3 ms at the PWM rate
    rig.drive.on_pwm(rig.plant.sample(), pwm);
    rig.plant.step(pwm, jd::kPwmDt, 0);
    rig.bus.step(jd::kPwmDt);
    std::fprintf(f, "%d,10,%.3f,%.3f\n", k * 50, rig.plant.iq, rig.plant.id);
  }
  std::fclose(f);
  std::printf("current step: iq = %.2f A after 3 ms (target 10 A); see j2_current_step.csv for the rise\n", rig.plant.iq);
}

void loaded_move(const std::string& dir, double payload_kg) {
  sim::JointRig rig(2);
  // Shoulder gravity from the design review: 32.0 N*m at 1 kg, 38.8 N*m at 2 kg (arm horizontal)
  const double g = payload_kg >= 2 ? 38.8 : 32.0;
  rig.gravity = [g](double q) { return g * std::cos(q); };
  rig.supported = true;
  rig.run_ms(150);
  rig.follow([](double) { return 0.0; }, 0.05);
  rig.supported = false;
  char name[64];
  std::snprintf(name, sizeof name, "/j2_move_%.0fkg.csv", payload_kg);
  FILE* f = std::fopen((dir + name).c_str(), "w");
  std::fprintf(f, "t,target_deg,output_deg,iq,winding_c,correction_deg\n");
  const double T = 2.0, A = -40 * kD;  // lift 40 deg in 2 s (30 deg/s class), hold, lower
  auto target = [&](double t) {
    auto qu = [](double s) { s = std::min(std::max(s, 0.0), 1.0); return s * s * s * (10 - 15 * s + 6 * s * s); };
    if (t < 0.5) return 0.0;
    if (t < 0.5 + T) return A * qu((t - 0.5) / T);
    if (t < 3.5 + T) return A;
    return A * (1 - qu((t - 3.5 - T) / T));
  };
  double worst = 0, peak_i = 0;
  for (int i = 0; i < 8000; ++i) {
    const double t = i * 1e-3;
    if (i % 4 == 0) rig.send_cmd(ijp::Ctrl::kRun, target(t));
    rig.step_ms();
    worst = std::max(worst, std::fabs(target(t) - rig.plant.theta_o));
    peak_i = std::max(peak_i, std::fabs(rig.plant.iq));
    if (i % 4 == 0) {
      std::fprintf(f, "%.3f,%.4f,%.4f,%.2f,%.2f,%.4f\n", t, target(t) / kD, rig.plant.theta_o / kD, rig.plant.iq,
                   rig.plant.t_winding, rig.drive.correction() / kD);
    }
  }
  std::fclose(f);
  std::printf("%.0f kg payload: worst following %.3f deg, final %.4f deg, peak iq %.1f A (%.2f N*m motor), faults 0x%x\n",
              payload_kg, worst / kD, (rig.plant.theta_o - 0) / kD, peak_i, peak_i * rig.cfg.kt, rig.drive.faults());
}

}  // namespace

int main(int argc, char** argv) {
  const std::string dir = argc > 1 ? argv[1] : ".";
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (ec) {
    std::fprintf(stderr, "cannot create %s\n", dir.c_str());
    return 1;
  }
  calibration(dir);
  current_step(dir);
  loaded_move(dir, 1.0);
  loaded_move(dir, 2.0);
  return 0;
}
