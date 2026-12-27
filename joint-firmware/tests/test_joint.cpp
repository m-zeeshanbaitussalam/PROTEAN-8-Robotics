// Joint drive tests: maths, codecs, then the real drive code closed-loop on
// the plant model (calibration, current loop, tracking under gravity, faults).
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../sim/joint_rig.hpp"
#include "../core/biss.hpp"
#include "../core/drv8353.hpp"

namespace {
int g_failed = 0, g_passed = 0;
#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
      ++g_failed;                                                            \
    } else {                                                                 \
      ++g_passed;                                                            \
    }                                                                        \
  } while (0)
#define CHECK_NEAR(a, b, tol)                                                                          \
  do {                                                                                                 \
    const double _a = (a), _b = (b);                                                                  \
    if (std::fabs(_a - _b) > (tol)) {                                                                 \
      std::printf("  FAIL %s:%d  %s = %g, expected %g +- %g\n", __FILE__, __LINE__, #a, _a, _b, (double)(tol)); \
      ++g_failed;                                                                                      \
    } else {                                                                                           \
      ++g_passed;                                                                                      \
    }                                                                                                  \
  } while (0)

constexpr double kDeg = sim::kPi / 180.0;
using ijp::Ctrl;
using ijp::State;

void test_math() {
  std::printf("FOC maths\n");
  for (float th = 0; th < 6.28f; th += 0.37f) {
    const float s = std::sin(th), c = std::cos(th);
    const jd::Dq x{1.3f, -0.7f};
    const jd::AlphaBeta ab = jd::inv_park(x, s, c);
    const jd::Abc abc = jd::inv_clarke(ab);
    const jd::Dq y = jd::park(jd::clarke(abc.a, abc.b, abc.c), s, c);
    CHECK_NEAR(y.d, x.d, 1e-5);
    CHECK_NEAR(y.q, x.q, 1e-5);
    // SVPWM: line-to-line voltages reproduce the command, duties stay in range
    const jd::AlphaBeta v{20.0f * c, 20.0f * s};
    const jd::Abc d = jd::svpwm(v, 48.0f);
    const jd::Abc want = jd::inv_clarke(v);
    CHECK(d.a >= 0 && d.a <= 1 && d.b >= 0 && d.b <= 1 && d.c >= 0 && d.c <= 1);
    CHECK_NEAR((d.a - d.b) * 48.0, want.a - want.b, 1e-3);
  }
  jd::Pi pi;
  pi.kp = 1;
  pi.ki = 100;
  pi.lo = -1;
  pi.hi = 1;
  for (int i = 0; i < 1000; ++i) pi.update(5.0f, 0.001f);
  CHECK(pi.integ <= 2.0f);  // anti-windup holds the integrator
  CHECK_NEAR(pi.integ, 0.0, 1e-6);  // saturated from the first step: nothing integrated
  CHECK_NEAR(pi.update(-0.5f, 0.001f), -0.55, 1e-4);
}

void test_codecs() {
  std::printf("CAN codecs, parameters, NTC\n");
  ijp::Cmd c;
  c.target_rad = -1.234567;
  c.vel_rad_s = 0.321;
  c.torque_ff = -42;
  c.ctrl = Ctrl::kHold;
  c.seq = 29;
  uint8_t d[8];
  c.encode(d);
  const ijp::Cmd c2 = ijp::Cmd::decode(d);
  CHECK_NEAR(c2.target_rad, c.target_rad, 1e-6);
  CHECK_NEAR(c2.vel_rad_s, 0.321, 1e-3);
  CHECK(c2.torque_ff == -42 && c2.ctrl == Ctrl::kHold && c2.seq == 29);

  ijp::Status s;
  s.angle_rad = 2.5;
  s.iq_a = -12.34;
  s.state = State::kHolding;
  s.flags = ijp::kFlagOutputValid | ijp::kFlagDerated;
  s.seq_echo = 7;
  s.encode(d);
  const ijp::Status s2 = ijp::Status::decode(d);
  CHECK_NEAR(s2.angle_rad, 2.5, 1e-6);
  CHECK_NEAR(s2.iq_a, -12.34, 0.006);
  CHECK(s2.state == State::kHolding && s2.flags == s.flags && s2.seq_echo == 7);

  ijp::Telem t;
  t.faults = ijp::kFaultBusOver | ijp::kFaultTwist;
  t.bus_v = 47.83;
  t.winding_c = 71;
  t.board_c = -5;
  t.twist_rad = -0.0123;
  t.encode(d);
  const ijp::Telem t2 = ijp::Telem::decode(d);
  CHECK(t2.faults == t.faults && t2.winding_c == 71 && t2.board_c == -5);
  CHECK_NEAR(t2.bus_v, 47.83, 0.01);
  CHECK_NEAR(t2.twist_rad, -0.0123, 1e-5);
  CHECK(ijp::node_of(ijp::id(ijp::kParam, 7)) == 7 && ijp::base_of(ijp::id(ijp::kParam, 7)) == ijp::kParam);

  jd::StoredParams sp;
  sp.p = jd::defaults_for(2);
  jd::seal(sp);
  CHECK(jd::valid(sp));
  *jd::param_ptr(sp.p, 5) += 1.0f;
  CHECK(!jd::valid(sp));
  CHECK(jd::param_ptr(sp.p, jd::kParamCount) == nullptr);
  CHECK_NEAR(*jd::param_ptr(sp.p, 0), 2.0, 0);  // index 0 is the node

  for (float tc : {-20.0f, 25.0f, 80.0f, 125.0f}) CHECK_NEAR(jd::ntc_celsius(jd::ntc_counts(tc)), tc, 0.05);
  CHECK(jd::ntc_celsius(4095) < -40);  // open sensor reads cold: the drive faults on it

  // every axis has sane defaults
  for (int n = 1; n <= 8; ++n) {
    const jd::Params p = jd::defaults_for(n);
    CHECK(p.node == n && p.ratio >= 17 && p.i_peak > p.i_cont && p.q_max > 0 && p.q_min < 0);
  }
}

void test_biss_and_drv() {
  std::printf("BiSS-C frame parsing, DRV8353S set-up words\n");
  uint8_t buf[8];
  for (uint32_t pos : {0u, 1u, 524287u, 1048575u, 333333u}) {
    for (int ack = 1; ack <= 4; ++ack) {
      jd::biss_build(pos, 20, false, false, ack, buf, sizeof buf);
      const jd::BissResult r = jd::biss_parse(buf, sizeof buf, 20);
      CHECK(r.ok && r.position == pos && !r.error && !r.warning);
    }
  }
  jd::biss_build(1234, 20, true, false, 2, buf, sizeof buf);
  CHECK(jd::biss_parse(buf, sizeof buf, 20).error);
  jd::biss_build(1234, 20, false, false, 2, buf, sizeof buf);
  buf[3] ^= 0x10;  // one bit flipped on the cable
  CHECK(!jd::biss_parse(buf, sizeof buf, 20).ok);

  const auto w = jd::drv8353::config_words();
  CHECK((w[0] >> 11) == jd::drv8353::kGateDriveHs && ((w[0] >> 8) & 0x7) == 0x3);  // unlock first
  CHECK((w[5] >> 11) == jd::drv8353::kGateDriveHs && ((w[5] >> 8) & 0x7) == 0x6);  // lock last
  CHECK((w[4] >> 11) == jd::drv8353::kCsaControl && ((w[4] >> 6) & 0x3) == 2 && (w[4] & (1u << 9)));  // 20 V/V, VREF/2
  CHECK(((w[1] >> 5) & 0x3) == 0);  // 6x PWM
  for (uint16_t x : w) CHECK((x & 0x8000) == 0);  // all writes
}

void test_boot_and_calibration() {
  std::printf("Boot offsets and commutation/encoder calibration (J2, bench, no gravity)\n");
  sim::JointRig rig(2, /*calibrated=*/false);
  rig.run_ms(150);
  CHECK(rig.drive.state() == State::kNoCalibration);
  // Enabling without calibration is refused
  rig.send_cmd(Ctrl::kRun, 0);
  rig.run_ms(2);
  CHECK(rig.drive.state() == State::kFault);
  CHECK(rig.drive.faults() & ijp::kFaultCalibration);
  rig.send_cmd(Ctrl::kClearFault, 0);
  rig.run_ms(2);
  CHECK(rig.drive.state() == State::kNoCalibration);

  // Calibration over CAN
  uint8_t d[8] = {static_cast<uint8_t>(ijp::ParamOp::kCalibrate), 0, 0, 0, 0, 0, 0, 0};
  rig.drive.on_can(ijp::id(ijp::kParam, 2), d, 8, rig.ms);
  CHECK(rig.drive.state() == State::kCalibrating);
  rig.run_ms(14000);
  CHECK(rig.drive.state() == State::kOff);
  const jd::Params& p = rig.drive.params();
  jd::Params truth = jd::defaults_for(2);
  sim::apply_true_calibration(rig.cfg, truth);
  CHECK(p.calibrated > 0.5f);
  CHECK(p.hall_dir == truth.hall_dir);
  CHECK(p.gear_sign == truth.gear_sign);
  CHECK_NEAR(jd::wrap_pi(p.elec_offset - truth.elec_offset), 0.0, 8 * kDeg);
  CHECK_NEAR(p.hall_off_cos, rig.cfg.c_off, 15);
  CHECK_NEAR(p.hall_off_sin, rig.cfg.s_off, 15);
  std::printf("  found elec offset %.1f deg (true %.1f), Hall offsets %.0f/%.0f\n", p.elec_offset / kDeg,
              truth.elec_offset / kDeg, p.hall_off_cos, p.hall_off_sin);

  // The output encoder zero is set on the bench at the CAD zero pose (out_zero).
  rig.drive.mutable_params().out_zero = truth.out_zero;
  // It now enables and holds.
  rig.run_ms(10);
  const double q0 = rig.plant.theta_o;
  rig.follow([&](double) { return q0; }, 0.3);
  CHECK(rig.drive.state() == State::kRunning);
  CHECK_NEAR(rig.drive.output_angle(), q0, 1e-3);
}

void test_current_loop() {
  std::printf("Current loop step (J2)\n");
  sim::JointRig rig(2);
  rig.run_ms(150);
  const double q0 = rig.plant.theta_o;
  rig.follow([&](double) { return q0; }, 0.05);
  CHECK(rig.drive.state() == State::kRunning);
  rig.drive.bench_current(10.0f);
  // 1 ms later the q current must have settled (1 kHz crossover)
  rig.send_cmd(Ctrl::kRun, q0);
  rig.step_ms();
  CHECK_NEAR(rig.plant.iq, 10.0, 0.6);
  CHECK_NEAR(rig.plant.id, 0.0, 0.6);
  rig.drive.bench_off();
}

void test_tracking_under_gravity() {
  std::printf("Shoulder tracking a 40 deg move under full gravity load (2 kg payload)\n");
  sim::JointRig rig(2);
  // 38.8 N*m gravity at the shoulder with the arm horizontal (design review)
  rig.gravity = [](double q) { return 38.8 * std::cos(q); };
  rig.plant.place(0.0);
  rig.supported = true;  // a person or a stand holds the arm while the drive boots
  rig.run_ms(150);
  rig.follow([](double) { return 0.0; }, 0.05);
  rig.supported = false;  // let go: the drive must catch the full load
  const double worst_hold = rig.follow([](double) { return 0.0; }, 0.6);
  CHECK(rig.drive.state() == State::kRunning);
  std::printf("  sag while enabling under load: %.3f deg\n", worst_hold / kDeg);
  CHECK(worst_hold < 0.5 * kDeg);
  // Quintic 0 -> 40 deg in 2.5 s (30 deg/s class), then hold
  const double T = 2.5, A = 40 * kDeg;
  auto target = [&](double t) {
    const double s = std::min(t / T, 1.0);
    return A * s * s * s * (10 - 15 * s + 6 * s * s);
  };
  const double worst = rig.follow(target, 3.5, 0.0);
  const double final_err = std::fabs(rig.plant.theta_o - A);
  std::printf("  worst following error %.3f deg, final error %.4f deg, iq %.1f A\n", worst / kDeg, final_err / kDeg,
              rig.drive.iq());
  CHECK(worst < 0.5 * kDeg);
  CHECK(final_err < 0.02 * kDeg);
  CHECK(rig.drive.faults() == 0);
}

void test_cmd_timeout_holds() {
  std::printf("Lost commands: the drive holds position (J3)\n");
  sim::JointRig rig(3);
  rig.gravity = [](double q) { return 20.6 * std::cos(q); };
  rig.supported = true;
  rig.run_ms(150);
  rig.follow([](double) { return 0.0; }, 0.05);
  rig.supported = false;
  rig.follow([](double t) { return 0.2 * t; }, 1.0);
  CHECK(rig.drive.state() == State::kRunning);
  rig.run_ms(500);  // no more CMD/SYNC
  CHECK(rig.drive.state() == State::kHolding);
  CHECK(rig.drive.faults() & ijp::kFaultCmdTimeout);
  const double held = rig.plant.theta_o;
  rig.run_ms(500);
  CHECK_NEAR(rig.plant.theta_o, held, 0.05 * kDeg);
  // Clear and resume from where it holds
  rig.send_cmd(Ctrl::kClearFault, held);
  rig.run_ms(4);
  CHECK((rig.drive.faults() & ijp::kFaultCmdTimeout) == 0);
  rig.follow([&](double) { return held; }, 0.2);
  CHECK(rig.drive.state() == State::kRunning);
}

void test_faults() {
  std::printf("Protection: overcurrent, blocked joint, encoder loss, gate fault, bus\n");
  {
    sim::JointRig rig(4);
    rig.run_ms(150);
    rig.follow([](double) { return 0.0; }, 0.1);
    rig.plant.iq = 40;  // a phase short shows up as a huge current
    rig.step_ms();
    CHECK(rig.drive.state() == State::kFault && (rig.drive.faults() & ijp::kFaultOvercurrent));
  }
  {
    sim::JointRig rig(5);
    rig.run_ms(150);
    rig.follow([](double) { return 0.0; }, 0.1);
    rig.plant.external_torque = 200;  // joint hits something solid
    rig.follow([](double t) { return 0.3 * t; }, 1.0);
    CHECK(rig.drive.state() == State::kFault);
    CHECK(rig.drive.faults() & (ijp::kFaultFollowing | ijp::kFaultTwist));
  }
  {
    sim::JointRig rig(1);
    rig.run_ms(150);
    rig.follow([](double) { return 0.0; }, 0.1);
    rig.plant.encoder_fail_ = true;
    rig.follow([](double) { return 0.0; }, 0.01);
    CHECK(rig.drive.state() == State::kFault && (rig.drive.faults() & ijp::kFaultOutputEncoder));
  }
  {
    sim::JointRig rig(6);
    rig.run_ms(150);
    rig.follow([](double) { return 0.0; }, 0.1);
    rig.plant.gate_fault_ = true;
    rig.step_ms();
    CHECK(rig.drive.state() == State::kFault && (rig.drive.faults() & ijp::kFaultGateDriver));
  }
  {
    sim::JointRig rig(7);
    rig.run_ms(150);
    rig.bus.supply_v = 62;  // wrong supply plugged in
    rig.run_ms(200);
    CHECK(rig.drive.faults() & ijp::kFaultBusOver);
  }
  {
    // Soft limit: a target past it is clamped, the joint stops at the limit
    sim::JointRig rig(6);
    rig.run_ms(150);
    const double lim = rig.drive.params().q_max;
    rig.follow([](double) { return 0.0; }, 0.1);
    rig.follow(
        [&](double t) {
          const double u = std::min(t / 4.0, 1.0);
          return (lim + 0.2) * u * u * u * (10 - 15 * u + 6 * u * u);
        },
        4.5);
    CHECK(rig.plant.theta_o <= lim + 0.01);
    CHECK(rig.drive.state() == State::kRunning);
  }
}

void test_regen_chopper() {
  std::printf("Regeneration: fast stop of the waist, chopper keeps the link down\n");
  sim::JointRig rig(1);
  rig.bus.cap = 0.5e-3;  // one board's link capacitors only: worst case
  rig.run_ms(150);
  double peak = 0;
  auto target = [](double t) {
    const double s = std::min(t / 1.0, 1.0);
    return 0.4 * s * s * s * (10 - 15 * s + 6 * s * s);
  };
  const int n = 1600;
  for (int i = 0; i < n; ++i) {
    if (i % 4 == 0) rig.send_cmd(Ctrl::kRun, target(i * 1e-3), 0);
    rig.step_ms();
    peak = std::max(peak, rig.bus.v);
  }
  std::printf("  peak link voltage %.2f V (chopper on at 54 V, trip at 58 V)\n", peak);
  CHECK(peak > 50.0);  // regen really happened
  CHECK(peak < 57.0);
  CHECK(rig.drive.faults() == 0);
}

void test_status_frames() {
  std::printf("STATUS every SYNC, TELEM every 5th\n");
  sim::JointRig rig(8);
  rig.run_ms(150);
  rig.statuses.clear();
  rig.telems.clear();
  rig.follow([](double t) { return std::min(0.1, 0.5 * t); }, 0.4);
  CHECK(rig.statuses.size() == 100);
  CHECK(rig.telems.size() == 20);
  CHECK(rig.statuses.back().state == State::kRunning);
  CHECK(rig.statuses.back().flags & ijp::kFlagOutputValid);
  CHECK_NEAR(rig.statuses.back().angle_rad, 0.1, 0.002);
  CHECK_NEAR(rig.telems.back().bus_v, 48.0, 1.0);
}

}  // namespace

int main() {
  test_math();
  test_codecs();
  test_biss_and_drv();
  test_boot_and_calibration();
  test_current_loop();
  test_tracking_under_gravity();
  test_cmd_timeout_holds();
  test_faults();
  test_regen_chopper();
  test_status_frames();
  std::printf("\n%d checks passed, %d failed\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}
