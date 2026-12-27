// Physics of one Rev B joint for the PC simulator and tests: 48 V link,
// three-phase bridge (average model), PMSM in d/q, rotor, cycloid reducer with
// backlash and torsional stiffness, output inertia and friction, gravity, plus
// the sensors the drive reads (shunt ADCs, two Hall ICs, absolute output
// encoder, NTCs). The joint firmware runs against this exactly as it would
// against the board.
//
// Every "true" value here (Hall offsets, commutation offset, gear direction)
// is deliberately different from the firmware defaults, so the calibration
// and the tests have something real to find.
#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <random>

#include "../joint-firmware/core/joint_drive.hpp"

namespace sim {

constexpr double kPi = 3.14159265358979323846;

// Shared 48 V link: one-way supply (cannot absorb regen), capacitor bank,
// brake chopper resistor.
struct Bus {
  double v = 48.0;
  double supply_v = 48.0, supply_r = 0.02;  // ohm
  double cap = 4.0e-3;                      // F, all drive boards together
  double chopper_r = 8.0;                   // ohm
  bool chopper = false;
  double load_w = 0;                        // summed each step by the joints

  void step(double dt) {
    double i_supply = v < supply_v ? (supply_v - v) / supply_r : 0.0;
    double i_chop = chopper ? v / chopper_r : 0.0;
    v += (i_supply - load_w / std::max(v, 1.0) - i_chop) / cap * dt;
    load_w = 0;
    chopper = false;  // drives set it again every tick
  }
};

struct PlantConfig {
  // motor (true values; the firmware has its own estimates)
  double pole_pairs = 7, r = 0.05, l = 120e-6, kt = 0.134, j_rotor = 4.23e-4;
  double motor_friction = 0.004;  // N*m coulomb at the motor
  // reducer
  double ratio = 29, gear_sign = -1;  // output = gear_sign * motor / ratio
  double stiffness = 15000;           // N*m/rad at the output
  double damping = 20;                // N*m*s/rad at the output
  double backlash = 2.9e-4;           // rad total at the output (1 arcmin)
  // load
  double j_load = 2.0;
  double coulomb = 1.0, viscous = 0.5;  // output friction N*m, N*m*s/rad
  // sensors
  double hall_offset_true = 1.1;      // rad electrical, rotor magnets vs encoder track
  double hall_dir_true = 1;
  double c_off = 2041, s_off = 2063, c_amp = 640, s_amp = 590, skew = 0.02;  // ADC counts
  double out_zero_true = 2.3;         // rad, encoder raw angle at kinematic zero
  double out_sign_true = 1;
  int out_bits = 20;
  // thermal
  double r_th = 1.2, c_th = 250, ambient = 30;
  unsigned seed = 1;
};

// Parameters for the firmware that match a PlantConfig, as if the bench
// calibration had already been done. Used by tests that are not about calibration.
inline void apply_true_calibration(const PlantConfig& c, jd::Params& p) {
  p.hall_off_cos = static_cast<float>(c.c_off);
  p.hall_off_sin = static_cast<float>(c.s_off);
  p.hall_gain_cos = static_cast<float>(1.0 / c.c_amp);
  p.hall_gain_sin = static_cast<float>(1.0 / c.s_amp);
  p.hall_skew = static_cast<float>(c.skew);
  p.hall_dir = static_cast<float>(c.hall_dir_true);
  // electrical angle = pp * motor angle; hall angle = dir * (pp * motor) + offset_true
  // firmware: theta_e = dir * hall + elec_offset  ->  elec_offset = -dir * offset_true
  p.elec_offset = static_cast<float>(std::fmod(-c.hall_dir_true * c.hall_offset_true + 4 * kPi, 2 * kPi));
  p.gear_sign = static_cast<float>(c.gear_sign);
  p.out_zero = static_cast<float>(c.out_zero_true);
  p.out_sign = static_cast<float>(c.out_sign_true);
  p.out_bits = static_cast<float>(c.out_bits);
  p.calibrated = 1;
}

class JointPlant : public jd::JointHw {
 public:
  explicit JointPlant(const PlantConfig& c, Bus& bus) : c_(c), bus_(bus), rng_(c.seed) {}

  // ---- JointHw
  void set_bridge(bool on) override { bridge_ = on; }
  bool gate_fault() override { return gate_fault_; }
  bool read_output_encoder(uint32_t& raw) override {
    if (encoder_fail_) return false;
    const double full = std::ldexp(1.0, c_.out_bits);
    double a = c_.out_sign_true * theta_o + c_.out_zero_true;
    a = std::fmod(a, 2 * kPi);
    if (a < 0) a += 2 * kPi;
    raw = static_cast<uint32_t>(a / (2 * kPi) * full) % static_cast<uint32_t>(full);
    return true;
  }
  void set_chopper(bool on) override { bus_.chopper = bus_.chopper || on; }
  void can_send(uint16_t id, const uint8_t* d) override {
    if (on_can_send) on_can_send(id, d);
  }
  bool save(const jd::StoredParams& p) override {
    saved = p;
    return true;
  }

  // ---- sensors at the PWM centre
  jd::AdcFrame sample() {
    jd::AdcFrame f{};
    const double te = c_.pole_pairs * theta_m;
    const double s = std::sin(te), co = std::cos(te);
    const double ialpha = id * co - iq * s, ibeta = id * s + iq * co;
    const double ia = ialpha, ib = -0.5 * ialpha + 0.866025403784 * ibeta, ic = -ia - ib;
    f.ia = adc(2048 + ia / jd::kAmpsPerCount, 2);
    f.ib = adc(2048 + ib / jd::kAmpsPerCount, 2);
    f.ic = adc(2048 + ic / jd::kAmpsPerCount, 2);
    const double h = c_.hall_dir_true * te + c_.hall_offset_true;
    f.hall_cos = adc(c_.c_off + c_.c_amp * std::cos(h), 3);
    f.hall_sin = adc(c_.s_off + c_.s_amp * std::sin(h + c_.skew), 3);
    f.vbus = adc(bus_.v / jd::kBusDivider / jd::kVref * jd::kAdcFull, 1);
    f.ntc_winding = adc(jd::ntc_counts(static_cast<float>(t_winding)), 1);
    f.ntc_board = adc(jd::ntc_counts(35.0f), 1);
    return f;
  }

  // ---- advance the physics by dt with the bridge duties held
  void step(const jd::PwmCmd& pwm, double dt, double gravity_torque) {
    const int sub = 2;
    const double h = dt / sub;
    for (int k = 0; k < sub; ++k) {
      const double we = c_.pole_pairs * omega_m;
      const double flux = c_.kt / (1.5 * c_.pole_pairs);
      if (bridge_ && pwm.on) {
        const double m = (pwm.a + pwm.b + pwm.c) / 3.0;
        const double va = (pwm.a - m) * bus_.v, vb = (pwm.b - m) * bus_.v, vc = (pwm.c - m) * bus_.v;
        const double valpha = (2 * va - vb - vc) / 3.0, vbeta = (vb - vc) / std::sqrt(3.0);
        const double te = c_.pole_pairs * theta_m;
        const double s = std::sin(te), co = std::cos(te);
        const double vd = valpha * co + vbeta * s, vq = -valpha * s + vbeta * co;
        id += (vd - c_.r * id + we * c_.l * iq) / c_.l * h;
        iq += (vq - c_.r * iq - we * c_.l * id - we * flux) / c_.l * h;
        bus_.load_w += 1.5 * (vd * id + vq * iq) / sub;
      } else {
        id = iq = 0;  // bridge off: the back-EMF stays under the link voltage at these speeds
      }
      const double te_m = c_.kt * iq;
      // reducer: twist measured at the output
      const double delta = c_.gear_sign * theta_m / c_.ratio - theta_o;
      const double half = 0.5 * c_.backlash;
      double engaged = 0;
      if (delta > half) engaged = delta - half;
      else if (delta < -half) engaged = delta + half;
      const double rel_v = c_.gear_sign * omega_m / c_.ratio - omega_o;
      const double tau_g = c_.stiffness * engaged + (engaged != 0 ? c_.damping * rel_v : 0.0);
      const double tau_m = te_m - c_.gear_sign * tau_g / c_.ratio - c_.motor_friction * std::tanh(omega_m / 0.5);
      omega_m += tau_m / c_.j_rotor * h;
      theta_m += omega_m * h;
      const double tau_o = tau_g - gravity_torque - external_torque - c_.coulomb * std::tanh(omega_o / 0.002) -
                           c_.viscous * omega_o;
      omega_o += tau_o / c_.j_load * h;
      theta_o += omega_o * h;
      t_winding += (1.5 * c_.r * (id * id + iq * iq) - (t_winding - c_.ambient) / c_.r_th) / c_.c_th * h;
    }
  }

  // Put the joint at an output angle with the gear at rest.
  void place(double q) {
    theta_o = q;
    theta_m = c_.gear_sign * q * c_.ratio;
    omega_m = omega_o = 0;
  }

  // state (public for the simulator's logs and the tests)
  double id = 0, iq = 0;
  double theta_m = 0, omega_m = 0;  // motor, rad
  double theta_o = 0, omega_o = 0;  // output, kinematic convention
  double t_winding = 30;
  double external_torque = 0;
  bool gate_fault_ = false, encoder_fail_ = false;
  jd::StoredParams saved{};
  std::function<void(uint16_t, const uint8_t*)> on_can_send;
  const PlantConfig& config() const { return c_; }

 private:
  uint16_t adc(double v, double noise) {
    v += std::normal_distribution<double>(0.0, noise)(rng_);
    if (v < 0) v = 0;
    if (v > 4095) v = 4095;
    return static_cast<uint16_t>(v + 0.5);
  }

  PlantConfig c_;
  Bus& bus_;
  bool bridge_ = false;
  std::mt19937 rng_;
};

// True-plant settings per axis (node 1..8): motor family values from the
// design data, reducer stiffness/backlash guesses for a cycloid of that size,
// output inertia and friction from the CAD analysis (engineering.py FRIC).
inline PlantConfig plant_for(int node) {
  PlantConfig c;
  const jd::Params p = jd::defaults_for(node);
  c.ratio = p.ratio;
  c.kt = p.kt * 1.04;   // the real motor is never exactly the estimate
  c.r = p.r_phase * 1.1;
  c.l = p.l_phase * 0.9;
  c.j_rotor = p.j_rotor;
  c.j_load = p.j_load;
  static const double stiff[4] = {15000, 8000, 3000, 1200};
  static const double back[4] = {2.9e-4, 2.9e-4, 4.4e-4, 5.8e-4};
  static const double fric[8] = {0.55, 1.0, 0.65, 0.30, 0.28, 0.15, 0.45, 0.20};
  const int fam = static_cast<int>(p.family);
  c.stiffness = stiff[fam];
  c.damping = 0.02 * c.stiffness;
  c.backlash = back[fam];
  c.coulomb = fric[node - 1];
  c.viscous = 0.3 * fric[node - 1];
  c.motor_friction = 0.02 * p.kt * p.i_cont;
  c.hall_offset_true = 0.4 + 0.37 * node;
  c.out_zero_true = 0.9 * node - 1.0;
  c.seed = static_cast<unsigned>(node);
  c.r_th = fam == 0 ? 1.0 : fam == 1 ? 1.4 : fam == 2 ? 2.5 : 4.0;
  c.c_th = fam == 0 ? 300 : fam == 1 ? 200 : fam == 2 ? 90 : 50;
  return c;
}

}  // namespace sim
