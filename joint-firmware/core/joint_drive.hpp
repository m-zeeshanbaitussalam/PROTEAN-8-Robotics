// One PROTEAN-8 joint drive: STM32G4 + DRV8353S three-phase bridge on a 48 V
// link, a custom 12-slot/14-pole BLDC, a cycloid cartridge (H/M/S/W) and two
// encoders:
//   * motor: two DRV5055 linear Hall ICs reading a 14-pole axial track
//     (sin/cos, one electrical cycle = 1/7 motor turn), see the J2 guide p.12-15
//   * output: an absolute ring after the reducer (BiSS-C, e.g. RLS AksIM-2)
//
// Loops, all in this class, independent of the STM32 so the PC tests and the
// simulator run exactly this code:
//   20 kHz  on_pwm(): current sampling, Hall angle + PLL, d/q current PI,
//           SVPWM, overcurrent trip; every 2nd call the motor speed PI
//    1 kHz  tick_1khz(): output encoder, CMD interpolation, dual-loop position
//           control (motor-side position + slow output-encoder correction that
//           removes backlash and twist), temperatures, bus, state machine,
//           calibration sequence
//   on CAN  on_can(): CMD latch, SYNC, PARAM; STATUS/TELEM replies
//
// Positions on the bus are output angles in the kinematic convention
// (host/arm/kinematics.py), absolute, after this board's calibration.
#pragma once

#include <cstdint>

#include "../../common/joint_can.hpp"
#include "foc_math.hpp"
#include "params.hpp"

namespace jd {

constexpr float kPwmHz = 20000.0f;
constexpr float kPwmDt = 1.0f / kPwmHz;
constexpr int kVelDivider = 2;             // speed loop at 10 kHz
constexpr float kVelDt = kPwmDt * kVelDivider;
constexpr float kTickDt = 0.001f;
constexpr int kCycleTicks = 4;             // cell cycle 4 ms = one CMD per 4 ticks
constexpr int kOffsetSamples = 2000;       // 100 ms of current-sense offset averaging at boot
constexpr int kOutputBadLimit = 3;         // bad absolute reads in a row = fault
constexpr int kHallBadLimit = 20;          // bad Hall samples in a row (1 ms) = fault

// Raw ADC values the PWM-centre trigger captures (12-bit, right aligned).
struct AdcFrame {
  uint16_t ia, ib, ic;     // shunt amplifiers, 1.65 V = 0 A
  uint16_t hall_cos, hall_sin;
  uint16_t vbus;           // through the 2 x 100k / 10k divider
  uint16_t ntc_winding, ntc_board;
};

struct PwmCmd {
  float a = 0.5f, b = 0.5f, c = 0.5f;  // duty per leg, 0..1
  bool on = false;                     // false: all six switches off
};

// Board functions the drive needs. The STM32 port implements them with the
// HAL; the simulator with models.
class JointHw {
 public:
  virtual ~JointHw() = default;
  virtual void set_bridge(bool on) = 0;            // DRV8353S ENABLE + TIM1 main output
  virtual bool gate_fault() = 0;                   // DRV8353S nFAULT is low
  virtual bool read_output_encoder(uint32_t& raw) = 0;  // false on CRC, timeout or error bit
  virtual void set_chopper(bool on) = 0;           // brake-resistor switch across the link
  virtual void can_send(uint16_t id, const uint8_t* data) = 0;  // 8 bytes
  virtual bool save(const StoredParams& p) = 0;    // flash write
};

class JointDrive {
 public:
  JointDrive(JointHw& hw, const Params& p);

  void on_pwm(const AdcFrame& adc, PwmCmd& out);
  void tick_1khz(uint32_t now_ms);
  void on_can(uint16_t id, const uint8_t* data, uint8_t len, uint32_t now_ms);

  // ---- for tests, the simulator and debugging
  ijp::State state() const { return state_; }
  uint16_t faults() const { return faults_; }
  float output_angle() const { return q_out_; }
  float motor_side_angle() const { return q_motor_; }
  float target() const { return q_ref_; }
  float iq() const { return iq_meas_; }
  float id() const { return id_meas_; }
  float iq_ref() const { return iq_ref_; }
  float motor_speed() const { return pll_.omega / p_.pole_pairs; }  // rad/s, motor
  float electrical_angle() const { return theta_e_; }
  float bus_voltage() const { return vbus_; }
  float winding_temp() const { return t_winding_; }
  float correction() const { return corr_; }
  const Params& params() const { return p_; }
  Params& mutable_params() { return p_; }
  void retune();  // recompute loop gains after a parameter change

  // Direct modes for bench bring-up (no CAN): torque (current) and speed.
  void bench_current(float iq_amps) { bench_mode_ = 1; bench_iq_ = iq_amps; }
  void bench_off() { bench_mode_ = 0; }
  void start_calibration();

 private:
  void enter(ijp::State s, uint32_t now_ms);
  void fault(uint16_t bits);
  void bridge(bool on);
  void read_output();
  void position_loop();
  void calibration_step();
  void send_status();
  void send_telem();
  void handle_param(const uint8_t* d);
  float current_limit();

  JointHw& hw_;
  Params p_;

  // state
  ijp::State state_ = ijp::State::kBoot;
  uint16_t faults_ = 0;
  uint32_t now_ms_ = 0, state_ms_ = 0;
  bool bridge_on_ = false;

  // current sensing
  float off_a_ = 2048, off_b_ = 2048, off_c_ = 2048;
  float acc_a_ = 0, acc_b_ = 0, acc_c_ = 0;
  int offset_n_ = 0;
  bool offsets_done_ = false;
  float id_meas_ = 0, iq_meas_ = 0;

  // current loop
  Pi pi_d_, pi_q_;
  float id_ref_ = 0;
  volatile float iq_ref_ = 0;
  float vbus_ = 48.0f;

  // motor angle
  AnglePll pll_;
  float theta_e_ = 0;           // electrical angle used for the transforms
  float hall_cos_ = 0, hall_sin_ = 0, hall_mag_ = 0;
  uint16_t raw_cos_ = 0, raw_sin_ = 0;
  float theta_meas_prev_ = 0;
  bool pll_started_ = false;
  int32_t elec_turns_ = 0;      // whole electrical turns since boot
  float elec_frac_ = 0;         // 0..2pi
  volatile float motor_angle_ = 0;  // rad, motor shaft since boot (one 32-bit word: safe to read in tick)
  int hall_bad_ = 0;

  // speed loop
  Pi pi_v_;
  volatile float vel_ref_ = 0;  // motor rad/s
  float iq_ff_ = 0;
  int vel_div_ = 0;

  // position (output units, rad)
  float q_out_ = 0, q_out_raw_prev_ = 0;
  bool out_valid_ = false, out_started_ = false;
  int out_bad_ = 0;
  float q_motor_ = 0, motor_offset_ = 0;
  float q_ref_ = 0, v_ff_ = 0, corr_ = 0;
  float seg_start_ = 0, seg_end_ = 0, seg_vel_ = 0;
  int seg_k_ = kCycleTicks;
  float hold_v_ = 0;
  float kp_pos_ = 0, w_dual_ = 0;

  // CAN
  ijp::Cmd pending_{}, active_{};
  bool have_pending_ = false, have_cmd_ = false;
  uint32_t last_sync_ms_ = 0;
  uint8_t seq_echo_ = 0xFF;
  uint32_t sync_count_ = 0;

  // temperatures, protection
  float t_winding_ = 25, t_board_ = 25;
  float i2t_ = 0;
  bool derated_ = false, chopper_ = false;

  // calibration
  int cal_step_ = 0;
  uint32_t cal_t0_ = 0;
  float cal_angle_ = 0;
  bool forced_ = false;
  float forced_theta_ = 0, forced_id_ = 0;
  float c_min_, c_max_, s_min_, s_max_;
  float sum_s_ = 0, sum_c_ = 0, sum_s2_ = 0, sum_c2_ = 0;
  float corr_dir_ = 0, prev_hall_ = 0, prev_forced_ = 0;
  float q_out_cal0_ = 0, motor_cal0_ = 0;
  bool out_cal_valid_ = false;

  // bench modes
  int bench_mode_ = 0;
  float bench_iq_ = 0;
};

}  // namespace jd
