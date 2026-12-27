// Joint drive parameters: motor, cycloid, encoders, loop tuning, limits.
//
// One struct per board, stored in the G4's last flash page with a CRC and
// the cartridge serial number. defaults_for(node) gives the starting values
// from the Rev B design data; every motor value marked "estimate" must be
// replaced by the bench measurement (J2 guide pages 16 and 21-27).
#pragma once

#include <cstddef>
#include <cstdint>

namespace jd {

enum class Family : uint8_t { H = 0, M = 1, S = 2, W = 3 };

struct Params {
  // --- identity
  float node = 1;               // CAN node 1..8 (J1..J6, B, C)
  float family = 0;             // Family as a number (0 H, 1 M, 2 S, 3 W)
  float serial = 0;             // cartridge serial, from the traveller
  // --- motor (12-slot / 14-pole SPM inrunner)
  float pole_pairs = 7;
  float r_phase = 0.05f;        // ohm, phase (line-to-line / 2). estimate: measure 4-wire
  float l_phase = 120e-6f;      // H, phase (d = q, surface magnets). estimate: measure LCR
  float kt = 0.134f;            // N*m per A PEAK (= Kt_rms / sqrt 2). estimate: measure EMF
  float j_rotor = 4.2e-4f;      // kg*m^2, rotor + spindle + eccentrics (CAD)
  float i_cont = 20.0f;         // A peak, continuous limit (thermal)
  float i_peak = 28.0f;         // A peak, short-time limit
  float i_trip = 35.0f;         // A, any phase sample over this = overcurrent fault
  // --- reducer and load
  float ratio = 29;             // cycloid input turns per output turn
  float gear_sign = -1;         // output angle / (motor angle / ratio): cycloid reverses
  float efficiency = 0.72f;     // screening value, measure on the bench
  float j_load = 2.0f;          // kg*m^2 seen at the output, worst case (CAD analysis)
  // --- loops
  float cur_bw_hz = 1000;       // current loop crossover
  float vel_bw_hz = 40;         // motor speed loop crossover with the full load coupled
  float vel_motor_cap_hz = 150; // ...but never above this with the rotor alone: inside the
                                // cycloid's backlash the motor sees only its own inertia,
                                // and a gain sized for the load makes it hunt there
  float pos_bw_hz = 8;          // motor-side position loop
  float dual_hz = 1.0f;         // output-encoder correction (removes backlash and twist)
  float dual_max = 0.0175f;     // rad, largest correction allowed (1 deg)
  float v_max = 0.70f;          // rad/s at the output, hard ceiling
  float a_max = 2.0f;           // rad/s^2 at the output, used by hold/stop ramps
  // --- limits and protection
  float q_min = -1.4f, q_max = 1.4f;  // rad, soft limits (kinematic convention)
  float following_max = 0.035f; // rad, target - output encoder, fault above (2 deg)
  float twist_max = 0.035f;     // rad, motor-derived - output angle beyond correction
  float winding_derate_c = 100; // start lowering the current limit
  float winding_trip_c = 130;
  float board_trip_c = 90;
  float bus_under_v = 36, bus_over_v = 58;
  float chopper_on_v = 54, chopper_off_v = 52;
  float torque_ff_scale = 0.5f; // N*m at the output per CMD torque_ff count
  // --- output absolute encoder (BiSS-C, e.g. RLS AksIM-2)
  float out_bits = 20;
  float out_sign = 1;
  float out_zero = 0;           // rad, raw angle at kinematic zero (set at the CAD zero pose)
  // --- motor Hall sin/cos readhead (2 x DRV5055A3 on a 14-pole track)
  float hall_off_cos = 2048, hall_off_sin = 2048;  // ADC counts at zero field
  float hall_gain_cos = 1.0f / 600, hall_gain_sin = 1.0f / 600;  // 1/counts -> unit amplitude
  float hall_skew = 0;          // rad, sin channel phase error (quadrature correction)
  float hall_dir = 1;           // +1 if the Hall angle increases with positive electrical angle
  float elec_offset = 0;        // rad, electrical angle = hall_dir * hall angle + elec_offset
  float calibrated = 0;         // 1 after encoder + commutation calibration passed
};

constexpr size_t kParamCount = sizeof(Params) / sizeof(float);
static_assert(sizeof(Params) == kParamCount * sizeof(float), "Params must hold only floats");

// Index access for the CAN PARAM frame (index = position in the struct).
float* param_ptr(Params& p, size_t index);

struct StoredParams {
  uint32_t magic = 0x494A4432;  // "IJD2"
  uint32_t version = 1;
  Params p;
  uint32_t crc = 0;
};

uint32_t crc32(const void* data, size_t len);
void seal(StoredParams& s);       // set crc
bool valid(const StoredParams& s);

// Starting values for each axis from the Rev B design (cartridge family,
// ratio, CAD rotor and load inertia, the design review's speeds and limits).
Params defaults_for(int node);

// Analogue helpers (shared with the simulator's sensor models)
constexpr float kAdcFull = 4095.0f;
constexpr float kVref = 3.3f;
constexpr float kShuntOhm = 0.002f;
constexpr float kCsaGain = 20.0f;
constexpr float kAmpsPerCount = kVref / kAdcFull / (kShuntOhm * kCsaGain);  // 0.0201 A
constexpr float kBusDivider = (200e3f + 10e3f) / 10e3f;                     // 2 x 100k over 10k
float ntc_celsius(float adc_counts);   // 3V3 -> 10k -> node -> NTC(10k, B3950) -> GND
float ntc_counts(float celsius);       // inverse, for the simulator and tests

}  // namespace jd
