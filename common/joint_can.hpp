// PROTEAN-8 joint CAN protocol (IJP): cell controller (STM32H7) <-> eight joint
// drives (STM32G4 + DRV8353S, one per cartridge). Shared, header-only, used by
// both firmwares and the simulator, so the two ends cannot drift apart.
//
// Classic CAN 2.0A, 1 Mbit/s, 11-bit IDs, 8-byte frames, little-endian.
// ID = function base + node. Nodes: J1..J6 = 1..6, bed B = 7, bed C = 8.
//
// Every 4 ms cycle the cell sends:
//   CMD  (0x100 + node) to each drive: target, velocity and torque feed-forward
//   SYNC (0x080)        all drives latch their CMD at the same instant
// and each drive answers the SYNC with:
//   STATUS (0x180 + node): output angle, q current, state, echo of CMD seq
// Every 5th SYNC (20 ms) a drive also sends TELEM (0x200 + node): faults, bus
// voltage, temperatures, motor-vs-output twist.
// PARAM (0x280 + node) reads/writes one tuning value; the reply is 0x300 + node.
//
// Bus load at 1 Mbit/s with 8 drives: ~17 frames / 4 ms + telemetry = about 58 %.
#pragma once

#include <cstdint>
#include <cstring>

namespace ijp {

constexpr uint32_t kBitrate = 1000000;
constexpr int kNodes = 8;

enum Base : uint16_t {
  kSync = 0x080,
  kCmd = 0x100,
  kStatus = 0x180,
  kTelem = 0x200,
  kParam = 0x280,
  kParamReply = 0x300,
};

inline uint16_t id(Base b, uint8_t node) { return static_cast<uint16_t>(b + node); }
inline Base base_of(uint16_t can_id) { return can_id == kSync ? kSync : static_cast<Base>(can_id & 0x780); }
inline uint8_t node_of(uint16_t can_id) { return static_cast<uint8_t>(can_id & 0x07F); }

// What the cell asks of a drive (low 3 bits of CMD byte 7).
enum class Ctrl : uint8_t {
  kOff = 0,         // bridge off (a gravity axis falls: support it or fit the brake)
  kRun = 1,         // enable if needed, then follow the target
  kHold = 2,        // quick stop: hold the present output angle, bridge on
  kClearFault = 3,  // forget latched faults, then behave like kOff
};

// Drive states (low 4 bits of STATUS byte 6).
enum class State : uint8_t {
  kBoot = 0,         // measuring current-sense offsets, bridge off
  kOff = 1,          // ready, bridge off
  kEnabling = 2,     // bridge on, settling on the present angle
  kRunning = 3,      // following CMD
  kHolding = 4,      // quick stop or lost CMD: holding position
  kFault = 5,        // latched fault, bridge off
  kCalibrating = 6,  // encoder / commutation calibration in progress
  kNoCalibration = 7 // parameters missing or bad CRC: will not enable
};

// STATUS byte 6 flags (high 4 bits)
constexpr uint8_t kFlagOutputValid = 0x10;  // output absolute encoder read OK
constexpr uint8_t kFlagMotorValid = 0x20;   // motor Hall angle OK
constexpr uint8_t kFlagLimit = 0x40;        // at a soft limit
constexpr uint8_t kFlagDerated = 0x80;      // current limit lowered by temperature

// Drive fault bits (TELEM bytes 0-1). Latched until kClearFault.
enum Fault : uint16_t {
  kFaultOvercurrent = 1u << 0,    // phase current over the hardware or software trip
  kFaultBusOver = 1u << 1,        // DC link above its trip (regen with no sink?)
  kFaultBusUnder = 1u << 2,
  kFaultWindingTemp = 1u << 3,
  kFaultBoardTemp = 1u << 4,
  kFaultMotorEncoder = 1u << 5,   // Hall signal too weak/strong, or angle jump
  kFaultOutputEncoder = 1u << 6,  // absolute encoder CRC/timeouts in a row
  kFaultCmdTimeout = 1u << 7,     // no CMD+SYNC for kCmdTimeoutMs while running
  kFaultFollowing = 1u << 8,      // output angle too far from target
  kFaultGateDriver = 1u << 9,     // DRV8353S nFAULT
  kFaultCalibration = 1u << 10,   // enable asked without valid calibration
  kFaultLimit = 1u << 11,         // output past soft limit + margin
  kFaultTwist = 1u << 12,         // motor angle / ratio disagrees with output (slip, broken pin)
};
constexpr uint16_t kFaultsBusVoltage = kFaultBusOver | kFaultBusUnder;

constexpr uint32_t kCmdTimeoutMs = 20;  // 5 missed cycles

// ---- byte helpers -----------------------------------------------------------
inline void put_i32(uint8_t* p, int32_t v) {
  uint32_t u = static_cast<uint32_t>(v);
  p[0] = u & 0xFF; p[1] = (u >> 8) & 0xFF; p[2] = (u >> 16) & 0xFF; p[3] = u >> 24;
}
inline void put_i16(uint8_t* p, int16_t v) {
  uint16_t u = static_cast<uint16_t>(v);
  p[0] = u & 0xFF; p[1] = u >> 8;
}
inline int32_t get_i32(const uint8_t* p) {
  return static_cast<int32_t>(static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                              (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24));
}
inline int16_t get_i16(const uint8_t* p) { return static_cast<int16_t>(p[0] | (p[1] << 8)); }
inline uint16_t get_u16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

inline int16_t sat16(double v) { return static_cast<int16_t>(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
inline int8_t sat8(double v) { return static_cast<int8_t>(v > 127 ? 127 : v < -127 ? -127 : v); }
inline int32_t round32(double v) { return static_cast<int32_t>(v >= 0 ? v + 0.5 : v - 0.5); }

// ---- CMD: cell -> drive ----------------------------------------------------
// bytes 0-3 target output angle, microradians (kinematic convention, absolute)
// bytes 4-5 velocity feed-forward, milliradians/s at the output
// byte  6   torque feed-forward, signed, units of torque_ff_scale (drive param)
// byte  7   ctrl (bits 0-2) | sequence (bits 3-7)
struct Cmd {
  double target_rad = 0;
  double vel_rad_s = 0;
  int8_t torque_ff = 0;
  Ctrl ctrl = Ctrl::kOff;
  uint8_t seq = 0;  // 0..31

  void encode(uint8_t* d) const {
    put_i32(d, round32(target_rad * 1e6));
    put_i16(d + 4, sat16(vel_rad_s * 1e3));
    d[6] = static_cast<uint8_t>(torque_ff);
    d[7] = static_cast<uint8_t>((static_cast<uint8_t>(ctrl) & 0x07) | ((seq & 0x1F) << 3));
  }
  static Cmd decode(const uint8_t* d) {
    Cmd c;
    c.target_rad = get_i32(d) * 1e-6;
    c.vel_rad_s = get_i16(d + 4) * 1e-3;
    c.torque_ff = static_cast<int8_t>(d[6]);
    c.ctrl = static_cast<Ctrl>(d[7] & 0x07);
    c.seq = d[7] >> 3;
    return c;
  }
};

// ---- STATUS: drive -> cell, every SYNC ------------------------------------
// bytes 0-3 output angle, microradians (absolute, calibrated)
// bytes 4-5 q-axis current, centiamps (peak-amplitude convention)
// byte  6   state (bits 0-3) | flags (bits 4-7)
// byte  7   seq of the CMD this SYNC latched (0..31), 0xFF = none yet
struct Status {
  double angle_rad = 0;
  double iq_a = 0;
  State state = State::kBoot;
  uint8_t flags = 0;
  uint8_t seq_echo = 0xFF;

  void encode(uint8_t* d) const {
    put_i32(d, round32(angle_rad * 1e6));
    put_i16(d + 4, sat16(iq_a * 100));
    d[6] = static_cast<uint8_t>((static_cast<uint8_t>(state) & 0x0F) | (flags & 0xF0));
    d[7] = seq_echo;
  }
  static Status decode(const uint8_t* d) {
    Status s;
    s.angle_rad = get_i32(d) * 1e-6;
    s.iq_a = get_i16(d + 4) * 0.01;
    s.state = static_cast<State>(d[6] & 0x0F);
    s.flags = d[6] & 0xF0;
    s.seq_echo = d[7];
    return s;
  }
};

// ---- TELEM: drive -> cell, every 5th SYNC ---------------------------------
// bytes 0-1 fault bits, 2-3 bus voltage (10 mV), 4 winding temp (deg C),
// 5 board temp (deg C), 6-7 twist = motor angle / ratio - output angle (urad x 10)
struct Telem {
  uint16_t faults = 0;
  double bus_v = 0;
  int8_t winding_c = 0;
  int8_t board_c = 0;
  double twist_rad = 0;

  void encode(uint8_t* d) const {
    d[0] = faults & 0xFF;
    d[1] = faults >> 8;
    const double v = bus_v * 100;
    const uint16_t u = static_cast<uint16_t>(v < 0 ? 0 : v > 65535 ? 65535 : v);
    d[2] = u & 0xFF;
    d[3] = u >> 8;
    d[4] = static_cast<uint8_t>(winding_c);
    d[5] = static_cast<uint8_t>(board_c);
    put_i16(d + 6, sat16(twist_rad * 1e5));
  }
  static Telem decode(const uint8_t* d) {
    Telem t;
    t.faults = get_u16(d);
    t.bus_v = get_u16(d + 2) * 0.01;
    t.winding_c = static_cast<int8_t>(d[4]);
    t.board_c = static_cast<int8_t>(d[5]);
    t.twist_rad = get_i16(d + 6) * 1e-5;
    return t;
  }
};

// ---- PARAM: read/write one float parameter --------------------------------
// request: byte 0 op (0 read, 1 write, 2 save to flash, 3 start calibration),
//          byte 1 index, bytes 4-7 float value (write)
// reply:   byte 0 op, byte 1 index, byte 2 result (0 ok, 1 bad index, 2 bad state), bytes 4-7 value
enum class ParamOp : uint8_t { kRead = 0, kWrite = 1, kSave = 2, kCalibrate = 3 };

inline void put_f32(uint8_t* p, float f) {
  uint32_t u;
  std::memcpy(&u, &f, 4);
  put_i32(p, static_cast<int32_t>(u));
}
inline float get_f32(const uint8_t* p) {
  const uint32_t u = static_cast<uint32_t>(get_i32(p));
  float f;
  std::memcpy(&f, &u, 4);
  return f;
}

}  // namespace ijp
