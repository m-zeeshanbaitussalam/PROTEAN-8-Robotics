// Cell-wide settings for the PROTEAN-8 MTM Mini Rev B workcell. The Python side
// has matching numbers in host/arm/kinematics.py (LIMITS, VMAX),
// host/arm/trajectory.py (DT) and host/arm/link.py (POINT_CAPACITY).
#pragma once

#include <array>
#include <cstdint>

namespace arm {

constexpr int kJoints = 8;  // J1..J6, bed B (tilt), bed C (turn)
constexpr double kPi = 3.14159265358979323846;

// Timing
constexpr uint32_t kTickHz = 1000;      // controller tick from a 1 kHz timer
constexpr uint32_t kCycleTicks = 4;     // one trajectory point and one CAN cycle every 4 ms
constexpr uint32_t kStatusTicks = 20;   // status to the PC every 20 ms
constexpr uint32_t kPointCapacity = 256;

// Axes wired up (bit 0 = J1 ... bit 7 = C). First powered bench: J2 only = 0x02.
constexpr uint8_t kActiveJoints = 0xFF;

// Timeouts (ms)
constexpr uint32_t kDriveRxTimeoutMs = 20;   // no STATUS from a drive for 5 cycles = fault
constexpr uint32_t kDriveBootGraceMs = 1500; // drives measure offsets after power-up
constexpr uint32_t kEnableTimeoutMs = 2000;
constexpr uint32_t kHostTimeoutMs = 500;
constexpr uint32_t kEncoderBadCycles = 3;    // output angle invalid this many ticks = fault

struct JointConfig {
  uint8_t node_id;           // CAN node of this axis' drive
  double min_rad, max_rad;   // soft limits, same as host/arm/kinematics.py LIMITS
  double max_step_rad;       // largest change between two 4 ms points (2 x sizing speed)
  double max_following_rad;  // command vs output encoder, larger = fault
};

constexpr double deg(double d) { return d * kPi / 180.0; }

// Limits and speeds from the Rev B CAD study (engineering.py Q_MIN/Q_MAX/SPEED).
inline constexpr std::array<JointConfig, kJoints> kJointConfig = {{
    {1, deg(-110), deg(110), deg(2 * 30) * 0.004, deg(1.5)},   // J1 waist, M 25:1
    {2, deg(-80), deg(80), deg(2 * 30) * 0.004, deg(1.5)},     // J2 shoulder, H 29:1
    {3, deg(-105), deg(105), deg(2 * 40) * 0.004, deg(1.5)},   // J3 elbow, M 25:1
    {4, deg(-105), deg(105), deg(2 * 55) * 0.004, deg(1.5)},   // J4 roll, S 19:1
    {5, deg(-85), deg(85), deg(2 * 55) * 0.004, deg(1.5)},     // J5 pitch, S 19:1
    {6, deg(-155), deg(155), deg(2 * 75) * 0.004, deg(1.5)},   // J6 tool roll, W 17:1
    {7, deg(-30), deg(30), deg(2 * 20) * 0.004, deg(1.5)},     // B bed tilt, M 25:1
    {8, deg(-180), deg(180), deg(2 * 45) * 0.004, deg(1.5)},   // C bed turn, W 17:1
}};

}  // namespace arm
