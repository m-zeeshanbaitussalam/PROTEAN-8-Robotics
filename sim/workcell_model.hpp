// Rigid-body data of the Rev B workcell for the simulator's gravity loads.
// Axis lines: 04_Engineering/Axis_frames.csv. Masses and centres of mass:
// 04_Engineering/analysis.json "bodies" (aluminium load case, kg and m, zero
// pose, bed data shifted +0.300 m in X to the workcell datum).
#pragma once

#include <array>
#include <cmath>

namespace sim {

struct V3 {
  double x, y, z;
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(double k, V3 a) { return {k * a.x, k * a.y, k * a.z}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

// Rotation about a unit axis (Rodrigues), applied to a vector.
inline V3 rotate(V3 v, V3 k, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return c * v + s * cross(k, v) + (dot(k, v) * (1 - c)) * k;
}

struct Axis {
  V3 point, dir;
};

// J1..J6 then B, C (world frame, m)
inline const std::array<Axis, 8>& axes() {
  static const std::array<Axis, 8> a = {{
      {{0.0, 0.0, 0.026}, {0, 0, 1}},
      {{0.0, -0.0527, 0.2054}, {0, 1, 0}},
      {{0.080, 0.0527, 0.3874}, {0, -1, 0}},
      {{0.208, -0.0087, 0.3874}, {1, 0, 0}},
      {{0.3494, -0.0504, 0.3874}, {0, 1, 0}},
      {{0.3494, -0.0087, 0.3254}, {0, 0, -1}},
      {{0.300, -0.2584, 0.155}, {0, 1, 0}},
      {{0.300, 0.0, 0.0716}, {0, 0, 1}},
  }};
  return a;
}

struct Body {
  int owner;  // arm: 1..6 = moved by J1..Jn; bed: 7 = moved by B, 8 = by B and C
  double mass;
  V3 com;
  bool payload;  // only while the gripper holds a part
};

inline const std::array<Body, 11>& bodies() {
  static const std::array<Body, 11> b = {{
      {1, 4.664, {0.0003, -0.0108, 0.1966}, false},
      {2, 3.423, {0.0635, 0.0258, 0.3491}, false},
      {3, 1.632, {0.2059, -0.0150, 0.3874}, false},
      {4, 1.471, {0.3388, -0.0183, 0.3874}, false},
      {5, 1.005, {0.3497, -0.0007, 0.3143}, false},
      {6, 0.152, {0.3494, -0.0087, 0.2550}, false},
      {6, 0.300, {0.3494, -0.0087, 0.2060}, false},  // gripper
      {6, 2.000, {0.3744, -0.0087, 0.1710}, true},   // 2 kg design payload
      {7, 2.584, {0.3001, -0.0081, 0.0970}, false},  // bed cradle
      {8, 0.859, {0.3000, 0.0000, 0.1502}, false},   // platter group
      {8, 2.000, {0.3000, 0.1250, 0.1800}, false},   // 2 kg workpiece at the rim
  }};
  return b;
}

// Gravity load torque on each axis (N*m, the torque the drive must supply to
// hold still, sign = opposing positive motion) for axis angles q[0..7].
inline std::array<double, 8> gravity_torques(const std::array<double, 8>& q, bool holding_part) {
  const V3 g{0, 0, -9.80665};
  std::array<double, 8> tau{};
  // Current axis lines: each moved by the axes before it in its chain.
  std::array<Axis, 8> cur = axes();
  for (int i = 0; i < 8; ++i) {
    const int first = i < 6 ? 0 : 6;
    for (int k = i - 1; k >= first; --k) {
      const Axis& ak = axes()[k];
      cur[i].point = ak.point + rotate(cur[i].point - ak.point, ak.dir, q[k]);
      cur[i].dir = rotate(cur[i].dir, ak.dir, q[k]);
    }
  }
  // Note: rotating by later axes first, then earlier ones, gives the product
  // of exponentials R1 R2 ... applied to the zero-pose geometry.
  for (const Body& b : bodies()) {
    if (b.payload && !holding_part) continue;
    const bool bed = b.owner >= 7;
    const int last = bed ? b.owner - 1 : b.owner - 1;  // index of the last axis moving it
    const int first = bed ? 6 : 0;
    V3 c = b.com;
    for (int k = last; k >= first; --k) {
      const Axis& ak = axes()[k];
      c = ak.point + rotate(c - ak.point, ak.dir, q[k]);
    }
    const V3 f = b.mass * g;
    for (int j = first; j <= last; ++j) {
      tau[j] -= dot(cur[j].dir, cross(c - cur[j].point, f));
    }
  }
  return tau;
}

}  // namespace sim
