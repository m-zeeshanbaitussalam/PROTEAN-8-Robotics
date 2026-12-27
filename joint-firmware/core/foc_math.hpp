// Field-oriented control maths. Single precision: the STM32G4 FPU is single.
//
// Transform convention (write it on the bench sheet, the guide asks for it):
//   amplitude-invariant Clarke, so |i_dq| equals the phase current PEAK.
//   theta_e = 0 is where a +d current along phase U pulls the rotor (the
//   alignment angle the commutation calibration finds).
//   Torque T = 1.5 * pole_pairs * flux * iq = kt_peak * iq.
#pragma once

#include <cmath>
#include <cstdint>

namespace jd {

constexpr float kPi = 3.14159265358979f;
constexpr float k2Pi = 6.28318530717959f;
constexpr float kSqrt3 = 1.7320508075688772f;
constexpr float kInvSqrt3 = 0.5773502691896258f;

inline float wrap_pi(float a) {
  while (a > kPi) a -= k2Pi;
  while (a <= -kPi) a += k2Pi;
  return a;
}
inline float wrap_2pi(float a) {
  while (a >= k2Pi) a -= k2Pi;
  while (a < 0) a += k2Pi;
  return a;
}
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

struct AlphaBeta { float alpha, beta; };
struct Dq { float d, q; };
struct Abc { float a, b, c; };

// Three measured currents (better: uses all shunts, so an offset shows up as a
// common-mode error that cancels). Amplitude invariant.
inline AlphaBeta clarke(float a, float b, float c) {
  return {(2.0f * a - b - c) * (1.0f / 3.0f), (b - c) * kInvSqrt3};
}
inline Dq park(AlphaBeta x, float s, float c) { return {x.alpha * c + x.beta * s, -x.alpha * s + x.beta * c}; }
inline AlphaBeta inv_park(Dq x, float s, float c) { return {x.d * c - x.q * s, x.d * s + x.q * c}; }
inline Abc inv_clarke(AlphaBeta x) {
  return {x.alpha, -0.5f * x.alpha + 0.5f * kSqrt3 * x.beta, -0.5f * x.alpha - 0.5f * kSqrt3 * x.beta};
}

// Space-vector PWM by min/max (zero-sequence) injection. Input: phase
// voltages in volts; output: duty 0..1 per leg. Linear up to |v| = Vbus/sqrt3.
inline Abc svpwm(AlphaBeta v, float vbus) {
  Abc p = inv_clarke(v);
  const float mx = std::fmax(p.a, std::fmax(p.b, p.c));
  const float mn = std::fmin(p.a, std::fmin(p.b, p.c));
  const float off = 0.5f * (mx + mn);
  const float k = 1.0f / vbus;
  return {clampf(0.5f + (p.a - off) * k, 0.0f, 1.0f), clampf(0.5f + (p.b - off) * k, 0.0f, 1.0f),
          clampf(0.5f + (p.c - off) * k, 0.0f, 1.0f)};
}

// PI with clamping anti-windup: the integrator stops while the output is
// saturated in the same direction as the error.
struct Pi {
  float kp = 0, ki = 0;  // ki in 1/s units (integral gain, not Ti)
  float lo = -1, hi = 1;
  float integ = 0;

  float update(float err, float dt, float ff = 0.0f) {
    const float p = kp * err;
    float out = p + integ + ff;
    const bool sat_hi = out > hi && err > 0;
    const bool sat_lo = out < lo && err < 0;
    if (!sat_hi && !sat_lo) integ += ki * err * dt;
    integ = clampf(integ, lo - hi, hi - lo);
    out = clampf(p + integ + ff, lo, hi);
    return out;
  }
  void reset(float v = 0) { integ = v; }
};

// Angle tracking observer (PLL) for the Hall sin/cos angle: smooth speed and
// a delay-compensated angle. Bandwidth set by kp, ki.
struct AnglePll {
  float kp = 1800, ki = 1.6e6f;
  float theta = 0, omega = 0;

  void update(float measured, float dt) {
    const float e = wrap_pi(measured - theta);
    omega += ki * e * dt;
    theta = wrap_2pi(theta + (omega + kp * e) * dt);
  }
  void reset(float measured) { theta = wrap_2pi(measured); omega = 0; }
};

}  // namespace jd
