#include "params.hpp"

#include <cmath>
#include <cstring>

namespace jd {

float* param_ptr(Params& p, size_t index) {
  if (index >= kParamCount) return nullptr;
  float* base = &p.node;  // Params is a plain array of floats (static_assert in the header)
  return base + index;
}

uint32_t crc32(const void* data, size_t len) {
  const auto* b = static_cast<const uint8_t*>(data);
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    c ^= b[i];
    for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

void seal(StoredParams& s) { s.crc = crc32(&s, offsetof(StoredParams, crc)); }

bool valid(const StoredParams& s) {
  return s.magic == 0x494A4432 && s.version == 1 && s.crc == crc32(&s, offsetof(StoredParams, crc));
}

namespace {

struct FamilyData {
  float ratio, efficiency, kt_rms, r, l, j_rotor, i_cont, i_peak, i_trip;
};

// Kt_rms and ratios: Rev B design review / engineering.py. R, L: estimates in
// the range the J2 guide's winding budget allows (H <= 0.058 ohm); measure them.
// Current limits: the review's continuous / peak motor torques divided by Kt,
// as peak amplitude, with the shunt range (+-41 A) as the ceiling.
constexpr FamilyData kFamily[4] = {
    // ratio eff   kt_rms  R      L        J_rotor  i_cont i_peak i_trip
    {29, 0.72f, 0.19f, 0.050f, 120e-6f, 4.23e-4f, 20.0f, 28.0f, 35.0f},   // H (J2)
    {25, 0.72f, 0.14f, 0.080f, 150e-6f, 1.76e-4f, 15.5f, 22.0f, 28.0f},   // M (J1, J3, B)
    {19, 0.70f, 0.095f, 0.200f, 250e-6f, 3.9e-5f, 9.0f, 13.0f, 17.0f},    // S (J4, J5)
    {17, 0.68f, 0.07f, 0.450f, 400e-6f, 1.4e-5f, 4.0f, 6.0f, 8.0f},       // W (J6, C)
};

struct AxisData {
  Family fam;
  float j_load;           // kg*m^2 at the output, CAD analysis "I" (2 kg payload, worst pose)
  float lim_deg;          // +- soft limit
  float v_deg, a_deg;     // sizing speed and acceleration
  float torque_ff_scale;  // N*m per count: peak output torque / 100
};

constexpr AxisData kAxis[8] = {
    {Family::M, 2.05f, 110, 30, 60, 0.07f},    // J1 waist
    {Family::H, 2.03f, 80, 30, 60, 0.70f},     // J2 shoulder
    {Family::M, 0.82f, 105, 40, 90, 0.38f},    // J3 elbow
    {Family::S, 0.12f, 105, 55, 130, 0.12f},   // J4 forearm roll
    {Family::S, 0.118f, 85, 55, 130, 0.12f},   // J5 wrist pitch
    {Family::W, 0.003f, 155, 75, 180, 0.012f}, // J6 tool roll
    {Family::M, 0.128f, 30, 20, 40, 0.10f},    // B bed tilt
    {Family::W, 0.039f, 180, 45, 90, 0.022f},  // C bed turn
};

}  // namespace

Params defaults_for(int node) {
  Params p;
  const int i = (node >= 1 && node <= 8) ? node - 1 : 0;
  const AxisData& a = kAxis[i];
  const FamilyData& f = kFamily[static_cast<int>(a.fam)];
  const float d2r = 3.14159265f / 180.0f;
  p.node = static_cast<float>(i + 1);
  p.family = static_cast<float>(static_cast<int>(a.fam));
  p.ratio = f.ratio;
  p.efficiency = f.efficiency;
  p.kt = f.kt_rms / std::sqrt(2.0f);
  p.r_phase = f.r;
  p.l_phase = f.l;
  p.j_rotor = f.j_rotor;
  p.i_cont = f.i_cont;
  p.i_peak = f.i_peak;
  p.i_trip = f.i_trip;
  p.j_load = a.j_load;
  p.q_min = -a.lim_deg * d2r;
  p.q_max = a.lim_deg * d2r;
  p.v_max = 1.5f * a.v_deg * d2r;  // ceiling above the planning speed
  p.a_max = a.a_deg * d2r;
  p.torque_ff_scale = a.torque_ff_scale;
  // The heavy, slow axes get a gentler position loop: their worst-case load
  // inertia puts the first structural mode near 10-15 Hz.
  p.pos_bw_hz = (a.j_load > 0.5f) ? 6.0f : 10.0f;
  p.vel_bw_hz = (a.j_load > 0.5f) ? 30.0f : 50.0f;
  return p;
}

float ntc_celsius(float counts) {
  const float v = counts * kVref / kAdcFull;
  if (v <= 0.01f) return 200.0f;   // shorted: read as very hot (fault)
  if (v >= 3.29f) return -60.0f;   // open: read as very cold (fault in the caller)
  const float r = 10e3f * v / (kVref - v);
  const float inv_t = 1.0f / 298.15f + std::log(r / 10e3f) / 3950.0f;
  return 1.0f / inv_t - 273.15f;
}

float ntc_counts(float c) {
  const float r = 10e3f * std::exp(3950.0f * (1.0f / (c + 273.15f) - 1.0f / 298.15f));
  return kAdcFull * r / (10e3f + r);
}

}  // namespace jd
