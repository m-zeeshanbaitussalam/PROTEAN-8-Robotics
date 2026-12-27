// A PC stand-in written in C++ for fast, repeatable runs: it does what
// host/arm/link.py does (HOME, ENABLE, stream points with the buffer kept
// topped up, gripper commands at the planned moments) over the same byte
// protocol, but in simulated time.
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "../cell-firmware/core/arm_controller.hpp"
#include "../cell-firmware/core/protocol.hpp"

namespace sim {

struct Program {
  std::vector<std::array<double, 8>> q;
  std::vector<int> grip;  // gripper state at each point (0 open, 1 closed)

  // CSV from host/examples/export_program.py: t,q1..q8,grip (rad)
  bool load_csv(const std::string& path) {
    FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return false;
    char line[1024];
    if (!std::fgets(line, sizeof line, f)) {  // header
      std::fclose(f);
      return false;
    }
    while (std::fgets(line, sizeof line, f)) {
      std::array<double, 8> r{};
      double t;
      int g = 0;
      if (std::sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%d", &t, &r[0], &r[1], &r[2], &r[3], &r[4], &r[5],
                      &r[6], &r[7], &g) == 10) {
        q.push_back(r);
        grip.push_back(g);
      }
    }
    std::fclose(f);
    return !q.empty();
  }
};

class SimHost : public arm::HostOut {
 public:
  // controller -> host bytes
  void write(const uint8_t* d, size_t n) override {
    for (size_t i = 0; i < n; ++i) {
      if (!parser_.feed(d[i])) continue;
      const auto& f = parser_.frame();
      if (f.type == arm::proto::kStatus) {
        state = static_cast<arm::proto::State>(f.payload[0]);
        faults = arm::proto::get_u16(&f.payload[1]);
        buffer_free = arm::proto::get_u16(&f.payload[3]);
        homed = f.payload[5];
        have_status = true;
      } else if (f.type == arm::proto::kAck) {
        last_ack_type = f.payload[0];
        last_ack = f.payload[1];
        acked = true;
      }
    }
  }

  // Encodes a request; the caller passes it to the controller.
  std::vector<uint8_t> request(uint8_t type, const uint8_t* payload = nullptr, uint16_t len = 0) {
    std::vector<uint8_t> out(len + 8u);
    out.resize(arm::proto::encode(type, seq_++, payload, len, out.data()));
    acked = false;
    return out;
  }

  // Next step of the run; returns bytes to send now (may be empty).
  std::vector<uint8_t> step(const Program& p, uint32_t now_ms) {
    using arm::proto::State;
    if (now_ms - last_ping_ > 100) {
      last_ping_ = now_ms;
      if (phase == Phase::kStream || phase == Phase::kWaitIdle || phase == Phase::kDone) return request(arm::proto::kPing);
    }
    if (!have_status) return {};
    switch (phase) {
      case Phase::kStart:
        if (state == State::kDisabled) {
          const uint8_t mask = 0xFF;
          phase = Phase::kHome;
          return request(arm::proto::kHome, &mask, 1);
        }
        break;
      case Phase::kHome:
        if (homed == 0xFF && acked) {
          phase = Phase::kEnable;
          have_status = false;
          return request(arm::proto::kEnable);
        }
        break;
      case Phase::kEnable:
        if (state == State::kReady) {
          phase = Phase::kStream;
          next = 1;
          grip_state = p.grip.empty() ? 0 : p.grip[0];
        }
        break;
      case Phase::kStream: {
        if (next >= p.q.size()) {
          phase = Phase::kDone;
          break;
        }
        if (p.grip[next] != grip_state) {  // gripper change: let the arm arrive first
          phase = Phase::kWaitIdle;
          have_status = false;
          break;
        }
        if (buffer_free < 8 + arm::proto::kMaxPointsPerFrame) break;
        size_t n = 0;
        uint8_t payload[1 + arm::proto::kMaxPointsPerFrame * 8 * 4];
        while (n < arm::proto::kMaxPointsPerFrame && next + n < p.q.size() && p.grip[next + n] == grip_state) {
          for (int j = 0; j < 8; ++j) {
            arm::proto::put_i32(&payload[1 + (n * 8 + j) * 4],
                                static_cast<int32_t>(std::lround(p.q[next + n][j] * 1e6)));
          }
          ++n;
        }
        payload[0] = static_cast<uint8_t>(n);
        next += n;
        buffer_free -= static_cast<uint16_t>(n);
        ++frames_sent;
        return request(arm::proto::kPoints, payload, static_cast<uint16_t>(1 + n * 32));
      }
      case Phase::kWaitIdle:
        if (state == State::kReady && buffer_free == arm::kPointCapacity) {
          grip_state = p.grip[next];
          const uint8_t g = static_cast<uint8_t>(grip_state);
          phase = Phase::kStream;
          return request(arm::proto::kGripper, &g, 1);
        }
        break;
      case Phase::kDone:
      case Phase::kFailed:
        break;
    }
    if (faults && phase != Phase::kDone) phase = Phase::kFailed;
    return {};
  }

  enum class Phase { kStart, kHome, kEnable, kStream, kWaitIdle, kDone, kFailed };
  Phase phase = Phase::kStart;
  arm::proto::State state = arm::proto::State::kBoot;
  uint16_t faults = 0, buffer_free = 0;
  uint8_t homed = 0;
  bool have_status = false, acked = false;
  uint8_t last_ack_type = 0, last_ack = 0;
  size_t next = 0;
  int grip_state = 0;
  uint32_t frames_sent = 0;

 private:
  arm::proto::Parser parser_;
  uint8_t seq_ = 0;
  uint32_t last_ping_ = 0;
};

}  // namespace sim
