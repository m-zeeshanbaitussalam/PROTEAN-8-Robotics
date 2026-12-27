// Cell controller tests, run against the full simulated workcell: the real
// controller, eight real joint drives on a simulated CAN bus, motor plants and
// gravity. Each test talks to the controller with the PC byte protocol.
#include <cmath>
#include <cstdio>
#include <vector>

#include "../../sim/sim_host.hpp"
#include "../../sim/workcell.hpp"

namespace {
int g_failed = 0, g_passed = 0;
#define CHECK(cond)                                                  \
  do {                                                               \
    if (!(cond)) {                                                   \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
      ++g_failed;                                                    \
    } else {                                                         \
      ++g_passed;                                                    \
    }                                                                \
  } while (0)

using arm::proto::State;
namespace proto = arm::proto;
constexpr double kD = 3.14159265358979323846 / 180.0;
const std::array<double, 8> kReady = {0.0, -14.8 * kD, -18.1 * kD, 0.0, -3.3 * kD, 0.0, 0.0, 0.0};

struct Bench {
  sim::SimHost host;
  sim::Workcell cell{host, kReady};

  void send(uint8_t type, std::vector<uint8_t> payload = {}) {
    auto b = host.request(type, payload.empty() ? nullptr : payload.data(), static_cast<uint16_t>(payload.size()));
    cell.host_bytes(b.data(), b.size());
  }
  void run(int ms, bool ping = true) {
    for (int i = 0; i < ms; ++i) {
      if (ping && cell.ms() % 100 == 0) send(proto::kPing);
      cell.step_ms();
    }
  }
  State state() { return cell.controller().state(); }
  uint16_t faults() { return cell.controller().faults(); }

  void home_and_enable() {
    run(400);
    send(proto::kHome, {0xFF});
    run(30);
    send(proto::kEnable);
    run(200);
  }

  // Joint-space points from the present command towards `to`, quintic, n points.
  std::vector<std::array<double, 8>> move_to(const std::array<double, 8>& to, int n) {
    const auto from = cell.controller().commanded();
    std::vector<std::array<double, 8>> pts;
    for (int i = 1; i <= n; ++i) {
      const double s = static_cast<double>(i) / n, u = s * s * s * (10 - 15 * s + 6 * s * s);
      std::array<double, 8> q{};
      for (int j = 0; j < 8; ++j) q[j] = from[j] + u * (to[j] - from[j]);
      pts.push_back(q);
    }
    return pts;
  }

  // Stream points with the buffer topped up, like link.py.
  void stream(const std::vector<std::array<double, 8>>& pts, size_t stop_after = SIZE_MAX) {
    size_t i = 0;
    while (i < pts.size() && i < stop_after) {
      if (cell.controller().queued_points() + proto::kMaxPointsPerFrame < arm::kPointCapacity - 8) {
        std::vector<uint8_t> p(1);
        size_t n = 0;
        while (n < proto::kMaxPointsPerFrame && i < pts.size() && i < stop_after) {
          for (int j = 0; j < 8; ++j) {
            uint8_t b[4];
            proto::put_i32(b, static_cast<int32_t>(std::lround(pts[i][j] * 1e6)));
            p.insert(p.end(), b, b + 4);
          }
          ++n;
          ++i;
        }
        p[0] = static_cast<uint8_t>(n);
        send(proto::kPoints, p);
      }
      run(4);
      if (state() == State::kFault) return;
    }
  }
};

void test_startup() {
  std::printf("Start-up: drives report, HOME reads absolute angles, ENABLE\n");
  Bench b;
  CHECK(b.state() == State::kBoot);
  b.run(400);
  CHECK(b.state() == State::kDisabled);
  b.send(proto::kEnable);  // not homed yet
  b.run(10, false);
  CHECK(b.host.last_ack == proto::kBadState);
  b.send(proto::kHome, {0xFF});
  b.run(30);
  CHECK(b.cell.controller().homed_mask() == 0xFF);
  for (int j = 0; j < 8; ++j) CHECK(std::fabs(b.cell.controller().measured()[j] - kReady[j]) < 1e-4);
  b.send(proto::kEnable);
  b.run(200);
  CHECK(b.state() == State::kReady);
  for (int j = 0; j < 8; ++j) CHECK(b.cell.drive(j).state() == ijp::State::kRunning);
  // The stand is gone now: the arm must hold itself up.
  b.run(1000);
  CHECK(std::fabs(b.cell.plant(1).theta_o - kReady[1]) < 0.05 * kD);
  CHECK(b.faults() == 0);
}

void test_move_all_axes() {
  std::printf("An 8-axis move under gravity and a 2 kg workpiece on the bed\n");
  Bench b;
  b.home_and_enable();
  const std::array<double, 8> to = {20 * kD, 0, 10 * kD, 30 * kD, -20 * kD, 90 * kD, -15 * kD, 120 * kD};
  b.stream(b.move_to(to, 1500));  // 6 s
  while (b.cell.controller().queued_points() > 0) b.run(4);
  b.run(400);
  CHECK(b.state() == State::kReady);
  CHECK(b.faults() == 0);
  if (b.faults()) std::printf("  faults 0x%x, last ack %d\n", b.faults(), b.host.last_ack);
  double worst = 0;
  for (int j = 0; j < 8; ++j) worst = std::max(worst, std::fabs(b.cell.plant(j).theta_o - to[j]));
  std::printf("  final error of the worst axis %.4f deg\n", worst / kD);
  CHECK(worst < 0.02 * kD);
}

void test_point_checks() {
  std::printf("Points outside limits or too far apart are refused\n");
  Bench b;
  b.home_and_enable();
  auto far = b.cell.controller().commanded();
  far[6] = 40 * kD;  // B past +30 deg
  std::vector<uint8_t> p(1, 1);
  for (int j = 0; j < 8; ++j) {
    uint8_t x[4];
    proto::put_i32(x, static_cast<int32_t>(std::lround(far[j] * 1e6)));
    p.insert(p.end(), x, x + 4);
  }
  b.send(proto::kPoints, p);
  b.run(2);
  CHECK(b.host.last_ack == proto::kLimit);
  auto jump = b.cell.controller().commanded();
  jump[0] += 5 * kD;  // 5 deg in 4 ms
  p.assign(1, 1);
  for (int j = 0; j < 8; ++j) {
    uint8_t x[4];
    proto::put_i32(x, static_cast<int32_t>(std::lround(jump[j] * 1e6)));
    p.insert(p.end(), x, x + 4);
  }
  b.send(proto::kPoints, p);
  b.run(2);
  CHECK(b.host.last_ack == proto::kLimit);
  CHECK(b.state() == State::kReady);
}

void test_underrun_holds() {
  std::printf("PC stops sending mid-move: UNDERRUN, drives hold the arm up\n");
  Bench b;
  b.home_and_enable();
  auto to = b.cell.controller().commanded();
  to[1] += 25 * kD;
  b.stream(b.move_to(to, 1000), 400);
  b.run(1500);
  CHECK(b.state() == State::kFault);
  CHECK(b.faults() & proto::kFaultUnderrun);
  CHECK(b.cell.drive(1).state() == ijp::State::kHolding);
  const double q2 = b.cell.plant(1).theta_o;
  b.run(1000);
  CHECK(std::fabs(b.cell.plant(1).theta_o - q2) < 0.05 * kD);
  // Clear: drives keep holding; ENABLE resumes from where the arm is
  b.send(proto::kClearFault);
  b.run(20);
  CHECK(b.state() == State::kDisabled);
  CHECK(b.cell.drive(1).state() == ijp::State::kHolding);
  b.send(proto::kEnable);
  b.run(100);
  CHECK(b.state() == State::kReady);
}

void test_estop() {
  std::printf("E-stop: FAULT, hold, clear refused while pressed\n");
  Bench b;
  b.home_and_enable();
  auto to = b.cell.controller().commanded();
  to[0] += 20 * kD;
  b.stream(b.move_to(to, 800), 300);
  b.cell.io().estop = true;
  b.run(500);
  CHECK(b.state() == State::kFault && (b.faults() & proto::kFaultEstop));
  for (int j = 0; j < 8; ++j) CHECK(b.cell.drive(j).state() == ijp::State::kHolding);
  b.send(proto::kClearFault);
  b.run(5);
  CHECK(b.host.last_ack == proto::kBadState);
  b.cell.io().estop = false;
  b.send(proto::kClearFault);
  b.run(20);
  CHECK(b.state() == State::kDisabled);
}

void test_can_and_drive_faults() {
  std::printf("CAN cable cut, encoder lost, link over-voltage\n");
  {
    Bench b;
    b.home_and_enable();
    b.cell.can().cut = true;
    b.run(100);
    CHECK(b.state() == State::kFault && (b.faults() & proto::kFaultCanTimeout));
    b.run(100);
    for (int j = 0; j < 8; ++j) CHECK(b.cell.drive(j).state() == ijp::State::kHolding);  // they hold on their own
  }
  {
    Bench b;
    b.home_and_enable();
    b.cell.plant(4).encoder_fail_ = true;
    b.run(50);
    CHECK(b.state() == State::kFault);
    CHECK(b.faults() & (proto::kFaultDrive | proto::kFaultEncoder));
    CHECK(b.cell.drive(4).state() == ijp::State::kFault);
  }
  {
    Bench b;
    b.home_and_enable();
    b.cell.bus.supply_v = 61;
    b.run(300);
    CHECK(b.faults() & proto::kFaultBusVoltage);
  }
}

void test_disable_and_host_timeout() {
  std::printf("Host silent while moving; DISABLE switches every drive off\n");
  Bench b;
  b.home_and_enable();
  auto to = b.cell.controller().commanded();
  to[7] += 90 * kD;
  b.stream(b.move_to(to, 600), 200);  // 200 points queued, then the PC goes quiet
  b.run(700, /*ping=*/false);
  CHECK(b.faults() & (proto::kFaultHostTimeout | proto::kFaultUnderrun));
  b.send(proto::kClearFault);
  b.run(20);
  b.send(proto::kDisable);
  b.run(20);
  for (int j = 0; j < 8; ++j) CHECK(b.cell.drive(j).state() == ijp::State::kOff);
}

}  // namespace

int main() {
  test_startup();
  test_move_all_axes();
  test_point_checks();
  test_underrun_holds();
  test_estop();
  test_can_and_drive_faults();
  test_disable_and_host_timeout();
  std::printf("\n%d checks passed, %d failed\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}
