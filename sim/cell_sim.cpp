// Rev B workcell simulator.
//
//   cell_sim
//       Real-time, PC protocol on stdin/stdout. host/arm/link.py starts it with
//       ArmLink.simulator("build/cell_sim"), exactly like the real board.
//
//   cell_sim --run program.csv [--log log.csv]
//       Plays a planned program (host/examples/export_program.py) as fast as
//       the PC can, through HOME, ENABLE, streaming and gripper commands, and
//       prints a report: following error per axis, peak currents, winding
//       temperatures, link voltage, CAN load, faults.
#include <fcntl.h>
#include <time.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "sim_host.hpp"
#include "workcell.hpp"

namespace {

class StdoutHost : public arm::HostOut {
 public:
  void write(const uint8_t* data, size_t len) override {
    while (len) {
      const ssize_t n = ::write(1, data, len);
      if (n <= 0) return;
      data += n;
      len -= static_cast<size_t>(n);
    }
  }
};

// Where the arm rests at power-up: the ready pose over the platter (from
// host/arm/kinematics.py READY).
constexpr double kD = 3.14159265358979323846 / 180.0;
const std::array<double, 8> kReady = {0.0, -14.8 * kD, -18.1 * kD, 0.0, -3.3 * kD, 0.0, 0.0, 0.0};

int realtime() {
  fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
  StdoutHost host;
  sim::Workcell cell(host, kReady);
  timespec next;
  clock_gettime(CLOCK_MONOTONIC, &next);
  uint8_t buf[4096];
  for (;;) {
    const ssize_t n = read(0, buf, sizeof(buf));
    if (n == 0) break;
    if (n > 0) cell.host_bytes(buf, static_cast<size_t>(n));
    cell.step_ms();
    next.tv_nsec += 1000000;
    if (next.tv_nsec >= 1000000000) {
      next.tv_nsec -= 1000000000;
      ++next.tv_sec;
    }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
  }
  return 0;
}

int run(const std::string& program_path, const std::string& log_path) {
  sim::Program prog;
  if (!prog.load_csv(program_path)) {
    std::fprintf(stderr, "cannot read %s\n", program_path.c_str());
    return 2;
  }
  sim::SimHost host;
  sim::Workcell cell(host, prog.q[0]);
  FILE* log = log_path.empty() ? nullptr : std::fopen(log_path.c_str(), "w");
  if (log) {
    std::fprintf(log, "t,state,grip");
    for (int j = 1; j <= 8; ++j) std::fprintf(log, ",cmd%d", j);
    for (int j = 1; j <= 8; ++j) std::fprintf(log, ",q%d", j);
    for (int j = 1; j <= 8; ++j) std::fprintf(log, ",iq%d", j);
    for (int j = 1; j <= 8; ++j) std::fprintf(log, ",temp%d", j);
    for (int j = 1; j <= 8; ++j) std::fprintf(log, ",grav%d", j);
    std::fprintf(log, ",bus_v\n");
  }

  std::array<double, 8> worst_follow{}, peak_iq{}, peak_temp{};
  const uint32_t limit_ms = static_cast<uint32_t>(prog.q.size() * 4 * 1.5 + 20000);
  bool started = false;
  uint32_t t_start = 0, t_end = 0;
  uint64_t bits_start = 0;
  while (cell.ms() < limit_ms) {
    auto bytes = host.step(prog, cell.ms());
    if (!bytes.empty()) cell.host_bytes(bytes.data(), bytes.size());
    cell.step_ms();
    const auto& ctl = cell.controller();
    if (!started && host.phase == sim::SimHost::Phase::kStream) {
      started = true;
      t_start = cell.ms();
      bits_start = cell.can().bits;
    }
    if (started) {
      for (int j = 0; j < 8; ++j) {
        worst_follow[j] = std::max(worst_follow[j], std::fabs(ctl.commanded()[j] - cell.plant(j).theta_o));
        peak_iq[j] = std::max(peak_iq[j], std::fabs(cell.plant(j).iq));
        peak_temp[j] = std::max(peak_temp[j], cell.plant(j).t_winding);
      }
    }
    if (log && cell.ms() % 4 == 0) {
      std::fprintf(log, "%.3f,%d,%d", cell.ms() * 1e-3, static_cast<int>(ctl.state()), cell.io().gripper_closed ? 1 : 0);
      for (int j = 0; j < 8; ++j) std::fprintf(log, ",%.6f", ctl.commanded()[j]);
      for (int j = 0; j < 8; ++j) std::fprintf(log, ",%.6f", cell.plant(j).theta_o);
      for (int j = 0; j < 8; ++j) std::fprintf(log, ",%.2f", cell.plant(j).iq);
      for (int j = 0; j < 8; ++j) std::fprintf(log, ",%.1f", cell.plant(j).t_winding);
      for (int j = 0; j < 8; ++j) std::fprintf(log, ",%.2f", cell.gravity()[j]);
      std::fprintf(log, ",%.2f\n", cell.bus.v);
    }
    if (host.phase == sim::SimHost::Phase::kFailed) break;
    if (host.phase == sim::SimHost::Phase::kDone && ctl.state() == arm::proto::State::kReady &&
        ctl.queued_points() == 0) {
      t_end = cell.ms();
      break;
    }
  }
  if (log) std::fclose(log);

  const char* names[8] = {"J1", "J2", "J3", "J4", "J5", "J6", "B", "C"};
  const auto& ctl = cell.controller();
  const double secs = (t_end ? t_end : cell.ms()) * 1e-3 - t_start * 1e-3;
  std::printf("program: %zu points, %.1f s of motion, finished %s\n", prog.q.size(), secs,
              t_end ? "OK" : "NOT finished");
  std::printf("controller state %d, faults 0x%04x\n", static_cast<int>(ctl.state()), ctl.faults());
  std::printf("axis  max following (deg)  peak motor iq (A)  peak winding (C)  drive faults\n");
  for (int j = 0; j < 8; ++j) {
    std::printf("%-4s  %18.3f  %17.1f  %16.1f  0x%04x\n", names[j], worst_follow[j] * 180 / 3.14159265358979,
                peak_iq[j], peak_temp[j], cell.drive(j).faults());
  }
  const double load = secs > 0 ? (cell.can().bits - bits_start) / secs / 1e6 * 100.0 : 0;
  std::printf("48 V link peak %.2f V, CAN load %.0f %% of 1 Mbit/s\n", cell.peak_bus(), load);
  return (t_end && ctl.faults() == 0) ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc >= 3 && std::strcmp(argv[1], "--run") == 0) {
    std::string log;
    if (argc >= 5 && std::strcmp(argv[3], "--log") == 0) log = argv[4];
    return run(argv[2], log);
  }
  return realtime();
}
