// TI DRV8353S gate driver set-up over SPI (16-bit words: bit 15 = read,
// bits 14-11 address, bits 10-0 data). Values follow the J2 guide's circuit:
// 6x PWM, 20 V/V current-sense gain with VREF/2 (bidirectional) reference,
// VDS overcurrent protection as a cycle-by-cycle backup to the MCU's trip.
// Check every field against data sheet SLVSDY6 before the first power-up and
// read each register back after writing it.
#pragma once

#include <array>
#include <cstdint>

namespace jd::drv8353 {

enum Reg : uint8_t {
  kFault1 = 0x00,
  kFault2 = 0x01,
  kDriverControl = 0x02,
  kGateDriveHs = 0x03,
  kGateDriveLs = 0x04,
  kOcpControl = 0x05,
  kCsaControl = 0x06,
};

constexpr uint16_t write_word(uint8_t reg, uint16_t data) {
  return static_cast<uint16_t>(((reg & 0x0F) << 11) | (data & 0x07FF));
}
constexpr uint16_t read_word(uint8_t reg) { return static_cast<uint16_t>(0x8000 | ((reg & 0x0F) << 11)); }

struct Settings {
  uint8_t pwm_mode = 0;      // 0 = 6x PWM (three timer channel pairs with dead time from TIM1)
  uint8_t idrivep_hs = 0x7;  // gate source current code (sets dV/dt: tune on the scope)
  uint8_t idriven_hs = 0x7;
  uint8_t idrivep_ls = 0x7;
  uint8_t idriven_ls = 0x7;
  uint8_t tdrive = 1;        // gate drive time
  uint8_t dead_time = 1;     // 100 ns (TIM1 also inserts its own)
  uint8_t ocp_mode = 0;      // 0 latched shutdown, 1 automatic retry, 2 report only, 3 off
  uint8_t ocp_deg = 1;       // deglitch 4 us
  uint8_t vds_lvl = 0x9;     // VDS trip level code: select from the FET RDS(on)
  uint8_t csa_gain = 2;      // 0 = 5, 1 = 10, 2 = 20, 3 = 40 V/V
  bool vref_div = true;      // bidirectional: zero current at VREF/2 = 1.65 V
};

// The words to write after ENABLE goes high (unlock first, lock last).
std::array<uint16_t, 6> config_words(const Settings& s = Settings());

}  // namespace jd::drv8353
