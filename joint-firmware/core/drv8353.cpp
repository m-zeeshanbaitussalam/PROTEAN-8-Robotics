#include "drv8353.hpp"

namespace jd::drv8353 {

std::array<uint16_t, 6> config_words(const Settings& s) {
  const uint16_t driver = static_cast<uint16_t>((s.pwm_mode & 0x3) << 5);
  const uint16_t unlock = static_cast<uint16_t>((0x3 << 8) | ((s.idrivep_hs & 0xF) << 4) | (s.idriven_hs & 0xF));
  const uint16_t lock = static_cast<uint16_t>((0x6 << 8) | ((s.idrivep_hs & 0xF) << 4) | (s.idriven_hs & 0xF));
  const uint16_t ls = static_cast<uint16_t>((1u << 10) | ((s.tdrive & 0x3) << 8) | ((s.idrivep_ls & 0xF) << 4) |
                                            (s.idriven_ls & 0xF));  // CBC = 1
  const uint16_t ocp = static_cast<uint16_t>(((s.dead_time & 0x3) << 8) | ((s.ocp_mode & 0x3) << 6) |
                                             ((s.ocp_deg & 0x3) << 4) | (s.vds_lvl & 0xF));
  const uint16_t csa = static_cast<uint16_t>((s.vref_div ? (1u << 9) : 0u) | ((s.csa_gain & 0x3) << 6));
  return {write_word(kGateDriveHs, unlock), write_word(kDriverControl, driver), write_word(kGateDriveLs, ls),
          write_word(kOcpControl, ocp),     write_word(kCsaControl, csa),       write_word(kGateDriveHs, lock)};
}

}  // namespace jd::drv8353
