// BiSS-C single-cycle read for the output absolute encoder (e.g. RLS AksIM-2
// with a BiSS-C interface). The STM32 port clocks the encoder with SPI (MA =
// SCK through the line driver, SLO = MISO through the receiver) and hands the
// received bytes here. Check the frame layout (data bits, status bits, CRC)
// against the ordered encoder's data sheet before the first power-up.
//
// Frame after the master starts clocking:
//   ack (one or more 0) | start 1 | CDS 0 | position (pos_bits, MSB first) |
//   nE (1 = OK) | nW (1 = OK) | CRC6 (x^6 + x + 1, sent inverted) | timeout
#pragma once

#include <cstddef>
#include <cstdint>

namespace jd {

struct BissResult {
  bool ok = false;        // frame found and CRC matched
  uint32_t position = 0;
  bool error = false;     // encoder says the reading is not valid (nE low)
  bool warning = false;   // e.g. magnetic field getting weak (nW low)
};

uint8_t biss_crc6(uint64_t bits, int nbits);  // CRC over the low nbits, MSB first, not inverted
BissResult biss_parse(const uint8_t* rx, size_t nbytes, int pos_bits);
// Builds the bit stream an encoder would send (for tests and the simulator).
size_t biss_build(uint32_t position, int pos_bits, bool error, bool warning, int ack_bits, uint8_t* out, size_t nbytes);

}  // namespace jd
