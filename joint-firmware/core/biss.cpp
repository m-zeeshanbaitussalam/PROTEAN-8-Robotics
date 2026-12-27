#include "biss.hpp"

namespace jd {

namespace {
int bit_at(const uint8_t* rx, size_t i) { return (rx[i / 8] >> (7 - i % 8)) & 1; }
void set_bit(uint8_t* out, size_t i, int v) {
  if (v) out[i / 8] |= static_cast<uint8_t>(0x80u >> (i % 8));
  else out[i / 8] &= static_cast<uint8_t>(~(0x80u >> (i % 8)));
}
}  // namespace

uint8_t biss_crc6(uint64_t bits, int nbits) {
  uint8_t crc = 0;
  for (int i = nbits - 1; i >= 0; --i) {
    const int b = static_cast<int>((bits >> i) & 1);
    const int fb = ((crc >> 5) & 1) ^ b;
    crc = static_cast<uint8_t>((crc << 1) & 0x3F);
    if (fb) crc ^= 0x03;  // x^6 + x + 1
  }
  return crc;
}

BissResult biss_parse(const uint8_t* rx, size_t nbytes, int pos_bits) {
  BissResult r;
  const size_t n = nbytes * 8;
  size_t i = 0;
  // The line idles high; the encoder answers the first clocks with ack = 0.
  while (i < n && bit_at(rx, i) == 1) ++i;
  while (i < n && bit_at(rx, i) == 0) ++i;  // ack
  if (i >= n) return r;
  ++i;  // start bit
  ++i;  // CDS
  const size_t need = static_cast<size_t>(pos_bits) + 2 + 6;
  if (i + need > n) return r;
  uint64_t payload = 0;
  for (int k = 0; k < pos_bits + 2; ++k) payload = (payload << 1) | static_cast<uint64_t>(bit_at(rx, i++));
  uint8_t crc = 0;
  for (int k = 0; k < 6; ++k) crc = static_cast<uint8_t>((crc << 1) | bit_at(rx, i++));
  crc = static_cast<uint8_t>(~crc & 0x3F);
  if (crc != biss_crc6(payload, pos_bits + 2)) return r;
  r.ok = true;
  r.position = static_cast<uint32_t>(payload >> 2);
  r.error = ((payload >> 1) & 1) == 0;
  r.warning = (payload & 1) == 0;
  return r;
}

size_t biss_build(uint32_t position, int pos_bits, bool error, bool warning, int ack_bits, uint8_t* out, size_t nbytes) {
  for (size_t k = 0; k < nbytes; ++k) out[k] = 0xFF;
  size_t i = 1;  // one idle-high bit as the line is first clocked
  for (int k = 0; k < ack_bits; ++k) set_bit(out, i++, 0);
  set_bit(out, i++, 1);  // start
  set_bit(out, i++, 0);  // CDS
  const uint64_t payload = (static_cast<uint64_t>(position) << 2) | (error ? 0u : 2u) | (warning ? 0u : 1u);
  for (int k = pos_bits + 1; k >= 0; --k) set_bit(out, i++, static_cast<int>((payload >> k) & 1));
  const uint8_t crc = static_cast<uint8_t>(~biss_crc6(payload, pos_bits + 2) & 0x3F);
  for (int k = 5; k >= 0; --k) set_bit(out, i++, (crc >> k) & 1);
  return i;
}

}  // namespace jd
