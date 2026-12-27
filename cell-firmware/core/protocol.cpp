#include "protocol.hpp"

#include <cstring>

namespace arm::proto {

uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc) {
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

bool Parser::feed(uint8_t byte) {
  switch (step_) {
    case Step::kSync1:
      if (byte == 0xA5) step_ = Step::kSync2;
      return false;
    case Step::kSync2:
      step_ = (byte == 0x5A) ? Step::kHeader : (byte == 0xA5 ? Step::kSync2 : Step::kSync1);
      pos_ = 0;
      return false;
    case Step::kHeader:
      header_[pos_++] = byte;
      if (pos_ == 4) {
        frame_.type = header_[0];
        frame_.seq = header_[1];
        frame_.length = get_u16(&header_[2]);
        pos_ = 0;
        if (frame_.length > kMaxPayload) {
          step_ = Step::kSync1;
        } else {
          step_ = frame_.length ? Step::kPayload : Step::kCrc;
        }
      }
      return false;
    case Step::kPayload:
      frame_.payload[pos_++] = byte;
      if (pos_ == frame_.length) {
        pos_ = 0;
        step_ = Step::kCrc;
      }
      return false;
    case Step::kCrc: {
      crc_bytes_[pos_++] = byte;
      if (pos_ < 2) return false;
      step_ = Step::kSync1;
      uint16_t crc = crc16(header_, 4);
      crc = crc16(frame_.payload, frame_.length, crc);
      if (crc == get_u16(crc_bytes_)) return true;
      ++crc_errors_;
      return false;
    }
  }
  return false;
}

size_t encode(uint8_t type, uint8_t seq, const uint8_t* payload, uint16_t payload_len, uint8_t* out) {
  out[0] = 0xA5;
  out[1] = 0x5A;
  out[2] = type;
  out[3] = seq;
  put_u16(&out[4], payload_len);
  if (payload_len) std::memcpy(&out[6], payload, payload_len);
  uint16_t crc = crc16(&out[2], 4u + payload_len);
  put_u16(&out[6 + payload_len], crc);
  return 8u + payload_len;
}

}  // namespace arm::proto
