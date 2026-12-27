// Messages between the PC and the cell controller (STM32H7). Same format as
// host/arm/protocol.py. Eight axes: J1..J6, bed B, bed C.
//
//   0xA5 0x5A | type u8 | seq u8 | length u16 | payload | crc16 u16   (little-endian)
//
// CRC-16/CCITT-FALSE over type, seq, length and payload.
#pragma once

#include <cstddef>
#include <cstdint>

namespace arm::proto {

constexpr size_t kMaxPayload = 1024;
constexpr size_t kMaxPointsPerFrame = 24;  // 24 x 8 axes x 4 bytes = 768

enum Msg : uint8_t {
  kPing = 0x01,
  kEnable = 0x02,
  kDisable = 0x03,
  kHome = 0x04,
  kPoints = 0x05,
  kStop = 0x06,
  kClearFault = 0x07,
  kGripper = 0x08,
  kAck = 0x81,
  kStatus = 0x82,
};

enum Result : uint8_t {
  kOk = 0,
  kBadState = 1,
  kBadPayload = 2,
  kBufferFull = 3,
  kLimit = 4,
};

enum class State : uint8_t {
  kBoot = 0,
  kDisabled = 1,
  kEnabling = 2,
  kReady = 3,
  kMoving = 4,
  kFault = 5,
};

enum Fault : uint16_t {
  kFaultEstop = 1u << 0,
  kFaultDrive = 1u << 1,
  kFaultCanTimeout = 1u << 2,
  kFaultEncoder = 1u << 3,
  kFaultLimit = 1u << 4,
  kFaultFollowing = 1u << 5,
  kFaultUnderrun = 1u << 6,
  kFaultHostTimeout = 1u << 7,
  kFaultMotorPower = 1u << 8,
  kFaultBusVoltage = 1u << 9,  // a joint drive saw the 48 V link outside its window
};

uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF);

struct Frame {
  uint8_t type = 0;
  uint8_t seq = 0;
  uint16_t length = 0;
  uint8_t payload[kMaxPayload];
};

// Byte-at-a-time parser; call feed() from the UART receive path.
class Parser {
 public:
  // Returns true when `frame` holds a complete, CRC-checked frame.
  bool feed(uint8_t byte);
  const Frame& frame() const { return frame_; }
  uint32_t crc_errors() const { return crc_errors_; }

 private:
  enum class Step { kSync1, kSync2, kHeader, kPayload, kCrc };
  Step step_ = Step::kSync1;
  uint8_t header_[4];
  size_t pos_ = 0;
  uint8_t crc_bytes_[2];
  Frame frame_;
  uint32_t crc_errors_ = 0;
};

// Writes a frame into `out` (needs payload_len + 8 bytes). Returns the size.
size_t encode(uint8_t type, uint8_t seq, const uint8_t* payload, uint16_t payload_len, uint8_t* out);

// Little-endian helpers
inline void put_u16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
inline void put_i32(uint8_t* p, int32_t v) {
  uint32_t u = static_cast<uint32_t>(v);
  p[0] = u & 0xFF; p[1] = (u >> 8) & 0xFF; p[2] = (u >> 16) & 0xFF; p[3] = u >> 24;
}
inline uint16_t get_u16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline int32_t get_i32(const uint8_t* p) {
  return static_cast<int32_t>(static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                              (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24));
}

}  // namespace arm::proto
