// What the cell controller needs from the eight joint drives. Implemented by
// JointCanDrives (PROTEAN-8 joint CAN protocol, common/joint_can.hpp). Angles are
// output angles in radians, kinematic convention, absolute (each drive reads
// its own output encoder and applies its own calibration).
#pragma once

#include <cstdint>

namespace arm {

enum class DriveCommand : uint8_t {
  kOff,        // bridge off. A gravity axis (J2, J3, B) falls unless supported or braked
  kRun,        // enable if needed, follow the target
  kHold,       // quick stop and hold position with the bridge on
  kClearFault, // forget latched drive faults
};

class Drives {
 public:
  virtual ~Drives() = default;

  virtual void begin(uint8_t active_mask, uint32_t now_ms) = 0;
  virtual void poll(uint32_t now_ms) = 0;  // every 1 ms tick: read what arrived
  virtual bool ready() const = 0;          // every active drive has reported

  virtual bool alive(int joint, uint32_t now_ms) const = 0;
  virtual double position(int joint) const = 0;        // rad
  virtual bool position_valid(int joint) const = 0;    // output encoder OK
  virtual bool running(int joint) const = 0;           // following targets
  virtual bool holding(int joint) const = 0;           // bridge on, holding still
  virtual bool faulted(int joint) const = 0;
  virtual uint16_t fault_bits(int joint) const = 0;    // ijp::Fault bits
  virtual double current(int joint) const = 0;         // A, q-axis, peak convention
  virtual int winding_temp(int joint) const = 0;       // deg C

  // Once per 4 ms cycle: command() each active joint, then send().
  virtual void command(int joint, DriveCommand cmd, double target_rad, double vel_rad_s) = 0;
  virtual void send(uint32_t now_ms) = 0;
};

}  // namespace arm
