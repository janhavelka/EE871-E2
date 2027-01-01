// The two wires of an E2 bus for the callbacks of the driver, with a look at every frame on them. No framework header.
#pragma once

#include <EE871/Config.h>

/// The wires. On a board E2Gpio.h, in the PC test a model. "High" only releases a wire, the pull-up does the rest.
class E2Lines {
 public:
  virtual void setClock(bool high) = 0;
  virtual void setData(bool high) = 0;
  virtual bool clock() = 0;
  virtual bool data() = 0;
  virtual void delayUs(uint32_t us) = 0;

 protected:
  ~E2Lines() = default;
};

/// The whole bytes between START and STOP. A read has control byte, data and PEC, a write has control byte, address, data and PEC.
struct E2Frame {
  static constexpr uint8_t CAPACITY = 4;
  uint8_t bytes[CAPACITY] = {};
  uint8_t size = 0;
  uint8_t acks = 0;  // bit 0: somebody acknowledged the first byte
  bool hasStop = false;

  bool isAcked(uint8_t place) const { return acks >> place & 1; }
  /// The probe may store the byte of a direct write (0x10) as soon as the PEC goes out, unless it refuses the PEC.
  bool mayStore() const { return (bytes[0] & 0xF1) == 0x10 && isAcked(2) && !(size == CAPACITY && !isAcked(3)); }
};

class E2Bus {
 public:
  static constexpr uint32_t HISTORY = 32;  // frames

  explicit E2Bus(E2Lines& itsLines) : lines(itsLines) {}
  E2Bus(const E2Bus&) = delete;
  E2Bus& operator=(const E2Bus&) = delete;

  /// The driver then uses these wires.
  void connect(EE871::Config& config);
  void setClock(bool high);
  void setData(bool high);

  /// Sends a control byte by hand, also to an address that the driver does not use. If it asks for a read and somebody acknowledges
  /// it, data and PEC follow. Nothing more goes out after a write control byte. False: a wire was low, or the clock was held for
  /// more than 25 ms.
  bool send(uint8_t control);
  /// Closes a frame without STOP. Needed after a call that failed, because its last frame can hang.
  void endFrame();

  uint32_t frames = 0;
  /// 0: the newest one, less than HISTORY and less than frames.
  const E2Frame& frame(uint32_t back) const { return history_[(frames - 1 - back) % HISTORY]; }

  E2Lines& lines;

 protected:
  ~E2Bus() = default;
  /// Before each START, when both wires are high. The next frame waits for it.
  virtual void onIdle() = 0;
  virtual void onFrame(const E2Frame& frame) = 0;

 private:
  bool clockUp();
  bool byte(uint8_t out, bool ack);

  E2Frame history_[HISTORY];
  E2Frame open_;
  int bits_ = 0;
  uint8_t shift_ = 0;
  bool isOpen_ = false;
  bool data_ = true;  // what the ESP32 wants
};
