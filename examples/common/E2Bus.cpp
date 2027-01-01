#include "E2Bus.h"

namespace {
constexpr uint32_t PHASE_US = 100;  // shortest clock phase of E2
constexpr uint32_t SETUP_US = 10;
constexpr uint32_t POLL_US = 5;
constexpr uint32_t STRETCH_US = 25000;  // longest clock that a probe may hold
E2Bus& bus(void* user) { return *static_cast<E2Bus*>(user); }
}  // namespace

void E2Bus::connect(EE871::Config& config) {
  config.busUser = this;
  config.setScl = [](bool high, void* user) { bus(user).setClock(high); };
  config.setSda = [](bool high, void* user) { bus(user).setData(high); };
  config.readScl = [](void* user) { return bus(user).lines.clock(); };
  config.readSda = [](void* user) { return bus(user).lines.data(); };
  config.delayUs = [](uint32_t us, void* user) { bus(user).lines.delayUs(us); };
}

/// The data is good until the clock falls, so this is the place to take a bit. It also works for a clock that the probe has held.
void E2Bus::setClock(bool high) {
  if (isOpen_ && !high && lines.clock()) {
    const bool bit = lines.data();
    if (++bits_ % 9) {  // 0 is the end of START
      shift_ = static_cast<uint8_t>(shift_ << 1 | bit);
    } else if (bits_ && open_.size < E2Frame::CAPACITY) {
      if (!bit) open_.acks = static_cast<uint8_t>(open_.acks | 1U << open_.size);
      open_.bytes[open_.size++] = shift_;
    }
  }
  lines.setClock(high);
}

void E2Bus::setData(bool high) {
  const bool isEdge = high != data_ && lines.clock();
  if (isEdge && !high) {
    endFrame();
    onIdle();
    open_ = {};
    bits_ = -1;
    isOpen_ = true;
  }
  data_ = high;
  lines.setData(high);
  if (isEdge && high && isOpen_) {
    open_.hasStop = true;
    endFrame();
  }
}

void E2Bus::endFrame() {
  if (isOpen_ && open_.size) {
    history_[frames++ % HISTORY] = open_;
    onFrame(open_);
  }
  isOpen_ = false;
}

bool E2Bus::clockUp() {
  setClock(true);
  for (uint32_t us = 0; !lines.clock(); us += POLL_US) {
    if (us >= STRETCH_US) return false;
    lines.delayUs(POLL_US);
  }
  lines.delayUs(PHASE_US);
  return true;
}

/// 0xFF as byte to send leaves the wire to the probe.
bool E2Bus::byte(uint8_t out, bool ack) {
  for (int place = 8; place >= 0; --place) {
    setData(place ? out >> (place - 1) & 1 : !ack);
    lines.delayUs(SETUP_US);
    if (!clockUp()) return false;
    setClock(false);
    lines.delayUs(PHASE_US);
  }
  return true;
}

bool E2Bus::send(uint8_t control) {
  if (!lines.clock() || !lines.data()) return false;
  setData(false);
  lines.delayUs(PHASE_US);
  setClock(false);
  lines.delayUs(PHASE_US);
  bool isGood = byte(control, false);
  if (isGood && (control & 1) && open_.isAcked(0)) isGood = byte(0xFF, true) && byte(0xFF, false);
  setData(false);
  lines.delayUs(SETUP_US);
  isGood = clockUp() && isGood;
  setData(true);
  lines.delayUs(PHASE_US);
  endFrame();
  return isGood;
}
