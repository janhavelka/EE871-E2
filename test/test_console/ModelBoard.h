// The wires of the PC tests with a modelled probe, and more of them if a test wants.
#pragma once

#include <deque>
#include <functional>

#include "../support/FakeE2Transport.h"
#include "common/E2Bus.h"

/// The probe of the hardware reports (firmware 1.4), with every setting that an EE871 can have.
class ModelWires final : public E2Lines {
 public:
  ModelWires() : wires_(chip.makeConfig()) { chip.setDeviceAddress(0); }
  void setClock(bool high) override {
    const bool isRise = high && !wasHigh_;
    if (isRise) ++clocks_;
    // A wrong bit on its way to the probe stands there only while the clock is high
    const bool isWrong = isRise && !isFromProbe && isWrongBit();
    if (isWrong) wires_.setSda(!data_, wires_.busUser);
    wires_.setScl(high, wires_.busUser);
    for (auto& other : others) configOf(other).setScl(high, &other);
    if (!high && wasHigh_ && !isFromProbe && isWrongBit()) wires_.setSda(data_, wires_.busUser);
    wasHigh_ = high;
  }
  void setData(bool high) override {
    if (!high && data_ && clock()) {
      ++frames;
      clocks_ = 0;
      if (beforeStart) beforeStart();
    }
    data_ = high;
    wires_.setSda(high, wires_.busUser);
    for (auto& other : others) configOf(other).setSda(high, &other);
  }
  bool clock() override { return wires_.readScl(wires_.busUser); }
  bool data() override {
    bool isHigh = wires_.readSda(wires_.busUser);
    for (auto& other : others) isHigh = configOf(other).readSda(&other) && isHigh;
    return isHigh != (isFromProbe && wasHigh_ && isWrongBit());
  }
  void delayUs(uint32_t time) override {
    us += time;
    wires_.delayUs(time, wires_.busUser);
    for (auto& other : others) configOf(other).delayUs(time, &other);
  }

  EE871Test::FakeE2Transport chip;
  std::deque<EE871Test::FakeE2Transport> others;  // on the same wires, each with its own address
  uint64_t us = 0;
  uint32_t frames = 0;  // since the start. During beforeStart the new one counts already
  std::function<void()> beforeStart;

  uint32_t wrongFrame = 0, wrongClock = 0;  // one wrong bit: number of the frame and of its clock, both from 1
  bool isFromProbe = false;                 // on its way to the ESP32

 private:
  static EE871::Config configOf(EE871Test::FakeE2Transport& other) { return other.makeConfig(); }
  bool isWrongBit() const { return frames == wrongFrame && clocks_ == wrongClock; }

  EE871::Config wires_;
  uint32_t clocks_ = 0;
  bool data_ = true, wasHigh_ = true;
};
