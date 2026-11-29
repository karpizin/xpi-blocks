// HX711 24-bit load-cell ADC over its two-wire interface (DOUT, PD_SCK).
//
// DOUT low means a conversion is ready. Each PD_SCK pulse shifts one bit out, MSB first;
// 25, 26 or 27 pulses in total select the gain of the next conversion (128 A, 32 B, 64 A).
// PD_SCK held high for more than 60 us powers the chip down, after which it resets to
// gain 128 and the reading in progress is garbage. Every high phase is timed: a reading
// whose clock stayed high too long (the thread was preempted) is rejected, and so is the
// next one, whose gain setting may have been lost.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>

#include "xpi_realtime/gpio.hpp"

namespace xpi_realtime
{

class Hx711
{
public:
  enum class Result
  {
    kOk,
    kNotReady,         // DOUT did not go low within the timeout (not wired? no power?)
    kTimingViolated,   // a clock high phase exceeded the limit: value rejected
    kDiscarded,        // first conversion after a violation: gain unknown, value rejected
  };

  static constexpr int64_t kMaxHighNs = 50000;   // datasheet: power-down after 60 us

  // gain: 128 (channel A), 64 (channel A) or 32 (channel B). Throws std::invalid_argument.
  Hx711(std::unique_ptr<InputLine> dout, std::unique_ptr<OutputLine> pd_sck, int gain,
    int64_t half_period_ns = 1000);

  // Waits for a conversion and reads it (sign-extended 24-bit value).
  Result read(int32_t & value, std::chrono::milliseconds timeout);

  int pulses() const {return pulses_;}
  uint64_t timing_violations() const {return violations_;}

private:
  bool clock_pulse(bool * bit);   // false when the high phase was too long

  std::unique_ptr<InputLine> dout_;
  std::unique_ptr<OutputLine> sck_;
  int pulses_;
  int64_t half_ns_;
  bool discard_next_ = false;
  uint64_t violations_ = 0;
};

}  // namespace xpi_realtime
