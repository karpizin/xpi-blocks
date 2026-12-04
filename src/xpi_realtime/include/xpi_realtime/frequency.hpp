// Frequency of a square wave from kernel edge timestamps.
//
// Counting pulses over a window (what a Python callback counter does) is off by up to one pulse:
// at 50 Hz over 100 ms that is +-10 Hz, 20 %. Here the frequency is (N - 1) periods over the
// time between the first and the last rising edge, both stamped by the kernel, so the error is
// the timestamp jitter (microseconds), not one pulse.
#pragma once

#include <cstdint>

#include "xpi_realtime/gpio.hpp"

namespace xpi_realtime
{

struct FrequencyReading
{
  double hz = 0.0;        // 0 when fewer than 2 edges came (below 1 / window)
  uint64_t edges = 0;     // rising edges seen in the window
  int64_t span_ns = 0;    // first to last edge
};

// Collects rising edges for `window_ns` (edges from before the call are dropped first).
// `in` should report rising edges only (Edge::kRising): half the interrupts of both edges.
FrequencyReading measure_frequency(EdgeInput & in, int64_t window_ns);

// TCS3200 / GY-31: S0, S1 select the output scaling, S2, S3 the colour filter.
namespace tcs3200
{
// S0, S1 for 2, 20 or 100 % output scaling; false when the scaling is not one of them.
bool scaling_pins(int percent, bool & s0, bool & s1);
// S2, S3 per filter, in the published order: red, green, blue, clear.
constexpr bool kFilters[4][2] = {{false, false}, {true, true}, {false, true}, {true, false}};
}  // namespace tcs3200

}  // namespace xpi_realtime
