// HC-SR04 ultrasonic ranging from kernel edge timestamps.
//
// The echo pulse is as long as the sound takes to the obstacle and back (58 us per cm). Timed in
// a Python callback it is off by the callback latency (0.1 ms = 1.7 cm, much more under load);
// here both edges carry the kernel's CLOCK_MONOTONIC timestamps from libgpiod, so the length is
// exact whenever this process gets to read them.
#pragma once

#include <cstdint>
#include <deque>
#include <memory>

#include "xpi_realtime/gpio.hpp"

namespace xpi_realtime
{

// m/s in air: 331.4 + 0.606 T + 0.0124 RH[%] (T in degC, humidity 0..1).
double speed_of_sound(double temperature_c, double relative_humidity = 0.0);

struct SonarReading
{
  enum class Status
  {
    kOk,          // distance within [min, max]
    kTooClose,    // echo shorter than min_distance
    kOutOfRange,  // echo longer than max_distance: nothing within range
    kNoEcho,      // echo never started: wiring, power, or a dead module
    kEchoStuck,   // echo started but did not end: echo line held high
  };
  Status status = Status::kNoEcho;
  double distance = 0.0;   // m, for kOk (and the measured value for kTooClose / kOutOfRange)
  int64_t echo_ns = 0;     // length of the echo pulse
};

class Hcsr04
{
public:
  // echo: an edge input on the echo line (both edges).
  Hcsr04(std::unique_ptr<OutputLine> trigger, std::unique_ptr<EdgeInput> echo);
  // One ranging: 10 us trigger pulse, then the echo pulse. Blocks up to ~45 ms.
  SonarReading measure(double speed_of_sound, double min_distance, double max_distance);

  static constexpr int64_t kTriggerNs = 10000;
  static constexpr int64_t kEchoStartTimeoutNs = 20000000;   // module answers within ~0.5 ms
  static constexpr int64_t kEchoMaxNs = 40000000;            // ~38 ms pulse when nothing is seen

private:
  std::unique_ptr<OutputLine> trig_;
  std::unique_ptr<EdgeInput> echo_;
};

// Median of the last n values (n = 1: no filtering). Infinities sort as values.
class MedianFilter
{
public:
  explicit MedianFilter(size_t n);
  double push(double v);
  void clear() {buf_.clear();}

private:
  size_t n_;
  std::deque<double> buf_;
};

}  // namespace xpi_realtime
