#include "xpi_realtime/sonar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

double speed_of_sound(double temperature_c, double relative_humidity)
{
  return 331.4 + 0.606 * temperature_c + 0.0124 * 100.0 * relative_humidity;
}

Hcsr04::Hcsr04(std::unique_ptr<OutputLine> trigger, std::unique_ptr<EdgeInput> echo)
: trig_(std::move(trigger)), echo_(std::move(echo))
{
  if (!trig_ || !echo_) {
    throw std::invalid_argument("HC-SR04 needs a trigger output and an echo input");
  }
  trig_->set(false);
}

namespace
{
// Waits for an edge of the given direction until the monotonic time `deadline`.
bool wait_edge(EdgeInput & in, bool rising, int64_t deadline, std::vector<EdgeEvent> & buf,
  int64_t & ts)
{
  while (true) {
    for (size_t i = 0; i < buf.size(); ++i) {
      if (buf[i].rising == rising) {
        ts = buf[i].timestamp_ns;
        buf.erase(buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(i) + 1);   // keep later edges
        return true;
      }
    }
    buf.clear();
    const int64_t left = deadline - monotonic_ns();
    if (left <= 0) {
      return false;
    }
    in.wait(std::chrono::nanoseconds(left), buf);
  }
}
}  // namespace

SonarReading Hcsr04::measure(double speed, double min_distance, double max_distance)
{
  SonarReading r;
  std::vector<EdgeEvent> buf;
  echo_->wait(std::chrono::nanoseconds(0), buf);   // drop edges from before this ranging
  buf.clear();

  trig_->set(true);
  busy_wait_ns(kTriggerNs);
  trig_->set(false);
  const int64_t t0 = monotonic_ns();

  int64_t rise = 0, fall = 0;
  if (!wait_edge(*echo_, true, t0 + kEchoStartTimeoutNs, buf, rise)) {
    r.status = SonarReading::Status::kNoEcho;
    return r;
  }
  // deadline from our clock: only the difference of the two kernel timestamps is used
  if (!wait_edge(*echo_, false, monotonic_ns() + kEchoMaxNs, buf, fall)) {
    r.status = SonarReading::Status::kEchoStuck;
    return r;
  }
  r.echo_ns = fall - rise;
  r.distance = static_cast<double>(r.echo_ns) * 1e-9 * speed / 2.0;
  if (r.distance < min_distance) {
    r.status = SonarReading::Status::kTooClose;
  } else if (r.distance > max_distance) {
    r.status = SonarReading::Status::kOutOfRange;
  } else {
    r.status = SonarReading::Status::kOk;
  }
  return r;
}

MedianFilter::MedianFilter(size_t n)
: n_(std::max<size_t>(1, n)) {}

double MedianFilter::push(double v)
{
  buf_.push_back(v);
  while (buf_.size() > n_) {
    buf_.pop_front();
  }
  std::vector<double> s(buf_.begin(), buf_.end());
  std::sort(s.begin(), s.end());
  const size_t m = s.size() / 2;
  if (s.size() % 2 || !std::isfinite(s[m - 1]) || !std::isfinite(s[m])) {
    return s[m];      // odd count, or an infinity in the middle (no mean of inf and a number)
  }
  return (s[m - 1] + s[m]) / 2.0;
}

}  // namespace xpi_realtime
