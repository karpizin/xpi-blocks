#include "xpi_realtime/frequency.hpp"

#include <chrono>
#include <vector>

#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

FrequencyReading measure_frequency(EdgeInput & in, int64_t window_ns)
{
  std::vector<EdgeEvent> buf;
  in.wait(std::chrono::nanoseconds(0), buf);     // drop what came before
  buf.clear();
  FrequencyReading r;
  int64_t first = 0, last = 0;
  const int64_t end = monotonic_ns() + window_ns;
  while (true) {
    const int64_t left = end - monotonic_ns();
    if (left <= 0) {
      break;
    }
    if (!in.wait(std::chrono::nanoseconds(left), buf)) {
      continue;
    }
    for (const auto & e : buf) {
      if (!e.rising) {
        continue;
      }
      if (r.edges == 0) {
        first = e.timestamp_ns;
      }
      last = e.timestamp_ns;
      ++r.edges;
    }
    buf.clear();
  }
  r.span_ns = last - first;
  if (r.edges >= 2 && r.span_ns > 0) {
    r.hz = static_cast<double>(r.edges - 1) * 1e9 / static_cast<double>(r.span_ns);
  }
  return r;
}

namespace tcs3200
{
bool scaling_pins(int percent, bool & s0, bool & s1)
{
  switch (percent) {
    case 2: s0 = false; s1 = true; return true;
    case 20: s0 = true; s1 = false; return true;
    case 100: s0 = true; s1 = true; return true;
    default: return false;
  }
}
}  // namespace tcs3200

}  // namespace xpi_realtime
