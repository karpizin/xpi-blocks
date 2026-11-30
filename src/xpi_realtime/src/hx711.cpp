#include "xpi_realtime/hx711.hpp"

#include <stdexcept>
#include <thread>

#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

Hx711::Hx711(std::unique_ptr<InputLine> dout, std::unique_ptr<OutputLine> pd_sck, int gain,
  int64_t half_period_ns)
: dout_(std::move(dout)), sck_(std::move(pd_sck)), half_ns_(half_period_ns)
{
  switch (gain) {
    case 128: pulses_ = 25; break;
    case 32: pulses_ = 26; break;
    case 64: pulses_ = 27; break;
    default: throw std::invalid_argument("HX711 gain must be 128, 64 or 32");
  }
  sck_->set(false);   // powered up
}

bool Hx711::clock_pulse(bool * bit)
{
  const int64_t t0 = monotonic_ns();
  sck_->set(true);
  busy_wait_ns(half_ns_);   // DOUT is valid 0.1 us after the rising edge
  const bool b = dout_->get();
  sck_->set(false);
  const int64_t high = monotonic_ns() - t0;
  if (bit) {
    *bit = b;
  }
  busy_wait_ns(half_ns_);
  return high <= kMaxHighNs;
}

Hx711::Result Hx711::read(int32_t & value, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (dout_->get()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return Result::kNotReady;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  bool ok = true;
  uint32_t raw = 0;
  for (int i = 0; i < 24; ++i) {
    bool bit = false;
    ok &= clock_pulse(&bit);
    raw = (raw << 1) | (bit ? 1u : 0u);
  }
  for (int i = 24; i < pulses_; ++i) {
    ok &= clock_pulse(nullptr);
  }

  if (!ok) {
    ++violations_;
    discard_next_ = true;
    return Result::kTimingViolated;
  }
  if (discard_next_) {
    discard_next_ = false;
    return Result::kDiscarded;
  }
  value = (raw & 0x800000u) ? static_cast<int32_t>(raw | 0xFF000000u) : static_cast<int32_t>(raw);
  return Result::kOk;
}

}  // namespace xpi_realtime
