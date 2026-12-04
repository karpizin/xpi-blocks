// Frequency from edge timestamps; rising-edge-only inputs on the fake chip.
#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <thread>

#include "xpi_realtime/frequency.hpp"
#include "xpi_realtime/realtime.hpp"

using namespace xpi_realtime;

namespace
{
// Square wave on `line` with an exact period: each edge carries its ideal timestamp and is
// delivered once that time has passed (as the kernel would deliver it).
class SquareWave
{
public:
  SquareWave(std::shared_ptr<FakeGpioChip> chip, unsigned line, double hz)
  : chip_(std::move(chip)), line_(line), half_ns_(static_cast<int64_t>(5e8 / hz))
  {
    thread_ = std::thread([this] {
          int64_t t = monotonic_ns();
          bool level = false;
          while (run_) {
            t += half_ns_;
            while (run_ && monotonic_ns() < t) {
              std::this_thread::sleep_for(std::chrono::microseconds(50));
            }
            level = !level;
            chip_->drive_at(line_, level, t);
          }
        });
  }
  ~SquareWave()
  {
    run_ = false;
    thread_.join();
  }

private:
  std::shared_ptr<FakeGpioChip> chip_;
  unsigned line_;
  int64_t half_ns_;
  std::atomic<bool> run_{true};
  std::thread thread_;
};
}  // namespace

TEST(Frequency, ExactFromTimestamps)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto in = chip->edges({7}, Bias::kAsIs, Edge::kRising);
  SquareWave w(chip, 7, 2000.0);
  const auto r = measure_frequency(*in, 50000000);
  EXPECT_NEAR(r.hz, 2000.0, 0.01);
  EXPECT_GE(r.edges, 90u);
}

TEST(Frequency, LowFrequencyWithoutCountingError)
{
  // 47 Hz over 100 ms: a counter sees 4 or 5 pulses (40 or 50 Hz); the timestamps give 47
  auto chip = std::make_shared<FakeGpioChip>();
  auto in = chip->edges({7}, Bias::kAsIs, Edge::kRising);
  SquareWave w(chip, 7, 47.0);
  const auto r = measure_frequency(*in, 100000000);
  ASSERT_GE(r.edges, 2u);
  EXPECT_NEAR(r.hz, 47.0, 0.01);
}

TEST(Frequency, DarkGivesZero)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto in = chip->edges({7}, Bias::kAsIs, Edge::kRising);
  const auto r = measure_frequency(*in, 20000000);
  EXPECT_EQ(r.hz, 0.0);
  EXPECT_EQ(r.edges, 0u);
}

TEST(Frequency, RisingOnlyInputs)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto rising = chip->edges({7}, Bias::kAsIs, Edge::kRising);
  auto both = chip->edges({7}, Bias::kAsIs);
  chip->drive(7, true);
  chip->drive(7, false);
  chip->drive(7, true);
  std::vector<EdgeEvent> a, b;
  rising->wait(std::chrono::milliseconds(10), a);
  both->wait(std::chrono::milliseconds(10), b);
  EXPECT_EQ(a.size(), 2u);
  EXPECT_EQ(b.size(), 3u);
  for (const auto & e : a) {
    EXPECT_TRUE(e.rising);
  }
}

TEST(Tcs3200, ScalingPins)
{
  bool s0, s1;
  ASSERT_TRUE(tcs3200::scaling_pins(2, s0, s1));
  EXPECT_FALSE(s0);
  EXPECT_TRUE(s1);
  ASSERT_TRUE(tcs3200::scaling_pins(20, s0, s1));
  EXPECT_TRUE(s0);
  EXPECT_FALSE(s1);
  EXPECT_FALSE(tcs3200::scaling_pins(50, s0, s1));
}
