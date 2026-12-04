// Minimal GPIO access: output lines and edge events with kernel timestamps.
//
// The real implementation uses libgpiod (the Linux GPIO character device, /dev/gpiochipN),
// which works on every Raspberry Pi including the Pi 5 and needs no root, only access
// to the device. FakeGpioChip is an in-memory chip for mock mode and tests.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace xpi_realtime
{

struct EdgeEvent
{
  unsigned offset;       // GPIO line (BCM number on a Raspberry Pi)
  bool rising;           // level after the edge
  int64_t timestamp_ns;  // kernel timestamp, CLOCK_MONOTONIC
};

class OutputLine
{
public:
  virtual ~OutputLine() = default;
  virtual void set(bool high) = 0;
};

class InputLine
{
public:
  virtual ~InputLine() = default;
  virtual bool get() = 0;
};

class EdgeInput
{
public:
  virtual ~EdgeInput() = default;
  // Levels of the requested lines, in request order.
  virtual std::vector<bool> levels() = 0;
  // Waits up to `timeout` for edges and appends them to `out` in the order they happened.
  // Returns false on timeout.
  virtual bool wait(std::chrono::nanoseconds timeout, std::vector<EdgeEvent> & out) = 0;
};

enum class Bias { kAsIs, kPullUp, kPullDown, kDisabled };
// Which edges an EdgeInput reports. One edge kind halves the interrupts on a fast signal.
enum class Edge { kBoth, kRising, kFalling };

class GpioChip
{
public:
  virtual ~GpioChip() = default;
  virtual std::unique_ptr<OutputLine> output(unsigned offset, bool initial) = 0;
  virtual std::unique_ptr<InputLine> input(unsigned offset, Bias bias) = 0;
  virtual std::unique_ptr<EdgeInput> edges(
    const std::vector<unsigned> & offsets, Bias bias, Edge edge = Edge::kBoth) = 0;
  virtual std::string name() const = 0;
};

// Opens a chip by name ("gpiochip0"), path ("/dev/gpiochip4") or number ("0"). An empty
// name picks the Raspberry Pi header GPIO chip (pinctrl-bcm2711/2835/rp1), else gpiochip0.
// `consumer` is the label shown by gpioinfo. Throws std::runtime_error.
std::unique_ptr<GpioChip> open_gpio_chip(const std::string & name, const std::string & consumer);

// In-memory GPIO chip. Thread safe.
class FakeGpioChip : public GpioChip, public std::enable_shared_from_this<FakeGpioChip>
{
public:
  std::unique_ptr<OutputLine> output(unsigned offset, bool initial) override;
  std::unique_ptr<InputLine> input(unsigned offset, Bias bias) override;
  std::unique_ptr<EdgeInput> edges(
    const std::vector<unsigned> & offsets, Bias bias, Edge edge = Edge::kBoth) override;
  std::string name() const override {return "fake";}

  // Called (outside the chip lock) after an output line is set: lets a test model a
  // device that reacts to the lines, e.g. clock a bit out on another line.
  void on_output(std::function<void(unsigned offset, bool level)> cb);

  // Drive an input line (as the outside world would); edge inputs watching it get an event.
  void drive(unsigned offset, bool level);
  // The same with a given edge timestamp (CLOCK_MONOTONIC ns), to model exact pulse lengths.
  void drive_at(unsigned offset, bool level, int64_t timestamp_ns);
  bool level(unsigned offset) const;
  // Rising edges seen on an output line since it was requested.
  uint64_t rising_edges(unsigned offset) const;
  // Number of times each output line was set (to see whether a line was touched at all).
  uint64_t writes(unsigned offset) const;
  bool is_output(unsigned offset) const;

private:
  friend class FakeOutput;
  friend class FakeEdgeInput;
  struct Watcher
  {
    std::vector<unsigned> offsets;
    Edge edge = Edge::kBoth;
    std::deque<EdgeEvent> queue;
  };
  void set_output(unsigned offset, bool level);
  void remove_watcher(Watcher * w);

  mutable std::mutex mu_;
  std::condition_variable cv_;
  std::map<unsigned, bool> levels_;
  std::map<unsigned, uint64_t> rising_;
  std::map<unsigned, uint64_t> writes_;
  std::map<unsigned, bool> outputs_;
  std::vector<Watcher *> watchers_;
  std::function<void(unsigned, bool)> on_output_;
};

}  // namespace xpi_realtime
