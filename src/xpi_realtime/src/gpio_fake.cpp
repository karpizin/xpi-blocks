#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <time.h>

#include "xpi_realtime/gpio.hpp"

namespace xpi_realtime
{

namespace
{
int64_t monotonic_ns()
{
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}
}  // namespace

class FakeOutput : public OutputLine
{
public:
  FakeOutput(std::shared_ptr<FakeGpioChip> chip, unsigned offset)
  : chip_(std::move(chip)), offset_(offset) {}
  void set(bool high) override {chip_->set_output(offset_, high);}

private:
  std::shared_ptr<FakeGpioChip> chip_;
  unsigned offset_;
};

class FakeInput : public InputLine
{
public:
  FakeInput(std::shared_ptr<FakeGpioChip> chip, unsigned offset)
  : chip_(std::move(chip)), offset_(offset) {}
  bool get() override {return chip_->level(offset_);}

private:
  std::shared_ptr<FakeGpioChip> chip_;
  unsigned offset_;
};

class FakeEdgeInput : public EdgeInput
{
public:
  FakeEdgeInput(std::shared_ptr<FakeGpioChip> chip, std::vector<unsigned> offsets, Edge edge)
  : chip_(std::move(chip))
  {
    watcher_.offsets = std::move(offsets);
    watcher_.edge = edge;
    std::lock_guard<std::mutex> lk(chip_->mu_);
    chip_->watchers_.push_back(&watcher_);
  }
  ~FakeEdgeInput() override {chip_->remove_watcher(&watcher_);}

  std::vector<bool> levels() override
  {
    std::vector<bool> out;
    for (unsigned o : watcher_.offsets) {
      out.push_back(chip_->level(o));
    }
    return out;
  }

  bool wait(std::chrono::nanoseconds timeout, std::vector<EdgeEvent> & out) override
  {
    std::unique_lock<std::mutex> lk(chip_->mu_);
    if (!chip_->cv_.wait_for(lk, timeout, [this] {return !watcher_.queue.empty();})) {
      return false;
    }
    out.insert(out.end(), watcher_.queue.begin(), watcher_.queue.end());
    watcher_.queue.clear();
    return true;
  }

private:
  std::shared_ptr<FakeGpioChip> chip_;
  FakeGpioChip::Watcher watcher_;
};

std::unique_ptr<OutputLine> FakeGpioChip::output(unsigned offset, bool initial)
{
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (outputs_.count(offset)) {
      throw std::runtime_error("GPIO " + std::to_string(offset) + " is already in use");
    }
    outputs_[offset] = true;
    levels_[offset] = initial;
  }
  return std::make_unique<FakeOutput>(shared_from_this(), offset);
}

std::unique_ptr<InputLine> FakeGpioChip::input(unsigned offset, Bias bias)
{
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (outputs_.count(offset)) {
      throw std::runtime_error("GPIO " + std::to_string(offset) + " is already in use");
    }
    if (!levels_.count(offset)) {
      levels_[offset] = bias == Bias::kPullUp;
    }
  }
  return std::make_unique<FakeInput>(shared_from_this(), offset);
}

void FakeGpioChip::on_output(std::function<void(unsigned, bool)> cb)
{
  std::lock_guard<std::mutex> lk(mu_);
  on_output_ = std::move(cb);
}

std::unique_ptr<EdgeInput> FakeGpioChip::edges(
  const std::vector<unsigned> & offsets, Bias bias, Edge edge)
{
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (unsigned o : offsets) {
      if (outputs_.count(o)) {
        throw std::runtime_error("GPIO " + std::to_string(o) + " is already in use");
      }
      if (!levels_.count(o)) {
        levels_[o] = bias == Bias::kPullUp;
      }
    }
  }
  return std::make_unique<FakeEdgeInput>(shared_from_this(), offsets, edge);
}

void FakeGpioChip::drive(unsigned offset, bool level)
{
  drive_at(offset, level, monotonic_ns());
}

void FakeGpioChip::drive_at(unsigned offset, bool level, int64_t timestamp_ns)
{
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (levels_[offset] == level) {
      return;
    }
    levels_[offset] = level;
    const EdgeEvent ev{offset, level, timestamp_ns};
    for (Watcher * w : watchers_) {
      const bool wanted = w->edge == Edge::kBoth || (w->edge == Edge::kRising) == level;
      if (wanted && std::find(w->offsets.begin(), w->offsets.end(), offset) != w->offsets.end()) {
        w->queue.push_back(ev);
      }
    }
  }
  cv_.notify_all();
}

void FakeGpioChip::set_output(unsigned offset, bool level)
{
  std::function<void(unsigned, bool)> cb;
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (level && !levels_[offset]) {
      ++rising_[offset];
    }
    ++writes_[offset];
    levels_[offset] = level;
    cb = on_output_;
  }
  if (cb) {
    cb(offset, level);
  }
}

void FakeGpioChip::remove_watcher(Watcher * w)
{
  std::lock_guard<std::mutex> lk(mu_);
  watchers_.erase(std::remove(watchers_.begin(), watchers_.end(), w), watchers_.end());
}

bool FakeGpioChip::level(unsigned offset) const
{
  std::lock_guard<std::mutex> lk(mu_);
  auto it = levels_.find(offset);
  return it != levels_.end() && it->second;
}

uint64_t FakeGpioChip::rising_edges(unsigned offset) const
{
  std::lock_guard<std::mutex> lk(mu_);
  auto it = rising_.find(offset);
  return it == rising_.end() ? 0 : it->second;
}

uint64_t FakeGpioChip::writes(unsigned offset) const
{
  std::lock_guard<std::mutex> lk(mu_);
  auto it = writes_.find(offset);
  return it == writes_.end() ? 0 : it->second;
}

bool FakeGpioChip::is_output(unsigned offset) const
{
  std::lock_guard<std::mutex> lk(mu_);
  return outputs_.count(offset) != 0;
}

}  // namespace xpi_realtime
