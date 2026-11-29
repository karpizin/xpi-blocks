// A model of the HX711 serial interface on a FakeGpioChip, for the tests.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include "xpi_realtime/gpio.hpp"

class Hx711Sim
{
public:
  Hx711Sim(std::shared_ptr<xpi_realtime::FakeGpioChip> chip, unsigned dout, unsigned sck)
  : chip_(std::move(chip)), dout_(dout), sck_(sck)
  {
    chip_->drive(dout_, true);   // busy until the first conversion
    chip_->on_output([this](unsigned o, bool level) {on_output(o, level);});
    thread_ = std::thread([this] {converter();});
  }

  ~Hx711Sim()
  {
    running_ = false;
    thread_.join();
    chip_->on_output(nullptr);
  }

  void push(int32_t v)
  {
    std::lock_guard<std::mutex> lk(mu_);
    queue_.push_back(v);
  }

  // Each high phase of the clock with this pulse number (1-based) lasts this long.
  void stretch_pulse(int pulse, std::chrono::microseconds d) {stretch_pulse_ = pulse; stretch_ = d;}

  int last_pulses() const {return last_pulses_.load();}
  int conversions() const {return conversions_.load();}

private:
  void on_output(unsigned offset, bool level)
  {
    if (offset != sck_ || !level) {
      if (offset == sck_ && !level && pulse_ > 0) {
        last_edge_ = std::chrono::steady_clock::now();
      }
      return;
    }
    ++pulse_;
    if (pulse_ == stretch_pulse_) {
      std::this_thread::sleep_for(stretch_);
    }
    if (pulse_ <= 24) {
      chip_->drive(dout_, ((static_cast<uint32_t>(cur_) >> (24 - pulse_)) & 1u) != 0);
    } else if (pulse_ == 25) {
      chip_->drive(dout_, true);   // conversion read, next one in progress
    }
    last_pulses_ = pulse_.load();
  }

  void converter()
  {
    while (running_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      const bool idle = pulse_ == 0 ||
        std::chrono::steady_clock::now() - last_edge_ > std::chrono::milliseconds(3);
      if (!idle || !chip_->level(dout_)) {
        continue;   // still being clocked, or a conversion is waiting to be read
      }
      std::lock_guard<std::mutex> lk(mu_);
      if (queue_.empty()) {
        continue;
      }
      cur_ = queue_.front() & 0xFFFFFF;
      queue_.pop_front();
      pulse_ = 0;
      ++conversions_;
      chip_->drive(dout_, false);   // ready
    }
  }

  std::shared_ptr<xpi_realtime::FakeGpioChip> chip_;
  unsigned dout_, sck_;
  std::mutex mu_;
  std::deque<int32_t> queue_;
  int32_t cur_ = 0;
  std::atomic<int> pulse_{0};
  std::atomic<int> last_pulses_{0};
  std::atomic<int> conversions_{0};
  std::chrono::steady_clock::time_point last_edge_{};
  int stretch_pulse_ = 0;
  std::chrono::microseconds stretch_{0};
  std::atomic<bool> running_{true};
  std::thread thread_;
};
