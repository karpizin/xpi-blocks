// HX711 load-cell amplifier: ~/raw (Int32), ~/weight (Float32), ~/tare (std_srvs/Trigger).
//
// Readings are clocked out in a dedicated (real-time when allowed) thread; readings whose
// clock timing was disturbed are rejected instead of published (see hx711.hpp).
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "xpi_realtime/hx711.hpp"
#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"
#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

Hx711Node::Hx711Node(const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: rclcpp::Node("hx711_node", options)
{
  const int64_t data_pin = declare_int(*this, "data_pin", 5, "GPIO (BCM) of DOUT");
  const int64_t clock_pin = declare_int(*this, "clock_pin", 6, "GPIO (BCM) of PD_SCK");
  ref_unit_ = declare_number(*this, "reference_unit", 1.0, "raw counts per unit of weight");
  const double rate = declare_number(*this, "publish_rate", 5.0, "Hz (HX711: 10 or 80 samples/s)");
  const int gain = static_cast<int>(declare_int(*this, "gain", 128, "128 or 64 (channel A), 32 (channel B)"));
  average_ = static_cast<int>(declare_int(*this, "average", 1, "readings averaged per published value"));
  tare_samples_ = static_cast<int>(declare_int(*this, "tare_samples", 15));
  const bool tare_on_start = declare_bool(*this, "tare_on_start", true);
  const std::string chip_name = declare_string(*this, "gpio_chip", "",
      "gpiochip name or path; empty = the Raspberry Pi header chip");
  rt_priority_ = static_cast<int>(declare_int(*this, "rt_priority", 50,
      "SCHED_FIFO priority of the reading thread, 0 = normal"));
  mock_ = declare_bool(*this, "mock_hardware", false);
  if (!(rate > 0.0) || average_ < 1 || tare_samples_ < 1 || ref_unit_ == 0.0) {
    throw std::invalid_argument("publish_rate > 0, average >= 1, tare_samples >= 1, reference_unit != 0");
  }
  period_ns_ = static_cast<int64_t>(1e9 / rate);

  if (chip) {
    chip_ = std::move(chip);
  } else if (!mock_) {
    try {
      chip_ = open_gpio_chip(chip_name, "xpi hx711");
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "HX711 GPIO: %s. Start with mock_hardware:=true to run without "
        "hardware.", e.what());
      throw HardwareUnavailable(e.what());
    }
  }
  if (chip_) {
    adc_ = std::make_unique<Hx711>(
      chip_->input(static_cast<unsigned>(data_pin), Bias::kAsIs),
      chip_->output(static_cast<unsigned>(clock_pin), false), gain);
  } else {
    RCLCPP_WARN(get_logger(), "HX711: MOCK mode, publishing simulated readings");
  }

  raw_pub_ = create_publisher<std_msgs::msg::Int32>("~/raw", 10);
  weight_pub_ = create_publisher<std_msgs::msg::Float32>("~/weight", 10);
  tare_srv_ = create_service<std_srvs::srv::Trigger>("~/tare",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        res->success = tare(std::chrono::seconds(5) +
        std::chrono::milliseconds(200 * tare_samples_));
        res->message = res->success ? "tared, offset " + std::to_string(offset_) :
        "tare failed: no readings from the HX711";
      });

  if (tare_on_start) {
    std::lock_guard<std::mutex> lk(mu_);
    tare_left_ = tare_samples_;
    tare_sum_ = 0.0;
  }
  thread_ = std::thread(&Hx711Node::run, this);
  RCLCPP_INFO(get_logger(), "HX711 on DOUT %ld / PD_SCK %ld, gain %d", static_cast<long>(data_pin),
    static_cast<long>(clock_pin), gain);
}

Hx711Node::~Hx711Node()
{
  {
    std::lock_guard<std::mutex> lk(mu_);
    running_ = false;
  }
  cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

bool Hx711Node::tare(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lk(mu_);
  tare_left_ = tare_samples_;
  tare_sum_ = 0.0;
  return cv_.wait_for(lk, timeout, [this] {return tare_left_ == 0 || !running_;}) && running_;
}

bool Hx711Node::read_one(int32_t & raw)
{
  if (!adc_) {   // mock: a load cell with a little noise
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    raw = 50000 + static_cast<int32_t>(30.0 * std::sin(monotonic_ns() / 1e8));
    return true;
  }
  const auto r = adc_->read(raw, std::chrono::milliseconds(1000));
  if (r == Hx711::Result::kNotReady) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "HX711 not ready (DOUT stays high): check wiring and power");
  } else if (r == Hx711::Result::kTimingViolated) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
      "HX711: %lu reading(s) rejected, clock held high > 50 us (thread preempted; grant SYS_NICE "
      "for real-time priority)", static_cast<unsigned long>(adc_->timing_violations()));
  }
  return r == Hx711::Result::kOk;
}

void Hx711Node::run()
{
  std::string err;
  if (adc_ && !make_realtime(rt_priority_, &err)) {
    RCLCPP_WARN(get_logger(), "reading thread without real-time priority (%s): more readings may be "
      "rejected under load", err.c_str());
  }
  int64_t next_t = monotonic_ns();
  while (true) {
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (!running_) {
        return;
      }
    }
    double sum = 0.0;
    int n = 0;
    for (int tries = 0; n < average_ && tries < 4 * average_; ++tries) {
      int32_t raw = 0;
      if (read_one(raw)) {
        sum += raw;
        ++n;
      }
    }
    if (n > 0) {
      const double mean = sum / n;
      bool tared = false;
      {
        std::lock_guard<std::mutex> lk(mu_);
        if (tare_left_ > 0) {
          tare_sum_ += mean;
          if (--tare_left_ == 0) {
            offset_ = tare_sum_ / tare_samples_;
            have_offset_ = true;
            tared = true;
          }
        }
      }
      if (tared) {
        cv_.notify_all();
        RCLCPP_INFO(get_logger(), "tare: offset %.1f", offset_);
      }
      std_msgs::msg::Int32 r;
      r.data = static_cast<int32_t>(std::lround(mean));
      raw_pub_->publish(r);
      if (have_offset_) {
        std_msgs::msg::Float32 w;
        w.data = static_cast<float>((mean - offset_) / ref_unit_);
        weight_pub_->publish(w);
      }
    }
    next_t += period_ns_;
    const int64_t now = monotonic_ns();
    if (next_t < now) {
      next_t = now;   // reading takes longer than the period
    } else {
      std::unique_lock<std::mutex> lk(mu_);
      cv_.wait_for(lk, std::chrono::nanoseconds(next_t - now), [this] {return !running_;});
    }
  }
}

}  // namespace xpi_realtime
