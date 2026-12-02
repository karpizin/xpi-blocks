// HX711 load-cell amplifier: ~/raw (Int32), ~/weight (Float32), ~/tare and ~/calibrate
// (std_srvs/Trigger). The zero offset and the scale (reference_unit) are saved to
// calibration_file after every tare / calibration and loaded at start.
//
// Readings are clocked out in a dedicated (real-time when allowed) thread; readings whose
// clock timing was disturbed are rejected instead of published (see hx711.hpp).
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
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
  ref_unit_ = declare_number(*this, "reference_unit", 1.0,
      "raw counts per unit of weight; a saved calibration replaces it");
  const double rate = declare_number(*this, "publish_rate", 5.0, "Hz (HX711: 10 or 80 samples/s)");
  const int gain = static_cast<int>(declare_int(*this, "gain", 128, "128 or 64 (channel A), 32 (channel B)"));
  average_ = static_cast<int>(declare_int(*this, "average", 1, "readings averaged per published value"));
  tare_samples_ = static_cast<int>(declare_int(*this, "tare_samples", 15));
  const bool tare_on_start = declare_bool(*this, "tare_on_start", true);
  const std::string chip_name = declare_string(*this, "gpio_chip", "",
      "gpiochip name or path; empty = the Raspberry Pi header chip");
  rt_priority_ = static_cast<int>(declare_int(*this, "rt_priority", 50,
      "SCHED_FIFO priority of the reading thread, 0 = normal"));
  calibration_file_ = declare_string(*this, "calibration_file", "~/.config/xpi/hx711_calibration.yaml",
      "offset and reference_unit, saved after ~/tare and ~/calibrate; empty = do not save");
  declare_number(*this, "calibration_weight", 0.0,
    "known weight for ~/calibrate, in the unit ~/weight should have (e.g. 500 for grams)");
  mock_ = declare_bool(*this, "mock_hardware", false);
  if (calibration_file_.rfind("~/", 0) == 0) {
    const char * home = std::getenv("HOME");
    calibration_file_ = std::string(home ? home : "") + calibration_file_.substr(1);
  }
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
  const auto wait = std::chrono::seconds(5) + std::chrono::milliseconds(200 * tare_samples_);
  tare_srv_ = create_service<std_srvs::srv::Trigger>("~/tare",
      [this, wait](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        res->success = tare(wait);
        res->message = res->success ? "tared, offset " + std::to_string(offset()) :
        "tare failed: no readings from the HX711";
      });
  calibrate_srv_ = create_service<std_srvs::srv::Trigger>("~/calibrate",
      [this, wait](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        const double weight = get_parameter("calibration_weight").as_double();
        res->success = calibrate(weight, wait, res->message);
      });

  const bool loaded = load_calibration();
  if (tare_on_start) {
    std::lock_guard<std::mutex> lk(mu_);
    collect_left_ = tare_samples_;
    collect_sum_ = 0.0;
    collect_is_start_tare_ = true;
  } else if (!loaded) {
    RCLCPP_WARN(get_logger(), "no saved zero offset and tare_on_start is off: ~/weight starts "
      "after a ~/tare call");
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

double Hx711Node::offset() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return offset_;
}

double Hx711Node::reference_unit() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return ref_unit_;
}

bool Hx711Node::measure(std::chrono::milliseconds timeout, double & mean)
{
  std::unique_lock<std::mutex> lk(mu_);
  collect_left_ = tare_samples_;
  collect_sum_ = 0.0;
  collect_is_start_tare_ = false;
  const uint64_t done = collect_done_;
  if (!cv_.wait_for(lk, timeout, [&] {return collect_done_ != done || !running_;}) || !running_) {
    collect_left_ = 0;
    return false;
  }
  mean = collect_mean_;
  return true;
}

bool Hx711Node::tare(std::chrono::milliseconds timeout)
{
  double mean = 0.0;
  if (!measure(timeout, mean)) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lk(mu_);
    offset_ = mean;
    have_offset_ = true;
  }
  RCLCPP_INFO(get_logger(), "tare: offset %.1f", mean);
  save_calibration();
  return true;
}

bool Hx711Node::calibrate(double weight, std::chrono::milliseconds timeout, std::string & message)
{
  if (!(std::abs(weight) > 0.0)) {
    message = "set calibration_weight first (ros2 param set <node> calibration_weight 500.0)";
    return false;
  }
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!have_offset_) {
      message = "tare the empty scale first (~/tare)";
      return false;
    }
  }
  double mean = 0.0;
  if (!measure(timeout, mean)) {
    message = "calibration failed: no readings from the HX711";
    return false;
  }
  double ref = 0.0;
  {
    std::lock_guard<std::mutex> lk(mu_);
    ref = (mean - offset_) / weight;
    // below ~20 counts the "weight" is noise: nothing was put on the scale
    if (std::abs(mean - offset_) < 20.0) {
      message = "calibration failed: the reading did not change; is the weight on the scale?";
      return false;
    }
    ref_unit_ = ref;
  }
  std::ostringstream os;
  os << "reference_unit " << ref << " (" << weight << " units = " << (mean - offset()) << " counts)";
  message = os.str();
  RCLCPP_INFO(get_logger(), "calibrated: %s", message.c_str());
  save_calibration();
  return true;
}

bool Hx711Node::load_calibration()
{
  if (calibration_file_.empty()) {
    return false;
  }
  std::ifstream in(calibration_file_);
  if (!in) {
    return false;
  }
  double offset = 0.0, ref = 0.0;
  bool got_offset = false, got_ref = false;
  std::string line;
  while (std::getline(in, line)) {
    const auto colon = line.find(':');
    if (line.empty() || line[0] == '#' || colon == std::string::npos) {
      continue;
    }
    const std::string key = line.substr(0, colon);
    try {
      const double v = std::stod(line.substr(colon + 1));
      if (key == "offset") {
        offset = v;
        got_offset = true;
      } else if (key == "reference_unit") {
        ref = v;
        got_ref = ref != 0.0;
      }
    } catch (const std::exception &) {
    }
  }
  if (!got_offset || !got_ref) {
    RCLCPP_WARN(get_logger(), "ignoring %s: no offset / reference_unit in it",
      calibration_file_.c_str());
    return false;
  }
  {
    std::lock_guard<std::mutex> lk(mu_);
    offset_ = offset;
    ref_unit_ = ref;
    have_offset_ = true;
  }
  RCLCPP_INFO(get_logger(), "calibration loaded from %s: offset %.1f, reference_unit %g",
    calibration_file_.c_str(), offset, ref);
  return true;
}

void Hx711Node::save_calibration()
{
  if (calibration_file_.empty()) {
    return;
  }
  double offset = 0.0, ref = 0.0;
  {
    std::lock_guard<std::mutex> lk(mu_);
    offset = offset_;
    ref = ref_unit_;
  }
  try {
    const std::filesystem::path path(calibration_file_);
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }
    const std::string tmp = calibration_file_ + ".tmp";
    {
      std::ofstream out(tmp);
      out.precision(10);
      out << "# HX711 calibration (xpi_realtime hx711_node)\n"
          << "offset: " << offset << "\n" << "reference_unit: " << ref << "\n";
      if (!out) {
        throw std::runtime_error("write failed");
      }
    }
    std::filesystem::rename(tmp, path);   // atomic: never a half-written file
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "could not save the calibration to %s: %s",
      calibration_file_.c_str(), e.what());
  }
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
      bool finished = false, start_tare = false, have_offset = false;
      double offset = 0.0, ref = 1.0;
      {
        std::lock_guard<std::mutex> lk(mu_);
        if (collect_left_ > 0) {
          collect_sum_ += mean;
          if (--collect_left_ == 0) {
            collect_mean_ = collect_sum_ / tare_samples_;
            ++collect_done_;
            finished = true;
            if (collect_is_start_tare_) {
              offset_ = collect_mean_;
              have_offset_ = true;
              start_tare = true;
            }
          }
        }
        have_offset = have_offset_;
        offset = offset_;
        ref = ref_unit_;
      }
      if (finished) {
        cv_.notify_all();
      }
      if (start_tare) {
        RCLCPP_INFO(get_logger(), "tare: offset %.1f", offset);
        save_calibration();
      }
      std_msgs::msg::Int32 r;
      r.data = static_cast<int32_t>(std::lround(mean));
      raw_pub_->publish(r);
      if (have_offset) {
        std_msgs::msg::Float32 w;
        w.data = static_cast<float>((mean - offset) / ref);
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
