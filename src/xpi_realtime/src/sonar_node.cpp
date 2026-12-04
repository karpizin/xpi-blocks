// HC-SR04 ultrasonic range sensor. Replaces the Python sonar_node (gpiozero DistanceSensor timed
// the echo in Python edge callbacks); the topics and parameters are the same.
//
//   ~/range   sensor_msgs/Range  every ranging (update_rate), median of median_window readings;
//                                REP 117: +inf = nothing within max_distance, -inf = closer than
//                                2 cm (out_of_range:=max publishes max_distance instead of +inf)
//   ~/alert   std_msgs/Bool      with alert_below / alert_above, on every reading
//   /diagnostics                 rate, missing echoes, time since the last echo
//
// Speed of sound from `temperature` or temperature_topic / humidity_topic.
#include <cmath>
#include <limits>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"
#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
}  // namespace

SonarNode::SonarNode(const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: rclcpp::Node("sonar_node", options), median_(1)
{
  const int64_t trig = declare_int(*this, "trigger_pin", 23, "GPIO (BCM) of TRIG");
  const int64_t echo = declare_int(*this, "echo_pin", 24, "GPIO (BCM) of ECHO (through a divider: 5 V!)");
  max_distance_ = declare_number(*this, "max_distance", 2.0, "m; farther = +inf (nothing seen)");
  frame_id_ = declare_string(*this, "frame_id", "sonar_link");
  const double rate = declare_number(*this, "update_rate", 10.0, "rangings per second (at most 16)");
  fov_ = declare_number(*this, "fov", 0.52, "rad, ~30 deg");
  mock_ = declare_bool(*this, "mock_hardware", false);
  temperature_ = declare_number(*this, "temperature", 20.0, "degC, until temperature_topic speaks");
  const std::string temp_topic = declare_string(*this, "temperature_topic", "",
      "sensor_msgs/Temperature for the speed of sound");
  const std::string hum_topic = declare_string(*this, "humidity_topic", "",
      "sensor_msgs/RelativeHumidity (0..1) for the speed of sound");
  const int64_t window = declare_int(*this, "median_window", 3, "median of this many readings; 1 = off");
  const std::string oor = declare_string(*this, "out_of_range", "inf",
      "'inf' (REP 117) or 'max' (max_distance, as the old gpiozero node)");
  rt_priority_ = static_cast<int>(declare_int(*this, "rt_priority", 50,
      "SCHED_FIFO priority of the ranging thread, 0 = normal"));
  const std::string chip_name = declare_string(*this, "gpio_chip", "",
      "gpiochip name or path; empty = the Raspberry Pi header chip");
  const bool diagnostics = declare_bool(*this, "diagnostics", true, "publish /diagnostics");
  const double diag_period = declare_number(*this, "diagnostics_period", 1.0, "s");
  stale_timeout_ = declare_number(*this, "stale_timeout", 0.0,
      "s without any echo before diagnostics say ERROR; 0 = 3 s");
  const std::string alert_source = declare_string(*this, "alert_source", "",
      "'' = no alert, '~/range' = alert on the range");
  alert_above_ = declare_number(*this, "alert_above", kNaN, "m; NaN = none");
  alert_below_ = declare_number(*this, "alert_below", kNaN, "m; NaN = none");
  alert_hyst_ = declare_number(*this, "alert_hysteresis", 0.0, "m");

  if (!(max_distance_ > min_distance_) || max_distance_ > 4.5) {
    throw std::invalid_argument("max_distance must be within 0.02..4.5 m (HC-SR04 range)");
  }
  if (!(rate > 0.0)) {
    throw std::invalid_argument("update_rate must be > 0");
  }
  // HC-SR04: at least 60 ms per ranging, or the echo of the last one is taken for this one
  period_ns_ = std::max<int64_t>(static_cast<int64_t>(1e9 / rate), 60000000);
  if (!(temperature_ >= -40.0 && temperature_ <= 85.0)) {
    throw std::invalid_argument("temperature must be -40..85 degC");
  }
  if (window < 1 || window > 15) {
    throw std::invalid_argument("median_window must be 1..15");
  }
  median_ = MedianFilter(static_cast<size_t>(window));
  if (oor != "inf" && oor != "max") {
    throw std::invalid_argument("out_of_range must be 'inf' or 'max'");
  }
  out_of_range_max_ = oor == "max";
  if (!(stale_timeout_ >= 0.0) || !(diag_period > 0.0)) {
    throw std::invalid_argument("stale_timeout must be >= 0 and diagnostics_period > 0");
  }
  if (stale_timeout_ == 0.0) {
    stale_timeout_ = 3.0;
  }
  if (!alert_source.empty()) {
    if (alert_source != "~/range" && alert_source != "range") {
      throw std::invalid_argument("alert_source: this node can only alert on '~/range'");
    }
    if (std::isnan(alert_above_) && std::isnan(alert_below_)) {
      throw std::invalid_argument("an alert needs alert_above and/or alert_below");
    }
    if (!(alert_hyst_ >= 0.0) || !std::isfinite(alert_hyst_)) {
      throw std::invalid_argument("alert_hysteresis must be >= 0");
    }
    if (!std::isnan(alert_above_) && !std::isnan(alert_below_) && alert_below_ >= alert_above_) {
      throw std::invalid_argument("alert_below must be lower than alert_above");
    }
    alert_ = true;
  }

  if (chip) {
    chip_ = std::move(chip);
  } else if (!mock_) {
    try {
      chip_ = open_gpio_chip(chip_name, "xpi sonar");
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "HC-SR04 GPIO: %s. Not falling back to simulated data; start "
        "with mock_hardware:=true to run without hardware.", e.what());
      throw HardwareUnavailable(e.what());
    }
  }
  if (chip_) {
    try {
      sensor_ = std::make_unique<Hcsr04>(chip_->output(static_cast<unsigned>(trig), false),
          chip_->edges({static_cast<unsigned>(echo)}, Bias::kPullDown));
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "HC-SR04 on TRIG %ld / ECHO %ld: %s", static_cast<long>(trig),
        static_cast<long>(echo), e.what());
      throw HardwareUnavailable(e.what());
    }
  } else {
    RCLCPP_WARN(get_logger(), "MOCK mode: a slowly sweeping simulated distance, no GPIO used");
  }

  range_pub_ = create_publisher<sensor_msgs::msg::Range>("~/range", 10);
  if (alert_) {
    alert_pub_ = create_publisher<std_msgs::msg::Bool>("~/alert", 10);
  }
  if (!temp_topic.empty()) {
    temp_sub_ = create_subscription<sensor_msgs::msg::Temperature>(temp_topic, 10,
        [this](sensor_msgs::msg::Temperature::ConstSharedPtr m) {
          if (m->temperature >= -40.0 && m->temperature <= 85.0) {   // NaN and broken readings out
            std::lock_guard<std::mutex> lk(mu_);
            temperature_ = m->temperature;
          }
        });
  }
  if (!hum_topic.empty()) {
    hum_sub_ = create_subscription<sensor_msgs::msg::RelativeHumidity>(hum_topic, 10,
        [this](sensor_msgs::msg::RelativeHumidity::ConstSharedPtr m) {
          if (m->relative_humidity >= 0.0 && m->relative_humidity <= 1.0) {
            std::lock_guard<std::mutex> lk(mu_);
            humidity_ = m->relative_humidity;
          }
        });
  }
  if (diagnostics) {
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    diag_time_ = monotonic_ns();
    diag_timer_ = create_wall_timer(std::chrono::duration<double>(diag_period),
        [this] {publish_diagnostics();});
  }
  last_echo_ns_ = monotonic_ns();
  thread_ = std::thread(&SonarNode::run, this);
  RCLCPP_INFO(get_logger(), "HC-SR04 on TRIG %ld / ECHO %ld, %.1f rangings/s, speed of sound %.1f m/s",
    static_cast<long>(trig), static_cast<long>(echo), 1e9 / static_cast<double>(period_ns_), speed());
}

SonarNode::~SonarNode()
{
  running_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }
}

double SonarNode::speed() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return speed_of_sound(temperature_, humidity_);
}

void SonarNode::run()
{
  std::string err;
  if (sensor_ && !make_realtime(rt_priority_, &err)) {
    RCLCPP_WARN(get_logger(), "ranging thread without real-time priority (%s): the echo is still "
      "timed by the kernel, only the latency grows", err.c_str());
  }
  int64_t next = monotonic_ns();
  const int64_t start = next;
  while (running_) {
    SonarReading r;
    if (sensor_) {
      r = sensor_->measure(speed(), min_distance_, max_distance_);
    } else {   // mock: 0.1 m .. max_distance and back, as the Python node simulated
      const double t = static_cast<double>(monotonic_ns() - start) * 1e-9;
      r.distance = 0.1 + (std::sin(t * 0.5) + 1.0) / 2.0 * (max_distance_ - 0.1);
      r.echo_ns = static_cast<int64_t>(r.distance * 2.0 / speed() * 1e9);
      r.status = SonarReading::Status::kOk;
    }
    handle(r);
    next += period_ns_;
    const int64_t now = monotonic_ns();
    if (next < now) {
      next = now;            // fell behind (a long echo, a busy system): do not burst
    }
    while (running_ && monotonic_ns() < next) {   // sleep in slices: quick shutdown
      sleep_until_ns(std::min(next, monotonic_ns() + 50000000));
    }
  }
}

void SonarNode::handle(const SonarReading & r)
{
  using S = SonarReading::Status;
  double value;
  switch (r.status) {
    case S::kOk: value = r.distance; break;
    case S::kTooClose: value = -kInf; break;
    case S::kOutOfRange: value = out_of_range_max_ ? max_distance_ : kInf; break;
    case S::kNoEcho:
      ++no_echo_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no echo pulse: check ECHO wiring, "
        "the voltage divider and 5 V power");
      return;
    case S::kEchoStuck:
    default:
      ++stuck_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "echo line stayed high for 40 ms");
      return;
  }
  last_echo_ns_ = monotonic_ns();
  ++readings_;
  const double filtered = median_.push(value);

  sensor_msgs::msg::Range msg;
  msg.header.stamp = now();
  msg.header.frame_id = frame_id_;
  msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
  msg.field_of_view = static_cast<float>(fov_);
  msg.min_range = static_cast<float>(min_distance_);
  msg.max_range = static_cast<float>(max_distance_);
  msg.range = static_cast<float>(filtered);
  range_pub_->publish(msg);

  if (alert_) {
    if (!std::isnan(alert_above_)) {
      alert_high_ = alert_high_ ? filtered >= alert_above_ - alert_hyst_ : filtered > alert_above_;
    }
    if (!std::isnan(alert_below_)) {
      alert_low_ = alert_low_ ? filtered <= alert_below_ + alert_hyst_ : filtered < alert_below_;
    }
    std_msgs::msg::Bool b;
    b.data = alert_high_ || alert_low_;
    alert_pub_->publish(b);
  }
}

void SonarNode::publish_diagnostics()
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  using diagnostic_msgs::msg::KeyValue;
  const int64_t now_ns = monotonic_ns();
  const uint64_t n = readings_.load();
  const double dt = static_cast<double>(now_ns - diag_time_) * 1e-9;
  const double rate = dt > 0 ? static_cast<double>(n - diag_readings_) / dt : 0.0;
  diag_readings_ = n;
  diag_time_ = now_ns;
  const double since = static_cast<double>(now_ns - last_echo_ns_.load()) * 1e-9;

  DiagnosticStatus st;
  st.name = std::string(get_fully_qualified_name()) + ": HC-SR04";
  st.hardware_id = st.name;
  if (since > stale_timeout_) {
    st.level = DiagnosticStatus::ERROR;
    st.message = "no echo for " + std::to_string(static_cast<int>(since)) + " s";
  } else if (no_echo_.load() + stuck_.load() > 0 && rate < 0.5 / (static_cast<double>(period_ns_) * 1e-9)) {
    st.level = DiagnosticStatus::WARN;
    st.message = "missing echoes";
  } else {
    st.level = DiagnosticStatus::OK;
    st.message = mock_ ? "OK (mock)" : "OK";
  }
  auto kv = [&](const std::string & k, const std::string & v) {
      KeyValue x;
      x.key = k;
      x.value = v;
      st.values.push_back(x);
    };
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1f", rate);
  kv("~/range rate (Hz)", buf);
  std::snprintf(buf, sizeof(buf), "%.2f", since);
  kv("seconds since last echo", buf);
  kv("missing echoes", std::to_string(no_echo_.load()));
  kv("stuck echoes", std::to_string(stuck_.load()));
  std::snprintf(buf, sizeof(buf), "%.1f", speed());
  kv("speed of sound (m/s)", buf);
  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = this->now();
  arr.status.push_back(st);
  diag_pub_->publish(arr);
}

}  // namespace xpi_realtime
