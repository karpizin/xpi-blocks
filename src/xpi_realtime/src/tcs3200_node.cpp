// TCS3200 / GY-31 colour sensor: a light-to-frequency converter behind four colour filters.
// Replaces the Python tcs3200_node, which counted pulses in gpiozero callbacks over a window.
//
//   ~/color            std_msgs/ColorRGBA        R, G, B relative to the clear channel (a = 1;
//                                                all 0 when the clear channel is dark)
//   ~/raw_frequencies  std_msgs/Int32MultiArray  [R, G, B, clear] in Hz at the chip output
//   /diagnostics                                 rate, clear-channel frequency, dark sensor
//
// Each filter is measured from the kernel timestamps of its rising edges (frequency.hpp):
// precise at low frequencies too, where counting over a window is off by a whole pulse.
#include <cmath>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"
#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

Tcs3200Node::Tcs3200Node(const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: rclcpp::Node("tcs3200_node", options)
{
  const int64_t s0 = declare_int(*this, "s0_pin", 23), s1 = declare_int(*this, "s1_pin", 24);
  const int64_t s2 = declare_int(*this, "s2_pin", 25), s3 = declare_int(*this, "s3_pin", 8);
  const int64_t out = declare_int(*this, "out_pin", 7, "GPIO (BCM) of OUT");
  const int64_t led = declare_int(*this, "led_pin", 12, "GPIO of the LEDs (LED/OE board pin), -1 = none");
  const int64_t scaling = declare_int(*this, "frequency_scaling", 2,
      "% of the full output frequency: 2 (up to ~12 kHz), 20 (~120 kHz) or 100");
  const double sample = declare_number(*this, "sample_duration", 0.1, "s per filter");
  const double settle = declare_number(*this, "settle_time", 0.005, "s after switching the filter");
  const double rate = declare_number(*this, "publish_rate", 2.0,
      "Hz (at most 1 / (4 x (settle_time + sample_duration)))");
  mock_ = declare_bool(*this, "mock_hardware", false);
  rt_priority_ = static_cast<int>(declare_int(*this, "rt_priority", 0,
      "SCHED_FIFO priority of the measuring thread, 0 = normal (edges are timestamped by the kernel)"));
  const std::string chip_name = declare_string(*this, "gpio_chip", "",
      "gpiochip name or path; empty = the Raspberry Pi header chip");
  const bool diagnostics = declare_bool(*this, "diagnostics", true, "publish /diagnostics");
  const double diag_period = declare_number(*this, "diagnostics_period", 1.0, "s");
  stale_timeout_ = declare_number(*this, "stale_timeout", 0.0,
      "s with a dark clear channel before diagnostics say ERROR; 0 = 3 s or 3 rounds");

  bool l0 = false, l1 = false;
  if (!tcs3200::scaling_pins(static_cast<int>(scaling), l0, l1)) {
    throw std::invalid_argument("frequency_scaling must be 2, 20 or 100");
  }
  if (!(sample > 0.0) || !(settle >= 0.0) || !(rate > 0.0) || !(diag_period > 0.0) ||
    !(stale_timeout_ >= 0.0))
  {
    throw std::invalid_argument("sample_duration and publish_rate must be > 0, settle_time and "
            "stale_timeout >= 0");
  }
  sample_ns_ = static_cast<int64_t>(sample * 1e9);
  settle_ns_ = static_cast<int64_t>(settle * 1e9);
  period_ns_ = static_cast<int64_t>(1e9 / rate);
  if (stale_timeout_ == 0.0) {
    stale_timeout_ = std::max(3.0, 3.0 * 4.0 * (sample + settle));
  }

  if (chip) {
    chip_ = std::move(chip);
  } else if (!mock_) {
    try {
      chip_ = open_gpio_chip(chip_name, "xpi tcs3200");
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "TCS3200 GPIO: %s. Not falling back to simulated data; start "
        "with mock_hardware:=true to run without hardware.", e.what());
      throw HardwareUnavailable(e.what());
    }
  }
  if (chip_) {
    try {
      s0_ = chip_->output(static_cast<unsigned>(s0), l0);
      s1_ = chip_->output(static_cast<unsigned>(s1), l1);
      s2_ = chip_->output(static_cast<unsigned>(s2), false);
      s3_ = chip_->output(static_cast<unsigned>(s3), false);
      if (led >= 0) {
        led_ = chip_->output(static_cast<unsigned>(led), true);
      }
      out_ = chip_->edges({static_cast<unsigned>(out)}, Bias::kAsIs, Edge::kRising);
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "TCS3200 pins: %s", e.what());
      throw HardwareUnavailable(e.what());
    }
  } else {
    RCLCPP_WARN(get_logger(), "MOCK mode: publishing simulated frequencies, no GPIO used");
  }
  if (scaling == 100) {
    RCLCPP_WARN(get_logger(), "frequency_scaling 100: up to ~600 kHz, as many interrupts per second; "
      "2 or 20 is enough with timestamped edges");
  }

  color_pub_ = create_publisher<std_msgs::msg::ColorRGBA>("~/color", 10);
  freq_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("~/raw_frequencies", 10);
  if (diagnostics) {
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    diag_time_ = monotonic_ns();
    diag_timer_ = create_wall_timer(std::chrono::duration<double>(diag_period),
        [this] {publish_diagnostics();});
  }
  last_light_ns_ = monotonic_ns();
  thread_ = std::thread(&Tcs3200Node::run, this);
  RCLCPP_INFO(get_logger(), "TCS3200: %ld %% output scaling, %.0f ms per filter",
    static_cast<long>(scaling), sample * 1000.0);
}

Tcs3200Node::~Tcs3200Node()
{
  running_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }
  if (led_) {
    led_->set(false);
  }
}

std::vector<double> Tcs3200Node::measure_round()
{
  std::vector<double> hz;
  if (!out_) {   // mock: a reddish surface, +-3 %
    const double base[4] = {1200, 900, 700, 2600};
    const int64_t t = monotonic_ns();
    sleep_until_ns(t + 4 * (settle_ns_ + sample_ns_));
    for (int i = 0; i < 4; ++i) {
      hz.push_back(base[i] * (1.0 + 0.03 * std::sin(static_cast<double>(t) * 1e-9 + i)));
    }
    return hz;
  }
  for (const auto & f : tcs3200::kFilters) {
    s2_->set(f[0]);
    s3_->set(f[1]);
    sleep_until_ns(monotonic_ns() + settle_ns_);
    hz.push_back(measure_frequency(*out_, sample_ns_).hz);
    if (!running_) {
      break;
    }
  }
  return hz;
}

void Tcs3200Node::publish(const std::vector<double> & hz)
{
  if (hz.size() != 4) {
    return;
  }
  ++rounds_;
  last_clear_ = hz[3];
  if (hz[3] > 0.0) {
    last_light_ns_ = monotonic_ns();
  }
  std_msgs::msg::Int32MultiArray f;
  for (double v : hz) {
    f.data.push_back(static_cast<int32_t>(std::lround(v)));
  }
  freq_pub_->publish(f);
  std_msgs::msg::ColorRGBA c;
  if (hz[3] > 0.0) {
    c.r = static_cast<float>(std::min(1.0, hz[0] / hz[3]));
    c.g = static_cast<float>(std::min(1.0, hz[1] / hz[3]));
    c.b = static_cast<float>(std::min(1.0, hz[2] / hz[3]));
    c.a = 1.0f;
  }
  color_pub_->publish(c);
}

void Tcs3200Node::run()
{
  std::string err;
  if (out_ && !make_realtime(rt_priority_, &err)) {
    RCLCPP_WARN(get_logger(), "measuring thread without real-time priority (%s)", err.c_str());
  }
  int64_t next = monotonic_ns();
  while (running_) {
    try {
      const auto hz = measure_round();
      if (running_) {
        publish(hz);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "TCS3200: %s", e.what());
    }
    next += period_ns_;
    const int64_t now = monotonic_ns();
    if (next < now) {
      next = now;   // measuring takes longer than the period
    }
    while (running_ && monotonic_ns() < next) {
      sleep_until_ns(std::min(next, monotonic_ns() + 50000000));
    }
  }
}

void Tcs3200Node::publish_diagnostics()
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  const int64_t now_ns = monotonic_ns();
  const uint64_t n = rounds_.load();
  const double dt = static_cast<double>(now_ns - diag_time_) * 1e-9;
  const double rate = dt > 0 ? static_cast<double>(n - diag_rounds_) / dt : 0.0;
  diag_rounds_ = n;
  diag_time_ = now_ns;
  const double dark = static_cast<double>(now_ns - last_light_ns_.load()) * 1e-9;
  DiagnosticStatus st;
  st.name = std::string(get_fully_qualified_name()) + ": TCS3200";
  st.hardware_id = st.name;
  if (dark > stale_timeout_) {
    st.level = DiagnosticStatus::ERROR;
    st.message = "no output from the sensor (OUT wiring, power, or complete darkness)";
  } else {
    st.level = DiagnosticStatus::OK;
    st.message = mock_ ? "OK (mock)" : "OK";
  }
  auto kv = [&](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue x;
      x.key = k;
      x.value = v;
      st.values.push_back(x);
    };
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", rate);
  kv("rounds per second", buf);
  std::snprintf(buf, sizeof(buf), "%.0f", last_clear_.load());
  kv("clear channel (Hz)", buf);
  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = now();
  arr.status.push_back(st);
  diag_pub_->publish(arr);
}

}  // namespace xpi_realtime
