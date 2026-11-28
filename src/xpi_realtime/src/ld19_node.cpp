// LDROBOT LD19 (and LD06) 2D lidar -> sensor_msgs/LaserScan on ~/scan.
//
// Every packet's CRC is checked, point angles come from each packet's start/end angle,
// points are binned into a fixed number of equal bins per revolution (constant scan size,
// as SLAM Toolbox requires), bins without a return are +inf (REP 117) and angles follow
// the ROS convention (counterclockwise) by default. Serial data is read in a blocking
// thread: no polling timer.
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"
#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

namespace
{
speed_t baud_constant(int baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return 0;
  }
}
}  // namespace

Ld19Node::Ld19Node(const rclcpp::NodeOptions & options)
: rclcpp::Node("ld19_node", options)
{
  port_ = declare_string(*this, "port", "/dev/ttyUSB0");
  baudrate_ = static_cast<int>(declare_int(*this, "baudrate", 230400, "LD19/LD06: 230400"));
  frame_id_ = declare_string(*this, "frame_id", "lidar_link");
  ld19::ScanConfig cfg;
  cfg.num_bins = static_cast<int>(declare_int(*this, "num_bins", 450,
      "points per published scan (fixed); 450 = LD19 at 10 Hz"));
  cfg.range_min = declare_number(*this, "range_min", 0.02, "m");
  cfg.range_max = declare_number(*this, "range_max", 12.0, "m");
  cfg.counterclockwise = declare_bool(*this, "counterclockwise", true,
      "true: ROS convention; false: the lidar's own clockwise angles");
  cfg.crop_min_deg = declare_number(*this, "angle_crop_min", 0.0,
      "lidar angles (deg, clockwise) in [min, max] are dropped, e.g. a mount in view");
  cfg.crop_max_deg = declare_number(*this, "angle_crop_max", 0.0, "crop is off when max <= min");
  const bool mock = declare_bool(*this, "mock_hardware", false);
  assembler_ = std::make_unique<ld19::ScanAssembler>(cfg);

  pub_ = create_publisher<sensor_msgs::msg::LaserScan>("~/scan", 10);  // reliable: matches every subscriber

  if (mock) {
    RCLCPP_WARN(get_logger(), "MOCK mode: simulated 4 x 4 m room, no serial port used");
    thread_ = std::thread(&Ld19Node::mock_thread, this);
  } else {
    if (!baud_constant(baudrate_)) {
      throw std::invalid_argument("unsupported baudrate " + std::to_string(baudrate_));
    }
    if (!open_port()) {
      const std::string msg = "cannot open " + port_ + ": " + std::strerror(errno);
      RCLCPP_FATAL(get_logger(), "%s. Not falling back to simulated data; start with "
        "mock_hardware:=true to run without the lidar.", msg.c_str());
      throw HardwareUnavailable(msg);
    }
    thread_ = std::thread(&Ld19Node::serial_thread, this);
  }

  stats_timer_ = create_wall_timer(std::chrono::seconds(10), [this] {
        const uint64_t e = parser_.crc_errors();
        if (e != last_crc_errors_) {
          RCLCPP_WARN(get_logger(), "%lu packets with a bad CRC in the last 10 s (dropped); "
            "check the cable and baudrate", static_cast<unsigned long>(e - last_crc_errors_));
          last_crc_errors_ = e;
        }
      });
  RCLCPP_INFO(get_logger(), "LD19 on %s, %d bins per scan", mock ? "mock" : port_.c_str(), cfg.num_bins);
}

Ld19Node::~Ld19Node()
{
  running_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }
  if (fd_ >= 0) {
    close(fd_);
  }
}

bool Ld19Node::open_port()
{
  fd_ = ::open(port_.c_str(), O_RDONLY | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) {
    return false;
  }
  termios tio{};
  if (tcgetattr(fd_, &tio) != 0) {
    close(fd_);
    fd_ = -1;
    return false;
  }
  cfmakeraw(&tio);
  cfsetispeed(&tio, baud_constant(baudrate_));
  cfsetospeed(&tio, baud_constant(baudrate_));
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    close(fd_);
    fd_ = -1;
    return false;
  }
  tcflush(fd_, TCIFLUSH);
  return true;
}

void Ld19Node::feed(const uint8_t * data, size_t len)
{
  parser_.feed(data, len, [this](const ld19::Packet & p) {
      const rclcpp::Time now = get_clock()->now();
      if (!have_start_) {
        scan_start_ = now;
        have_start_ = true;
      }
      ld19::Scan scan;
      if (!assembler_->add(p, scan)) {
        return;
      }
      const auto & cfg = assembler_->config();
      sensor_msgs::msg::LaserScan msg;
      msg.header.stamp = scan_start_;
      msg.header.frame_id = frame_id_;
      msg.angle_min = 0.0f;
      msg.angle_increment = static_cast<float>(2.0 * M_PI / cfg.num_bins);
      msg.angle_max = msg.angle_min + msg.angle_increment * static_cast<float>(cfg.num_bins - 1);
      msg.time_increment = 0.0f;  // the bins are not time-ordered measurements
      msg.scan_time = static_cast<float>(scan.scan_time);
      msg.range_min = static_cast<float>(cfg.range_min);
      msg.range_max = static_cast<float>(cfg.range_max);
      msg.ranges = std::move(scan.ranges);
      msg.intensities = std::move(scan.intensities);
      pub_->publish(msg);
      scan_start_ = now;
    });
}

void Ld19Node::serial_thread()
{
  uint8_t buf[1024];
  int64_t last_data = monotonic_ns();
  bool warned = false;
  while (running_) {
    if (fd_ < 0) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      if (open_port()) {
        RCLCPP_INFO(get_logger(), "%s reopened", port_.c_str());
      }
      continue;
    }
    pollfd pfd{fd_, POLLIN, 0};
    const int rc = poll(&pfd, 1, 200);
    if (rc > 0 && (pfd.revents & POLLIN)) {
      const ssize_t n = read(fd_, buf, sizeof(buf));
      if (n > 0) {
        feed(buf, static_cast<size_t>(n));
        last_data = monotonic_ns();
        warned = false;
        continue;
      }
    }
    if (rc < 0 || (rc > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)))) {
      RCLCPP_ERROR(get_logger(), "%s: read error (%s), reopening", port_.c_str(), std::strerror(errno));
      close(fd_);
      fd_ = -1;
      continue;
    }
    if (!warned && monotonic_ns() - last_data > 2000000000LL) {
      RCLCPP_WARN(get_logger(), "no data from %s for 2 s: is the lidar powered and TX connected?",
        port_.c_str());
      warned = true;
    }
  }
}

void Ld19Node::mock_thread()
{
  // The lidar in the middle of a 4 x 4 m square room, turning at 10 Hz.
  const double speed = 3600.0;  // deg/s
  const double packet_period = ld19::kPointsPerPacket / ld19::kMeasureRate;
  const double packet_span = speed * (ld19::kPointsPerPacket - 1) / ld19::kMeasureRate;
  double angle = 0.0;
  uint16_t stamp = 0;
  int64_t t = monotonic_ns();
  double due = 0.0;  // packets owed, fractional
  while (running_) {
    t += 20000000;  // 20 ms of data at a time, like a UART FIFO
    sleep_until_ns(t);
    due += 0.020 / packet_period;
    for (; due >= 1.0; due -= 1.0) {
      ld19::Packet p{};
      p.speed_dps = static_cast<uint16_t>(speed);
      p.start_deg = angle;
      p.end_deg = std::fmod(angle + packet_span, 360.0);
      p.timestamp_ms = stamp;
      for (size_t i = 0; i < ld19::kPointsPerPacket; ++i) {
        const double a = (angle + packet_span * i / (ld19::kPointsPerPacket - 1)) * M_PI / 180.0;
        const double d = 2.0 / std::max(std::abs(std::cos(a)), std::abs(std::sin(a)));
        p.points[i] = {static_cast<uint16_t>(d * 1000.0), 200};
      }
      const auto bytes = ld19::encode(p);
      feed(bytes.data(), bytes.size());
      angle = std::fmod(angle + speed * packet_period, 360.0);
      stamp = static_cast<uint16_t>(stamp + 3);
    }
  }
}

}  // namespace xpi_realtime
