// LDROBOT LD19 / LD06 serial protocol and assembling packets into full revolutions.
//
// A packet is 47 bytes: 0x54, 0x2C, speed (deg/s, u16), start angle (0.01 deg, u16),
// 12 x (distance mm u16, intensity u8), end angle (0.01 deg, u16), timestamp (ms, u16),
// CRC-8 (polynomial 0x4D, initial value 0) over the 46 bytes before it. All little endian.
// The lidar turns clockwise seen from above and its angles grow clockwise; a distance of
// 0 means no measurement.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace xpi_realtime
{

namespace ld19
{

constexpr uint8_t kHeader = 0x54;
constexpr uint8_t kVerLen = 0x2C;
constexpr size_t kPointsPerPacket = 12;
constexpr size_t kPacketSize = 47;
constexpr double kMeasureRate = 4500.0;  // points per second

uint8_t crc8(const uint8_t * data, size_t len);

struct Point
{
  uint16_t distance_mm;
  uint8_t intensity;
};

struct Packet
{
  uint16_t speed_dps;
  double start_deg;
  double end_deg;
  uint16_t timestamp_ms;
  std::array<Point, kPointsPerPacket> points;

  // Angle of point i (degrees, clockwise, [0, 360)), interpolated between start and end.
  double angle(size_t i) const;
  // Angular span of the packet in degrees.
  double span() const;
};

// Serialize a packet with its CRC (used by the simulator and the tests).
std::array<uint8_t, kPacketSize> encode(const Packet & p);

// Finds packets in a byte stream: resynchronizes on the header, checks the CRC.
class Parser
{
public:
  using Callback = std::function<void (const Packet &)>;

  void feed(const uint8_t * data, size_t len, const Callback & on_packet);

  uint64_t packets() const {return packets_;}
  uint64_t crc_errors() const {return crc_errors_;}
  uint64_t rejected() const {return rejected_;}  // CRC fine, but impossible angles

private:
  std::vector<uint8_t> buf_;
  uint64_t packets_ = 0;
  uint64_t crc_errors_ = 0;
  uint64_t rejected_ = 0;
};

struct ScanConfig
{
  int num_bins = 450;
  double range_min = 0.02;     // m
  double range_max = 12.0;     // m
  bool counterclockwise = true;  // ROS convention (REP 103): angles grow counterclockwise
  double crop_min_deg = 0.0;   // lidar angles in [crop_min, crop_max] are dropped
  double crop_max_deg = 0.0;   // ... when crop_max > crop_min
};

struct Scan
{
  std::vector<float> ranges;       // num_bins, +inf where nothing was measured (REP 117)
  std::vector<float> intensities;  // num_bins
  double scan_time;                // s, one revolution, from the reported speed
};

// Collects packets into one revolution and bins the points into a fixed number of
// equal angular bins (SLAM toolbox and similar need a constant scan size). When several
// points fall into one bin, the nearest one is kept.
class ScanAssembler
{
public:
  explicit ScanAssembler(const ScanConfig & cfg);

  // Returns true when this packet completed a revolution; the scan is then in `out`.
  bool add(const Packet & p, Scan & out);

  const ScanConfig & config() const {return cfg_;}

private:
  void clear();
  void add_point(double angle_deg, const Point & pt);

  ScanConfig cfg_;
  Scan cur_;
  double last_angle_ = -1.0;
  bool started_ = false;
  double speed_sum_ = 0.0;
  int speed_n_ = 0;
};

}  // namespace ld19
}  // namespace xpi_realtime
