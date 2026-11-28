#include "xpi_realtime/ld19_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace xpi_realtime
{
namespace ld19
{

namespace
{
constexpr std::array<uint8_t, 256> make_crc_table()
{
  std::array<uint8_t, 256> t{};
  for (int i = 0; i < 256; ++i) {
    uint8_t c = static_cast<uint8_t>(i);
    for (int b = 0; b < 8; ++b) {
      c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x4D) : static_cast<uint8_t>(c << 1);
    }
    t[i] = c;
  }
  return t;
}
constexpr auto kCrcTable = make_crc_table();

uint16_t u16(const uint8_t * p) {return static_cast<uint16_t>(p[0] | (p[1] << 8));}
void put16(uint8_t * p, uint16_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>(v >> 8);
}

Packet decode(const uint8_t * b)
{
  Packet p{};
  p.speed_dps = u16(b + 2);
  p.start_deg = u16(b + 4) / 100.0;
  for (size_t i = 0; i < kPointsPerPacket; ++i) {
    p.points[i].distance_mm = u16(b + 6 + 3 * i);
    p.points[i].intensity = b[8 + 3 * i];
  }
  p.end_deg = u16(b + 42) / 100.0;
  p.timestamp_ms = u16(b + 44);
  return p;
}
}  // namespace

uint8_t crc8(const uint8_t * data, size_t len)
{
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc = kCrcTable[crc ^ data[i]];
  }
  return crc;
}

double Packet::span() const
{
  return std::fmod(end_deg - start_deg + 360.0, 360.0);
}

double Packet::angle(size_t i) const
{
  const double a = start_deg + span() * static_cast<double>(i) / (kPointsPerPacket - 1);
  return std::fmod(a, 360.0);
}

std::array<uint8_t, kPacketSize> encode(const Packet & p)
{
  std::array<uint8_t, kPacketSize> b{};
  b[0] = kHeader;
  b[1] = kVerLen;
  put16(&b[2], p.speed_dps);
  put16(&b[4], static_cast<uint16_t>(std::lround(p.start_deg * 100.0) % 36000));
  for (size_t i = 0; i < kPointsPerPacket; ++i) {
    put16(&b[6 + 3 * i], p.points[i].distance_mm);
    b[8 + 3 * i] = p.points[i].intensity;
  }
  put16(&b[42], static_cast<uint16_t>(std::lround(p.end_deg * 100.0) % 36000));
  put16(&b[44], p.timestamp_ms);
  b[46] = crc8(b.data(), kPacketSize - 1);
  return b;
}

void Parser::feed(const uint8_t * data, size_t len, const Callback & on_packet)
{
  buf_.insert(buf_.end(), data, data + len);
  size_t pos = 0;
  while (buf_.size() - pos >= kPacketSize) {
    if (buf_[pos] != kHeader || buf_[pos + 1] != kVerLen) {
      ++pos;  // resynchronize one byte at a time
      continue;
    }
    const uint8_t * b = &buf_[pos];
    if (crc8(b, kPacketSize - 1) != b[kPacketSize - 1]) {
      ++crc_errors_;
      ++pos;  // a false header inside data, or a corrupted packet
      continue;
    }
    Packet p = decode(b);
    pos += kPacketSize;
    // A packet covers 12 points at about kMeasureRate: its span cannot be much larger
    // than the reported speed allows. The margin is generous (the example packet in the
    // vendor manual spans 2x the nominal value); this only drops garbage angles.
    const double max_span = p.speed_dps * kPointsPerPacket / kMeasureRate * 2.5;
    if (p.speed_dps == 0 || p.span() > max_span) {
      ++rejected_;
      continue;
    }
    ++packets_;
    on_packet(p);
  }
  buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos));
}

ScanAssembler::ScanAssembler(const ScanConfig & cfg)
: cfg_(cfg)
{
  if (cfg_.num_bins < 1) {
    throw std::invalid_argument("num_bins must be >= 1");
  }
  clear();
}

void ScanAssembler::clear()
{
  cur_.ranges.assign(cfg_.num_bins, std::numeric_limits<float>::infinity());
  cur_.intensities.assign(cfg_.num_bins, 0.0f);
  cur_.scan_time = 0.0;
  speed_sum_ = 0.0;
  speed_n_ = 0;
}

void ScanAssembler::add_point(double angle_deg, const Point & pt)
{
  if (cfg_.crop_max_deg > cfg_.crop_min_deg &&
    angle_deg >= cfg_.crop_min_deg && angle_deg <= cfg_.crop_max_deg)
  {
    return;
  }
  if (pt.distance_mm == 0) {
    return;  // no measurement: the bin stays +inf
  }
  const double range = pt.distance_mm / 1000.0;
  if (range < cfg_.range_min || range > cfg_.range_max) {
    return;
  }
  double a = cfg_.counterclockwise ? 360.0 - angle_deg : angle_deg;
  a = std::fmod(a + 360.0, 360.0);
  int bin = static_cast<int>(a / 360.0 * cfg_.num_bins);
  bin = std::clamp(bin, 0, cfg_.num_bins - 1);
  if (range < cur_.ranges[bin]) {
    cur_.ranges[bin] = static_cast<float>(range);
    cur_.intensities[bin] = static_cast<float>(pt.intensity);
  }
}

bool ScanAssembler::add(const Packet & p, Scan & out)
{
  bool complete = false;
  for (size_t i = 0; i < kPointsPerPacket; ++i) {
    const double a = p.angle(i);
    if (last_angle_ >= 0.0 && a < last_angle_ - 180.0) {  // passed 0 degrees
      if (started_) {
        cur_.scan_time = speed_n_ > 0 ? 360.0 / (speed_sum_ / speed_n_) : 0.0;
        out = cur_;
        complete = true;
      }
      started_ = true;  // the first, partial revolution is dropped
      clear();
    }
    last_angle_ = a;
    add_point(a, p.points[i]);
  }
  speed_sum_ += p.speed_dps;
  ++speed_n_;
  return complete;
}

}  // namespace ld19
}  // namespace xpi_realtime
