#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "xpi_realtime/ld19_protocol.hpp"

using namespace xpi_realtime::ld19;

namespace
{
// Example packet from the LDROBOT LD06/LD19 development manual.
const std::vector<uint8_t> kManualPacket = {
  0x54, 0x2C, 0x68, 0x08, 0xAB, 0x7E, 0xE0, 0x00, 0xE4, 0xDC, 0x00, 0xE2, 0xD9, 0x00, 0xE5,
  0xD5, 0x00, 0xE3, 0xD3, 0x00, 0xE4, 0xD0, 0x00, 0xE9, 0xCD, 0x00, 0xE4, 0xCA, 0x00, 0xE2,
  0xC7, 0x00, 0xE9, 0xC5, 0x00, 0xE5, 0xC2, 0x00, 0xE5, 0xC0, 0x00, 0xE5, 0xBE, 0x82, 0x3A,
  0x1A, 0x50};

Packet make_packet(double start, double span, uint16_t dist_mm, uint16_t speed = 3600)
{
  Packet p{};
  p.speed_dps = speed;
  p.start_deg = start;
  p.end_deg = std::fmod(start + span, 360.0);
  for (auto & pt : p.points) {
    pt = {dist_mm, 100};
  }
  return p;
}

std::vector<Packet> parse(const std::vector<uint8_t> & bytes, Parser & parser)
{
  std::vector<Packet> out;
  parser.feed(bytes.data(), bytes.size(), [&](const Packet & p) {out.push_back(p);});
  return out;
}

// Feed whole revolutions at 10 Hz (3600 deg/s): 37.5 packets each.
std::vector<Scan> revolutions(ScanAssembler & as, int n, uint16_t dist_mm)
{
  std::vector<Scan> scans;
  const double span = 3600.0 * 11 / kMeasureRate;
  const double step = 3600.0 * 12 / kMeasureRate;
  double a = 0.0;
  for (int k = 0; k < n * 38 + 2; ++k) {
    Scan s;
    if (as.add(make_packet(a, span, dist_mm), s)) {
      scans.push_back(s);
    }
    a = std::fmod(a + step, 360.0);
  }
  return scans;
}
}  // namespace

TEST(Ld19, CrcOfManualPacket)
{
  EXPECT_EQ(crc8(kManualPacket.data(), 46), 0x50);
}

TEST(Ld19, DecodesManualPacket)
{
  Parser parser;
  const auto pkts = parse(kManualPacket, parser);
  ASSERT_EQ(pkts.size(), 1u);
  EXPECT_EQ(pkts[0].speed_dps, 2152);
  EXPECT_NEAR(pkts[0].start_deg, 324.27, 1e-9);
  EXPECT_NEAR(pkts[0].end_deg, 334.70, 1e-9);
  EXPECT_EQ(pkts[0].points[0].distance_mm, 224);
  EXPECT_EQ(pkts[0].points[0].intensity, 0xE4);
  EXPECT_NEAR(pkts[0].angle(11), 334.70, 1e-9);
}

TEST(Ld19, ResyncAfterGarbageAndDropsBadCrc)
{
  std::vector<uint8_t> bytes = {0x00, 0x54, 0x2C, 0x13, 0x54};  // noise, a false header
  auto bad = kManualPacket;
  bad[10] ^= 0xFF;  // corrupted in transit
  bytes.insert(bytes.end(), bad.begin(), bad.end());
  bytes.insert(bytes.end(), kManualPacket.begin(), kManualPacket.end());
  Parser parser;
  const auto pkts = parse(bytes, parser);
  EXPECT_EQ(pkts.size(), 1u);
  EXPECT_GE(parser.crc_errors(), 1u);
}

TEST(Ld19, PacketSplitAcrossReads)
{
  Parser parser;
  int n = 0;
  for (uint8_t b : kManualPacket) {
    parser.feed(&b, 1, [&](const Packet &) {++n;});
  }
  EXPECT_EQ(n, 1);
}

TEST(Ld19, RoundTrip)
{
  const Packet p = make_packet(359.5, 9.0, 1234);
  const auto bytes = encode(p);
  Parser parser;
  const auto pkts = parse(std::vector<uint8_t>(bytes.begin(), bytes.end()), parser);
  ASSERT_EQ(pkts.size(), 1u);
  EXPECT_NEAR(pkts[0].start_deg, 359.5, 1e-9);
  EXPECT_NEAR(pkts[0].end_deg, 8.5, 1e-9);
  EXPECT_NEAR(pkts[0].span(), 9.0, 1e-9);
  EXPECT_NEAR(pkts[0].angle(11), 8.5, 1e-9);  // wraps through 0
}

TEST(Ld19, RejectsImpossibleSpan)
{
  const auto bytes = encode(make_packet(10.0, 120.0, 1000));  // 12 points over 120 deg at 10 Hz
  Parser parser;
  EXPECT_TRUE(parse(std::vector<uint8_t>(bytes.begin(), bytes.end()), parser).empty());
  EXPECT_EQ(parser.rejected(), 1u);
}

TEST(Ld19, FixedSizeScans)
{
  ScanConfig cfg;
  cfg.num_bins = 450;
  ScanAssembler as(cfg);
  const auto scans = revolutions(as, 3, 1500);
  ASSERT_GE(scans.size(), 2u);  // the first, partial revolution is dropped
  for (const auto & s : scans) {
    EXPECT_EQ(s.ranges.size(), 450u);
    EXPECT_EQ(s.intensities.size(), 450u);
    EXPECT_NEAR(s.scan_time, 0.1, 1e-6);
    int filled = 0;
    for (float r : s.ranges) {
      filled += std::isfinite(r);
    }
    EXPECT_GE(filled, 440);  // 4500 points per revolution fill nearly every bin
  }
  EXPECT_FLOAT_EQ(scans[0].ranges[100], 1.5f);
}

TEST(Ld19, ZeroDistanceIsNoReturn)
{
  ScanAssembler as(ScanConfig{});
  for (const auto & s : revolutions(as, 2, 0)) {
    for (float r : s.ranges) {
      EXPECT_TRUE(std::isinf(r) && r > 0);
    }
  }
}

TEST(Ld19, OutOfRangeIsNoReturn)
{
  ScanConfig cfg;
  cfg.range_max = 1.0;
  ScanAssembler as(cfg);
  for (const auto & s : revolutions(as, 2, 1500)) {
    EXPECT_TRUE(std::isinf(s.ranges[10]));
  }
}

TEST(Ld19, CounterclockwiseMirrorsAngles)
{
  // One obstacle at lidar angle 90 deg (clockwise) is at ROS angle 270 deg.
  for (bool ccw : {true, false}) {
    ScanConfig cfg;
    cfg.num_bins = 360;
    cfg.counterclockwise = ccw;
    ScanAssembler as(cfg);
    Scan out;
    bool done = false;
    const double step = 3600.0 * 12 / kMeasureRate;
    for (int k = 0; k < 38 * 3 && !done; ++k) {
      const double a = std::fmod(k * step, 360.0);
      Packet p = make_packet(a, 3600.0 * 11 / kMeasureRate, 0);
      for (size_t i = 0; i < kPointsPerPacket; ++i) {
        if (std::abs(p.angle(i) - 90.0) < 0.5) {
          p.points[i].distance_mm = 800;
        }
      }
      done = as.add(p, out) && k > 38;
    }
    ASSERT_TRUE(done);
    const int expect = ccw ? 270 : 90;
    EXPECT_TRUE(std::isfinite(out.ranges[expect]) || std::isfinite(out.ranges[expect - 1])) << ccw;
    EXPECT_TRUE(std::isinf(out.ranges[ccw ? 90 : 270])) << ccw;
  }
}

TEST(Ld19, CropDropsAngles)
{
  ScanConfig cfg;
  cfg.num_bins = 360;
  cfg.counterclockwise = false;
  cfg.crop_min_deg = 90.0;
  cfg.crop_max_deg = 180.0;
  ScanAssembler as(cfg);
  const auto scans = revolutions(as, 2, 1000);
  ASSERT_FALSE(scans.empty());
  EXPECT_TRUE(std::isinf(scans[0].ranges[135]));
  EXPECT_TRUE(std::isfinite(scans[0].ranges[45]));
}

TEST(Ld19, NearestPointWinsInABin)
{
  ScanConfig cfg;
  cfg.num_bins = 1;
  ScanAssembler as(cfg);
  Scan out;
  const double step = 3600.0 * 12 / kMeasureRate;
  bool done = false;
  for (int k = 0; k < 38 * 4; ++k) {
    Packet p = make_packet(std::fmod(k * step, 360.0), 3600.0 * 11 / kMeasureRate, 3000);
    if (k == 50) {  // in the second revolution
      p.points[3].distance_mm = 700;
    }
    if (as.add(p, out) && k > 50) {
      done = true;
      break;
    }
  }
  ASSERT_TRUE(done);
  EXPECT_FLOAT_EQ(out.ranges[0], 0.7f);
}
