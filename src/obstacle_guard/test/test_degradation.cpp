#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "obstacle_guard/degradation.hpp"

using obstacle_guard::degrade;
using obstacle_guard::DegradationConfig;
using obstacle_guard::Point3;

namespace {
std::vector<Point3> ring(std::size_t n = 3600, float r = 5.F) {
  std::vector<Point3> pts;
  for (std::size_t i = 0; i < n; ++i) {
    const float a = static_cast<float>(i) / static_cast<float>(n) * 2.F * static_cast<float>(M_PI);
    pts.push_back({r * std::cos(a), r * std::sin(a), 0.F});
  }
  return pts;
}
}  // namespace

TEST(Degradation, DG01_IdentityWhenDisabled) {
  const auto in = ring();
  const auto out = degrade(in, DegradationConfig{});
  ASSERT_EQ(out.size(), in.size());
  for (std::size_t i = 0; i < in.size(); ++i) {
    EXPECT_FLOAT_EQ(out[i].x, in[i].x);
  }
}

TEST(Degradation, DG02_DropoutRateApproximatelyHonoured) {
  DegradationConfig c;
  c.dropout_prob = 0.5F;
  const auto out = degrade(ring(10000), c);
  EXPECT_NEAR(static_cast<double>(out.size()) / 10000.0, 0.5, 0.03);
}

TEST(Degradation, DG03_BlindSectorRemovesOnlyThatSector) {
  DegradationConfig c;
  c.blind_sector_start_deg = -10.F;
  c.blind_sector_end_deg = 10.F;
  const auto out = degrade(ring(3600), c);
  for (const auto& p : out) {
    const float az = std::atan2(p.y, p.x) * 180.F / static_cast<float>(M_PI);
    EXPECT_FALSE(az >= -10.F && az <= 10.F);
  }
  EXPECT_NEAR(static_cast<double>(out.size()), 3600.0 * 340.0 / 360.0, 5.0);
}

TEST(Degradation, DG04_SectorWrapsThrough180) {
  DegradationConfig c;
  c.blind_sector_start_deg = 170.F;
  c.blind_sector_end_deg = -170.F;
  const auto out = degrade(ring(3600), c);
  EXPECT_NEAR(static_cast<double>(out.size()), 3600.0 * 340.0 / 360.0, 5.0);
}

TEST(Degradation, DG05_ClutterAddsNearRangePoints) {
  DegradationConfig c;
  c.clutter_points = 50;
  c.clutter_max_range = 1.5F;
  const auto out = degrade({}, c);
  ASSERT_EQ(out.size(), 50U);
  for (const auto& p : out) {
    EXPECT_LE(std::hypot(p.x, p.y), 1.5F + 1e-4F);
    EXPECT_GE(p.x, 0.F);  // in front of the sensor
  }
}

TEST(Degradation, DG06_MaxRangeCuts) {
  DegradationConfig c;
  c.max_range = 4.F;
  EXPECT_TRUE(degrade(ring(100, 5.F), c).empty());
  EXPECT_EQ(degrade(ring(100, 3.F), c).size(), 100U);
}

TEST(Degradation, DG07_NanInjection) {
  DegradationConfig c;
  c.nan_prob = 1.F;
  for (const auto& p : degrade(ring(100), c)) EXPECT_TRUE(std::isnan(p.x));
}

TEST(Degradation, DG08_SeededAndReproducible) {
  DegradationConfig c;
  c.noise_stddev = 0.05F;
  c.dropout_prob = 0.3F;
  c.clutter_points = 10;
  const auto a = degrade(ring(), c);
  const auto b = degrade(ring(), c);
  ASSERT_EQ(a.size(), b.size());
  for (std::size_t i = 0; i < a.size(); ++i) EXPECT_EQ(a[i].x, b[i].x);
  c.seed = 8;
  EXPECT_NE(degrade(ring(), c).size() + 0, 0U);
}

TEST(Degradation, DG09_NoiseHasRoughlyRequestedSpread) {
  DegradationConfig c;
  c.noise_stddev = 0.1F;
  std::vector<Point3> zeros(20000, Point3{1.F, 0.F, 0.F});
  const auto out = degrade(zeros, c);
  double sum = 0, sq = 0;
  for (const auto& p : out) {
    sum += p.z;
    sq += static_cast<double>(p.z) * p.z;
  }
  const double n = static_cast<double>(out.size());
  const double sd = std::sqrt(sq / n - (sum / n) * (sum / n));
  EXPECT_NEAR(sd, 0.1, 0.01);
}

TEST(Degradation, DG10_InvalidInputPassesThrough) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const auto out = degrade({{nan, nan, nan}}, DegradationConfig{});
  ASSERT_EQ(out.size(), 1U);
  EXPECT_TRUE(std::isnan(out[0].x));
}
