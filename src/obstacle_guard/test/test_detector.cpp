// Unit tests for the detector. Test IDs (UT-xx) map to docs/TEST_PLAN.md.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "obstacle_guard/detector.hpp"

using obstacle_guard::Detector;
using obstacle_guard::DetectorConfig;
using obstacle_guard::Point3;

namespace {

std::vector<Point3> flatGround(float z = -1.F, float x_max = 6.F, float y_half = 3.F,
                               float step = 0.1F) {
  std::vector<Point3> pts;
  for (float x = 0.F; x <= x_max; x += step) {
    for (float y = -y_half; y <= y_half; y += step) {
      pts.push_back({x, y, z});
    }
  }
  return pts;
}

// Dense vertical "pole" of points: an obstacle that is clearly not ground.
std::vector<Point3> pole(float x, float y, float z0 = -1.F, float z1 = 0.F) {
  std::vector<Point3> pts;
  for (float z = z0; z <= z1; z += 0.05F) {
    for (float dx = 0.F; dx <= 0.2F; dx += 0.05F) {
      pts.push_back({x + dx, y, z});
      pts.push_back({x + dx, y + 0.2F, z});
    }
  }
  return pts;
}

std::vector<Point3> concat(std::vector<Point3> a, const std::vector<Point3>& b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

}  // namespace

// UT-01: empty input is handled, nothing detected, no stop.
TEST(Detector, UT01_EmptyCloud) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process({});
  EXPECT_EQ(r.input_points, 0U);
  EXPECT_TRUE(r.clusters.empty());
  EXPECT_FALSE(r.obstacle_in_field);
  EXPECT_TRUE(std::isinf(r.nearest_distance));
}

// UT-02: NaN points are invalid (failed measurement); Inf points are "no
// return" (beam hit nothing in range). Both are dropped before clustering, but
// only NaN counts towards the FAULT_DEGRADED rule. Changed for ISSUE-8: Gazebo
// (and many drivers) mark sky-pointing beams as -inf, which used to look like
// a 56 % broken sensor.
TEST(Detector, UT02_InvalidPointsCountedAndDropped) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const Detector det{DetectorConfig{}};
  const auto r = det.process({{nan, 0, 0}, {0, inf, 0}, {-inf, -inf, -inf}, {1.F, 0.F, 0.F}});
  EXPECT_EQ(r.input_points, 4U);
  EXPECT_EQ(r.invalid_points, 1U);
  EXPECT_EQ(r.no_return_points, 2U);
  EXPECT_EQ(r.valid_points, 1U);
}

// UT-03: points outside the region of interest are ignored.
TEST(Detector, UT03_RoiFilter) {
  DetectorConfig cfg;
  cfg.roi_max_x = 5.F;
  const Detector det{cfg};
  std::size_t invalid = 0;
  const auto kept = det.filterValid({{-1.F, 0, 0}, {2.F, 0, 0}, {6.F, 0, 0}, {2.F, 0, 5.F}}, &invalid);
  ASSERT_EQ(kept.size(), 1U);
  EXPECT_FLOAT_EQ(kept[0].x, 2.F);
  EXPECT_EQ(invalid, 0U);
}

// UT-04: voxel downsampling merges points in one voxel into their centroid.
TEST(Detector, UT04_VoxelCentroid) {
  DetectorConfig cfg;
  cfg.voxel_size = 1.F;
  const Detector det{cfg};
  const auto out = det.voxelDownsample({{0.1F, 0.1F, 0.1F}, {0.3F, 0.3F, 0.3F}, {5.5F, 0, 0}});
  ASSERT_EQ(out.size(), 2U);
  EXPECT_NEAR(out[0].x, 0.2F, 1e-6);
  EXPECT_NEAR(out[1].x, 5.5F, 1e-6);
}

// UT-05: voxel size <= 0 disables downsampling.
TEST(Detector, UT05_VoxelDisabled) {
  DetectorConfig cfg;
  cfg.voxel_size = 0.F;
  const Detector det{cfg};
  EXPECT_EQ(det.voxelDownsample({{0, 0, 0}, {0, 0, 0}}).size(), 2U);
}

// UT-06: a flat ground plane is removed completely; no false obstacle.
TEST(Detector, UT06_FlatGroundRemoved) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process(flatGround());
  EXPECT_GT(r.ground_points, 0U);
  EXPECT_TRUE(r.clusters.empty());
  EXPECT_FALSE(r.obstacle_in_field);
}

// UT-07: a vertical wall is NOT mistaken for ground (tilt limit).
TEST(Detector, UT07_WallIsNotGround) {
  std::vector<Point3> wall;
  for (float y = -1.F; y <= 1.F; y += 0.05F) {
    for (float z = -1.F; z <= 1.F; z += 0.05F) {
      wall.push_back({2.F, y, z});
    }
  }
  const Detector det{DetectorConfig{}};
  std::size_t ground = 0;
  const auto rest = det.removeGround(wall, &ground);
  EXPECT_EQ(ground, 0U);
  EXPECT_EQ(rest.size(), wall.size());
}

// UT-08: obstacle inside the protective field triggers obstacle_in_field.
TEST(Detector, UT08_ObstacleInField) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process(concat(flatGround(), pole(2.F, -0.1F)));
  ASSERT_EQ(r.clusters.size(), 1U);
  EXPECT_TRUE(r.obstacle_in_field);
  EXPECT_NEAR(r.nearest_distance, 2.F, 0.1F);
}

// UT-09: obstacle beside the field (|y| > half width) does not trigger a stop.
TEST(Detector, UT09_ObstacleOutsideFieldLaterally) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process(concat(flatGround(), pole(2.F, 1.5F)));
  ASSERT_EQ(r.clusters.size(), 1U);
  EXPECT_FALSE(r.obstacle_in_field);
}

// UT-10: obstacle beyond field length does not trigger a stop.
TEST(Detector, UT10_ObstacleBeyondField) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process(concat(flatGround(), pole(4.5F, -0.1F)));
  ASSERT_EQ(r.clusters.size(), 1U);
  EXPECT_FALSE(r.obstacle_in_field);
  EXPECT_NEAR(r.nearest_distance, 4.5F, 0.1F);
}

// UT-11: field boundary is inclusive (x == length, |y| == half width).
TEST(Detector, UT11_FieldBoundaryInclusive) {
  DetectorConfig cfg;
  const Detector det{cfg};
  EXPECT_TRUE(det.inProtectiveField({cfg.protective_field_length, 0.F, 0.F}));
  EXPECT_TRUE(det.inProtectiveField({1.F, cfg.protective_field_half_width, 0.F}));
  EXPECT_FALSE(det.inProtectiveField({cfg.protective_field_length + 0.01F, 0.F, 0.F}));
  EXPECT_FALSE(det.inProtectiveField({-0.01F, 0.F, 0.F}));
}

// UT-12: clusters smaller than min_cluster_points are dropped (single stray
// return does not cause a phantom stop). This is a SAFETY TRADE-OFF:
// an object seen by < min points is invisible. See TEST_PLAN H1/H3.
TEST(Detector, UT12_SmallClusterIgnored) {
  DetectorConfig cfg;
  cfg.min_cluster_points = 5;
  const Detector det{cfg};
  const auto r = det.process(concat(flatGround(), {{1.5F, 0.F, -0.5F}}));
  EXPECT_TRUE(r.clusters.empty());
  EXPECT_FALSE(r.obstacle_in_field);
}

// UT-13: two well-separated obstacles give two clusters; nearest is the closer.
TEST(Detector, UT13_TwoClusters) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process(concat(concat(flatGround(), pole(2.F, 1.5F)), pole(4.F, -1.5F)));
  EXPECT_EQ(r.clusters.size(), 2U);
  EXPECT_NEAR(r.nearest_distance, std::hypot(2.F, 1.5F), 0.1F);
}

// UT-14: determinism. Same input twice => identical output.
TEST(Detector, UT14_Deterministic) {
  const Detector det{DetectorConfig{}};
  const auto cloud = concat(flatGround(), pole(2.F, -0.1F));
  const auto a = det.process(cloud);
  const auto b = det.process(cloud);
  ASSERT_EQ(a.clusters.size(), b.clusters.size());
  EXPECT_EQ(a.ground_points, b.ground_points);
  EXPECT_EQ(a.nearest_distance, b.nearest_distance);
}

// UT-15: fewer than 3 points: ground removal is skipped safely.
TEST(Detector, UT15_TooFewPointsForRansac) {
  const Detector det{DetectorConfig{}};
  std::size_t ground = 99;
  const auto rest = det.removeGround({{1, 0, 0}, {2, 0, 0}}, &ground);
  EXPECT_EQ(rest.size(), 2U);
  EXPECT_EQ(ground, 0U);
}

// Ground tilted by `deg` about the y axis (rising ahead), starting at x0.
std::vector<Point3> rampAhead(float x0, float deg, float x_max = 6.F, float y_half = 3.F) {
  std::vector<Point3> pts;
  const float slope = std::tan(deg * static_cast<float>(M_PI) / 180.F);
  for (float x = 0.F; x <= x_max; x += 0.1F) {
    const float z = -1.F + (x > x0 ? (x - x0) * slope : 0.F);
    for (float y = -y_half; y <= y_half; y += 0.1F) pts.push_back({x, y, z});
  }
  return pts;
}

// UT-16: the robot standing on a uniform 10 deg slope. One plane still fits
// (tilt limit is 15 deg), so the clear path must not stop the robot.
TEST(Detector, UT16_UniformSlopeIsGround) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process(rampAhead(0.F, 10.F));
  EXPECT_FALSE(r.obstacle_in_field);
}

// ISSUE-7 (availability): flat ground, then a 10 deg ramp starting 2 m ahead.
// A single global RANSAC plane fits the flat part; ramp points inside the
// field rise above the 8 cm band and look like an obstacle. Expected after a
// fix (local ground model): no obstacle on a clear ramp.
TEST(Detector, DISABLED_KnownIssue_RampAheadFalseStop) {
  const Detector det{DetectorConfig{}};
  const auto r = det.process(rampAhead(2.F, 10.F));
  EXPECT_FALSE(r.obstacle_in_field);
}

// ---- Coverage check (ISSUE-1 / ISSUE-4 fix) --------------------------------

// UT-27: a clear, fully visible field has no blocked sectors.
TEST(Detector, UT27_ClearFieldFullyCovered) {
  const Detector det{DetectorConfig{}};
  EXPECT_EQ(det.process(flatGround()).blocked_sectors, 0U);
}

// UT-28: removing every return in a +-10 deg wedge blocks the bins it covers.
TEST(Detector, UT28_BlindWedgeIsBlocked) {
  std::vector<Point3> pts;
  for (const auto& p : flatGround()) {
    if (std::abs(std::atan2(p.y, p.x)) > 10.F * static_cast<float>(M_PI) / 180.F) pts.push_back(p);
  }
  const Detector det{DetectorConfig{}};
  EXPECT_EQ(det.process(pts).blocked_sectors, 4U);  // 4 bins of 5 deg in -10..+10
}

// UT-29: range shorter than the field (fog) blocks the forward bins.
TEST(Detector, UT29_ShortRangeIsBlocked) {
  std::vector<Point3> pts;
  for (const auto& p : flatGround()) {
    if (std::hypot(p.x, p.y) < 2.F) pts.push_back(p);
  }
  const Detector det{DetectorConfig{}};
  EXPECT_GT(det.process(pts).blocked_sectors, 0U);
}

// UT-30: an obstacle in the field hides what is behind it; its bins are exempt,
// so the state stays OBSTACLE rather than a coverage fault.
TEST(Detector, UT30_ObstacleShadowIsNotBlockage) {
  std::vector<Point3> pts;
  for (const auto& p : flatGround()) {
    if (!(p.x > 2.F && std::abs(p.y) < 0.4F)) pts.push_back(p);  // shadow behind the pole
  }
  const Detector det{DetectorConfig{}};
  const auto r = det.process(concat(pts, pole(2.F, -0.1F)));
  EXPECT_TRUE(r.obstacle_in_field);
  EXPECT_EQ(r.blocked_sectors, 0U);
}

// UT-31: where a ray leaves the field: straight ahead at the field length, at
// 90 deg at the half width, in between at whichever side it crosses first.
TEST(Detector, UT31_FieldExitDistance) {
  const Detector det{DetectorConfig{}};
  EXPECT_NEAR(det.fieldExitDistance(0.F), 3.0F, 1e-4F);
  EXPECT_NEAR(det.fieldExitDistance(90.F), 0.8F, 1e-4F);
  EXPECT_NEAR(det.fieldExitDistance(-45.F), 0.8F / std::sin(static_cast<float>(M_PI) / 4.F), 1e-4F);
  EXPECT_NEAR(det.fieldExitDistance(10.F), 3.0F / std::cos(10.F * static_cast<float>(M_PI) / 180.F),
              1e-4F);
}

// UT-32: a sensor that returns nothing at all (every beam Inf, e.g. fully
// covered) is blocked everywhere, not "clear".
TEST(Detector, UT32_NoReturnsAtAllIsBlocked) {
  const float inf = std::numeric_limits<float>::infinity();
  const Detector det{DetectorConfig{}};
  const auto r = det.process(std::vector<Point3>(500, Point3{inf, inf, inf}));
  EXPECT_EQ(r.invalid_points, 0U);
  EXPECT_EQ(r.blocked_sectors, 36U);
  EXPECT_FALSE(r.obstacle_in_field);
}

// UT-33: the check can be switched off (coverage_bin_deg <= 0), and points
// behind the sensor are ignored by it.
TEST(Detector, UT33_CoverageDisabledAndRearPointsIgnored) {
  DetectorConfig cfg;
  cfg.coverage_bin_deg = 0.F;
  EXPECT_EQ(Detector{cfg}.process({}).blocked_sectors, 0U);
  const Detector det{DetectorConfig{}};
  EXPECT_EQ(det.blockedSectors({{-1.F, 0.F, -1.F}}, {}), 36U);
}
