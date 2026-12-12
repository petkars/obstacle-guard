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

// UT-02: NaN/Inf points are counted as invalid and never reach clustering.
TEST(Detector, UT02_InvalidPointsCountedAndDropped) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const Detector det{DetectorConfig{}};
  const auto r = det.process({{nan, 0, 0}, {0, inf, 0}, {1.F, 0.F, 0.F}});
  EXPECT_EQ(r.input_points, 3U);
  EXPECT_EQ(r.invalid_points, 2U);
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

// TODO(shubham) UT-16: ramp / slope scenario (ground tilted 10 deg). Write the
// test first, watch it pass or fail, and log the result in the test plan.
