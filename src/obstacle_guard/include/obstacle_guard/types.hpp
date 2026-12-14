// Core data types for obstacle_guard. No ROS dependency, so the core can be
// unit-tested, coverage-measured and regression-tested without a ROS install.
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace obstacle_guard {

struct Point3 {
  float x{0.F};
  float y{0.F};
  float z{0.F};
};

struct Cluster {
  Point3 centroid;
  Point3 min;
  Point3 max;
  std::size_t num_points{0};
  // Closest horizontal (xy) distance from the sensor origin to any point.
  float nearest_xy{std::numeric_limits<float>::infinity()};
};

struct DetectorConfig {
  // Region of interest in the sensor frame (metres). x forward, z up.
  float roi_min_x{0.0F};
  float roi_max_x{20.0F};
  float roi_min_y{-10.0F};
  float roi_max_y{10.0F};
  float roi_min_z{-2.0F};
  float roi_max_z{3.0F};

  // Voxel downsampling edge length (metres). <= 0 disables downsampling.
  float voxel_size{0.1F};

  // RANSAC ground plane.
  float ground_dist_threshold{0.08F};
  int ransac_iterations{100};
  float ground_max_tilt_deg{15.0F};
  std::uint32_t ransac_seed{42U};

  // Grid-based clustering: cell edge length and minimum cluster size.
  float cluster_tolerance{0.3F};
  std::size_t min_cluster_points{5};

  // Protective field: rectangle in front of the robot, sensor frame.
  float protective_field_length{3.0F};
  float protective_field_half_width{0.8F};

  // Coverage check (ISSUE-1, ISSUE-4): the front half-plane (azimuth -90..+90
  // deg) is split into bins of this width. In every bin the sensor must return
  // at least coverage_min_returns points, and the farthest one must lie beyond
  // the protective field along that bin's direction; otherwise the guard cannot
  // see its whole field and the bin counts as blocked. A bin that contains an
  // obstacle point inside the field is exempt (that obstacle already stops the
  // robot and legitimately hides what is behind it). <= 0 disables the check.
  float coverage_bin_deg{5.0F};
  std::size_t coverage_min_returns{1};
};

struct DetectionResult {
  std::vector<Cluster> clusters;
  float nearest_distance{std::numeric_limits<float>::infinity()};
  bool obstacle_in_field{false};
  std::size_t input_points{0};
  std::size_t valid_points{0};   // finite points inside the ROI
  std::size_t invalid_points{0};    // NaN: failed measurement
  std::size_t no_return_points{0};  // +/-Inf: beam hit nothing within range
  std::size_t ground_points{0};
  std::size_t blocked_sectors{0};   // coverage bins that cannot see the field
};

}  // namespace obstacle_guard
