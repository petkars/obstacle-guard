#pragma once

#include <vector>

#include "obstacle_guard/types.hpp"

namespace obstacle_guard {

// Deterministic LiDAR obstacle detector:
//   finite/ROI filter -> voxel downsample -> RANSAC ground removal ->
//   grid clustering -> protective-field check, plus a coverage check that
//   asks whether the sensor can actually see the whole protective field.
// Same input + same config => bit-identical output (needed for golden tests).
class Detector {
 public:
  explicit Detector(DetectorConfig config);

  DetectionResult process(const std::vector<Point3>& cloud) const;

  const DetectorConfig& config() const { return config_; }

  // Exposed for unit tests.
  // NaN points count as invalid (failed measurement). Inf points count as
  // "no return" (the beam hit nothing within range, e.g. a beam pointing at
  // the sky); they are dropped but are not a sensor fault by themselves.
  std::vector<Point3> filterValid(const std::vector<Point3>& cloud, std::size_t* invalid_count,
                                  std::size_t* no_return_count = nullptr) const;
  std::vector<Point3> voxelDownsample(const std::vector<Point3>& cloud) const;
  // Returns the non-ground points; ground_count receives the removed count.
  std::vector<Point3> removeGround(const std::vector<Point3>& cloud,
                                   std::size_t* ground_count) const;
  std::vector<std::vector<Point3>> cluster(const std::vector<Point3>& cloud) const;
  bool inProtectiveField(const Point3& p) const;
  // Distance from the sensor at which a ray with this azimuth leaves the field.
  float fieldExitDistance(float azimuth_deg) const;
  // Number of coverage bins that cannot see through the field (see
  // DetectorConfig::coverage_bin_deg). in_field_obstacle_points exempt their bins.
  std::size_t blockedSectors(const std::vector<Point3>& valid,
                             const std::vector<Point3>& in_field_obstacle_points) const;

 private:
  DetectorConfig config_;
};

}  // namespace obstacle_guard
