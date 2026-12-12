#pragma once

#include <vector>

#include "obstacle_guard/types.hpp"

namespace obstacle_guard {

// Deterministic LiDAR obstacle detector:
//   finite/ROI filter -> voxel downsample -> RANSAC ground removal ->
//   grid clustering -> protective-field check.
// Same input + same config => bit-identical output (needed for golden tests).
class Detector {
 public:
  explicit Detector(DetectorConfig config);

  DetectionResult process(const std::vector<Point3>& cloud) const;

  const DetectorConfig& config() const { return config_; }

  // Exposed for unit tests.
  std::vector<Point3> filterValid(const std::vector<Point3>& cloud,
                                  std::size_t* invalid_count) const;
  std::vector<Point3> voxelDownsample(const std::vector<Point3>& cloud) const;
  // Returns the non-ground points; ground_count receives the removed count.
  std::vector<Point3> removeGround(const std::vector<Point3>& cloud,
                                   std::size_t* ground_count) const;
  std::vector<std::vector<Point3>> cluster(const std::vector<Point3>& cloud) const;
  bool inProtectiveField(const Point3& p) const;

 private:
  DetectorConfig config_;
};

}  // namespace obstacle_guard
