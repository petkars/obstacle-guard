// Sensor degradation model used for fault injection, both offline (envelope
// sweeps in CI) and online (degradation_injector_node between the simulator
// and the guard). One implementation, so offline and sim results are
// comparable.
//
// These are deliberately simple, physically-motivated approximations:
//   noise        -> range/extrinsic jitter
//   dropout      -> low-reflectivity / absorbed returns
//   blind sector -> dirty or blocked window, partial occlusion, dead beams
//   clutter      -> dust, rain, spray: spurious returns close to the sensor
//   max range    -> fog / heavy rain cutting effective range
//   nan          -> driver marking failed returns as NaN
// They are NOT validated sensor models. Saying that plainly is part of the
// test strategy (see TEST_PLAN.md, "Limitations").
#pragma once

#include <cstdint>
#include <limits>
#include <vector>

#include "obstacle_guard/types.hpp"

namespace obstacle_guard {

struct DegradationConfig {
  float noise_stddev{0.F};                 // metres, per axis
  float dropout_prob{0.F};                 // [0,1], independent per point
  float blind_sector_start_deg{0.F};       // azimuth, degrees, sensor frame
  float blind_sector_end_deg{0.F};         // empty sector if start == end
  std::size_t clutter_points{0};           // spurious returns per frame
  float clutter_max_range{1.5F};           // metres from sensor
  float max_range{std::numeric_limits<float>::infinity()};
  float nan_prob{0.F};                     // [0,1]
  std::uint32_t seed{7U};
};

std::vector<Point3> degrade(const std::vector<Point3>& cloud, const DegradationConfig& cfg);

}  // namespace obstacle_guard
