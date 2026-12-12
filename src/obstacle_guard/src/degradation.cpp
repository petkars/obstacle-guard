#include "obstacle_guard/degradation.hpp"

#include <cmath>
#include <random>

namespace obstacle_guard {
namespace {

// Portable uniform [0,1) from mt19937 (std distributions differ across
// standard libraries, which would break cross-platform golden results).
float uniform01(std::mt19937& rng) {
  return static_cast<float>(rng() >> 8) / static_cast<float>(1U << 24);
}

// Box-Muller with the portable uniform above.
float gaussian(std::mt19937& rng, float stddev) {
  if (stddev <= 0.F) return 0.F;
  float u1 = uniform01(rng);
  if (u1 < 1e-7F) u1 = 1e-7F;
  const float u2 = uniform01(rng);
  return stddev * std::sqrt(-2.F * std::log(u1)) * std::cos(2.F * static_cast<float>(M_PI) * u2);
}

bool inSector(const Point3& p, float start_deg, float end_deg) {
  if (start_deg == end_deg) return false;
  const float az = std::atan2(p.y, p.x) * 180.F / static_cast<float>(M_PI);
  return start_deg < end_deg ? (az >= start_deg && az <= end_deg)
                             : (az >= start_deg || az <= end_deg);  // wraps through 180
}

}  // namespace

std::vector<Point3> degrade(const std::vector<Point3>& cloud, const DegradationConfig& cfg) {
  std::mt19937 rng(cfg.seed);
  std::vector<Point3> out;
  out.reserve(cloud.size() + cfg.clutter_points);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (const auto& p : cloud) {
    // Draw the same number of random numbers per point regardless of branch,
    // so one knob does not reshuffle the randomness of the others.
    const float r_drop = uniform01(rng);
    const float r_nan = uniform01(rng);
    const float nx = gaussian(rng, cfg.noise_stddev);
    const float ny = gaussian(rng, cfg.noise_stddev);
    const float nz = gaussian(rng, cfg.noise_stddev);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      out.push_back(p);
      continue;
    }
    if (r_drop < cfg.dropout_prob) continue;
    if (inSector(p, cfg.blind_sector_start_deg, cfg.blind_sector_end_deg)) continue;
    if (std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z) > cfg.max_range) continue;
    if (r_nan < cfg.nan_prob) {
      out.push_back({nan, nan, nan});
      continue;
    }
    out.push_back({p.x + nx, p.y + ny, p.z + nz});
  }
  for (std::size_t i = 0; i < cfg.clutter_points; ++i) {
    // Airborne particles: uniform in a half-sphere-ish volume in front of the
    // sensor, between 0.2 m and clutter_max_range, z from -0.8 to +0.5.
    const float r = 0.2F + uniform01(rng) * (cfg.clutter_max_range - 0.2F);
    const float az = (uniform01(rng) - 0.5F) * static_cast<float>(M_PI);
    const float z = -0.8F + uniform01(rng) * 1.3F;
    out.push_back({r * std::cos(az), r * std::sin(az), z});
  }
  return out;
}

}  // namespace obstacle_guard
