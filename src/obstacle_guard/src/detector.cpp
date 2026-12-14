#include "obstacle_guard/detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <queue>
#include <random>
#include <tuple>
#include <utility>

namespace obstacle_guard {
namespace {

using CellKey = std::tuple<std::int64_t, std::int64_t, std::int64_t>;

CellKey cellOf(const Point3& p, float size) {
  return {static_cast<std::int64_t>(std::floor(p.x / size)),
          static_cast<std::int64_t>(std::floor(p.y / size)),
          static_cast<std::int64_t>(std::floor(p.z / size))};
}

bool isFinite(const Point3& p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool hasNan(const Point3& p) { return std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z); }

constexpr float kRadToDeg = 180.F / static_cast<float>(M_PI);

float xyDistance(const Point3& p) { return std::hypot(p.x, p.y); }

}  // namespace

Detector::Detector(DetectorConfig config) : config_(config) {}

std::vector<Point3> Detector::filterValid(const std::vector<Point3>& cloud,
                                          std::size_t* invalid_count,
                                          std::size_t* no_return_count) const {
  std::vector<Point3> out;
  out.reserve(cloud.size());
  std::size_t invalid = 0;
  std::size_t no_return = 0;
  for (const auto& p : cloud) {
    if (hasNan(p)) {
      ++invalid;
      continue;
    }
    if (!isFinite(p)) {
      ++no_return;
      continue;
    }
    if (p.x < config_.roi_min_x || p.x > config_.roi_max_x || p.y < config_.roi_min_y ||
        p.y > config_.roi_max_y || p.z < config_.roi_min_z || p.z > config_.roi_max_z) {
      continue;
    }
    out.push_back(p);
  }
  if (invalid_count != nullptr) {
    *invalid_count = invalid;
  }
  if (no_return_count != nullptr) {
    *no_return_count = no_return;
  }
  return out;
}

std::vector<Point3> Detector::voxelDownsample(const std::vector<Point3>& cloud) const {
  if (config_.voxel_size <= 0.F) {
    return cloud;
  }
  // std::map keeps keys sorted, so output order (and float summation order)
  // is deterministic regardless of input order inside a voxel... mostly:
  // summation order inside a voxel still follows input order, which is fixed
  // for a given input file.
  struct Acc {
    double x{0}, y{0}, z{0};
    std::size_t n{0};
  };
  std::map<CellKey, Acc> voxels;
  for (const auto& p : cloud) {
    auto& a = voxels[cellOf(p, config_.voxel_size)];
    a.x += p.x;
    a.y += p.y;
    a.z += p.z;
    ++a.n;
  }
  std::vector<Point3> out;
  out.reserve(voxels.size());
  for (const auto& kv : voxels) {
    const auto& a = kv.second;
    const auto n = static_cast<double>(a.n);
    out.push_back({static_cast<float>(a.x / n), static_cast<float>(a.y / n),
                   static_cast<float>(a.z / n)});
  }
  return out;
}

std::vector<Point3> Detector::removeGround(const std::vector<Point3>& cloud,
                                           std::size_t* ground_count) const {
  if (ground_count != nullptr) {
    *ground_count = 0;
  }
  const std::size_t n = cloud.size();
  if (n < 3 || config_.ransac_iterations <= 0) {
    return cloud;
  }
  // mt19937 output is fully specified by the standard; distributions are not,
  // so we index with a plain modulo to stay identical across standard libraries.
  std::mt19937 rng(config_.ransac_seed);
  const double max_tilt_rad = config_.ground_max_tilt_deg * M_PI / 180.0;
  const double min_cos_tilt = std::cos(max_tilt_rad);

  std::size_t best_inliers = 0;
  std::array<double, 4> best{0, 0, 1, 0};  // ax + by + cz + d = 0, |(a,b,c)| = 1
  for (int it = 0; it < config_.ransac_iterations; ++it) {
    const auto& p1 = cloud[rng() % n];
    const auto& p2 = cloud[rng() % n];
    const auto& p3 = cloud[rng() % n];
    const double ux = p2.x - p1.x, uy = p2.y - p1.y, uz = p2.z - p1.z;
    const double vx = p3.x - p1.x, vy = p3.y - p1.y, vz = p3.z - p1.z;
    double a = uy * vz - uz * vy;
    double b = uz * vx - ux * vz;
    double c = ux * vy - uy * vx;
    const double norm = std::sqrt(a * a + b * b + c * c);
    if (norm < 1e-9) {
      continue;  // degenerate sample
    }
    a /= norm;
    b /= norm;
    c /= norm;
    if (std::abs(c) < min_cos_tilt) {
      continue;  // too steep to be ground (e.g. a wall)
    }
    const double d = -(a * p1.x + b * p1.y + c * p1.z);
    std::size_t inliers = 0;
    for (const auto& p : cloud) {
      if (std::abs(a * p.x + b * p.y + c * p.z + d) <= config_.ground_dist_threshold) {
        ++inliers;
      }
    }
    if (inliers > best_inliers) {
      best_inliers = inliers;
      best = {a, b, c, d};
    }
  }
  if (best_inliers == 0) {
    return cloud;
  }
  // TODO(shubham): a single global plane fails on ramps / uneven track beds.
  // Interview talking point: how would you test for that? (ramp scenario)
  std::vector<Point3> out;
  out.reserve(n - best_inliers);
  std::size_t removed = 0;
  for (const auto& p : cloud) {
    const double dist = std::abs(best[0] * p.x + best[1] * p.y + best[2] * p.z + best[3]);
    if (dist <= config_.ground_dist_threshold) {
      ++removed;
    } else {
      out.push_back(p);
    }
  }
  if (ground_count != nullptr) {
    *ground_count = removed;
  }
  return out;
}

std::vector<std::vector<Point3>> Detector::cluster(const std::vector<Point3>& cloud) const {
  // Connected components over a grid with cell size = cluster_tolerance and
  // 26-neighbourhood. Approximates Euclidean clustering: two points in
  // neighbouring cells can be up to ~2*sqrt(3)*tolerance apart.
  std::map<CellKey, std::vector<std::size_t>> cells;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    cells[cellOf(cloud[i], config_.cluster_tolerance)].push_back(i);
  }
  std::map<CellKey, bool> visited;
  std::vector<std::vector<Point3>> clusters;
  for (const auto& kv : cells) {
    if (visited[kv.first]) {
      continue;
    }
    std::vector<Point3> members;
    std::queue<CellKey> todo;
    todo.push(kv.first);
    visited[kv.first] = true;
    while (!todo.empty()) {
      const CellKey key = todo.front();
      todo.pop();
      for (const auto idx : cells.at(key)) {
        members.push_back(cloud[idx]);
      }
      const auto [cx, cy, cz] = key;
      for (std::int64_t dx = -1; dx <= 1; ++dx) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
          for (std::int64_t dz = -1; dz <= 1; ++dz) {
            const CellKey nb{cx + dx, cy + dy, cz + dz};
            if (cells.count(nb) != 0U && !visited[nb]) {
              visited[nb] = true;
              todo.push(nb);
            }
          }
        }
      }
    }
    if (members.size() >= config_.min_cluster_points) {
      clusters.push_back(std::move(members));
    }
  }
  return clusters;
}

bool Detector::inProtectiveField(const Point3& p) const {
  return p.x >= 0.F && p.x <= config_.protective_field_length &&
         std::abs(p.y) <= config_.protective_field_half_width;
}

float Detector::fieldExitDistance(float azimuth_deg) const {
  const double a = std::abs(azimuth_deg) * M_PI / 180.0;
  const double length = config_.protective_field_length;
  const double half_width = config_.protective_field_half_width;
  const double c = std::cos(a);
  const double s = std::sin(a);
  double exit = std::numeric_limits<double>::infinity();
  if (c > 1e-9) exit = std::min(exit, length / c);
  if (s > 1e-9) exit = std::min(exit, half_width / s);
  return static_cast<float>(exit);
}

std::size_t Detector::blockedSectors(const std::vector<Point3>& valid,
                                     const std::vector<Point3>& in_field_obstacle_points) const {
  if (config_.coverage_bin_deg <= 0.F) {
    return 0;
  }
  const auto bins = static_cast<std::size_t>(std::ceil(180.F / config_.coverage_bin_deg));
  // Bin index for azimuths in [-90, +90] degrees; -1 for points behind the sensor.
  const auto binOf = [&](const Point3& p) -> long {
    const float az = std::atan2(p.y, p.x) * kRadToDeg;
    if (az < -90.F || az > 90.F) return -1;
    const auto i = static_cast<long>((az + 90.F) / config_.coverage_bin_deg);
    return std::min(i, static_cast<long>(bins) - 1);
  };
  std::vector<std::size_t> count(bins, 0);
  std::vector<float> farthest(bins, 0.F);
  std::vector<bool> exempt(bins, false);
  for (const auto& p : valid) {
    const long i = binOf(p);
    if (i < 0) continue;
    ++count[static_cast<std::size_t>(i)];
    farthest[static_cast<std::size_t>(i)] =
        std::max(farthest[static_cast<std::size_t>(i)], xyDistance(p));
  }
  for (const auto& p : in_field_obstacle_points) {
    const long i = binOf(p);
    if (i >= 0) exempt[static_cast<std::size_t>(i)] = true;
  }
  std::size_t blocked = 0;
  for (std::size_t i = 0; i < bins; ++i) {
    if (exempt[i]) continue;
    const float centre = -90.F + (static_cast<float>(i) + 0.5F) * config_.coverage_bin_deg;
    if (count[i] < config_.coverage_min_returns || farthest[i] < fieldExitDistance(centre)) {
      ++blocked;
    }
  }
  return blocked;
}

DetectionResult Detector::process(const std::vector<Point3>& cloud) const {
  DetectionResult result;
  result.input_points = cloud.size();
  auto valid = filterValid(cloud, &result.invalid_points, &result.no_return_points);
  result.valid_points = valid.size();
  auto down = voxelDownsample(valid);
  auto obstacles = removeGround(down, &result.ground_points);
  std::vector<Point3> in_field;
  for (const auto& members : cluster(obstacles)) {
    Cluster c;
    c.num_points = members.size();
    c.min = members.front();
    c.max = members.front();
    double sx = 0, sy = 0, sz = 0;
    for (const auto& p : members) {
      sx += p.x;
      sy += p.y;
      sz += p.z;
      c.min = {std::min(c.min.x, p.x), std::min(c.min.y, p.y), std::min(c.min.z, p.z)};
      c.max = {std::max(c.max.x, p.x), std::max(c.max.y, p.y), std::max(c.max.z, p.z)};
      c.nearest_xy = std::min(c.nearest_xy, xyDistance(p));
      if (inProtectiveField(p)) {
        result.obstacle_in_field = true;
        in_field.push_back(p);
      }
    }
    const auto n = static_cast<double>(members.size());
    c.centroid = {static_cast<float>(sx / n), static_cast<float>(sy / n),
                  static_cast<float>(sz / n)};
    result.nearest_distance = std::min(result.nearest_distance, c.nearest_xy);
    result.clusters.push_back(c);
  }
  result.blocked_sectors = blockedSectors(valid, in_field);
  return result;
}

}  // namespace obstacle_guard
