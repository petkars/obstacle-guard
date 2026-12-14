#include "obstacle_guard/io.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace obstacle_guard {
namespace {

float parseToken(const std::string& tok) {
  if (tok == "nan" || tok == "NaN") {
    return std::numeric_limits<float>::quiet_NaN();
  }
  if (tok == "inf") {
    return std::numeric_limits<float>::infinity();
  }
  return std::stof(tok);
}

}  // namespace

std::vector<Point3> readXyz(std::istream& in) {
  std::vector<Point3> out;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream ss(line);
    std::string a, b, c;
    if (!(ss >> a >> b >> c)) {
      throw std::runtime_error("malformed xyz line: " + line);
    }
    out.push_back({parseToken(a), parseToken(b), parseToken(c)});
  }
  return out;
}

std::vector<Point3> readXyzFile(const std::string& path) {
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("cannot open " + path);
  }
  return readXyz(f);
}

void writeResult(std::ostream& out, const DetectionResult& r) {
  out << std::fixed << std::setprecision(4);
  out << "input_points " << r.input_points << "\n";
  out << "valid_points " << r.valid_points << "\n";
  out << "invalid_points " << r.invalid_points << "\n";
  out << "no_return_points " << r.no_return_points << "\n";
  out << "ground_points " << r.ground_points << "\n";
  out << "blocked_sectors " << r.blocked_sectors << "\n";
  out << "clusters " << r.clusters.size() << "\n";
  for (std::size_t i = 0; i < r.clusters.size(); ++i) {
    const auto& c = r.clusters[i];
    out << "cluster " << i << " " << c.centroid.x << " " << c.centroid.y << " " << c.centroid.z
        << " " << c.min.x << " " << c.min.y << " " << c.min.z << " " << c.max.x << " "
        << c.max.y << " " << c.max.z << " " << c.num_points << "\n";
  }
  if (std::isfinite(r.nearest_distance)) {
    out << "nearest " << r.nearest_distance << "\n";
  } else {
    out << "nearest inf\n";
  }
  out << "obstacle_in_field " << (r.obstacle_in_field ? 1 : 0) << "\n";
}

}  // namespace obstacle_guard
