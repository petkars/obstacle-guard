#pragma once

#include <istream>
#include <ostream>
#include <string>
#include <vector>

#include "obstacle_guard/types.hpp"

namespace obstacle_guard {

// Plain-text "x y z" per line; lines starting with '#' are comments.
// "nan" tokens are accepted so invalid-point handling can be tested.
std::vector<Point3> readXyz(std::istream& in);
std::vector<Point3> readXyzFile(const std::string& path);

// Stable, human-diffable text format used for golden files.
void writeResult(std::ostream& out, const DetectionResult& result);

}  // namespace obstacle_guard
