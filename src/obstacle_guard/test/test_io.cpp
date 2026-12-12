#include <gtest/gtest.h>

#include <cmath>
#include <sstream>
#include <stdexcept>

#include "obstacle_guard/io.hpp"

TEST(Io, ReadsPointsCommentsAndNan) {
  std::istringstream in("# comment\n1 2 3\n\nnan nan nan\n0.5 -0.5 inf\n");
  const auto pts = obstacle_guard::readXyz(in);
  ASSERT_EQ(pts.size(), 3U);
  EXPECT_FLOAT_EQ(pts[0].z, 3.F);
  EXPECT_TRUE(std::isnan(pts[1].x));
  EXPECT_TRUE(std::isinf(pts[2].z));
}

TEST(Io, MalformedLineThrows) {
  std::istringstream in("1 2\n");
  EXPECT_THROW(obstacle_guard::readXyz(in), std::runtime_error);
}

TEST(Io, MissingFileThrows) {
  EXPECT_THROW(obstacle_guard::readXyzFile("/nonexistent/file.xyz"), std::runtime_error);
}

TEST(Io, WritesInfForNoObstacle) {
  std::ostringstream out;
  obstacle_guard::writeResult(out, obstacle_guard::DetectionResult{});
  EXPECT_NE(out.str().find("nearest inf"), std::string::npos);
  EXPECT_NE(out.str().find("obstacle_in_field 0"), std::string::npos);
}
