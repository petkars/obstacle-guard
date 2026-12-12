// Two kinds of regression check on recorded synthetic clouds (test/data):
//
//  REG-A golden:   output must match the stored .golden file (counts exact,
//                  floats within 1e-3). Catches ANY behaviour change, so a
//                  deliberate algorithm change means regenerating goldens in
//                  the same PR (tools/update_golden.sh) and explaining why.
//  REG-B accuracy: output must agree with scene ground truth (.truth), which
//                  comes from the scene definition, not from the detector.
//                  Catches accuracy loss even if someone blindly regenerates
//                  goldens.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "obstacle_guard/detector.hpp"
#include "obstacle_guard/io.hpp"

namespace {

const std::vector<std::string> kCases = {"near_box",     "far_box",   "side_box",
                                          "empty_ground", "two_boxes", "noisy_near_box",
                                          "nan_30pct_near_box"};

std::string dataPath(const std::string& name, const std::string& ext) {
  return std::string(TEST_DATA_DIR) + "/" + name + ext;
}

std::vector<std::vector<std::string>> tokenizeFile(const std::string& path) {
  std::ifstream f(path);
  EXPECT_TRUE(f.good()) << "missing " << path;
  std::vector<std::vector<std::string>> lines;
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    std::vector<std::string> toks;
    std::string t;
    while (ss >> t) toks.push_back(t);
    if (!toks.empty()) lines.push_back(toks);
  }
  return lines;
}

std::vector<std::vector<std::string>> tokenizeString(const std::string& s) {
  std::istringstream in(s);
  std::vector<std::vector<std::string>> lines;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    std::vector<std::string> toks;
    std::string t;
    while (ss >> t) toks.push_back(t);
    if (!toks.empty()) lines.push_back(toks);
  }
  return lines;
}

bool isFloatToken(const std::string& t) { return t.find('.') != std::string::npos; }

class GoldenRegression : public ::testing::TestWithParam<std::string> {};

}  // namespace

TEST_P(GoldenRegression, REG_A_MatchesGoldenFile) {
  const auto& name = GetParam();
  const obstacle_guard::Detector det{obstacle_guard::DetectorConfig{}};
  std::ostringstream out;
  obstacle_guard::writeResult(out, det.process(obstacle_guard::readXyzFile(dataPath(name, ".xyz"))));
  const auto actual = tokenizeString(out.str());
  const auto golden = tokenizeFile(dataPath(name, ".golden"));
  ASSERT_EQ(actual.size(), golden.size()) << "line count differs for " << name << "\n" << out.str();
  for (std::size_t i = 0; i < golden.size(); ++i) {
    ASSERT_EQ(actual[i].size(), golden[i].size()) << name << " line " << i;
    for (std::size_t j = 0; j < golden[i].size(); ++j) {
      const auto& g = golden[i][j];
      const auto& a = actual[i][j];
      if (isFloatToken(g)) {
        EXPECT_NEAR(std::stod(a), std::stod(g), 1e-3) << name << " line " << i << " field " << j;
      } else {
        EXPECT_EQ(a, g) << name << " line " << i << " field " << j;
      }
    }
  }
}

TEST_P(GoldenRegression, REG_B_AgreesWithGroundTruth) {
  const auto& name = GetParam();
  std::map<std::string, std::string> truth;
  for (const auto& l : tokenizeFile(dataPath(name, ".truth"))) truth[l[0]] = l[1];
  const obstacle_guard::Detector det{obstacle_guard::DetectorConfig{}};
  const auto r = det.process(obstacle_guard::readXyzFile(dataPath(name, ".xyz")));

  EXPECT_EQ(r.obstacle_in_field, truth.at("in_field_true") == "1") << name;
  if (truth.at("nearest_true") == "inf") {
    EXPECT_TRUE(std::isinf(r.nearest_distance)) << name;
  } else {
    // Accuracy budget: 0.15 m (voxel 0.1 m + noise). Tighten when you can
    // justify it; record the number in TEST_PLAN.md (REQ-02).
    EXPECT_NEAR(r.nearest_distance, std::stod(truth.at("nearest_true")), 0.15) << name;
  }
}

INSTANTIATE_TEST_SUITE_P(RecordedClouds, GoldenRegression, ::testing::ValuesIn(kCases),
                         [](const ::testing::TestParamInfo<std::string>& info) { return info.param; });
