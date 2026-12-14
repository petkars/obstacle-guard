// Offline degradation-envelope sweep.
//
// For each recorded scene x degradation axis x level, run N seeds through
// degrade() -> Detector -> decide() and count:
//   missed      : scene truly has an obstacle in the field, guard says GO
//   false_stop  : scene has no obstacle in the field, guard says STOP
//   degraded_fault / blocked_fault : the guard itself reported FAULT_DEGRADED /
//                 FAULT_BLOCKED (a stop with a reason: "I cannot trust / see")
// Writes CSV to stdout. The "envelope" is the largest level per axis where
// missed == 0 (safety) and false_stop stays under a budget (availability).
//
//   envelope_sweep <data_dir> [trials] > envelope.csv
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "obstacle_guard/degradation.hpp"
#include "obstacle_guard/detector.hpp"
#include "obstacle_guard/io.hpp"
#include "obstacle_guard/safety_monitor.hpp"

using namespace obstacle_guard;

namespace {

struct Axis {
  std::string name;
  std::vector<float> levels;
  std::function<void(DegradationConfig&, float)> apply;
};

std::map<std::string, std::string> readTruth(const std::string& path) {
  std::ifstream f(path);
  std::map<std::string, std::string> m;
  std::string k, v;
  while (f >> k >> v) m[k] = v;
  return m;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: envelope_sweep <data_dir> [trials]\n";
    return 2;
  }
  const std::string dir = argv[1];
  const int trials = argc > 2 ? std::atoi(argv[2]) : 20;
  const std::vector<std::string> scenes = {"near_box", "side_box", "far_box", "empty_ground"};

  const std::vector<Axis> axes = {
      {"noise_stddev_m", {0.0F, 0.02F, 0.05F, 0.08F, 0.12F, 0.2F},
       [](DegradationConfig& c, float v) { c.noise_stddev = v; }},
      {"dropout_prob", {0.0F, 0.3F, 0.6F, 0.8F, 0.9F, 0.95F, 0.98F},
       [](DegradationConfig& c, float v) { c.dropout_prob = v; }},
      {"clutter_points", {0.F, 10.F, 25.F, 50.F, 100.F, 200.F},
       [](DegradationConfig& c, float v) { c.clutter_points = static_cast<std::size_t>(v); }},
      {"blind_sector_halfwidth_deg", {0.F, 2.F, 5.F, 10.F, 20.F},
       [](DegradationConfig& c, float v) {
         c.blind_sector_start_deg = -v;
         c.blind_sector_end_deg = v;
       }},
      {"max_range_m", {100.F, 10.F, 5.F, 3.F, 2.5F, 2.0F},
       [](DegradationConfig& c, float v) { c.max_range = v; }},
      {"nan_prob", {0.0F, 0.2F, 0.4F, 0.5F, 0.6F, 0.8F},
       [](DegradationConfig& c, float v) { c.nan_prob = v; }},
  };

  const Detector detector{DetectorConfig{}};
  const SafetyConfig safety;
  std::map<std::string, std::vector<Point3>> clouds;
  std::map<std::string, bool> truth_in_field;
  for (const auto& s : scenes) {
    clouds[s] = readXyzFile(dir + "/" + s + ".xyz");
    truth_in_field[s] = readTruth(dir + "/" + s + ".truth").at("in_field_true") == "1";
  }

  std::cout << "axis,level,scene,obstacle_in_field_true,trials,missed,false_stop,degraded_fault,"
               "blocked_fault\n";
  for (const auto& axis : axes) {
    for (const float level : axis.levels) {
      for (const auto& s : scenes) {
        int missed = 0, false_stop = 0, degraded = 0, blocked = 0;
        for (int t = 0; t < trials; ++t) {
          DegradationConfig dc;
          dc.seed = 1000U + static_cast<std::uint32_t>(t);
          axis.apply(dc, level);
          const auto result = detector.process(degrade(clouds[s], dc));
          const auto decision = decide(safety, InputWatchdog::State::kOk, &result);
          if (decision.state == GuardState::kFaultDegraded) ++degraded;
          if (decision.state == GuardState::kFaultBlocked) ++blocked;
          if (truth_in_field[s] && !decision.stop) ++missed;
          if (!truth_in_field[s] && decision.stop) ++false_stop;
        }
        std::cout << axis.name << "," << level << "," << s << "," << (truth_in_field[s] ? 1 : 0)
                  << "," << trials << "," << missed << "," << false_stop << "," << degraded << ","
                  << blocked << "\n";
      }
    }
  }
  return 0;
}
