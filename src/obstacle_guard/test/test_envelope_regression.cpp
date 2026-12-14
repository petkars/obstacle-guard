// REG-C: degradation-envelope regression.
//
// Encodes the envelope measured by tools/envelope_sweep on the synthetic
// scenes (first sweep: Dec 12, 2026, scaffold v0.1, 20 seeds per cell).
// Two kinds of test:
//   * Envelope_*         : properties that HOLD today. If a change shrinks
//                          the envelope, CI fails.
//   * DISABLED_KnownIssue_* : failures the first sweep found. They document
//                          the bug as an executable spec. Fix the detector,
//                          remove DISABLED_, and the test guards the fix.
// Re-run the sweep yourself before trusting any number here.
#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include "obstacle_guard/degradation.hpp"
#include "obstacle_guard/detector.hpp"
#include "obstacle_guard/io.hpp"
#include "obstacle_guard/safety_monitor.hpp"

using namespace obstacle_guard;

namespace {

constexpr int kSeeds = 5;

const std::vector<Point3>& scene(const std::string& name) {
  static std::map<std::string, std::vector<Point3>> cache;
  auto it = cache.find(name);
  if (it == cache.end()) {
    it = cache.emplace(name, readXyzFile(std::string(TEST_DATA_DIR) + "/" + name + ".xyz")).first;
  }
  return it->second;
}

// Count how many seeds end in STOP for this scene under this degradation.
int stops(const std::string& name, DegradationConfig dc) {
  const Detector det{DetectorConfig{}};
  int n = 0;
  for (int s = 0; s < kSeeds; ++s) {
    dc.seed = 1000U + static_cast<std::uint32_t>(s);
    const auto r = det.process(degrade(scene(name), dc));
    if (decide(SafetyConfig{}, InputWatchdog::State::kOk, &r).stop) ++n;
  }
  return n;
}

// Count how many seeds end in this exact state (safe vs silent).
int inState(const std::string& name, DegradationConfig dc, GuardState state) {
  const Detector det{DetectorConfig{}};
  int n = 0;
  for (int s = 0; s < kSeeds; ++s) {
    dc.seed = 1000U + static_cast<std::uint32_t>(s);
    const auto r = det.process(degrade(scene(name), dc));
    if (decide(SafetyConfig{}, InputWatchdog::State::kOk, &r).state == state) ++n;
  }
  return n;
}

}  // namespace

// ---- Safety side: an obstacle in the field must always give STOP. --------

TEST(Envelope, NoMissUnderNoiseUpTo20cm) {
  for (float n : {0.02F, 0.05F, 0.12F, 0.2F}) {
    DegradationConfig dc;
    dc.noise_stddev = n;
    EXPECT_EQ(stops("near_box", dc), kSeeds) << "noise " << n;
  }
}

TEST(Envelope, NoMissUnderDropoutUpTo95Percent) {
  // Caveat: synthetic boxes are sampled every 5 cm, far denser than a real
  // 16-beam LiDAR at 2 m. The simulator sweep is the honest number.
  for (float p : {0.3F, 0.6F, 0.9F, 0.95F}) {
    DegradationConfig dc;
    dc.dropout_prob = p;
    EXPECT_EQ(stops("near_box", dc), kSeeds) << "dropout " << p;
  }
}

TEST(Envelope, NoMissUnderNanUpTo80Percent) {
  // Holds partly because >50% NaN trips FAULT_DEGRADED, which also stops.
  for (float p : {0.2F, 0.4F, 0.6F, 0.8F}) {
    DegradationConfig dc;
    dc.nan_prob = p;
    EXPECT_EQ(stops("near_box", dc), kSeeds) << "nan " << p;
  }
}

TEST(Envelope, NoMissWithNarrowBlindSector) {
  DegradationConfig dc;
  dc.blind_sector_start_deg = -5.F;
  dc.blind_sector_end_deg = 5.F;
  EXPECT_EQ(stops("near_box", dc), kSeeds);
}

// ---- Availability side: a clear path should not stop. ---------------------

TEST(Envelope, NoFalseStopAtLowNoise) {
  DegradationConfig dc;
  dc.noise_stddev = 0.02F;
  EXPECT_EQ(stops("empty_ground", dc), 0);
  EXPECT_EQ(stops("side_box", dc), 0);
}

TEST(Envelope, NoFalseStopUnderHeavyDropout) {
  DegradationConfig dc;
  dc.dropout_prob = 0.9F;
  EXPECT_EQ(stops("empty_ground", dc), 0);
}

// ---- Known issues from the first sweep (executable bug reports). ----------

// ISSUE-1 (safety, was silent; FIXED by the coverage check): a blind sector
// covering the obstacle (window blocked, mud, dead beams) used to give GO with
// state OK in 20 of 20 runs. The guard now notices that it cannot see part of
// its field and stops with FAULT_BLOCKED: still a miss of the obstacle itself,
// but a safe one.
TEST(Envelope, FixedIssue1_BlindSectorStopsWithFault) {
  DegradationConfig dc;
  dc.blind_sector_start_deg = -10.F;
  dc.blind_sector_end_deg = 10.F;
  EXPECT_EQ(stops("near_box", dc), kSeeds);
  EXPECT_EQ(inState("near_box", dc, GuardState::kFaultBlocked), kSeeds);
  EXPECT_EQ(inState("empty_ground", dc, GuardState::kFaultBlocked), kSeeds);
}

// ISSUE-2 (availability): extra noise of 5 cm per axis on top of the scene's
// 1 cm makes the ground survive the 8 cm RANSAC band, so the clear path
// stops every time. Expected after fix: no false stop at 5 cm, e.g. by
// estimating noise and adapting the band, or by height-above-plane gating.
TEST(Envelope, DISABLED_KnownIssue_NoiseFalseStop) {
  DegradationConfig dc;
  dc.noise_stddev = 0.05F;
  EXPECT_EQ(stops("empty_ground", dc), 0);
}

// ISSUE-3 (availability): 10 dust/rain returns within 1.5 m cause false
// stops on part of the seeds, 25+ on all. Expected after fix: tolerate a
// stated clutter level, e.g. temporal persistence (k of n frames) — but that
// adds latency, so check it against REQ-04's reaction-time budget.
TEST(Envelope, DISABLED_KnownIssue_ClutterFalseStop) {
  DegradationConfig dc;
  dc.clutter_points = 10;
  EXPECT_EQ(stops("empty_ground", dc), 0);
}

// ISSUE-4 (safety, was silent; FIXED by the coverage check): with effective
// range cut to 2 m (fog) the guard used to report OK although it could not
// see its own 3 m field. Now: FAULT_BLOCKED and STOP.
TEST(Envelope, FixedIssue4_RangeLossStopsWithFault) {
  DegradationConfig dc;
  dc.max_range = 2.0F;
  EXPECT_EQ(stops("empty_ground", dc), kSeeds);
  EXPECT_EQ(inState("empty_ground", dc, GuardState::kFaultBlocked), kSeeds);
}

// Availability guard for the fix: enough range to see the field must not
// fault (max range 5 m keeps ground out to about 4.9 m, beyond the 3 m field).
TEST(Envelope, NoCoverageFaultWithRangeBeyondField) {
  DegradationConfig dc;
  dc.max_range = 5.0F;
  EXPECT_EQ(stops("empty_ground", dc), 0);
}
