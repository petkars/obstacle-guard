#include <gtest/gtest.h>

#include "obstacle_guard/safety_monitor.hpp"

using obstacle_guard::decide;
using obstacle_guard::DetectionResult;
using obstacle_guard::GuardState;
using obstacle_guard::InputWatchdog;
using obstacle_guard::SafetyConfig;

namespace {
constexpr std::int64_t kMs = 1000000;
}

// UT-20: nothing received yet => NEVER_RECEIVED.
TEST(Watchdog, UT20_NeverReceived) {
  const InputWatchdog wd(300 * kMs);
  EXPECT_EQ(wd.check(0), InputWatchdog::State::kNeverReceived);
}

// UT-21: within timeout OK, past timeout STALE, boundary is still OK.
TEST(Watchdog, UT21_TimeoutBoundary) {
  InputWatchdog wd(300 * kMs);
  wd.feed(1000 * kMs);
  EXPECT_EQ(wd.check(1100 * kMs), InputWatchdog::State::kOk);
  EXPECT_EQ(wd.check(1300 * kMs), InputWatchdog::State::kOk);
  EXPECT_EQ(wd.check(1300 * kMs + 1), InputWatchdog::State::kStale);
}

// UT-22: clock going backwards is treated as stale (cannot prove freshness).
TEST(Watchdog, UT22_ClockBackwards) {
  InputWatchdog wd(300 * kMs);
  wd.feed(1000 * kMs);
  EXPECT_EQ(wd.check(900 * kMs), InputWatchdog::State::kStale);
}

// UT-23: recovery after a new frame.
TEST(Watchdog, UT23_Recovers) {
  InputWatchdog wd(300 * kMs);
  wd.feed(0);
  EXPECT_EQ(wd.check(500 * kMs), InputWatchdog::State::kStale);
  wd.feed(600 * kMs);
  EXPECT_EQ(wd.check(700 * kMs), InputWatchdog::State::kOk);
}

// UT-24: decision table. Every fault => stop (fail-safe).
TEST(Decide, UT24_DecisionTable) {
  const SafetyConfig cfg;
  DetectionResult clear;
  clear.input_points = 100;
  DetectionResult blocked = clear;
  blocked.obstacle_in_field = true;
  DetectionResult degraded = clear;
  degraded.invalid_points = 60;

  auto d = decide(cfg, InputWatchdog::State::kNeverReceived, nullptr);
  EXPECT_TRUE(d.stop);
  EXPECT_EQ(d.state, GuardState::kFaultNoInput);

  d = decide(cfg, InputWatchdog::State::kOk, nullptr);
  EXPECT_TRUE(d.stop);

  d = decide(cfg, InputWatchdog::State::kStale, &clear);
  EXPECT_TRUE(d.stop);
  EXPECT_EQ(d.state, GuardState::kFaultStale);

  d = decide(cfg, InputWatchdog::State::kOk, &degraded);
  EXPECT_TRUE(d.stop);
  EXPECT_EQ(d.state, GuardState::kFaultDegraded);

  d = decide(cfg, InputWatchdog::State::kOk, &blocked);
  EXPECT_TRUE(d.stop);
  EXPECT_EQ(d.state, GuardState::kObstacle);

  d = decide(cfg, InputWatchdog::State::kOk, &clear);
  EXPECT_FALSE(d.stop);
  EXPECT_EQ(d.state, GuardState::kOk);
}

// UT-25: an empty frame (0 points) is not "degraded" by division by zero.
TEST(Decide, UT25_EmptyFrameNotDegraded) {
  DetectionResult empty;
  const auto d = decide(SafetyConfig{}, InputWatchdog::State::kOk, &empty);
  EXPECT_FALSE(d.stop);
  EXPECT_EQ(d.state, GuardState::kOk);
}

TEST(Decide, StateNames) {
  EXPECT_EQ(obstacle_guard::toString(GuardState::kOk), "OK");
  EXPECT_EQ(obstacle_guard::toString(GuardState::kObstacle), "OBSTACLE");
  EXPECT_EQ(obstacle_guard::toString(GuardState::kFaultNoInput), "FAULT_NO_INPUT");
  EXPECT_EQ(obstacle_guard::toString(GuardState::kFaultStale), "FAULT_STALE");
  EXPECT_EQ(obstacle_guard::toString(GuardState::kFaultDegraded), "FAULT_DEGRADED");
}
