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

// UT-34: frames that arrive but are rejected (too old, ISSUE-6) mean STALE,
// not NEVER_RECEIVED, and they never refresh the timeout.
TEST(Watchdog, UT34_RejectedFramesAreStale) {
  InputWatchdog wd(300 * kMs);
  wd.reject();
  EXPECT_EQ(wd.check(10 * kMs), InputWatchdog::State::kStale);
  wd.feed(1000 * kMs);
  wd.reject();
  EXPECT_EQ(wd.check(1200 * kMs), InputWatchdog::State::kOk);
  EXPECT_EQ(wd.check(1301 * kMs), InputWatchdog::State::kStale);
  // Only rejected frames, so no result yet: still a stale sensor, not "no input".
  const auto d = decide(SafetyConfig{}, InputWatchdog::State::kStale, nullptr);
  EXPECT_TRUE(d.stop);
  EXPECT_EQ(d.state, GuardState::kFaultStale);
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
  DetectionResult no_view = blocked;  // obstacle seen, but part of the field is not
  no_view.blocked_sectors = 2;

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

  d = decide(cfg, InputWatchdog::State::kOk, &no_view);
  EXPECT_TRUE(d.stop);
  EXPECT_EQ(d.state, GuardState::kFaultBlocked);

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
  EXPECT_EQ(obstacle_guard::toString(GuardState::kFaultBlocked), "FAULT_BLOCKED");
}

// UT-26: REQ-04 data age (ISSUE-6). Exactly 300 ms old is fresh, 1 ns more is
// not; a stamp from the future beyond the allowance is rejected too.
TEST(DataAge, UT26_DataFreshBoundaries) {
  using obstacle_guard::dataFresh;
  const std::int64_t now = 10000 * kMs;
  EXPECT_TRUE(dataFresh(now, now, 300 * kMs, 50 * kMs));
  EXPECT_TRUE(dataFresh(now - 300 * kMs, now, 300 * kMs, 50 * kMs));
  EXPECT_FALSE(dataFresh(now - 300 * kMs - 1, now, 300 * kMs, 50 * kMs));
  EXPECT_FALSE(dataFresh(now - 400 * kMs, now, 300 * kMs, 50 * kMs));  // SIM-11 case
  EXPECT_TRUE(dataFresh(now + 50 * kMs, now, 300 * kMs, 50 * kMs));
  EXPECT_FALSE(dataFresh(now + 50 * kMs + 1, now, 300 * kMs, 50 * kMs));
}
