#pragma once

#include <cstdint>
#include <string>

#include "obstacle_guard/types.hpp"

namespace obstacle_guard {

// Input watchdog driven by an injected monotonic clock (nanoseconds), so it
// can be tested without real time. In the ROS node it is fed from a STEADY
// clock on purpose: with sim time, a frozen simulator also freezes the clock,
// and a sim-time watchdog would never fire.
class InputWatchdog {
 public:
  enum class State { kNeverReceived, kOk, kStale };

  explicit InputWatchdog(std::int64_t timeout_ns);

  void feed(std::int64_t now_ns);
  // A frame arrived but was rejected (e.g. its data is too old, REQ-04). It
  // proves the sensor is talking, so the state becomes STALE rather than
  // NEVER_RECEIVED, but it does not refresh the timeout.
  void reject();
  State check(std::int64_t now_ns) const;

 private:
  std::int64_t timeout_ns_;
  std::int64_t last_feed_ns_{0};
  bool received_{false};
  bool fed_{false};
};

enum class GuardState {
  kOk,              // input healthy, path clear
  kObstacle,        // obstacle in protective field
  kFaultNoInput,    // nothing received yet
  kFaultStale,      // input stopped arriving
  kFaultDegraded,   // too many invalid points in the last frame
  kFaultBlocked,    // part of the protective field cannot be seen (blockage, range loss)
};

struct SafetyDecision {
  bool stop{true};  // fail-safe default
  GuardState state{GuardState::kFaultNoInput};
};

struct SafetyConfig {
  // Stop if more than this fraction of the last frame was NaN/Inf.
  float max_invalid_fraction{0.5F};
};

// Combines detection and input health into the stop decision.
// Any fault => stop (fail-safe). TODO(shubham): decide whether a fault should
// latch until an operator reset; today it clears as soon as input recovers.
SafetyDecision decide(const SafetyConfig& config, InputWatchdog::State input,
                      const DetectionResult* last_result);

std::string toString(GuardState state);

// REQ-04 data-age check (ISSUE-6). The input watchdog measures when a frame
// ARRIVED; this measures how old the data INSIDE it is. stamp_ns and now_ns
// must come from the same clock (in simulation: sim time). A stamp too far in
// the future also fails: we cannot trust a clock we cannot explain.
bool dataFresh(std::int64_t stamp_ns, std::int64_t now_ns, std::int64_t max_age_ns,
               std::int64_t max_future_ns);

}  // namespace obstacle_guard
