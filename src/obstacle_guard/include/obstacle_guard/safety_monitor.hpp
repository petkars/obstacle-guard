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
  State check(std::int64_t now_ns) const;

 private:
  std::int64_t timeout_ns_;
  std::int64_t last_feed_ns_{0};
  bool received_{false};
};

enum class GuardState {
  kOk,              // input healthy, path clear
  kObstacle,        // obstacle in protective field
  kFaultNoInput,    // nothing received yet
  kFaultStale,      // input stopped arriving
  kFaultDegraded,   // too many invalid points in the last frame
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

}  // namespace obstacle_guard
