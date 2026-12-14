#include "obstacle_guard/safety_monitor.hpp"

namespace obstacle_guard {

InputWatchdog::InputWatchdog(std::int64_t timeout_ns) : timeout_ns_(timeout_ns) {}

void InputWatchdog::feed(std::int64_t now_ns) {
  last_feed_ns_ = now_ns;
  received_ = true;
  fed_ = true;
}

void InputWatchdog::reject() { received_ = true; }

InputWatchdog::State InputWatchdog::check(std::int64_t now_ns) const {
  if (!received_) {
    return State::kNeverReceived;
  }
  if (!fed_) {
    return State::kStale;  // only rejected frames so far
  }
  // A clock that goes backwards is treated as stale: we cannot prove freshness.
  if (now_ns < last_feed_ns_) {
    return State::kStale;
  }
  return (now_ns - last_feed_ns_) > timeout_ns_ ? State::kStale : State::kOk;
}

SafetyDecision decide(const SafetyConfig& config, InputWatchdog::State input,
                      const DetectionResult* last_result) {
  SafetyDecision d;  // stop = true by default
  if (input == InputWatchdog::State::kNeverReceived) {
    d.state = GuardState::kFaultNoInput;
    return d;
  }
  // Stale is checked before "no result": frames that arrive but are all
  // rejected as too old leave no result, and that is a stale sensor.
  if (input == InputWatchdog::State::kStale) {
    d.state = GuardState::kFaultStale;
    return d;
  }
  if (last_result == nullptr) {
    d.state = GuardState::kFaultNoInput;
    return d;
  }
  if (last_result->input_points > 0) {
    const float invalid_fraction = static_cast<float>(last_result->invalid_points) /
                                   static_cast<float>(last_result->input_points);
    if (invalid_fraction > config.max_invalid_fraction) {
      d.state = GuardState::kFaultDegraded;
      return d;
    }
  }
  if (last_result->blocked_sectors > 0) {
    d.state = GuardState::kFaultBlocked;
    return d;
  }
  if (last_result->obstacle_in_field) {
    d.state = GuardState::kObstacle;
    return d;
  }
  d.stop = false;
  d.state = GuardState::kOk;
  return d;
}

bool dataFresh(std::int64_t stamp_ns, std::int64_t now_ns, std::int64_t max_age_ns,
               std::int64_t max_future_ns) {
  const std::int64_t age = now_ns - stamp_ns;
  return age <= max_age_ns && age >= -max_future_ns;
}

std::string toString(GuardState state) {
  switch (state) {
    case GuardState::kOk:
      return "OK";
    case GuardState::kObstacle:
      return "OBSTACLE";
    case GuardState::kFaultNoInput:
      return "FAULT_NO_INPUT";
    case GuardState::kFaultStale:
      return "FAULT_STALE";
    case GuardState::kFaultDegraded:
      return "FAULT_DEGRADED";
    case GuardState::kFaultBlocked:
      return "FAULT_BLOCKED";
  }
  return "UNKNOWN";
}

}  // namespace obstacle_guard
