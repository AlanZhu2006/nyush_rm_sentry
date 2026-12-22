#pragma once

#include "sentry_decision/waypoint_scheduler.hpp"

#include <cstdint>

namespace sentry_decision {

// Serialized action-client events. The ROS adapter owns the goal handle and
// performs the returned operation without blocking the next safety tick.
class NavDispatcher {
public:
  enum class Request { None, Send, Cancel };

  explicit NavDispatcher(double timeout_s = 3.0);
  Request Update(const MissionDecision &decision, bool server_ready, double now_s);
  Request OnResponse(bool accepted, double now_s);
  void OnCancelRejected();
  void OnResult(bool succeeded, double now_s);
  std::optional<MissionGoal> Completed() const;
  // Only executing goals count toward the no-progress detector.
  std::optional<Pose2D> ActiveGoal() const;
  // A timed-out action's callbacks must never claim its replacement.
  std::uint64_t Generation() const { return generation_; }

private:
  enum class Phase { Idle, Pending, CancelOnAccept, Active, Canceling, RetryCancel, Succeeded };
  Phase phase_ = Phase::Idle;
  MissionGoal sent_;
  double timeout_s_;
  double deadline_s_ = kUnseen;
  std::uint64_t generation_ = 0;
  double retry_after_s_ = kUnseen;
};

}  // namespace sentry_decision
