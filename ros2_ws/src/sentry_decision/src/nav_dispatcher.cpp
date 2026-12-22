#include "sentry_decision/nav_dispatcher.hpp"

#include <cmath>
#include <stdexcept>

namespace sentry_decision {

NavDispatcher::NavDispatcher(double timeout_s) : timeout_s_(timeout_s) {
  if (!std::isfinite(timeout_s) || timeout_s <= 0) {
    throw std::invalid_argument("Invalid Nav2 action timeout");
  }
}

NavDispatcher::Request NavDispatcher::Update(const MissionDecision &decision, bool server_ready,
                                             double now_s) {
  // Changing the desired goal or retrying a rejected cancel must not extend
  // the original deadline. An accepted cancel still needs a terminal result.
  if ((phase_ == Phase::Pending || phase_ == Phase::CancelOnAccept ||
       phase_ == Phase::Canceling || phase_ == Phase::RetryCancel) && now_s >= deadline_s_) {
    ++generation_;
    phase_ = Phase::Idle;
    retry_after_s_ = now_s + 1.0;
    return Request::None;
  }
  if (phase_ == Phase::CancelOnAccept || phase_ == Phase::Canceling) {
    return Request::None;
  }
  if (phase_ == Phase::RetryCancel) {
    phase_ = Phase::Canceling;
    return Request::Cancel;
  }
  const bool hold = decision.should_cancel_nav || !decision.target_pose;
  if (phase_ != Phase::Idle) {
    if (!hold && !GoalChanged(sent_, {decision.objective, *decision.target_pose})) {
      return Request::None;
    }
    if (phase_ == Phase::Pending) {
      phase_ = Phase::CancelOnAccept;
      return Request::None;
    }
    if (phase_ == Phase::Active) {
      phase_ = Phase::Canceling;
      deadline_s_ = now_s + timeout_s_;
      return Request::Cancel;
    }
    phase_ = Phase::Idle;  // A completed target was superseded.
  }
  if (hold || !server_ready || now_s < retry_after_s_) {
    return Request::None;
  }
  sent_ = {decision.objective, *decision.target_pose};
  phase_ = Phase::Pending;
  deadline_s_ = now_s + timeout_s_;
  return Request::Send;
}

NavDispatcher::Request NavDispatcher::OnResponse(bool accepted, double now_s) {
  if (phase_ != Phase::Pending && phase_ != Phase::CancelOnAccept) {
    return Request::None;
  }
  if (!accepted) {
    phase_ = Phase::Idle;
    retry_after_s_ = now_s + 1.0;
    return Request::None;
  }
  if (phase_ == Phase::CancelOnAccept) {
    phase_ = Phase::Canceling;
    deadline_s_ = now_s + timeout_s_;
    return Request::Cancel;
  }
  phase_ = Phase::Active;
  return Request::None;
}

void NavDispatcher::OnCancelRejected() {
  if (phase_ == Phase::Canceling) {
    phase_ = Phase::RetryCancel;
  }
}

void NavDispatcher::OnResult(bool succeeded, double now_s) {
  if (phase_ != Phase::Active && phase_ != Phase::Canceling && phase_ != Phase::RetryCancel) {
    return;
  }
  if (phase_ == Phase::Active) {
    if (succeeded) {
      phase_ = Phase::Succeeded;
      return;
    }
    retry_after_s_ = now_s + 1.0;
  }
  phase_ = Phase::Idle;
}

std::optional<Pose2D> NavDispatcher::ActiveGoal() const {
  return phase_ == Phase::Active ? std::optional<Pose2D>(sent_.pose) : std::nullopt;
}

std::optional<MissionGoal> NavDispatcher::Completed() const {
  return phase_ == Phase::Succeeded ? std::optional<MissionGoal>(sent_) : std::nullopt;
}

}  // namespace sentry_decision
