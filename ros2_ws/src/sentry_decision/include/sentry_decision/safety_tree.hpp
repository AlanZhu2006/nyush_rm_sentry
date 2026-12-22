#pragma once

#include "sentry_decision/waypoint_scheduler.hpp"

#include <behaviortree_cpp_v3/bt_factory.h>
#include <nlohmann/json_fwd.hpp>

namespace sentry_decision {

using SafetyDecision = MissionDecision;

// Both modes use the same reactive fallback. All references must outlive the tree.
// Observer mode retains the safety monitor's hold diagnoses and never proposes motion.
void RegisterSafetyNodes(BT::BehaviorTreeFactory &factory, const SafetyReport &report,
                         SafetyDecision &decision);
void RegisterMissionNodes(BT::BehaviorTreeFactory &factory, WaypointScheduler &scheduler,
                          const MissionInputs &inputs, MissionDecision &decision);
nlohmann::json StateMessage(const SafetyReport &report, const MissionDecision &decision);
nlohmann::json SpinMessage(const MissionDecision &decision);

}  // namespace sentry_decision
