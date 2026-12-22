#include "sentry_decision/safety_tree.hpp"

#include <nlohmann/json.hpp>

namespace sentry_decision {

void RegisterMissionNodes(BT::BehaviorTreeFactory &factory, WaypointScheduler &scheduler,
                          const MissionInputs &inputs, MissionDecision &decision) {
  const auto action = [&](const char *id, WaypointScheduler::Branch branch) {
    factory.registerSimpleAction(id, [&, branch](BT::TreeNode &) {
      auto result = (scheduler.*branch)(inputs);
      if (!result) {
        return BT::NodeStatus::FAILURE;
      }
      decision = std::move(*result);
      return BT::NodeStatus::SUCCESS;
    });
  };
  action("PublishHold", &WaypointScheduler::PublishHold);
  action("DispatchStuckEscape", &WaypointScheduler::DispatchStuckEscape);
  action("DispatchServiceReturn", &WaypointScheduler::DispatchServiceReturn);
  action("DispatchEvade", &WaypointScheduler::DispatchEvade);
  action("DispatchOperatorGoal", &WaypointScheduler::DispatchOperatorGoal);
  action("DispatchUtilityGoal", &WaypointScheduler::DispatchUtilityGoal);
}

void RegisterSafetyNodes(BT::BehaviorTreeFactory &factory, const SafetyReport &report,
                         SafetyDecision &decision) {
  factory.registerSimpleAction("PublishHold", [&](BT::TreeNode &) {
    decision = {};
    if (!report.localized) {
      decision.state = "HOLD";
    } else if (!report.match_active) {
      decision.state = "STANDBY_HOLD";
    } else if (!report.sensors_ready) {
      decision.state = "SENSOR_HOLD";
    } else {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  });
  factory.registerSimpleAction("DispatchStuckEscape", [&](BT::TreeNode &) {
    decision.state = "STUCK_HOLD";
    return report.stuck ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("DispatchServiceReturn", [&](BT::TreeNode &) {
    decision.state = "LOW_HP_HOLD";
    return report.low_hp ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("DispatchEvade", [](BT::TreeNode &) {
    return BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("DispatchOperatorGoal", [](BT::TreeNode &) {
    return BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("DispatchUtilityGoal", [&](BT::TreeNode &) {
    if (report.heat_critical) {
      decision.state = "HEAT_HOLD";
    } else {
      decision.state = "READY";
      decision.max_speed_m_s = report.primary_ready && report.secondary_ready ? 2.2 : 1.0;
    }
    return BT::NodeStatus::SUCCESS;
  });
}

nlohmann::json StateMessage(const SafetyReport &report, const MissionDecision &decision) {
  nlohmann::json goal = nullptr;
  if (decision.target_pose) {
    const auto &p = *decision.target_pose;
    goal = {{"frame_id", "map"}, {"x", p.x}, {"y", p.y}, {"yaw", p.yaw}};
  }
  return {{"state", decision.state}, {"objective", decision.objective}, {"goal", goal},
          {"max_speed_m_s", decision.max_speed_m_s}, {"should_cancel_nav", decision.should_cancel_nav},
          {"utilities", decision.utilities},
          {"threat_bearing", report.threat_bearing ? nlohmann::json(*report.threat_bearing)
                                                   : nlohmann::json(nullptr)},
          {"stuck", report.stuck}, {"operator_command_fresh", report.operator_command_fresh},
          {"safety_flags", {{"localization_ready", report.localized},
                            {"referee_online", report.referee_online},
                            {"match_active", report.match_active},
                            {"sensors_ready", report.sensors_ready},
                            {"link_ready", report.link_ready},
                            {"primary_lidar_ready", report.primary_ready},
                            {"secondary_lidar_ready", report.secondary_ready},
                            {"low_hp", report.low_hp}, {"heat_critical", report.heat_critical}}}};
}

nlohmann::json SpinMessage(const MissionDecision &decision) {
  return {{"mode", decision.spin_mode}, {"base_wz_rad_s", decision.base_wz_rad_s},
          {"amp_wz_rad_s", decision.amp_wz_rad_s}, {"freq_hz", decision.freq_hz},
          {"direction", decision.direction}, {"max_speed_m_s", decision.max_speed_m_s},
          {"power_boost", decision.power_boost}, {"spin_priority", decision.spin_priority}};
}

}  // namespace sentry_decision
