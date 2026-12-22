#pragma once

#include "sentry_decision/tactical_engine.hpp"

#include <cstdint>
#include <map>
#include <set>
#include <vector>

namespace sentry_decision {

struct ArenaZones {
  Pose2D service_zone, central_zone, outpost_zone, base_zone;
  std::vector<Pose2D> patrol_waypoints;
};
using ArenaProfiles = std::map<std::string, ArenaZones>;

// Load map-frame poses in metres and radians. Invalid profiles fail at startup.
ArenaProfiles LoadArenaZones(const std::string &path);

struct Obstacle {
  double x, y, radius;
};
struct ObstacleSample {
  double stamp_s;
  std::vector<Obstacle> obstacles;
};
std::optional<ObstacleSample> ParseObstacles(std::string_view payload);

struct OperatorGoal {
  Pose2D pose;
  double stamp_s;
};

struct MissionGoal {
  std::string objective;
  Pose2D pose;
};

// Static map used to check the swept footprint of short relocation goals.
struct ArenaMap {
  Pose2D origin;
  double resolution;
  std::uint32_t width, height;
  std::vector<std::int8_t> cells;
};

struct MissionInputs {
  SafetyReport safety;
  RefereeState referee{};
  Pose2D robot;
  double command_heading_rad = 0;  // Direction of blocked translation in map.
  std::vector<Obstacle> obstacles;
  std::optional<OperatorGoal> operator_goal;
  std::optional<MissionGoal> completed_goal;  // Success reported by the current Nav2 goal.
  double now_s = 0;  // Monotonic seconds.
  std::optional<ArenaMap> map;
};

struct SchedulerConfig {
  std::string arena_profile = "auto";
  double switch_margin = 0.15;
  double min_dwell_s = 3.0;
  double cruise_wz_rad_s = 0.6;
};

struct MissionDecision {
  std::string state = "HOLD";
  std::string objective = "none";
  std::optional<Pose2D> target_pose;
  bool should_cancel_nav = true;
  double max_speed_m_s = 0.0;
  std::string spin_mode = "OFF";
  double base_wz_rad_s = 0.0;
  double amp_wz_rad_s = 0.0;
  double freq_hz = 0.6;
  int direction = 1;
  bool power_boost = false;
  bool spin_priority = false;
  std::map<std::string, double> utilities;
};

// Compare against the last sent goal so small shifts accumulate.
bool GoalChanged(const MissionGoal &sent, const MissionGoal &desired);

class WaypointScheduler {
public:
  WaypointScheduler(ArenaProfiles profiles, SchedulerConfig config = {});
  MissionDecision Decide(const MissionInputs &inputs);
  bool Blacklisted(const Pose2D &point, double now_s) const;

  // The reactive tree evaluates these guards in order, stopping at the first decision.
  using Branch = std::optional<MissionDecision> (WaypointScheduler::*)(const MissionInputs &);
  std::optional<MissionDecision> PublishHold(const MissionInputs &inputs);
  std::optional<MissionDecision> DispatchStuckEscape(const MissionInputs &inputs);
  std::optional<MissionDecision> DispatchServiceReturn(const MissionInputs &inputs);
  std::optional<MissionDecision> DispatchEvade(const MissionInputs &inputs);
  std::optional<MissionDecision> DispatchOperatorGoal(const MissionInputs &inputs);
  std::optional<MissionDecision> DispatchUtilityGoal(const MissionInputs &inputs);

private:
  bool RouteBlocked(const MissionInputs &in, const Pose2D &target) const;
  std::optional<Pose2D> Relocate(const MissionInputs &in, double heading, int side,
                                 double distance) const;
  std::optional<Pose2D> Detour(const MissionInputs &in);
  MissionDecision Navigate(const MissionInputs &inputs, const std::string &state,
                           const std::string &objective, Pose2D pose, double speed) const;
  struct BlockedZone {
    Pose2D center;
    double until_s;
  };
  ArenaProfiles profiles_;
  SchedulerConfig config_;
  std::optional<std::string> team_prefix_;
  std::string profile_, active_;
  double active_since_s_ = kUnseen;
  double arrived_s_ = kUnseen;
  std::size_t patrol_index_ = 0;
  std::set<std::string> visited_;
  std::vector<BlockedZone> blocked_;
  std::optional<Pose2D> escape_;
  std::optional<Pose2D> detour_;
  double escape_until_s_ = kUnseen;
  bool was_stuck_ = false;
  std::optional<Pose2D> evade_;
  double evade_stamp_s_ = kUnseen;
  double completed_operator_s_ = kUnseen;
};

}  // namespace sentry_decision
