#pragma once

#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <string_view>

namespace sentry_decision {

inline constexpr double kUnseen = -std::numeric_limits<double>::infinity();

struct Pose2D {
  double x = 0, y = 0, yaw = 0;
};

struct RefereeState {
  bool online;
  int game_progress;
  int current_hp;
  int max_hp;
  int barrel_heat;
  int barrel_heat_limit;
  double stamp_s;
  std::string team = "unknown";
  int stage_remain_time_s = 0;
  int robot_id = 0;
  int hurt_armor_id = -1;
  int hurt_type = -1;
  int hurt_counter = -1;  // Absent on older bridges.
  double buffer_energy_j = 0.0;
};

// Decode the safety fields from bridge JSON. A missing or mistyped field invalidates the sample.
std::optional<RefereeState> ParseReferee(std::string_view payload);
std::optional<bool> ParseLinkHealth(std::string_view payload);

struct SafetyConfig {
  double retreat_hp_ratio = 0.32;
  double recover_hp_ratio = 0.78;
  double data_timeout_s = 0.60;
  double map_cmd_timeout_s = 15.0;
  double referee_grace_s = 1.5;
};

struct SpeedSample {
  double speed_m_s = 0.0;
  double stamp_s = kUnseen;
};

// All sample times are in the same monotonic time base as Evaluate().
struct SafetyInputs {
  bool icp_ready = false;
  bool map_tf_fresh = false;
  bool link_ok = false;
  double link_stamp_s = kUnseen;
  double primary_stamp_s = kUnseen;
  double secondary_stamp_s = kUnseen;
  double operator_stamp_s = kUnseen;
  Pose2D robot_pose;
  std::optional<Pose2D> active_goal;  // Accepted, executing Nav2 goal only.
};

struct SafetyReport {
  bool localized = false;
  bool referee_online = false;
  bool match_active = false;
  bool sensors_ready = false;
  bool link_ready = false;
  bool primary_ready = false;
  bool secondary_ready = false;
  bool low_hp = false;
  bool heat_critical = false;
  bool stuck = false;
  bool operator_command_fresh = false;
  std::optional<double> threat_bearing;  // Relative to the chassis at contact, CCW radians.
  double contact_stamp_s = kUnseen;
  int spin_direction = 1;
};

// Stateful telemetry checks only. The engine has no ROS or hardware dependencies.
class TacticalEngine {
public:
  explicit TacticalEngine(SafetyConfig config = {});
  // Access the accepted sample only, excluding duplicates and out-of-order telemetry.
  const std::optional<RefereeState> &Referee() const { return referee_; }
  // Malformed packets cannot refresh telemetry, but an explicit match exit still stops motion.
  bool ObserveRefereePacket(std::string_view payload, double now_s);
  void ObserveReferee(std::optional<RefereeState> sample, double now_s);
  // Feed each velocity sample so a brief stop or movement between tree ticks breaks continuity.
  void ObserveCommand(SpeedSample sample);
  void ObserveOdometry(SpeedSample sample);
  void ObserveGoalAbort(double now_s);
  SafetyReport Evaluate(const SafetyInputs &inputs, double now_s);

private:
  void ResetMatch();
  bool RefereeFresh(double now_s) const;
  bool GoalStalled(const SafetyInputs &inputs, bool ready, double now_s);

  SafetyConfig config_;
  std::optional<RefereeState> referee_;
  double referee_stamp_s_ = kUnseen;
  double last_referee_source_s_ = kUnseen;
  double last_contact_s_ = kUnseen;
  double contact_bearing_ = 0;
  int spin_direction_ = -1;
  struct PositionSample {
    double stamp_s;
    Pose2D pose;
  };
  std::deque<PositionSample> progress_;
  std::optional<Pose2D> tracked_goal_;
  SpeedSample command_, odom_;
  bool low_hp_ = false;
  std::optional<double> mismatch_since_;
  double last_tick_s_ = kUnseen;
  double previous_abort_s_ = kUnseen;
  double last_abort_s_ = kUnseen;
};

}  // namespace sentry_decision
