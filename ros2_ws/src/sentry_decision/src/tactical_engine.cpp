#include "sentry_decision/tactical_engine.hpp"

#include <cmath>
#include <stdexcept>
#include <nlohmann/json.hpp>

namespace sentry_decision {
namespace {

constexpr double kMinCommand = 0.25;
constexpr double kMaxStalledSpeed = 0.06;
constexpr double kProgressWindowS = 2.5;
constexpr double kContactDurationS = 1.5;
constexpr double kPi = 3.141592653589793;

bool Fresh(double stamp_s, double now_s, double timeout_s) {
  const double age = now_s - stamp_s;
  return age >= 0 && age <= timeout_s;
}

bool ValidSpeed(const SpeedSample &sample, double now_s, double timeout_s) {
  return Fresh(sample.stamp_s, now_s, timeout_s) &&
         std::isfinite(sample.speed_m_s) && sample.speed_m_s >= 0.0;
}

std::optional<RefereeState> DecodeReferee(const nlohmann::json &doc) {
  if (!doc.is_object() || !doc.contains("referee_online") ||
      !doc["referee_online"].is_boolean() || !doc.contains("stamp_s") ||
      !doc["stamp_s"].is_number() || !std::isfinite(doc["stamp_s"].get<double>()) ||
      doc["stamp_s"] < 0) {
    return std::nullopt;
  }
  for (const char *key : {"game_progress", "current_hp", "max_hp", "barrel_heat",
                          "barrel_heat_limit", "stage_remain_time_s", "robot_id"}) {
    if (!doc.contains(key) || !doc[key].is_number_integer() ||
        doc[key] < 0 || doc[key] > 65535) {
      return std::nullopt;
    }
  }
  if (!doc.contains("team") || (doc["team"] != "red" && doc["team"] != "blue" &&
      doc["team"] != "unknown") || doc["robot_id"] > 255 ||
      doc["game_progress"] > 5 || doc["current_hp"] > doc["max_hp"]) {
    return std::nullopt;
  }
  RefereeState state{doc["referee_online"].get<bool>(), doc["game_progress"].get<int>(),
                      doc["current_hp"].get<int>(), doc["max_hp"].get<int>(),
                      doc["barrel_heat"].get<int>(), doc["barrel_heat_limit"].get<int>(),
                      doc["stamp_s"].get<double>(), doc["team"].get<std::string>(),
                      doc["stage_remain_time_s"].get<int>(), doc["robot_id"].get<int>()};
  if (doc.contains("buffer_energy_j")) {
    const auto &energy = doc["buffer_energy_j"];
    if (!energy.is_number() || energy < 0 || energy > 255) {
      return std::nullopt;
    }
    state.buffer_energy_j = energy.get<double>();
  }
  if (doc.contains("hurt_counter") || doc.contains("hurt_type") || doc.contains("hurt_armor_id")) {
    for (const char *key : {"hurt_counter", "hurt_type", "hurt_armor_id"}) {
      if (!doc.contains(key) || !doc[key].is_number_integer() || doc[key] < 0 || doc[key] > 255) {
        return std::nullopt;
      }
    }
    if (doc["hurt_type"] > 15 || doc["hurt_armor_id"] > 15) {
      return std::nullopt;
    }
    state.hurt_counter = doc["hurt_counter"].get<int>();
    state.hurt_type = doc["hurt_type"].get<int>();
    state.hurt_armor_id = doc["hurt_armor_id"].get<int>();
  }
  return state;
}

}  // namespace

std::optional<RefereeState> ParseReferee(std::string_view payload) {
  return DecodeReferee(nlohmann::json::parse(payload, nullptr, false));
}

std::optional<bool> ParseLinkHealth(std::string_view payload) {
  const auto doc = nlohmann::json::parse(payload, nullptr, false);
  if (!doc.is_object() || !doc.contains("usb") || !doc["usb"].is_object()) {
    return std::nullopt;
  }
  const auto &usb = doc["usb"];
  if (!usb.contains("connected") || !usb["connected"].is_boolean() ||
      !usb.contains("telemetry_fresh") || !usb["telemetry_fresh"].is_boolean()) {
    return std::nullopt;
  }
  return usb["connected"].get<bool>() && usb["telemetry_fresh"].get<bool>();
}

TacticalEngine::TacticalEngine(SafetyConfig config) : config_(config) {
  if (!(0.0 < config.retreat_hp_ratio && config.retreat_hp_ratio < config.recover_hp_ratio &&
        config.recover_hp_ratio <= 1.0) || !std::isfinite(config.data_timeout_s) ||
      config.data_timeout_s <= 0 || !std::isfinite(config.map_cmd_timeout_s) ||
      config.map_cmd_timeout_s <= 0 || !std::isfinite(config.referee_grace_s) ||
      config.referee_grace_s <= 0) {
    throw std::invalid_argument("Invalid HP thresholds or telemetry timeout");
  }
}

bool TacticalEngine::RefereeFresh(double now_s) const {
  return referee_ && referee_->online && Fresh(referee_stamp_s_, now_s,
      referee_->game_progress == 4 ? config_.referee_grace_s : config_.data_timeout_s);
}

void TacticalEngine::ResetMatch() {
  low_hp_ = false;
  last_contact_s_ = kUnseen;
  spin_direction_ = -1;
  progress_.clear();
  mismatch_since_.reset();
  previous_abort_s_ = last_abort_s_ = kUnseen;
}

bool TacticalEngine::ObserveRefereePacket(std::string_view payload, double now_s) {
  const auto doc = nlohmann::json::parse(payload, nullptr, false);
  const auto sample = DecodeReferee(doc);
  if (!sample && doc.contains("game_progress") && doc["game_progress"].is_number_integer() &&
      doc["game_progress"] >= 0 && doc["game_progress"] <= 5 && doc["game_progress"] != 4) {
    referee_.reset();
    ResetMatch();
    return false;
  }
  ObserveReferee(sample, now_s);
  return sample.has_value();
}

void TacticalEngine::ObserveReferee(std::optional<RefereeState> sample, double now_s) {
  // Only a valid advancing packet can extend the grace window. A reported phase
  // change takes precedence over the online bit.
  if (!sample || (!sample->online && sample->game_progress == 4)) {
    if (!RefereeFresh(now_s) || referee_->game_progress != 4) {
      referee_.reset();
    }
    return;
  }
  // The bridge JSON does not specify a clock epoch. Age locally and require its source
  // stamp to advance. After a source clock restart, wait for a second advancing sample.
  if (sample->stamp_s <= last_referee_source_s_) {
    if (sample->stamp_s < last_referee_source_s_ && !RefereeFresh(now_s)) {
      last_referee_source_s_ = sample->stamp_s;
      referee_.reset();
    }
    return;
  }
  // Compare consecutive accepted samples, including events between tree ticks.
  // The bridge reports an 8-bit counter. Baseline on startup or a new match.
  if (!RefereeFresh(now_s) || sample->robot_id != referee_->robot_id || sample->team != referee_->team) {
    last_contact_s_ = kUnseen;
  } else if (sample->game_progress == 4 && referee_->game_progress == 4 &&
             referee_->hurt_counter >= 0 && sample->hurt_counter >= 0 &&
             sample->hurt_type == 0 && sample->hurt_armor_id >= 0 && sample->hurt_armor_id < 4) {
    const int delta = (sample->hurt_counter - referee_->hurt_counter + 256) % 256;
    if (delta > 0 && delta < 128) {
      constexpr double bearings[] = {0, kPi / 2, kPi, -kPi / 2};
      contact_bearing_ = bearings[sample->hurt_armor_id];
      last_contact_s_ = now_s;
      spin_direction_ = -spin_direction_;
    }
  }
  last_referee_source_s_ = sample->stamp_s;
  referee_ = sample;
  referee_stamp_s_ = now_s;
  if (sample->game_progress != 4) {
    ResetMatch();
  } else if (sample->max_hp > 0) {
    const double hp_ratio = static_cast<double>(sample->current_hp) / sample->max_hp;
    if (hp_ratio < config_.retreat_hp_ratio) {
      low_hp_ = true;
    } else if (hp_ratio >= config_.recover_hp_ratio) {
      low_hp_ = false;
    }
  }
}

void TacticalEngine::ObserveCommand(SpeedSample sample) {
  if (!Fresh(command_.stamp_s, sample.stamp_s, config_.data_timeout_s) ||
      !std::isfinite(sample.speed_m_s) || sample.speed_m_s <= kMinCommand) {
    mismatch_since_.reset();
  }
  command_ = sample;
}

void TacticalEngine::ObserveOdometry(SpeedSample sample) {
  if (!Fresh(odom_.stamp_s, sample.stamp_s, config_.data_timeout_s) ||
      !std::isfinite(sample.speed_m_s) || sample.speed_m_s < 0 ||
      sample.speed_m_s >= kMaxStalledSpeed) {
    mismatch_since_.reset();
  }
  odom_ = sample;
}

void TacticalEngine::ObserveGoalAbort(double now_s) {
  if (!RefereeFresh(now_s) || referee_->game_progress != 4) {
    return;
  }
  previous_abort_s_ = last_abort_s_;
  last_abort_s_ = now_s;
}

bool TacticalEngine::GoalStalled(const SafetyInputs &inputs, bool ready, double now_s) {
  const auto &robot = inputs.robot_pose;
  const auto &goal = inputs.active_goal;
  if (!ready || !goal || !std::isfinite(robot.x) || !std::isfinite(robot.y) ||
      !std::isfinite(goal->x) || !std::isfinite(goal->y) ||
      std::hypot(goal->x - robot.x, goal->y - robot.y) <= 0.40) {
    progress_.clear();
    tracked_goal_.reset();
    return false;
  }
  if (!tracked_goal_ || tracked_goal_->x != goal->x || tracked_goal_->y != goal->y) {
    progress_.clear();
    tracked_goal_ = goal;
  }
  // Net displacement over a sliding window catches oscillation as well as a full stop.
  progress_.push_back({now_s, robot});
  while (progress_.size() > 1 && now_s - progress_[1].stamp_s >= kProgressWindowS) {
    progress_.pop_front();
  }
  const auto &start = progress_.front();
  return now_s - start.stamp_s >= kProgressWindowS &&
         std::hypot(robot.x - start.pose.x, robot.y - start.pose.y) < 0.10;
}

SafetyReport TacticalEngine::Evaluate(const SafetyInputs &inputs, double now_s) {
  SafetyReport report;
  const double timeout = config_.data_timeout_s;
  const bool odom_fresh = ValidSpeed(odom_, now_s, timeout);
  report.localized = inputs.icp_ready && inputs.map_tf_fresh && odom_fresh;
  report.referee_online = RefereeFresh(now_s);
  report.match_active = report.referee_online && referee_->game_progress == 4;
  report.primary_ready = Fresh(inputs.primary_stamp_s, now_s, timeout);
  report.secondary_ready = Fresh(inputs.secondary_stamp_s, now_s, timeout);
  report.link_ready = inputs.link_ok && Fresh(inputs.link_stamp_s, now_s, timeout);
  report.sensors_ready = report.link_ready && (report.primary_ready || report.secondary_ready) &&
                         report.referee_online && referee_->max_hp > 0;
  report.low_hp = low_hp_;
  report.heat_critical = report.referee_online && referee_->barrel_heat_limit > 0 &&
                         100 * referee_->barrel_heat >= 85 * referee_->barrel_heat_limit;
  report.operator_command_fresh = Fresh(inputs.operator_stamp_s, now_s, config_.map_cmd_timeout_s);
  const bool ready = report.match_active && report.localized && report.sensors_ready;
  if (ready && Fresh(last_contact_s_, now_s, kContactDurationS)) {
    report.threat_bearing = contact_bearing_;
    report.contact_stamp_s = last_contact_s_;
    report.spin_direction = spin_direction_;
  }

  if (!Fresh(last_tick_s_, now_s, timeout)) {
    mismatch_since_.reset();
    progress_.clear();
  }
  last_tick_s_ = now_s;
  const bool mismatch = ready &&
                        ValidSpeed(command_, now_s, timeout) &&
                        command_.speed_m_s > kMinCommand && odom_.speed_m_s < kMaxStalledSpeed;
  if (!mismatch) {
    mismatch_since_.reset();
  } else if (!mismatch_since_) {
    mismatch_since_ = now_s;
  }
  const bool stalled = mismatch_since_ && now_s - *mismatch_since_ >= 0.65;
  const bool repeated_abort = Fresh(previous_abort_s_, now_s, 6.0) && Fresh(last_abort_s_, now_s, 6.0);
  report.stuck = GoalStalled(inputs, ready, now_s) || stalled || (report.match_active && repeated_abort);
  return report;
}

}  // namespace sentry_decision
