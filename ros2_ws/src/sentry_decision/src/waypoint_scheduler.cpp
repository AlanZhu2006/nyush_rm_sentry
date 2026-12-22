#include "sentry_decision/waypoint_scheduler.hpp"

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace sentry_decision {
namespace {

constexpr double kArrivalM = 0.20;
constexpr double kEscapeM = 0.85;
constexpr double kBlacklistM = 1.2;
constexpr double kBlacklistS = 10.0;
constexpr double kFootprintM = 0.39;  // Circumscribed radius of the 0.55 m square.
constexpr double kPi = 3.141592653589793;

bool Valid(const Pose2D &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}

double Distance(const Pose2D &a, const Pose2D &b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

// An overlapping start may move out of a blocked disk, never deeper into it.
bool Intersects(const Pose2D &a, const Pose2D &b, const Pose2D &center, double radius) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double dot = (center.x - a.x) * dx + (center.y - a.y) * dy;
  if (dot <= 1e-12) {
    return Distance(b, center) <= radius;
  }
  const double t = std::min(1.0, dot / (dx * dx + dy * dy));
  return std::hypot(center.x - a.x - t * dx, center.y - a.y - t * dy) <= radius;
}

bool WallInPath(const ArenaMap &map, const Pose2D &start, const Pose2D &goal) {
  if (!Valid(map.origin) || !std::isfinite(map.resolution) || map.resolution <= 0 ||
      map.cells.size() != static_cast<std::size_t>(map.width) * map.height) {
    return true;
  }
  const double c = std::cos(map.origin.yaw), s = std::sin(map.origin.yaw);
  const auto local = [&](const Pose2D &p) {
    const double x = p.x - map.origin.x, y = p.y - map.origin.y;
    return Pose2D{c * x + s * y, -s * x + c * y};
  };
  const auto a = local(start), b = local(goal);
  const double cell = map.resolution;
  const double x0 = std::min(a.x, b.x) - kFootprintM, y0 = std::min(a.y, b.y) - kFootprintM;
  const double x1 = std::max(a.x, b.x) + kFootprintM, y1 = std::max(a.y, b.y) + kFootprintM;
  if (!(x0 >= 0 && y0 >= 0 && x1 < map.width * cell && y1 < map.height * cell)) {
    return true;
  }
  // Test only the swept bounding box. Include the half-diagonal of each cell.
  const double radius = kFootprintM + cell * std::sqrt(0.5);
  for (std::size_t y = y0 / cell; y <= y1 / cell; ++y) {
    for (std::size_t x = x0 / cell; x <= x1 / cell; ++x) {
      const auto value = map.cells[y * map.width + x];
      if ((value < 0 || value >= 50) &&
          Intersects(a, b, {(x + 0.5) * cell, (y + 0.5) * cell}, radius)) {
        return true;
      }
    }
  }
  return false;
}

bool ClearRelocation(const MissionInputs &in, const Pose2D &target) {
  return (!in.map || !WallInPath(*in.map, in.robot, target)) &&
         std::none_of(in.obstacles.begin(), in.obstacles.end(), [&](const Obstacle &o) {
           return Intersects(in.robot, target, {o.x, o.y}, o.radius + kFootprintM);
         });
}

bool Reached(const MissionInputs &in, const std::string &objective, const Pose2D &target) {
  return Distance(in.robot, target) <= kArrivalM ||
         (in.completed_goal && !GoalChanged(*in.completed_goal, {objective, target}));
}

double Clearance(const Pose2D &p, const std::vector<Obstacle> &obstacles) {
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto &o : obstacles) {
    nearest = std::min(nearest, std::hypot(p.x - o.x, p.y - o.y) - o.radius);
  }
  return nearest;
}

Pose2D ReadPose(const YAML::Node &node, std::optional<double> default_yaw = std::nullopt) {
  if (!node.IsSequence() || (node.size() != 3 && !(node.size() == 2 && default_yaw))) {
    throw std::invalid_argument("Expected [x, y, yaw] in arena profile");
  }
  Pose2D pose{node[0].as<double>(), node[1].as<double>(),
              node.size() == 3 ? node[2].as<double>() : *default_yaw};
  if (!Valid(pose)) {
    throw std::invalid_argument("Non-finite arena coordinate");
  }
  return pose;
}

}  // namespace

ArenaProfiles LoadArenaZones(const std::string &path) {
  const auto root = YAML::LoadFile(path);
  if (!root.IsMap() || root.size() == 0) {
    throw std::invalid_argument("Expected named arena profiles in " + path);
  }
  ArenaProfiles profiles;
  const auto load = [&](const std::string &name, const YAML::Node &zone) {
    ArenaZones arena{ReadPose(zone["service_zone"]), ReadPose(zone["central_zone"]),
                     ReadPose(zone["outpost_zone"]), ReadPose(zone["base_zone"]), {}};
    const auto patrol = zone["patrol"] ? zone["patrol"] : zone["patrol_waypoints"];
    if (!patrol.IsSequence() || patrol.size() == 0) {
      throw std::invalid_argument("Missing patrol waypoints in " + name);
    }
    for (const auto &point : patrol) {
      arena.patrol_waypoints.push_back(ReadPose(point, arena.base_zone.yaw));
    }
    if (!profiles.emplace(name, std::move(arena)).second) {
      throw std::invalid_argument("Duplicate arena profile " + name);
    }
  };
  for (const auto &entry : root) {
    const auto name = entry.first.as<std::string>();
    if (entry.second["red"] || entry.second["blue"]) {
      load(name + "/red", entry.second["red"]);
      load(name + "/blue", entry.second["blue"]);
    } else {
      load(name, entry.second);
    }
  }
  return profiles;
}

std::optional<ObstacleSample> ParseObstacles(std::string_view payload) {
  const auto doc = nlohmann::json::parse(payload, nullptr, false);
  if (!doc.is_object() || !doc.contains("frame_id") || doc["frame_id"] != "map" ||
      !doc.contains("stamp_s") || !doc["stamp_s"].is_number() || doc["stamp_s"] < 0 ||
      !doc.contains("obstacles") || !doc["obstacles"].is_array()) {
    return std::nullopt;
  }
  ObstacleSample sample{doc["stamp_s"].get<double>(), {}};
  for (const auto &entry : doc["obstacles"]) {
    if (!entry.contains("x") || !entry["x"].is_number() ||
        !entry.contains("y") || !entry["y"].is_number() ||
        !entry.contains("radius") || !entry["radius"].is_number() || entry["radius"] < 0) {
      return std::nullopt;
    }
    sample.obstacles.push_back({entry["x"].get<double>(), entry["y"].get<double>(),
                                entry["radius"].get<double>()});
  }
  return sample;
}

bool GoalChanged(const MissionGoal &sent, const MissionGoal &desired) {
  return sent.objective != desired.objective || Distance(sent.pose, desired.pose) > 0.35;
}

WaypointScheduler::WaypointScheduler(ArenaProfiles profiles, SchedulerConfig config)
    : profiles_(std::move(profiles)), config_(std::move(config)) {
  const auto &name = config_.arena_profile;
  if (name == "auto" || !profiles_.count(name)) {
    team_prefix_ = name == "auto" ? "" : name + "/";
  }
  if (team_prefix_ && (!profiles_.count(*team_prefix_ + "red") ||
                       !profiles_.count(*team_prefix_ + "blue"))) {
    throw std::invalid_argument("Missing arena profile for " + name);
  }
  for (const auto &entry : profiles_) {
    if (entry.second.patrol_waypoints.empty()) {
      throw std::invalid_argument("Empty patrol in " + entry.first);
    }
  }
  if (!(config_.switch_margin >= 0 && config_.switch_margin <= 1) ||
      !std::isfinite(config_.min_dwell_s) || config_.min_dwell_s < 0 ||
      !std::isfinite(config_.cruise_wz_rad_s) || config_.cruise_wz_rad_s < 0) {
    throw std::invalid_argument("Invalid utility hysteresis or cruise rate");
  }
}

MissionDecision WaypointScheduler::Decide(const MissionInputs &in) {
  for (auto branch : {&WaypointScheduler::PublishHold, &WaypointScheduler::DispatchStuckEscape,
                      &WaypointScheduler::DispatchServiceReturn, &WaypointScheduler::DispatchEvade,
                      &WaypointScheduler::DispatchOperatorGoal,
                      &WaypointScheduler::DispatchUtilityGoal}) {
    if (auto result = (this->*branch)(in)) {
      return *result;
    }
  }
  return {};
}

bool WaypointScheduler::Blacklisted(const Pose2D &point, double now_s) const {
  return std::any_of(blocked_.begin(), blocked_.end(), [&](const BlockedZone &zone) {
    return now_s < zone.until_s && Distance(point, zone.center) <= kBlacklistM;
  });
}

bool WaypointScheduler::RouteBlocked(const MissionInputs &in, const Pose2D &target) const {
  // The escape ends inside the destination blacklist. Leave room to depart
  // tangentially, but reject segments that cut back through the wedge.
  return Blacklisted(target, in.now_s) ||
         std::any_of(blocked_.begin(), blocked_.end(), [&](const BlockedZone &zone) {
           return in.now_s < zone.until_s && Intersects(in.robot, target, zone.center, 0.60);
         });
}

std::optional<Pose2D> WaypointScheduler::Relocate(const MissionInputs &in, double heading,
                                                 int side, double distance) const {
  // Prefer a tangent. Try diagonally back when both tangents run into walls.
  for (double angle : {kPi / 2, 3 * kPi / 4}) {
    std::optional<Pose2D> best;
    for (int sign : {side, -side}) {
      const double yaw = heading + sign * angle;
      Pose2D candidate{in.robot.x + distance * std::cos(yaw),
                       in.robot.y + distance * std::sin(yaw), in.robot.yaw};
      if (!RouteBlocked(in, candidate) && ClearRelocation(in, candidate) &&
          (!best || Clearance(candidate, in.obstacles) > Clearance(*best, in.obstacles))) {
        best = candidate;
      }
    }
    if (best) {
      return best;
    }
  }
  return std::nullopt;
}

std::optional<Pose2D> WaypointScheduler::Detour(const MissionInputs &in) {
  if (blocked_.empty()) {
    return std::nullopt;
  }
  // All direct approaches cross the wedge. Take one fixed lateral step
  // outside the blacklist, then reassess the original objectives.
  if (!detour_) {
    const auto &wedge = blocked_.back().center;
    const double heading = std::atan2(wedge.y - in.robot.y, wedge.x - in.robot.x);
    detour_ = Relocate(in, heading, 1, kBlacklistM + kArrivalM);
  }
  if (detour_ && !Reached(in, "detour", *detour_) && !RouteBlocked(in, *detour_) &&
      ClearRelocation(in, *detour_)) {
    return detour_;
  }
  return std::nullopt;
}

MissionDecision WaypointScheduler::Navigate(const MissionInputs &in, const std::string &state,
                                           const std::string &objective, Pose2D pose,
                                           double speed) const {
  MissionDecision result;
  result.state = state;
  result.objective = objective;
  result.target_pose = pose;
  result.should_cancel_nav = false;
  const bool dual_lidar = in.safety.primary_ready && in.safety.secondary_ready;
  result.max_speed_m_s = std::min(speed, dual_lidar ? 2.2 : 1.0);
  if (in.safety.heat_critical) {
    result.max_speed_m_s = std::min(result.max_speed_m_s, 0.8);
  } else if (state == "EVADE") {
    result.spin_mode = "MODULATED";
    result.base_wz_rad_s = 1.6;
    result.amp_wz_rad_s = 0.75;
    result.direction = in.safety.spin_direction;
    result.freq_hz = result.direction > 0 ? 0.85 : 1.15;
    result.spin_priority = true;
    result.power_boost = in.referee.buffer_energy_j > 25;
  } else if (state == "UTILITY" || state == "SERVICE_RETURN") {
    if (config_.cruise_wz_rad_s > 0) {
      result.spin_mode = "CRUISE";
      result.base_wz_rad_s = config_.cruise_wz_rad_s;
    }
    result.power_boost = state == "SERVICE_RETURN" && in.referee.buffer_energy_j > 30;
  }
  return result;
}

std::optional<MissionDecision> WaypointScheduler::PublishHold(const MissionInputs &in) {
  const auto &report = in.safety;
  const auto name = team_prefix_ ? *team_prefix_ + in.referee.team : config_.arena_profile;
  if (!report.localized || !report.match_active || !report.sensors_ready ||
      !Valid(in.robot) || !std::isfinite(in.now_s) || !profiles_.count(name) ||
      (team_prefix_ && in.referee.team != "red" && in.referee.team != "blue")) {
    active_.clear();
    escape_.reset();
    evade_.reset();
    was_stuck_ = false;
    if (report.referee_online && !report.match_active) {
      profile_.clear();
    }
    return MissionDecision{};
  }
  if (name != profile_) {
    profile_ = name;
    active_.clear();
    visited_.clear();
    patrol_index_ = 0;
    blocked_.clear();
    escape_.reset();
    evade_.reset();
    was_stuck_ = false;
  }
  blocked_.erase(std::remove_if(blocked_.begin(), blocked_.end(),
    [&](const BlockedZone &zone) { return in.now_s >= zone.until_s; }), blocked_.end());
  return std::nullopt;
}

std::optional<MissionDecision> WaypointScheduler::DispatchStuckEscape(const MissionInputs &in) {
  // Freeze the blocked heading and destination. Motion clears the speed mismatch before arrival.
  if (in.safety.stuck && !was_stuck_ && !escape_) {
    const double heading = std::isfinite(in.command_heading_rad) ? in.command_heading_rad : in.robot.yaw;
    escape_ = Relocate(in, heading, 1, kEscapeM);
    detour_.reset();
    escape_until_s_ = in.now_s + 5.0;
    blocked_.push_back({in.robot, in.now_s + kBlacklistS});
    active_.clear();
  }
  was_stuck_ = in.safety.stuck;
  if (escape_ && (Reached(in, "stuck_escape", *escape_) || in.now_s >= escape_until_s_ ||
                  !ClearRelocation(in, *escape_))) {
    escape_.reset();
  }
  if (escape_) {
    return Navigate(in, "STUCK_ESCAPE", "stuck_escape", *escape_, 0.6);
  }
  if (in.safety.stuck) {
    return MissionDecision{};
  }
  return std::nullopt;
}

std::optional<MissionDecision> WaypointScheduler::DispatchServiceReturn(const MissionInputs &in) {
  if (!in.safety.low_hp) {
    return std::nullopt;
  }
  active_.clear();
  const auto &service = profiles_.at(profile_).service_zone;
  if (!RouteBlocked(in, service)) {
    return Navigate(in, "SERVICE_RETURN", "service_zone", service, 2.0);
  }
  // Stage on the nearest clear side until the direct approach reopens.
  std::optional<Pose2D> staging;
  for (int i = 0; i < 8; ++i) {
    const double angle = i * kPi / 4;
    Pose2D p{service.x + 1.5 * std::cos(angle), service.y + 1.5 * std::sin(angle), service.yaw};
    if (!RouteBlocked(in, p) && (!staging || Distance(in.robot, p) < Distance(in.robot, *staging)) &&
        ClearRelocation(in, p)) {
      staging = p;
    }
  }
  if (staging) {
    return Navigate(in, "SERVICE_RETURN", "service_staging", *staging, 2.0);
  }
  if (auto via = Detour(in)) {
    return Navigate(in, "SERVICE_RETURN", "detour", *via, 1.0);
  }
  return MissionDecision{};
}

std::optional<MissionDecision> WaypointScheduler::DispatchEvade(const MissionInputs &in) {
  if (!in.safety.threat_bearing || in.safety.heat_critical) {
    return std::nullopt;
  }
  // Freeze the map-frame target while the chassis spins under it.
  if (evade_stamp_s_ != in.safety.contact_stamp_s) {
    evade_stamp_s_ = in.safety.contact_stamp_s;
    evade_ = Relocate(in, in.robot.yaw + *in.safety.threat_bearing, in.safety.spin_direction,
                      kEscapeM);
  }
  if (!evade_ || !ClearRelocation(in, *evade_)) {
    return std::nullopt;
  }
  active_.clear();
  return Navigate(in, "EVADE", "evade", *evade_, 2.2);
}

std::optional<MissionDecision> WaypointScheduler::DispatchOperatorGoal(const MissionInputs &in) {
  const auto &goal = in.operator_goal;
  if (!in.safety.operator_command_fresh || !goal || !Valid(goal->pose) ||
      !(goal->stamp_s > completed_operator_s_)) {
    return std::nullopt;
  }
  if (Reached(in, "operator", goal->pose)) {
    completed_operator_s_ = goal->stamp_s;
    return std::nullopt;
  }
  if (RouteBlocked(in, goal->pose)) {
    return std::nullopt;
  }
  active_.clear();
  return Navigate(in, "OPERATOR_GOAL", "operator", goal->pose, 2.2);
}

std::optional<MissionDecision> WaypointScheduler::DispatchUtilityGoal(const MissionInputs &in) {
  const auto &zones = profiles_.at(profile_);
  const auto &patrol = zones.patrol_waypoints;
  const double hp = std::clamp(static_cast<double>(in.referee.current_hp) /
                               std::max(1, in.referee.max_hp), 0.0, 1.0);
  const double remaining = std::clamp(in.referee.stage_remain_time_s / 420.0, 0.0, 1.0);
  const bool hot = in.safety.heat_critical;

  struct Candidate {
    std::string name;
    double score;
    Pose2D pose;
    std::optional<std::size_t> patrol_index;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(3 + patrol.size());
  const auto add = [&](std::string name, Pose2D pose, double score,
                       std::optional<std::size_t> index = std::nullopt) {
    // Penalize congestion inside 3 m, measured from the nearest obstacle boundary.
    const double congestion = std::clamp(1.0 - Clearance(pose, in.obstacles) / 3.0, 0.0, 1.0);
    const double utility = RouteBlocked(in, pose)
        ? 0.0 : std::clamp(score - 0.60 * congestion, 0.0, 1.0);
    candidates.push_back({std::move(name), utility, pose, index});
  };
  add("central_zone", zones.central_zone, 0.44 + 0.30 * hp + 0.16 * remaining - (hot ? 0.60 : 0));
  add("outpost_zone", zones.outpost_zone, 0.42 + 0.20 * hp + 0.06 * remaining - (hot ? 0.38 : 0));
  add("base_zone", zones.base_zone, 0.36 + 0.24 * (1 - hp) + 0.32 * (1 - remaining) + (hot ? 0.20 : 0));
  for (std::size_t i = 0; i < patrol.size(); ++i) {
    const auto index = (patrol_index_ + i) % patrol.size();
    add("patrol_" + std::to_string(index), patrol[index],
        0.48 + 0.10 * (1 - hp) + (hot ? 0.26 : 0) + (i == 0 ? 0.20 : 0), index);
  }

  // Start zone dwell on arrival, independently of the travel-time hysteresis.
  bool dwelling = false;
  const Candidate *active = nullptr;
  for (const auto &c : candidates) {
    if (c.name == active_) {
      active = &c;
      if (Reached(in, c.name, c.pose)) {
        if (arrived_s_ == kUnseen) {
          arrived_s_ = in.now_s;
        }
        dwelling = !c.patrol_index && c.score > 0 && !hot &&
                   in.now_s - arrived_s_ < config_.min_dwell_s;
        if (!dwelling && visited_.insert(c.name).second && c.patrol_index) {
          patrol_index_ = (*c.patrol_index + 1) % patrol.size();
        }
      } else {
        arrived_s_ = kUnseen;
      }
      break;
    }
  }
  const auto unvisited = [&](const Candidate &c) {
    const bool preferred = !hot || c.patrol_index || c.name == "base_zone";
    return preferred && c.score > 0 && !visited_.count(c.name);
  };
  if (std::none_of(candidates.begin(), candidates.end(), unvisited)) {
    // Resume the safe loop even if a distant checkpoint is unavailable or heat stays high.
    const bool arrived = visited_.count(active_) != 0;
    visited_.clear();
    if (arrived) {
      visited_.insert(active_);
    }
  }

  MissionDecision decision;
  const Candidate *best = nullptr;
  for (auto &c : candidates) {
    if (visited_.count(c.name)) {
      c.score = 0;
    }
    decision.utilities[c.name] = c.score;
    if (c.score > 0 && (!best || c.score > best->score)) {
      best = &c;
    }
  }
  if (active && best && !RouteBlocked(in, active->pose) &&
      (dwelling || in.now_s - active_since_s_ < config_.min_dwell_s ||
       (active->score > 0 && best->score <= active->score + config_.switch_margin))) {
    best = active;
  }
  if (!best) {
    active_.clear();
    if (auto via = Detour(in)) {
      auto result = Navigate(in, "UTILITY", "detour", *via, 1.0);
      result.utilities = std::move(decision.utilities);
      return result;
    }
    return decision;
  }
  if (active_ != best->name) {
    active_ = best->name;
    active_since_s_ = in.now_s;
    arrived_s_ = kUnseen;
  }
  auto result = Navigate(in, "UTILITY", best->name, best->pose, 2.2);
  result.utilities = std::move(decision.utilities);
  return result;
}

}  // namespace sentry_decision
