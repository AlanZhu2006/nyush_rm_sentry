#include "sentry_decision/safety_tree.hpp"
#include "sentry_decision/nav_dispatcher.hpp"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace sentry_decision {
namespace {

class SafetyTree : public ::testing::Test {
protected:
  void SetUp() override {
    RegisterSafetyNodes(factory, report, decision);
    tree = factory.createTreeFromFile(SENTRY_TREE_XML);
    inputs.icp_ready = inputs.map_tf_fresh = inputs.link_ok = true;
    FreshData(0.0);
  }

  void FreshData(double t) {
    referee.stamp_s += 0.05;
    engine.ObserveReferee(referee, t);
    inputs.link_stamp_s = inputs.primary_stamp_s = inputs.secondary_stamp_s = t;
    engine.ObserveCommand({command_speed, t});
    engine.ObserveOdometry({odom_speed, t});
  }

  void Tick(double t) {
    report = engine.Evaluate(inputs, t);
    ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
    const auto spin = SpinMessage(decision);
    EXPECT_EQ(spin["mode"], "OFF");
    EXPECT_EQ(spin["base_wz_rad_s"], 0.0);
    EXPECT_EQ(spin["amp_wz_rad_s"], 0.0);
    EXPECT_EQ(spin["power_boost"], false);
    EXPECT_EQ(spin["spin_priority"], false);
    EXPECT_EQ(spin["max_speed_m_s"], decision.max_speed_m_s);
    EXPECT_TRUE(StateMessage(report, decision)["goal"].is_null());
    if (decision.state != "READY") {
      EXPECT_DOUBLE_EQ(decision.max_speed_m_s, 0.0);
    }
  }

  RefereeState referee{true, 4, 400, 400, 40, 400, 1234.56};
  double command_speed = 0.0, odom_speed = 0.0;
  TacticalEngine engine;
  SafetyInputs inputs;
  SafetyReport report;
  SafetyDecision decision;
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
};

TEST_F(SafetyTree, LocalizationLossPreemptsOtherConditions) {
  inputs.icp_ready = false;
  referee.game_progress = 3;
  FreshData(1.0);
  Tick(1.0);
  EXPECT_EQ(decision.state, "HOLD");
  inputs.icp_ready = true;
  inputs.map_tf_fresh = false;
  Tick(1.1);
  EXPECT_EQ(decision.state, "HOLD");
}

TEST_F(SafetyTree, CountdownAndOfflineRefereeRemainInStandby) {
  referee.game_progress = 3;
  FreshData(1.0);
  Tick(1.0);
  EXPECT_EQ(decision.state, "STANDBY_HOLD");
  referee.game_progress = 4;
  referee.online = false;
  FreshData(2.0);
  Tick(2.0);
  EXPECT_EQ(decision.state, "STANDBY_HOLD");
}

TEST_F(SafetyTree, MatchStartPublishesReadyWithContractSpinSchema) {
  Tick(0.0);
  EXPECT_EQ(decision.state, "READY");
  const nlohmann::json expected = {{"mode", "OFF"}, {"base_wz_rad_s", 0.0},
    {"amp_wz_rad_s", 0.0}, {"freq_hz", 0.6}, {"direction", 1}, {"max_speed_m_s", 2.2},
    {"power_boost", false}, {"spin_priority", false}};
  EXPECT_EQ(SpinMessage(decision), expected);
}

TEST_F(SafetyTree, HpLatchSurvivesPartialRecoveryAndMissingTelemetry) {
  for (int hp : {100, 220}) {
    referee.current_hp = hp;
    FreshData(1.0);
    Tick(1.0);
    EXPECT_TRUE(report.low_hp);
    EXPECT_EQ(decision.state, "LOW_HP_HOLD");
  }
  engine.ObserveReferee(std::nullopt, 1.1);
  Tick(1.1);
  EXPECT_TRUE(report.low_hp);
  EXPECT_EQ(decision.state, "LOW_HP_HOLD");
  referee.current_hp = 340;
  FreshData(1.2);
  Tick(1.2);
  EXPECT_FALSE(report.low_hp);
  EXPECT_EQ(decision.state, "READY");
}

TEST_F(SafetyTree, HpBoundariesAndSubTickDrop) {
  referee.current_hp = 128;
  FreshData(0.1);
  Tick(0.1);
  EXPECT_FALSE(report.low_hp);
  referee.current_hp = 127;
  referee.stamp_s += 0.02;
  engine.ObserveReferee(referee, 0.12);
  referee.current_hp = 311;
  FreshData(0.2);
  Tick(0.2);
  EXPECT_TRUE(report.low_hp);
  referee.current_hp = 312;
  FreshData(0.3);
  Tick(0.3);
  EXPECT_FALSE(report.low_hp);
}

TEST_F(SafetyTree, HeatLimitBoundaryAndUnavailableLimit) {
  for (int heat : {339, 340, 360}) {
    referee.barrel_heat = heat;
    FreshData(1.0);
    Tick(1.0);
    EXPECT_EQ(decision.state, heat < 340 ? "READY" : "HEAT_HOLD");
  }
  referee.barrel_heat_limit = 0;
  FreshData(2.0);
  Tick(2.0);
  EXPECT_FALSE(report.heat_critical);
  EXPECT_EQ(decision.state, "READY");
}

TEST_F(SafetyTree, SingleLidarCapsSpeedAndDualDropoutHolds) {
  inputs.secondary_stamp_s = kUnseen;
  Tick(0.0);
  EXPECT_EQ(decision.state, "READY");
  EXPECT_DOUBLE_EQ(decision.max_speed_m_s, 1.0);
  inputs.primary_stamp_s = kUnseen;
  Tick(0.0);
  EXPECT_EQ(decision.state, "SENSOR_HOLD");
  inputs.secondary_stamp_s = 0.1;
  Tick(0.1);
  EXPECT_DOUBLE_EQ(decision.max_speed_m_s, 1.0);
}

TEST_F(SafetyTree, StaleOdomStaleRefereeAndLinkLossHaveDistinctDiagnostics) {
  FreshData(0.0);
  inputs.link_stamp_s = inputs.primary_stamp_s = 1.6;
  engine.ObserveOdometry({0.0, 0.0});
  Tick(1.6);
  EXPECT_EQ(decision.state, "HOLD");
  engine.ObserveOdometry({0.0, 1.6});
  Tick(1.6);
  EXPECT_EQ(decision.state, "STANDBY_HOLD");
  FreshData(2.0);
  inputs.link_ok = false;
  Tick(2.0);
  EXPECT_EQ(decision.state, "SENSOR_HOLD");
  EXPECT_FALSE(report.link_ready);
}

TEST_F(SafetyTree, ReplayedRefereeStampExpiresAndRestartRequiresProgress) {
  inputs.link_stamp_s = inputs.primary_stamp_s = 0.8;
  engine.ObserveOdometry({0.0, 0.8});
  engine.ObserveReferee(referee, 0.8);
  Tick(0.8);
  EXPECT_EQ(decision.state, "READY");
  inputs.link_stamp_s = inputs.primary_stamp_s = 1.6;
  engine.ObserveOdometry({0.0, 1.6});
  engine.ObserveReferee(referee, 1.6);
  Tick(1.6);
  EXPECT_EQ(decision.state, "STANDBY_HOLD");
  referee.stamp_s = 0;
  engine.ObserveReferee(referee, 1.65);
  Tick(1.65);
  EXPECT_EQ(decision.state, "STANDBY_HOLD");
  FreshData(1.7);
  Tick(1.7);
  EXPECT_EQ(decision.state, "READY");
}

TEST_F(SafetyTree, WedgingRequiresContinuousCommandAndLowMeasuredSpeed) {
  command_speed = 0.8;
  odom_speed = 0.01;
  for (double t : {0.0, 0.30, 0.64, 0.65, 0.80}) {
    FreshData(t);
    Tick(t);
    EXPECT_EQ(report.stuck, t >= 0.65);
    EXPECT_EQ(decision.state, t >= 0.65 ? "STUCK_HOLD" : "READY");
  }
  odom_speed = 0.06;
  FreshData(0.9);
  Tick(0.9);
  EXPECT_FALSE(report.stuck);
}

TEST_F(SafetyTree, ExpiredCommandAndTickGapResetWedgeTimer) {
  command_speed = 0.8;
  engine.ObserveCommand({command_speed, 0.0});
  Tick(0.0);
  FreshData(0.4);
  Tick(0.4);
  FreshData(0.7);
  engine.ObserveCommand({command_speed, 0.0});
  Tick(0.7);
  EXPECT_FALSE(report.stuck);
  for (double t : {0.8, 1.2, 2.0, 2.4}) {
    FreshData(t);
    Tick(t);
    EXPECT_FALSE(report.stuck);
  }
}

TEST_F(SafetyTree, SubTickStopOrMovementBreaksContinuousWedgeEvidence) {
  command_speed = 0.8;
  for (double t : {0.0, 0.5}) {
    FreshData(t);
    Tick(t);
  }
  engine.ObserveCommand({0.0, 0.52});
  engine.ObserveCommand({0.8, 0.56});
  FreshData(0.7);
  Tick(0.7);
  EXPECT_FALSE(report.stuck);
  FreshData(1.2);
  Tick(1.2);
  engine.ObserveOdometry({0.1, 1.22});
  engine.ObserveOdometry({0.01, 1.26});
  FreshData(1.4);
  Tick(1.4);
  EXPECT_FALSE(report.stuck);
}

TEST_F(SafetyTree, TwoDistinctAbortsExpireOnSlidingWindow) {
  engine.ObserveGoalAbort(0.0);
  Tick(0.0);
  EXPECT_FALSE(report.stuck);
  FreshData(6.0);
  engine.ObserveGoalAbort(6.0);
  Tick(6.0);
  EXPECT_EQ(decision.state, "STUCK_HOLD");
  FreshData(6.01);
  Tick(6.01);
  EXPECT_FALSE(report.stuck);
}

TEST_F(SafetyTree, EndOfRoundClearsHealthLatchAndAborts) {
  engine.ObserveGoalAbort(0.0);
  engine.ObserveGoalAbort(0.1);
  referee.current_hp = 100;
  FreshData(0.1);
  Tick(0.1);
  ASSERT_TRUE(report.low_hp && report.stuck);
  referee.game_progress = 5;
  FreshData(0.2);
  engine.ObserveGoalAbort(0.21);
  referee.game_progress = 4;
  referee.current_hp = 220;
  FreshData(0.3);
  engine.ObserveGoalAbort(0.3);
  Tick(0.3);
  EXPECT_EQ(decision.state, "READY");
}

TEST_F(SafetyTree, OperatorFreshnessExpiresBySourceTime) {
  inputs.operator_stamp_s = 1.0;
  for (double t : {0.5, 1.0, 16.0, 16.01}) {
    FreshData(t);
    Tick(t);
    EXPECT_EQ(report.operator_command_fresh, t >= 1.0 && t <= 16.0);
  }
}

TEST_F(SafetyTree, UnknownHpAndInvalidVelocityAreNotReady) {
  referee.max_hp = referee.current_hp = 0;
  FreshData(1.0);
  Tick(1.0);
  EXPECT_EQ(decision.state, "SENSOR_HOLD");
  engine.ObserveOdometry({std::numeric_limits<double>::quiet_NaN(), 1.0});
  Tick(1.0);
  EXPECT_EQ(decision.state, "HOLD");
}

TEST(BridgeSchema, RefereeSampleAndMalformedFields) {
  auto data = nlohmann::json::parse(R"({"stamp_s":1234.56,"referee_online":true,"ins_online":true,
    "power_limit_active":false,"team":"red","robot_id":7,"game_progress":4,"stage_remain_time_s":385,
    "current_hp":400,"max_hp":400,"chassis_power_limit_w":100,"chassis_power_w":62.4,
    "buffer_energy_j":58,"hurt_armor_id":0,"hurt_type":0,"hurt_counter":3,"barrel_heat":40,
    "barrel_heat_limit":400,"mcu_yaw_rad":0.1234})");
  const auto sample = ParseReferee(data.dump());
  ASSERT_TRUE(sample);
  EXPECT_EQ(sample->current_hp, 400);
  EXPECT_EQ(sample->barrel_heat, 40);
  EXPECT_EQ(sample->hurt_counter, 3);
  EXPECT_EQ(sample->hurt_type, 0);
  EXPECT_EQ(sample->hurt_armor_id, 0);
  EXPECT_EQ(sample->buffer_energy_j, 58);
  for (const char *key : {"hurt_counter", "hurt_armor_id", "hurt_type", "buffer_energy_j"}) {
    auto invalid = data;
    invalid[key] = 256;
    EXPECT_FALSE(ParseReferee(invalid.dump()));
    invalid[key] = "1";
    EXPECT_FALSE(ParseReferee(invalid.dump()));
  }
  for (const auto &invalid : {nlohmann::json("400"), nlohmann::json(-1), nlohmann::json(401),
                              nlohmann::json(100.5), nlohmann::json(nullptr)}) {
    data["current_hp"] = invalid;
    EXPECT_FALSE(ParseReferee(data.dump()));
  }
  data.erase("current_hp");
  EXPECT_FALSE(ParseReferee(data.dump()));
  EXPECT_FALSE(ParseReferee("{"));
  EXPECT_FALSE(ParseReferee("null"));
}

TEST(BridgeSchema, LinkHealthDistinguishesDisconnectedFromMalformed) {
  EXPECT_EQ(ParseLinkHealth(R"({"usb":{"connected":true,"telemetry_fresh":true},"mcu":null})"), true);
  EXPECT_EQ(ParseLinkHealth(R"({"usb":{"connected":true,"telemetry_fresh":false}})"), false);
  EXPECT_FALSE(ParseLinkHealth(R"({"usb":{"connected":true,"telemetry_fresh":"yes"}})").has_value());
  EXPECT_FALSE(ParseLinkHealth("{}").has_value());
}

TEST(Thresholds, RejectInvalidRatiosAndTimeouts) {
  SafetyConfig config;
  config.recover_hp_ratio = config.retreat_hp_ratio;
  EXPECT_THROW((TacticalEngine{config}), std::invalid_argument);
  config = SafetyConfig{};
  config.map_cmd_timeout_s = std::numeric_limits<double>::infinity();
  EXPECT_THROW((TacticalEngine{config}), std::invalid_argument);
  config = SafetyConfig{};
  config.referee_grace_s = 0;
  EXPECT_THROW((TacticalEngine{config}), std::invalid_argument);
  EXPECT_THROW((NavDispatcher{0}), std::invalid_argument);
}

class Mission : public ::testing::Test {
protected:
  void SetUp() override {
    RegisterMissionNodes(factory, scheduler, in, decision);
    tree = factory.createTreeFromFile(SENTRY_TREE_XML);
    in.referee = {true, 4, 400, 400, 40, 400, 10.0, "red", 420, 7};
    inputs.icp_ready = inputs.map_tf_fresh = inputs.link_ok = true;
    Observe(0);
  }

  void Observe(double t) {
    in.now_s = t;
    in.referee.stamp_s += 0.05;
    engine.ObserveReferee(in.referee, t);
    inputs.primary_stamp_s = inputs.secondary_stamp_s = inputs.link_stamp_s = t;
    engine.ObserveOdometry({0.0, t});
    in.safety = engine.Evaluate(inputs, t);
  }

  void Tick(const char *state) {
    ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(decision.state, state);
    const bool hold = decision.state == "HOLD";
    EXPECT_EQ(decision.should_cancel_nav, hold);
    EXPECT_EQ(decision.target_pose.has_value(), !hold);
    EXPECT_EQ(decision.max_speed_m_s == 0, hold);
    const auto message = StateMessage(in.safety, decision);
    EXPECT_EQ(message["objective"], decision.objective);
    EXPECT_EQ(message["stuck"], in.safety.stuck);
    EXPECT_EQ(message["safety_flags"]["low_hp"], in.safety.low_hp);
    EXPECT_EQ(message["goal"].is_null(), hold);
    EXPECT_TRUE(message["utilities"].is_object());
    if (decision.target_pose) {
      EXPECT_EQ(message["goal"]["frame_id"], "map");
      EXPECT_EQ(message["goal"]["yaw"], decision.target_pose->yaw);
    }
  }

  ArenaProfiles profiles = LoadArenaZones(SENTRY_ZONES_YAML);
  WaypointScheduler scheduler{profiles};
  MissionInputs in;
  MissionDecision decision;
  TacticalEngine engine;
  SafetyInputs inputs;
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
};

TEST_F(Mission, ReactiveTreePreemptsThroughAllPriorities) {
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "central_zone");
  EXPECT_EQ(decision.utilities.size(), 6u);
  in.operator_goal = OperatorGoal{{3, 4, 0.8}, 1};
  in.safety.operator_command_fresh = true;
  Tick("OPERATOR_GOAL");
  in.safety.low_hp = true;
  Tick("SERVICE_RETURN");
  in.safety.stuck = true;
  Tick("STUCK_ESCAPE");
  for (auto flag : {&SafetyReport::localized, &SafetyReport::match_active,
                    &SafetyReport::sensors_ready}) {
    in.safety.*flag = false;
    Tick("HOLD");
    EXPECT_EQ(SpinMessage(decision)["mode"], "OFF");
    in.safety.*flag = true;
  }
}

TEST_F(Mission, AcceptedGoalWithZeroCommandTriggersTangentialEscapeAtTwoAndAHalfSeconds) {
  NavDispatcher client;
  Tick("UTILITY");
  ASSERT_EQ(client.Update(decision, true, 0), NavDispatcher::Request::Send);
  EXPECT_FALSE(client.ActiveGoal());
  client.OnResponse(true, 0);
  inputs.active_goal = client.ActiveGoal();
  ASSERT_TRUE(inputs.active_goal);
  const auto goal = *inputs.active_goal;
  in.command_heading_rad = std::atan2(goal.y, goal.x);
  for (double t : {0.0, 0.5, 1.0, 1.5, 2.0, 2.49, 2.5}) {
    engine.ObserveCommand({0, t});
    inputs.robot_pose = in.robot;
    Observe(t);
    EXPECT_EQ(in.safety.stuck, t >= 2.5);
    Tick(t >= 2.5 ? "STUCK_ESCAPE" : "UTILITY");
  }
  const auto target = *decision.target_pose;
  EXPECT_NEAR(target.x * goal.x + target.y * goal.y, 0, 1e-9);
  EXPECT_NEAR(std::hypot(target.x, target.y), 0.85, 1e-9);
  EXPECT_EQ(client.Update(decision, true, 2.5), NavDispatcher::Request::Cancel);
  EXPECT_FALSE(client.ActiveGoal());
}

TEST_F(Mission, ProgressWindowMeasuresNetTravelAndRequiresContinuousFarGoalAndReadiness) {
  inputs.active_goal = Pose2D{3, 0};
  for (int i = 0; i <= 25; ++i) {
    const double t = i * 0.5;
    if (i == 5) inputs.robot_pose.x = 0.10;  // Exactly enough net displacement.
    if (i == 6) inputs.active_goal = Pose2D{4, 0};
    if (i == 10) inputs.active_goal.reset();
    if (i == 11) inputs.active_goal = Pose2D{4, 0};
    if (i == 15) inputs.active_goal = Pose2D{0.5, 0};  // Exactly 0.40 m away.
    if (i == 16) inputs.active_goal = Pose2D{4, 0};
    inputs.link_ok = i != 19;
    if (i == 22) inputs.robot_pose.x = 0.32;
    if (i == 23) inputs.robot_pose.x = 0.16;
    Observe(t);
    EXPECT_EQ(in.safety.stuck, i == 25) << t;
  }
}

TEST_F(Mission, RefereeGraceRetainsOneMissionWithoutExtendingLastValidTime) {
  Tick("UTILITY");
  const auto objective = decision.objective;
  const double stamp = in.referee.stamp_s;
  EXPECT_FALSE(engine.ObserveRefereePacket("{", 0.05));
  for (double t : {0.1, 0.61, 1.5, 1.501}) {
    in.now_s = t;
    inputs.link_stamp_s = inputs.primary_stamp_s = t;
    engine.ObserveOdometry({0, t});
    in.safety = engine.Evaluate(inputs, t);
    EXPECT_EQ(in.safety.referee_online, t <= 1.5);
    if (t <= 1.5) {
      ASSERT_TRUE(engine.Referee());
      in.referee = *engine.Referee();
      EXPECT_DOUBLE_EQ(in.referee.stamp_s, stamp);
      Tick("UTILITY");
      EXPECT_EQ(decision.objective, objective);
    } else {
      Tick("HOLD");
    }
  }
  Observe(1.6);
  Tick("UTILITY");
  in.referee.game_progress = 5;
  Observe(1.61);
  Tick("HOLD");
  EXPECT_TRUE(in.safety.referee_online);
  EXPECT_FALSE(in.safety.match_active);
}

TEST_F(Mission, OfflineAndMalformedPacketsCannotRenewConfiguredGraceOrMaskPhaseExit) {
  SafetyConfig config;
  config.referee_grace_s = 0.25;
  TacticalEngine monitor(config);
  auto sample = in.referee;
  monitor.ObserveOdometry({0, 0});
  monitor.ObserveReferee(sample, 0);
  sample.online = false;
  sample.stamp_s += 0.1;
  monitor.ObserveReferee(sample, 0.1);
  monitor.ObserveReferee(std::nullopt, 0.2);
  EXPECT_TRUE(monitor.Evaluate(inputs, 0.25).match_active);
  EXPECT_FALSE(monitor.Evaluate(inputs, 0.251).referee_online);
  sample.online = true;
  sample.stamp_s += 0.1;
  monitor.ObserveReferee(sample, 0.3);
  sample.game_progress = 3;
  sample.online = false;
  sample.stamp_s += 0.1;
  monitor.ObserveReferee(sample, 0.31);
  EXPECT_FALSE(monitor.Evaluate(inputs, 0.31).match_active);
}

TEST_F(Mission, ExplicitMatchExitTakesPrecedenceOverMalformedHealth) {
  Tick("UTILITY");
  EXPECT_FALSE(engine.ObserveRefereePacket(R"({"game_progress":4,"current_hp":"bad"})", 0.1));
  in.safety = engine.Evaluate(inputs, 0.1);
  Tick("UTILITY");
  EXPECT_FALSE(engine.ObserveRefereePacket(R"({"game_progress":5,"current_hp":"bad"})", 0.2));
  in.safety = engine.Evaluate(inputs, 0.2);
  Tick("HOLD");
}

TEST_F(Mission, ServiceLatchIncludesArrivalUntilExactly78Percent) {
  in.referee.current_hp = 127;
  Observe(0.1);
  Tick("SERVICE_RETURN");
  ASSERT_TRUE(decision.target_pose);
  EXPECT_EQ(decision.objective, "service_zone");
  EXPECT_DOUBLE_EQ(decision.target_pose->x, profiles.at("red").service_zone.x);
  in.robot = *decision.target_pose;
  for (int hp : {128, 220, 311}) {
    in.referee.current_hp = hp;
    Observe(in.now_s + 0.1);
    Tick("SERVICE_RETURN");
  }
  in.referee.current_hp = 312;
  Observe(1);
  Tick("UTILITY");
}

TEST_F(Mission, ArmorCounterWrapAndRepeatsProduceRelativeBearingAndAlternatingBursts) {
  const double pi = std::acos(-1.0);
  const double bearings[] = {0, pi / 2, pi, -pi / 2};
  in.referee.hurt_counter = 255;
  in.referee.hurt_type = in.referee.hurt_armor_id = 0;
  in.referee.buffer_energy_j = 40;
  Observe(0.1);
  Tick("UTILITY");  // Baseline only.
  EXPECT_TRUE(StateMessage(in.safety, decision)["threat_bearing"].is_null());
  in.robot.yaw = 0.6;
  int previous_direction = 0;
  for (int id = 0; id < 4; ++id) {
    in.referee.hurt_counter = id;
    in.referee.hurt_armor_id = id;
    Observe(in.now_s + 0.1);
    Tick("EVADE");
    const auto message = StateMessage(in.safety, decision);
    ASSERT_TRUE(message["threat_bearing"].is_number());
    EXPECT_NEAR(message["threat_bearing"].get<double>(), bearings[id], 1e-12);
    const auto spin = SpinMessage(decision);
    EXPECT_EQ(spin["mode"], "MODULATED");
    EXPECT_GT(spin["amp_wz_rad_s"].get<double>(), 0);
    EXPECT_GT(spin["freq_hz"].get<double>(), 0);
    EXPECT_EQ(spin["spin_priority"], true);
    EXPECT_EQ(spin["power_boost"], true);
    EXPECT_EQ(std::abs(decision.direction), 1);
    EXPECT_NE(decision.direction, previous_direction);
    previous_direction = decision.direction;
    const auto target = *decision.target_pose;
    const double heading = in.robot.yaw + bearings[id];
    EXPECT_NEAR(target.x * std::cos(heading) + target.y * std::sin(heading), 0, 1e-9);
    EXPECT_NEAR(std::hypot(target.x, target.y), 0.85, 1e-9);
    in.robot.yaw += 0.25;
    Observe(in.now_s + 0.1);
    Tick("EVADE");
    EXPECT_DOUBLE_EQ(decision.target_pose->x, target.x);
    EXPECT_DOUBLE_EQ(decision.target_pose->y, target.y);
    EXPECT_EQ(decision.direction, previous_direction);
  }
  in.referee.buffer_energy_j = 25;
  Observe(1.0);
  Tick("EVADE");
  EXPECT_FALSE(decision.power_boost);
  Observe(2.31);
  Tick("UTILITY");
  EXPECT_FALSE(in.safety.threat_bearing);
  EXPECT_FALSE(decision.spin_priority);
}

TEST_F(Mission, NonContactInvalidPlateAndReplayDoNotTriggerOrExtendEvade) {
  in.referee.hurt_counter = 0;
  in.referee.hurt_type = 0;
  in.referee.hurt_armor_id = 1;
  Observe(0.1);
  in.referee.hurt_counter++;
  in.referee.hurt_type = 2;
  Observe(0.2);
  Tick("UTILITY");
  in.referee.hurt_counter++;
  in.referee.hurt_type = 0;
  in.referee.hurt_armor_id = 4;
  Observe(0.3);
  Tick("UTILITY");
  in.referee.hurt_armor_id = 3;
  in.referee.hurt_counter++;
  engine.ObserveReferee(in.referee, 0.4);  // Duplicate source timestamp.
  in.safety = engine.Evaluate(inputs, 0.4);
  Tick("UTILITY");
  Observe(0.5);
  Tick("EVADE");
  in.safety.low_hp = true;
  Tick("SERVICE_RETURN");
  in.safety.stuck = true;
  Tick("STUCK_ESCAPE");
  in.safety.localized = false;
  Tick("HOLD");
  EXPECT_FALSE(decision.power_boost);
  EXPECT_FALSE(decision.spin_priority);
}

TEST_F(Mission, ServiceBoostHasStrictReserveAndRespectsHeatAndSingleLidarCaps) {
  in.referee.current_hp = 100;
  in.referee.buffer_energy_j = 30;
  Observe(0.1);
  Tick("SERVICE_RETURN");
  EXPECT_FALSE(decision.power_boost);
  EXPECT_DOUBLE_EQ(decision.max_speed_m_s, 2.0);
  EXPECT_EQ(decision.spin_mode, "CRUISE");
  in.referee.buffer_energy_j = 31;
  Observe(0.2);
  Tick("SERVICE_RETURN");
  EXPECT_TRUE(decision.power_boost);
  EXPECT_FALSE(decision.spin_priority);
  in.safety.secondary_ready = false;
  Tick("SERVICE_RETURN");
  EXPECT_DOUBLE_EQ(decision.max_speed_m_s, 1.0);
  in.safety.heat_critical = true;
  Tick("SERVICE_RETURN");
  EXPECT_DOUBLE_EQ(decision.max_speed_m_s, 0.8);
  EXPECT_EQ(decision.spin_mode, "OFF");
  EXPECT_FALSE(decision.power_boost);
}

TEST_F(Mission, RefereeSelectsBlueAndExplicitRoomOverridesTeam) {
  in.safety.low_hp = true;
  Tick("SERVICE_RETURN");
  const double red_y = decision.target_pose->y;
  in.referee.team = "blue";
  in.referee.robot_id = 107;
  Tick("SERVICE_RETURN");
  EXPECT_NE(red_y, decision.target_pose->y);
  EXPECT_DOUBLE_EQ(decision.target_pose->y, profiles.at("blue").service_zone.y);
  WaypointScheduler room(profiles, {"local_test"});
  EXPECT_DOUBLE_EQ(room.Decide(in).target_pose->y, profiles.at("local_test").service_zone.y);
  in.referee.team = "unknown";
  Tick("HOLD");
  EXPECT_THROW((WaypointScheduler{profiles, {"typo"}}), std::invalid_argument);
}

TEST_F(Mission, EscapeIsPerpendicularAndFrozenUntilArrival) {
  in.safety.stuck = true;
  in.robot = {2, 3, 1.2};
  in.command_heading_rad = std::acos(-1.0) / 2;
  in.obstacles = {{1.1, 3.0, 0.2}};
  Tick("STUCK_ESCAPE");
  const auto target = *decision.target_pose;
  EXPECT_NEAR(target.x, 2.85, 1e-10);
  EXPECT_NEAR(target.y, 3.0, 1e-10);
  EXPECT_DOUBLE_EQ(target.yaw, in.robot.yaw);
  in.command_heading_rad = 0;
  in.robot.x = 2.3;
  in.now_s = 0.5;
  Tick("STUCK_ESCAPE");
  EXPECT_DOUBLE_EQ(decision.target_pose->x, target.x);
  in.safety.stuck = false;
  Tick("STUCK_ESCAPE");
  in.robot = target;
  Tick("UTILITY");
  EXPECT_TRUE(scheduler.Blacklisted({2, 3, 0}, 9.999));
  EXPECT_FALSE(scheduler.Blacklisted({2, 3, 0}, 10.0));
}

TEST_F(Mission, Rmuc2025RotatesEveryTeamPoseAboutArenaCenter) {
  const auto &red = profiles.at("rmuc_2025/red");
  const auto &blue = profiles.at("rmuc_2025/blue");
  const auto rotated = [](const Pose2D &r, const Pose2D &b, double x, double y) {
    EXPECT_DOUBLE_EQ(r.x, x);
    EXPECT_DOUBLE_EQ(r.y, y);
    EXPECT_DOUBLE_EQ(r.yaw, 0);
    EXPECT_NEAR(r.x + b.x, 29, 1e-12);
    EXPECT_NEAR(r.y + b.y, 16, 1e-12);
    EXPECT_NEAR(b.yaw - r.yaw, std::acos(-1.0), 1e-12);
  };
  rotated(red.service_zone, blue.service_zone, 3.4, 9.5);
  rotated(red.base_zone, blue.base_zone, 3.8, 8);
  rotated(red.outpost_zone, blue.outpost_zone, 9.5, 11.2);
  rotated(red.central_zone, blue.central_zone, 13.0, 9.5);
  const Pose2D patrol[] = {{6.8, 9.5}, {9.5, 6.2}, {11.2, 9.5}, {6.8, 6.5}};
  ASSERT_EQ(red.patrol_waypoints.size(), 4u);
  ASSERT_EQ(blue.patrol_waypoints.size(), 4u);
  for (std::size_t i = 0; i < 4; ++i) {
    rotated(red.patrol_waypoints[i], blue.patrol_waypoints[i], patrol[i].x, patrol[i].y);
  }
  WaypointScheduler arena(profiles, {"rmuc_2025"});
  in.safety.low_hp = true;
  EXPECT_DOUBLE_EQ(arena.Decide(in).target_pose->x, 3.4);
  in.referee.team = "blue";
  EXPECT_DOUBLE_EQ(arena.Decide(in).target_pose->x, 25.6);
  in.referee.team = "unknown";
  EXPECT_EQ(arena.Decide(in).state, "HOLD");
  EXPECT_DOUBLE_EQ(profiles.at("blue").central_zone.y, profiles.at("red").central_zone.y);
  EXPECT_DOUBLE_EQ(profiles.at("local_test").central_zone.x, 1.0);
}

TEST_F(Mission, EscapeChecksSweptFootprintAgainstWallsUnknownCellsAndMapEdge) {
  in.safety.stuck = true;
  in.map = ArenaMap{{-2, -2, 0}, 0.05, 80, 80, std::vector<std::int8_t>(6400, 0)};
  // Off the centre ray, midway to the default tangent. Both endpoints are clear.
  in.map->cells[48 * 80 + 46] = 100;
  Tick("STUCK_ESCAPE");
  EXPECT_NEAR(decision.target_pose->y, -0.85, 1e-9);
  in.map->cells[31 * 80 + 46] = -1;
  WaypointScheduler diagonal(profiles);
  const auto fallback = diagonal.Decide(in);
  ASSERT_EQ(fallback.state, "STUCK_ESCAPE");
  EXPECT_LT(fallback.target_pose->x, -0.5);
  in.robot.y = 1.4;
  WaypointScheduler boundary(profiles);
  in.map->cells.assign(6400, 0);
  const auto away = boundary.Decide(in);
  ASSERT_EQ(away.state, "STUCK_ESCAPE");
  EXPECT_NEAR(away.target_pose->y, 0.55, 1e-9);
  in.map->cells.assign(6400, 100);
  WaypointScheduler enclosed(profiles);
  EXPECT_EQ(enclosed.Decide(in).state, "HOLD");
}

TEST_F(Mission, TangentialEscapeCanSeparateFromExistingContact) {
  in.safety.stuck = true;
  in.obstacles = {{0.6, 0, 0.35}};
  Tick("STUCK_ESCAPE");
  EXPECT_NEAR(decision.target_pose->x, 0, 1e-9);
  EXPECT_NEAR(std::abs(decision.target_pose->y), 0.85, 1e-9);
}

TEST_F(Mission, RouteCrossingWedgeSkipsDistantOperatorGoalUntilExpiry) {
  in.safety.stuck = true;
  Tick("STUCK_ESCAPE");
  in.robot = *decision.target_pose;
  in.safety.stuck = false;
  in.safety.operator_command_fresh = true;
  in.operator_goal = OperatorGoal{{0, -4, 0}, 1};
  in.now_s = 2;
  EXPECT_FALSE(scheduler.Blacklisted(in.operator_goal->pose, in.now_s));
  EXPECT_NE(scheduler.Decide(in).objective, "operator");
  in.now_s = 10;
  Tick("OPERATOR_GOAL");
}

TEST_F(Mission, ZoneDwellStartsOnArrivalAndRetainsUtilityUntilRotation) {
  Tick("UTILITY");
  in.robot = *decision.target_pose;
  for (double t : {8.0, 10.99}) {
    in.now_s = t;
    Tick("UTILITY");
    EXPECT_EQ(decision.objective, "central_zone");
    EXPECT_GT(decision.utilities.at("central_zone"), 0.8);
  }
  in.now_s = 11;
  Tick("UTILITY");
  EXPECT_NE(decision.objective, "central_zone");
  EXPECT_DOUBLE_EQ(decision.utilities.at("central_zone"), 0);
}

TEST_F(Mission, BlacklistExcludesUtilityAndOperatorTargetsForTenSeconds) {
  in.safety.stuck = true;
  in.robot = profiles.at("red").central_zone;
  in.command_heading_rad = 0;
  in.obstacles = {{in.robot.x, in.robot.y + 0.85, 0.35}};
  in.now_s = 3.0;
  Tick("STUCK_ESCAPE");
  EXPECT_NEAR(decision.target_pose->y, in.robot.y - 0.85, 1e-10);
  EXPECT_TRUE(scheduler.Blacklisted({in.robot.x + 1.199, in.robot.y, 0}, 12.999));
  EXPECT_FALSE(scheduler.Blacklisted({in.robot.x + 1.201, in.robot.y, 0}, 12.999));
  in.safety.stuck = false;
  in.obstacles.clear();
  in.safety.operator_command_fresh = true;
  in.operator_goal = OperatorGoal{in.robot, 4};
  in.robot = *decision.target_pose;
  in.now_s = 4;
  Tick("UTILITY");
  EXPECT_DOUBLE_EQ(decision.utilities.at("central_zone"), 0);
  ASSERT_EQ(decision.objective, "detour");
  const auto via = *decision.target_pose;
  EXPECT_FALSE(scheduler.Blacklisted(via, in.now_s));
  in.now_s = 12.999;
  Tick("UTILITY");
  EXPECT_DOUBLE_EQ(decision.target_pose->x, via.x);
  EXPECT_DOUBLE_EQ(decision.target_pose->y, via.y);
  in.now_s = 13;
  Tick("OPERATOR_GOAL");
}

TEST_F(Mission, OperatorTimeoutUsesSourceTimeAndPreemptsWithoutDwell) {
  Tick("UTILITY");
  inputs.operator_stamp_s = 1.0;
  in.operator_goal = OperatorGoal{{5.25, 0.5, 1.0}, 1.0};
  for (double t : {1.0, 16.0}) {
    Observe(t);
    Tick("OPERATOR_GOAL");
    EXPECT_DOUBLE_EQ(decision.target_pose->x, 5.25);
    EXPECT_DOUBLE_EQ(decision.target_pose->yaw, 1.0);
  }
  Observe(16.001);
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "central_zone");
}

TEST_F(Mission, ReachedOperatorGoalStaysConsumedUntilANewCommand) {
  in.safety.operator_command_fresh = true;
  in.operator_goal = OperatorGoal{{1.0, 0, 0}, 10};
  Tick("OPERATOR_GOAL");
  in.robot.x = 0.9;
  Tick("UTILITY");
  in.robot.x = 0;
  Tick("UTILITY");
  in.operator_goal->stamp_s = 11;
  Tick("OPERATOR_GOAL");
  in.completed_goal = MissionGoal{"operator", {5, 0, 0}};
  Tick("OPERATOR_GOAL");  // Late success for a superseded command.
  in.completed_goal = MissionGoal{"operator", in.operator_goal->pose};
  Tick("UTILITY");
}

TEST_F(Mission, UtilityRequiresStrictMarginAndDwell) {
  const auto &center = profiles.at("red").central_zone;
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "central_zone");
  // Peak central utility is 0.90. Congestion costs 0.20 per metre inside 3 m.
  in.obstacles = {{center.x + 0.95, center.y, 0.30}};
  in.now_s = 2.999;
  Tick("UTILITY");
  EXPECT_NEAR(decision.utilities.at("patrol_0") - decision.utilities.at("central_zone"), 0.25, 1e-9);
  EXPECT_EQ(decision.objective, "central_zone");
  in.now_s = 3;
  in.obstacles.front().x = center.x + 1.95;
  Tick("UTILITY");
  EXPECT_NEAR(decision.utilities.at("patrol_0") - decision.utilities.at("central_zone"), 0.05, 1e-9);
  EXPECT_EQ(decision.objective, "central_zone");
  in.obstacles.front().x = center.x + 0.95;
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "patrol_0");
  for (const auto &entry : decision.utilities) {
    EXPECT_GE(entry.second, 0);
    EXPECT_LE(entry.second, 1);
  }
}

TEST_F(Mission, HeatCapsSpeedAndAdvancesPatrolInOrder) {
  in.referee.barrel_heat = 340;
  Observe(1);
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "patrol_0");
  EXPECT_LE(decision.max_speed_m_s, 0.8);
  EXPECT_EQ(SpinMessage(decision)["mode"], "OFF");
  in.robot = *decision.target_pose;
  Observe(3);
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "patrol_0");
  Observe(4);
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "patrol_1");
  in.robot = *decision.target_pose;
  Observe(7);
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "patrol_2");
}

TEST_F(Mission, PersistentHeatRepeatsStandOffPointsAndCapsSpeedDuringDwell) {
  Tick("UTILITY");
  in.safety.heat_critical = true;
  in.now_s = 1;
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "central_zone");
  EXPECT_DOUBLE_EQ(decision.max_speed_m_s, 0.8);
  for (int i = 0; i < 10; ++i) {
    in.now_s += 3;
    Tick("UTILITY");
    EXPECT_TRUE(decision.objective == "base_zone" || decision.objective.find("patrol_") == 0);
    in.robot = *decision.target_pose;
  }
}

TEST_F(Mission, BlockedServiceStagesOnClearSideUntilBlacklistExpires) {
  in.robot = profiles.at("red").service_zone;
  const auto service = in.robot;
  in.safety.low_hp = in.safety.stuck = true;
  Tick("STUCK_ESCAPE");
  in.robot = *decision.target_pose;
  in.safety.stuck = false;
  in.now_s = 2;
  Tick("SERVICE_RETURN");
  EXPECT_EQ(decision.objective, "service_staging");
  const auto staging = *decision.target_pose;
  EXPECT_FALSE(scheduler.Blacklisted(staging, in.now_s));
  EXPECT_NEAR(std::hypot(staging.x - service.x, staging.y - service.y), 1.5, 1e-9);
  in.obstacles = {{staging.x, staging.y, 0.1}};
  Tick("SERVICE_RETURN");
  EXPECT_GT(std::hypot(decision.target_pose->x - staging.x, decision.target_pose->y - staging.y), 0.5);
  in.now_s = 10;
  Tick("SERVICE_RETURN");
  EXPECT_EQ(decision.objective, "service_zone");
}

TEST_F(Mission, MatchClockHealthAndLidarInfluenceDecision) {
  in.safety.secondary_ready = false;
  const auto early = scheduler.Decide(in);
  EXPECT_DOUBLE_EQ(early.max_speed_m_s, 1.0);
  in.referee.stage_remain_time_s = 5;
  in.referee.current_hp = 140;
  in.now_s = 4;
  const auto late = scheduler.Decide(in);
  EXPECT_LT(late.utilities.at("central_zone"), early.utilities.at("central_zone"));
  EXPECT_GT(late.utilities.at("base_zone"), early.utilities.at("base_zone"));
  EXPECT_EQ(late.objective, "base_zone");
}

TEST_F(Mission, CruiseContractAndGoalChangeThreshold) {
  WaypointScheduler custom(profiles, {"red", 0.15, 3, 0.45});
  const auto result = custom.Decide(in);
  const auto spin = SpinMessage(result);
  EXPECT_EQ(spin["mode"], "CRUISE");
  EXPECT_EQ(spin["base_wz_rad_s"], 0.45);
  EXPECT_EQ(spin["max_speed_m_s"], 2.2);
  EXPECT_EQ(spin["amp_wz_rad_s"], 0.0);
  EXPECT_FALSE(spin["power_boost"].get<bool>());
  EXPECT_FALSE(spin["spin_priority"].get<bool>());
  MissionGoal sent{result.objective, {}};
  auto desired = sent;
  desired.pose.x = 0.35;
  EXPECT_FALSE(GoalChanged(sent, desired));
  desired.pose.x = 0.351;
  EXPECT_TRUE(GoalChanged(sent, desired));
  desired = sent;
  desired.objective = "operator";
  EXPECT_TRUE(GoalChanged(sent, desired));
}

using Request = NavDispatcher::Request;

TEST_F(Mission, HungSendAndCancelOnAcceptExpireEvenDuringHold) {
  Tick("UTILITY");
  for (bool preempt : {false, true}) {
    NavDispatcher client;
    ASSERT_EQ(client.Update(decision, true, 0), Request::Send);
    const auto original = client.Generation();
    MissionDecision hold;
    EXPECT_EQ(client.Update(preempt ? hold : decision, true, 2.999), Request::None);
    EXPECT_EQ(client.Generation(), original);
    EXPECT_EQ(client.Update(preempt ? hold : decision, false, 3), Request::None);
    EXPECT_NE(client.Generation(), original);
    client.OnResponse(true, 3.1);
    EXPECT_FALSE(client.ActiveGoal());
    EXPECT_EQ(client.Update(decision, true, 3.999), Request::None);
    EXPECT_EQ(client.Update(decision, true, 4), Request::Send);
    client.OnResponse(true, 4.05);
    EXPECT_TRUE(client.ActiveGoal());
  }
}

TEST_F(Mission, HungCancelAndMissingTerminalResultBackOffBeforeSendingLatestGoal) {
  NavDispatcher client;
  Tick("UTILITY");
  ASSERT_EQ(client.Update(decision, true, 0), Request::Send);
  client.OnResponse(true, 0.1);
  EXPECT_EQ(client.Update(decision, true, 30), Request::None);  // Legitimate long travel.
  in.safety.low_hp = true;
  Tick("SERVICE_RETURN");
  ASSERT_EQ(client.Update(decision, true, 31), Request::Cancel);
  const auto original = client.Generation();
  EXPECT_EQ(client.Update(decision, true, 33.999), Request::None);
  EXPECT_EQ(client.Generation(), original);
  EXPECT_EQ(client.Update(decision, true, 34), Request::None);
  EXPECT_NE(client.Generation(), original);
  EXPECT_EQ(client.Update(decision, true, 34.99), Request::None);
  EXPECT_EQ(client.Update(decision, true, 35), Request::Send);
  client.OnResult(true, 35.01);  // Retired result while awaiting the replacement.
  EXPECT_FALSE(client.Completed());
  client.OnResponse(true, 35.02);
  client.OnResult(true, 36);
  ASSERT_TRUE(client.Completed());
  EXPECT_EQ(client.Completed()->objective, "service_zone");
}

TEST_F(Mission, CancelOnLateAcceptanceGetsItsOwnBoundedDeadlineDespiteRejections) {
  NavDispatcher client(0.5);
  Tick("UTILITY");
  ASSERT_EQ(client.Update(decision, true, 0), Request::Send);
  EXPECT_EQ(client.Update({}, true, 0.2), Request::None);
  EXPECT_EQ(client.OnResponse(true, 0.4), Request::Cancel);
  client.OnCancelRejected();
  EXPECT_EQ(client.Update(decision, true, 0.8), Request::Cancel);
  client.OnCancelRejected();
  EXPECT_EQ(client.Update(decision, true, 0.9), Request::None);
  EXPECT_EQ(client.Update(decision, true, 1.9), Request::Send);
}

TEST_F(Mission, NavClientSequenceIncludesHoldWhileAwaitingAcceptance) {
  // Replay the fake server sequence with explicit response and terminal events.
  NavDispatcher client;
  Tick("UTILITY");
  EXPECT_EQ(client.Update(decision, false, 0), Request::None);
  EXPECT_EQ(client.Update(decision, true, 0), Request::Send);
  EXPECT_EQ(client.Update(decision, true, 0.01), Request::None);
  EXPECT_EQ(client.OnResponse(true, 0.02), Request::None);
  in.operator_goal = OperatorGoal{{3, 0, 0}, 1};
  in.safety.operator_command_fresh = true;
  Tick("OPERATOR_GOAL");
  EXPECT_EQ(client.Update(decision, true, 0.1), Request::Cancel);
  EXPECT_EQ(client.Update(decision, true, 0.2), Request::None);
  client.OnResult(false, 0.25);
  EXPECT_EQ(client.Update(decision, true, 0.3), Request::Send);
  EXPECT_EQ(client.OnResponse(true, 0.31), Request::None);
  in.operator_goal->pose.x = 3.2;
  Tick("OPERATOR_GOAL");
  EXPECT_EQ(client.Update(decision, true, 0.4), Request::None);
  in.operator_goal->pose.x = 3.5;
  Tick("OPERATOR_GOAL");
  EXPECT_EQ(client.Update(decision, true, 0.5), Request::Cancel);
  client.OnResult(false, 0.55);
  EXPECT_EQ(client.Update(decision, true, 0.6), Request::Send);
  EXPECT_EQ(client.OnResponse(true, 0.61), Request::None);
  in.safety.low_hp = true;
  Tick("SERVICE_RETURN");
  EXPECT_EQ(client.Update(decision, true, 0.7), Request::Cancel);
  client.OnResult(false, 0.75);
  EXPECT_EQ(client.Update(decision, true, 0.8), Request::Send);
  in.safety.localized = false;
  Tick("HOLD");
  EXPECT_EQ(client.Update(decision, true, 0.9), Request::None);
  EXPECT_EQ(client.OnResponse(true, 1.0), Request::Cancel);
  client.OnCancelRejected();
  EXPECT_EQ(client.Update(decision, true, 1.1), Request::Cancel);
  client.OnResult(false, 1.2);
  EXPECT_EQ(client.Update(decision, true, 1.3), Request::None);
}

TEST_F(Mission, NavResultsLatchSuccessAndBackOffRejectionAndAbort) {
  NavDispatcher client;
  Tick("UTILITY");
  EXPECT_EQ(client.Update(decision, true, 0), Request::Send);
  EXPECT_EQ(client.OnResponse(false, 0), Request::None);
  EXPECT_EQ(client.Update(decision, true, 0.9), Request::None);
  EXPECT_EQ(client.Update(decision, true, 1), Request::Send);
  client.OnResponse(true, 1);
  client.OnResult(false, 1.5);
  EXPECT_EQ(client.Update(decision, true, 2), Request::None);
  EXPECT_EQ(client.Update(decision, true, 2.5), Request::Send);
  client.OnResponse(true, 2.6);
  client.OnResult(true, 2.7);
  EXPECT_EQ(client.Update(decision, true, 3), Request::None);
  in.completed_goal = client.Completed();
  ASSERT_TRUE(in.completed_goal);
  EXPECT_EQ(in.completed_goal->objective, decision.objective);
  in.now_s = 4;
  Tick("UTILITY");
  EXPECT_EQ(decision.objective, "central_zone");
  EXPECT_EQ(client.Update(decision, true, 4), Request::None);
  in.now_s = 7;
  Tick("UTILITY");
  EXPECT_NE(decision.objective, "central_zone");
  EXPECT_EQ(client.Update(decision, true, 7), Request::Send);
  EXPECT_FALSE(client.Completed());
}

TEST(MissionSchema, ContractFieldsAndMalformedReferee) {
  auto doc = nlohmann::json::parse(R"({"stamp_s":8,"referee_online":true,"game_progress":4,
    "current_hp":200,"max_hp":400,"barrel_heat":40,"barrel_heat_limit":400,
    "team":"blue","robot_id":107,"stage_remain_time_s":385})");
  const auto parsed = ParseReferee(doc.dump());
  ASSERT_TRUE(parsed);
  EXPECT_EQ(parsed->robot_id, 107);
  EXPECT_EQ(parsed->stage_remain_time_s, 385);
  EXPECT_EQ(parsed->team, "blue");
  for (const auto &key : {"robot_id", "team", "stage_remain_time_s"}) {
    auto invalid = doc;
    invalid.erase(key);
    EXPECT_FALSE(ParseReferee(invalid.dump()));
  }
  doc["robot_id"] = 256;
  EXPECT_FALSE(ParseReferee(doc.dump()));
  doc["robot_id"] = 107;
  doc["team"] = "green";
  EXPECT_FALSE(ParseReferee(doc.dump()));
}

TEST(MissionSchema, OnlyMapObstaclePositionsAndValidRadii) {
  auto doc = nlohmann::json::parse(R"({"frame_id":"map","stamp_s":1.5,
    "obstacles":[{"x":3.2,"y":-1.2,"radius":0.35,"predictions":[{"x":8}]}]})");
  const auto parsed = ParseObstacles(doc.dump());
  ASSERT_TRUE(parsed);
  ASSERT_EQ(parsed->obstacles.size(), 1u);
  EXPECT_DOUBLE_EQ(parsed->stamp_s, 1.5);
  EXPECT_DOUBLE_EQ(parsed->obstacles.front().x, 3.2);
  EXPECT_DOUBLE_EQ(parsed->obstacles.front().y, -1.2);
  doc["frame_id"] = "base_link";
  EXPECT_FALSE(ParseObstacles(doc.dump()));
  doc["frame_id"] = "map";
  doc["obstacles"][0]["radius"] = -0.2;
  EXPECT_FALSE(ParseObstacles(doc.dump()));
  EXPECT_FALSE(ParseObstacles("{"));
}

TEST(Blackbox, DefaultTopicsIncludeControlAndNavigationDiagnosticsExactlyOnce) {
  const auto src = std::filesystem::path(SENTRY_ZONES_YAML).parent_path().parent_path().parent_path();
  std::ifstream recorder(src / "mid360_nav_bringup/scripts/record_blackbox.sh");
  ASSERT_TRUE(recorder);
  // Inspect the default array without starting rosbag or requiring a storage plugin.
  std::string token;
  while (recorder >> token && token != "topics=(") {}
  ASSERT_EQ(token, "topics=(");
  std::multiset<std::string> topics;
  while (recorder >> token && token != ")") {
    topics.insert(token);
  }
  ASSERT_EQ(token, ")");
  for (const char *topic : {"/sentry/control_flags", "/sentry/e_stop", "/rosout", "/plan",
                            "/cmd_vel_nav_ready"}) {
    EXPECT_EQ(topics.count(topic), 1u) << topic;
  }
}

}  // namespace
}  // namespace sentry_decision
