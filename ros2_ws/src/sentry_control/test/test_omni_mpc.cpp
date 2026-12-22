#include "sentry_control/omni_mpc_core.hpp"
#include "sentry_control/control_inputs.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

namespace
{
using sentry_control::BrakingGuard;
using sentry_control::BrakingLimits;
using sentry_control::stoppingDistance;

constexpr BrakingLimits limits{0.20, 3.5, 0.10};

TEST(BrakingGuardTest, CountsMarginReactionTravelAndBrakingTravel)
{
  EXPECT_DOUBLE_EQ(stoppingDistance(0.0, limits), 0.20);
  EXPECT_NEAR(stoppingDistance(2.5, limits), 1.342857142857143, 1e-12);
  EXPECT_GT(stoppingDistance(2.5, limits), stoppingDistance(1.0, limits));
}

TEST(BrakingGuardTest, SpeedCapVariesContinuouslyWithAvailableDistance)
{
  for (const double delay_s : {0.0, 0.1, 0.5}) {
    const BrakingLimits parameters{0.2, 3.5, delay_s};
    BrakingGuard guard(parameters);
    double previous_m_s = 0.0;
    for (const double room_m : {1e-12, 0.001, 0.01, 0.1, 0.2, 0.5, 1.0, 5.0}) {
      const double clearance_m = parameters.margin_m + BrakingGuard::proactive_margin_m + room_m;
      const double cap_m_s = guard.limitSpeed(20.0, 0.0, clearance_m);
      EXPECT_GT(cap_m_s, previous_m_s);
      EXPECT_NEAR(stoppingDistance(cap_m_s, parameters) + cap_m_s * delay_s +
        BrakingGuard::proactive_margin_m, clearance_m, 1e-12);
      previous_m_s = cap_m_s;
    }
  }
}

TEST(BrakingGuardTest, CanOnlyReduceRequestedSpeed)
{
  BrakingGuard guard(limits);
  for (const double request_m_s : {0.0, 0.1, 0.5, 1.0, 2.5}) {
    EXPECT_DOUBLE_EQ(guard.limitSpeed(request_m_s, 0.1, 10.0), request_m_s);
    const double limited = guard.limitSpeed(request_m_s, 0.1, 0.25);
    EXPECT_GE(limited, 0.0);
    EXPECT_LE(limited, request_m_s);
  }
}

TEST(BrakingGuardTest, CurrentSpeedDeterminesEmergencyStop)
{
  BrakingGuard guard(limits);
  EXPECT_DOUBLE_EQ(guard.limitSpeed(0.1, 2.5, 0.9), 0.0);
  const double trip = stoppingDistance(1.5, limits);
  EXPECT_DOUBLE_EQ(guard.limitSpeed(2.5, 1.5, trip + 0.07), 0.0);
  const double recovered = guard.limitSpeed(2.5, 1.5, trip + 0.09);
  EXPECT_GT(recovered, 0);
  EXPECT_LT(recovered, 1.5);
  EXPECT_DOUBLE_EQ(guard.limitSpeed(0.1, 0.5, 2.0), 0.1);
  EXPECT_GT(guard.limitSpeed(2.5, 0.0, 0.4), 0.0);
  EXPECT_DOUBLE_EQ(guard.limitSpeed(2.5, 0.0, 2.0), 2.5);
  EXPECT_DOUBLE_EQ(guard.limitSpeed(0.1, 0.0, limits.margin_m), 0.0);
  EXPECT_DOUBLE_EQ(guard.limitSpeed(0.1, 0.0, -0.01), 0.0);
}

TEST(BrakingGuardTest, RejectsUnavailableMeasurementsAndInvalidParameters)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double invalid : {nan, inf, -inf, -0.01}) {
    for (const BrakingLimits bad : {
        BrakingLimits{invalid, 3.5, 0.1}, BrakingLimits{0.2, invalid, 0.1},
        BrakingLimits{0.2, 3.5, invalid}})
    {
      EXPECT_TRUE(std::isinf(stoppingDistance(1.0, bad)));
      EXPECT_DOUBLE_EQ(BrakingGuard(bad).limitSpeed(1.0, 0.0, 5.0), 0.0);
    }
    EXPECT_DOUBLE_EQ(BrakingGuard(limits).limitSpeed(invalid, 0.0, 5.0), 0.0);
    EXPECT_DOUBLE_EQ(BrakingGuard(limits).limitSpeed(1.0, invalid, 5.0), 0.0);
    EXPECT_DOUBLE_EQ(BrakingGuard(limits).limitSpeed(1.0, 0.0, invalid), 0.0);
  }
  EXPECT_DOUBLE_EQ(BrakingGuard({0.2, 0.0, 0.1}).limitSpeed(1.0, 0.0, 5.0), 0.0);
}

TEST(BrakingGuardTest, ConfigurableIndoorProactiveMarginAllowsTightCorridorCreep)
{
  const BrakingLimits indoor{0.06, 3.5, 0.12, 0.05};
  BrakingGuard guard(indoor);
  // 0.22 m clearance freezes under 0.20+0.15 competition defaults, but moves smoothly indoors.
  const double v_tight = guard.limitSpeed(0.80, 0.0, 0.22);
  EXPECT_GT(v_tight, 0.30);
  EXPECT_LE(v_tight, 0.80);
  // Still hard-stops at or below margin_m.
  EXPECT_DOUBLE_EQ(guard.limitSpeed(0.80, 0.0, 0.06), 0.0);
  // Rejects negative proactive_margin_m safely.
  EXPECT_DOUBLE_EQ(BrakingGuard({0.06, 3.5, 0.12, -0.01}).limitSpeed(0.80, 0.0, 5.0), 0.0);
}

TEST(BrakingGuardTest, StopsFromTwoPointFiveMetersPerSecondWithDelayedActuation)
{
  constexpr double request_m_s = 2.5;
  constexpr double period_s = 0.02;
  constexpr unsigned actuator_delay_ticks = 4;
  static_assert((actuator_delay_ticks + 1) * period_s <= limits.delay_s);

  BrakingGuard guard(limits);
  std::deque<double> pending(actuator_delay_ticks, request_m_s);
  double speed_m_s = request_m_s;
  // The stationary obstacle appears 1.6 m ahead of the leading footprint edge.
  double clearance_m = 1.60;
  bool brake_requested = false;
  bool reached_standstill = false;
  for (unsigned tick = 0; tick < 150; ++tick) {
    const double command = guard.limitSpeed(request_m_s, speed_m_s, clearance_m);
    if (command == 0.0) {
      brake_requested = true;
    }
    if (brake_requested) {
      ASSERT_DOUBLE_EQ(command, 0.0);
    }

    pending.push_back(command);
    const double applied = pending.front();
    pending.pop_front();
    const double max_delta = limits.deceleration_m_s2 * period_s;
    const double next = speed_m_s + std::clamp(applied - speed_m_s, -max_delta, max_delta);
    const double changing_s = std::abs(next - speed_m_s) / limits.deceleration_m_s2;
    clearance_m -= 0.5 * (speed_m_s + next) * changing_s + next * (period_s - changing_s);
    speed_m_s = next;
    ASSERT_GE(clearance_m, limits.margin_m);
    if (reached_standstill) {
      ASSERT_DOUBLE_EQ(speed_m_s, 0.0);
    }
    reached_standstill = speed_m_s == 0.0;
  }
  EXPECT_TRUE(brake_requested);
  EXPECT_TRUE(reached_standstill);
  EXPECT_LT(clearance_m, limits.margin_m + BrakingGuard::proactive_margin_m + request_m_s * period_s);
  RecordProperty("final_footprint_clearance_m", std::to_string(clearance_m));
}

}  // namespace

namespace
{
using namespace sentry_control;

struct TrackerTest : testing::Test
{
  std::vector<uint8_t> cells = std::vector<uint8_t>(160 * 160, 0);
  CostGrid grid{cells.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
  OmniMpcTracker tracker;
  void SetUp() override {tracker.setPlan({{0, 0}, {8, 0}});}
  void mark(double x, double y, uint8_t cost = 254)
  {
    cells.at(static_cast<int>((y + 4) / 0.05) * 160 + static_cast<int>((x + 4) / 0.05)) = cost;
  }
};

TEST_F(TrackerTest, StraightLineAtCruiseAndPhysicalRpmCeiling)
{
  TrackerConfig cfg;
  cfg.max_wheel_rpm = 8000;  // Isolate trajectory tracking from the 7500 RPM actuator limit.
  OmniMpcTracker fast(cfg);
  fast.setPlan({{0, 0}, {8, 0}});
  Twist feedback{};
  Pose pose{};
  for (int i = 0; i < 100; ++i) {
    grid.origin.position.x = pose.position.x - 4;
    const auto command = fast.track(pose, feedback, grid, {}, {}, 0.02 * i);
    EXPECT_LE(command.linear.x - feedback.linear.x, 0.060001);
    EXPECT_NEAR(command.linear.y, 0, 1e-8);
    pose.position.x += command.linear.x * 0.02;
    feedback = command;
  }
  EXPECT_NEAR(feedback.linear.x, 2.5, 0.001);
  EXPECT_DOUBLE_EQ(tracker.profileSpeed(0), 2.5);
  const auto capped = tracker.track(pose, feedback, grid, {}, {}, 2.0);
  EXPECT_NEAR(capped.linear.x, 7500 * 2 * M_PI * 0.060 / (19 * 60), 1e-8);
  EXPECT_LT(tracker.profileSpeed(7.9), 0.85);
  EXPECT_DOUBLE_EQ(tracker.profileSpeed(8), 0);
}

TEST_F(TrackerTest, CornerSlowsBeforeTurnAndRecovers)
{
  tracker.setPlan({{0, 0}, {3, 0}, {3, 0}, {3, 3}});
  EXPECT_DOUBLE_EQ(tracker.profileSpeed(0.5), 2.5);
  EXPECT_LT(tracker.profileSpeed(2.6), 1.8);
  EXPECT_LT(tracker.profileSpeed(3.0), 0.35);
  EXPECT_GT(tracker.profileSpeed(4.2), 2.3);
  const auto at_corner = tracker.track({{3, 0}, 0}, {{0.25, 0}, 0}, grid, {}, {}, 0);
  EXPECT_GT(at_corner.linear.y, 0);
  EXPECT_LT(std::hypot(at_corner.linear.x, at_corner.linear.y), 0.35);
}

TEST_F(TrackerTest, ExactWheelEnvelopeInBothModes)
{
  constexpr double wheel_limit = 7500 * 2 * M_PI * 0.06 / (19 * 60);
  for (const bool priority : {false, true}) {
    for (const int sign : {-1, 1}) {
      const auto command = saturateWheels({{2, 0}, sign * 4.0}, 7500, priority);
      EXPECT_GT(command.linear.x, 0.0);
      EXPECT_LT(command.linear.x, 2.0);
      EXPECT_NEAR(command.wz, sign * (priority ? 4.0 : 2 * command.linear.x), 1e-9);
      double peak = 0;
      for (const double x : {0.15, -0.15}) {
        for (const double y : {0.175, -0.175}) {
          peak = std::max(peak, std::hypot(command.linear.x - y * command.wz,
              command.linear.y + x * command.wz));
        }
      }
      EXPECT_NEAR(peak, wheel_limit, 1e-9);
    }
  }
  const auto pure = saturateWheels({{1, 0}, -20}, 7500, true);
  EXPECT_NEAR(pure.linear.x, 0, 1e-9);
  EXPECT_NEAR(pure.wz, -wheel_limit / std::hypot(0.15, 0.175), 1e-9);
}

TEST_F(TrackerTest, ProfileFollowsClockAndBaseFrame)
{
  SpinProfile spin{SpinMode::MODULATED, 2, 1, 0.5, -1};
  const Pose pose{{0, 0}, M_PI / 2};
  const auto command = tracker.track(pose, {{0, -0.8}, 0}, grid, {}, spin, 0.5);
  EXPECT_NEAR(command.wz, -3, 1e-9);
  EXPECT_NEAR(command.linear.x, 0, 1e-9);
  EXPECT_LT(command.linear.y, -0.8);
  spin.mode = SpinMode::CRUISE;
  EXPECT_DOUBLE_EQ(tracker.track({}, {}, grid, {}, spin, 0.5).wz, -2);
  spin.mode = SpinMode::OFF;
  EXPECT_DOUBLE_EQ(tracker.track({}, {}, grid, {}, spin, 0.5).wz, 0);
}

TEST_F(TrackerTest, PredictedMovingObstacleDeflectsBeforeCollision)
{
  DynamicObstacle crossing{{1.5, 1.7}, {0, 0}, 0.20, 1.0,
    {{0.5, {1.5, 0.45}}, {1.0, {1.5, 0.30}}}};
  EXPECT_NEAR(crossing.at(0.25).y, 1.075, 1e-9);
  const Twist v{{1, 0}, 0};
  const auto clear = tracker.track({}, v, grid, {}, {}, 0);
  const auto avoid = tracker.track({}, v, grid, {crossing}, {}, 0);
  EXPECT_GT(avoid.linear.x, 0);
  EXPECT_LT(avoid.linear.y, clear.linear.y - 1e-5);
  crossing.predictions.clear();
  EXPECT_NEAR(tracker.track({}, v, grid, {crossing}, {}, 0).linear.y, 0, 1e-8);
}

TEST_F(TrackerTest, InflationGradientAndRotatingFootprint)
{
  for (int i = 0; i < 30; ++i) {
    mark(i * 0.05, 0.375, 220);
  }
  EXPECT_LT(tracker.track({}, {{1, 0}, 0}, grid, {}, {}, 0).linear.y, 0);
  mark(0.36, 0.02);
  tracker.setPlan({{0, 0}});
  const SpinProfile spin{SpinMode::CRUISE, 2};
  EXPECT_DOUBLE_EQ(tracker.track({}, {}, grid, {}, spin, 0).wz, 0);
  mark(0.36, 0.02, 0);
  EXPECT_DOUBLE_EQ(tracker.track({}, {}, grid, {}, spin, 0).wz, 2);
}

TEST_F(TrackerTest, BrakesAlongMeasuredMotionAndReleasesOnlyWithClearance)
{
  mark(0.02, 1.2);
  const auto stop = tracker.track({}, {{0, 2.0}, 0}, grid, {}, {}, 0);
  EXPECT_DOUBLE_EQ(stop.linear.x, 0);
  EXPECT_DOUBLE_EQ(stop.linear.y, 0);
  tracker.setPlan({{0, 0}, {3, 0}});
  EXPECT_DOUBLE_EQ(tracker.track({}, {{0, 2.0}, 0}, grid, {}, {}, 0).linear.x, 0);
  EXPECT_GT(tracker.track({}, {{0.2, 0}, 0}, grid, {}, {}, 0).linear.x, 0);
  EXPECT_GT(tracker.track({}, {}, grid, {}, {}, 0).linear.x, 0);
  grid.current = false;
  EXPECT_DOUBLE_EQ(tracker.track({}, {{1.5, 0}, 0}, grid, {}, {}, 0).linear.x, 0);
}

TEST_F(TrackerTest, DynamicTimeToContactAndUnknownMap)
{
  const DynamicObstacle approaching{{1.5, 0}, {-1, 0}, 0.25, 1, {}};
  EXPECT_DOUBLE_EQ(tracker.track({}, {{1.8, 0}, 0}, grid, {approaching}, {}, 0).linear.x, 0);
  mark(0.01, 0.01, 255);
  EXPECT_DOUBLE_EQ(tracker.track({}, {}, grid, {}, {}, 0).linear.x, 0);
}

struct DelayedOdomTest : TrackerTest, testing::WithParamInterface<int> {};

TEST_P(DelayedOdomTest, FiftyHzWithTenHzDelayedOdometry)
{
  constexpr double dt = 0.02, goal = 3.4;
  tracker.setPlan({{0, 0}, {goal, 0}});
  double speed = 0, x = 0, peak = 0, previous = 0, first_half_speed = 0;
  double max_deceleration = 0, overshoot = 0;
  int reversals = 0, restarts = 0;
  bool stopped = false;
  // Hold samples for five ticks, with up to 100 ms of additional latency.
  std::deque<std::pair<double, double>> history(GetParam(), {0, 0});
  Pose pose{};
  Twist odom{};
  for (int tick = 0; tick < 300; ++tick) {
    history.push_back({x, speed});
    if (tick % 5 == 0) {
      pose.position.x = history.front().first;
      odom.linear.x = history.front().second;
    }
    history.pop_front();
    grid.origin.position.x = pose.position.x - 4;
    const auto cmd = tracker.track(pose, odom, grid, {}, {}, tick * dt);
    EXPECT_NEAR(cmd.linear.y, 0, 1e-9);
    const double v = cmd.linear.x;
    if (v < -1e-8) {++reversals;}
    if (stopped && v > 1e-8) {++restarts;}
    stopped = v == 0 && peak > 0;
    EXPECT_LE(v - previous, 3.0 * dt + 1e-9);
    if (v > 0) {EXPECT_LE(previous - v, 3.5 * dt + 1e-9);}
    if (tick < 25) {
      EXPECT_GE(v, previous - 1e-9);
      first_half_speed = v;
    }
    previous = v;
    const double next = speed + std::clamp(v - speed, -3.5 * dt, 3.0 * dt);
    max_deceleration = std::max(max_deceleration, (speed - next) / dt);
    x += 0.5 * dt * (speed + next);
    speed = next;
    overshoot = std::max(overshoot, x - goal);
    peak = std::max(peak, speed);
  }
  EXPECT_GE(first_half_speed / 0.5, 2.0);
  EXPECT_GT(peak, 2.0);
  EXPECT_EQ(reversals, 0);
  EXPECT_EQ(restarts, 0);
  EXPECT_NEAR(x, goal, 0.05);
  EXPECT_LT(overshoot, 0.05);
  EXPECT_DOUBLE_EQ(speed, 0);
  RecordProperty("first_half_s_accel_m_s2", std::to_string(first_half_speed / 0.5));
  RecordProperty("peak_m_s", std::to_string(peak));
  RecordProperty("max_decel_m_s2", std::to_string(max_deceleration));
  RecordProperty("final_m", std::to_string(x));
  RecordProperty("overshoot_m", std::to_string(overshoot));
  RecordProperty("reversals", reversals);
  RecordProperty("restarts", restarts);
}

INSTANTIATE_TEST_SUITE_P(LatencyTicks, DelayedOdomTest, testing::Range(0, 6));

TEST_F(TrackerTest, ApproachesWallWithoutStopAndGoAtTenHz)
{
  double x = 0, speed = 0;
  Twist odom{};
  Pose pose{};
  for (int i = -30; i < 30; ++i) {mark(3.02, i * 0.05 + 0.01);}
  bool stopped = false;
  for (int i = 0; i < 300; ++i) {
    if (i % 5 == 0) {
      pose.position.x = x;
      odom.linear.x = speed;
    }
    const auto cmd = tracker.track(pose, odom, grid, {}, {}, i * 0.02);
    if (stopped) {ASSERT_EQ(cmd.linear.x, 0);}
    stopped = cmd.linear.x == 0;
    const double next = speed + std::clamp(cmd.linear.x - speed, -0.07, 0.06);
    x += 0.01 * (speed + next);
    speed = next;
    ASSERT_LE(x, 3.0 - 0.275 - 0.20);
  }
  EXPECT_TRUE(stopped);
  EXPECT_EQ(speed, 0);
  EXPECT_GT(x, 2.25);
  RecordProperty("footprint_clearance_m", std::to_string(3.0 - 0.275 - x));
}

TEST_F(TrackerTest, CommandCorridorFollowsSlipAndResetsAfterGapsOrStops)
{
  Twist cmd{};
  for (int i = 0; i < 30; ++i) {
    cmd = tracker.track({}, {}, grid, {}, {}, i * 0.02);
  }
  EXPECT_GE(cmd.linear.x, 0.45);
  EXPECT_LE(cmd.linear.x, 0.51 + 1e-9);
  EXPECT_NEAR(tracker.track({}, {}, grid, {}, {}, 1).linear.x, 0.06, 1e-9);
  tracker.track({}, {}, grid, {}, {}, 1.02);
  grid.current = false;
  EXPECT_EQ(tracker.track({}, {}, grid, {}, {}, 1.04).linear.x, 0);
  grid.current = true;
  EXPECT_NEAR(tracker.track({}, {}, grid, {}, {}, 1.06).linear.x, 0.06, 1e-9);
}

TEST_F(TrackerTest, CommandHistoryStaysInPlanFrameAcrossRotationAndReplan)
{
  tracker.track({}, {}, grid, {}, {}, 0);
  tracker.setPlan({{0, 0}, {7, 0}});
  const auto second = tracker.track({{}, M_PI / 2}, {}, grid, {}, {}, 0.02);
  EXPECT_NEAR(second.linear.x, 0, 1e-9);
  EXPECT_NEAR(second.linear.y, -0.12, 1e-9);
}

TEST_F(TrackerTest, EscapeRequiresSeparationFromEveryContact)
{
  const SpinProfile spin{SpinMode::CRUISE, 2};
  DynamicObstacle behind{{-0.40, 0}, {}, 0.20, 1, {}};
  Twist cmd{};
  mark(-0.23, 0.02);
  for (int i = 0; i < 15; ++i) {
    cmd = tracker.track({}, cmd, grid, {behind}, spin, i * 0.02);
    ASSERT_GT(cmd.linear.x, 0);
    EXPECT_LE(std::hypot(cmd.linear.x, cmd.linear.y), 0.5);
    EXPECT_EQ(cmd.wz, 0);
  }
  EXPECT_GT(cmd.linear.x, 0.45);
  // Free travel ahead now forces a speed slower than the rear contact.
  behind.velocity.x = 0.4;
  mark(0.82, 0);
  EXPECT_EQ(tracker.track({}, cmd, grid, {behind}, spin, 0.30).linear.x, 0);
  mark(0.82, 0, 0);
  behind.velocity.x = 0;
  mark(0.24, 0);
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 1).linear.x, 0);
  mark(0.24, 0, 0);
  mark(0.5, 0);
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 2).linear.x, 0);
  mark(0.5, 0, 0);
  behind.velocity.x = 0.8;
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 3).linear.x, 0);
  tracker.setPlan({{0, 0}, {-2, 0}});
  EXPECT_EQ(tracker.track({}, {}, grid, {}, spin, 4).linear.x, 0);
  mark(-0.23, 0.02, 0);
  behind.velocity.x = 0;
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 5).linear.x, 0);
  tracker.setPlan({{0, 0}, {0, 2}});
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 6).linear.y, 0);
}

TEST_F(TrackerTest, RotatingCornerYieldsToWallParallelTranslation)
{
  for (int i = -30; i <= 30; ++i) {mark(i * 0.05 + 0.01, 0.32);}
  const SpinProfile spin{SpinMode::CRUISE, 0.6};
  for (const double measured_wz : {0.0, 0.6}) {
    const auto cmd = tracker.track({}, {{0.25, 0}, measured_wz}, grid, {}, spin, 0);
    EXPECT_GT(cmd.linear.x, 0.25);
    EXPECT_EQ(cmd.wz, 0);
  }
}

TEST_F(TrackerTest, TranslationStopRetainsCollisionFreeSpin)
{
  mark(0.52, 0);
  const SpinProfile spin{SpinMode::CRUISE, 1};
  const auto cmd = tracker.track({}, {{1, 0}, 0}, grid, {}, spin, 0);
  EXPECT_EQ(cmd.linear.x, 0);
  EXPECT_EQ(cmd.wz, 1);
}

TEST_F(TrackerTest, BodyFrameSpinRespectsSmootherSlew)
{
  SpinProfile spin{SpinMode::CRUISE, 8};
  for (bool priority : {false, true}) {
    spin.spin_priority = priority;
    const auto cmd = tracker.track({}, {{1.5, 0}, 0}, grid, {}, spin, 0);
    EXPECT_LE(cmd.linear.x * cmd.wz, 3.0 + 1e-9);
    if (priority) {EXPECT_EQ(cmd.wz, 8);} else {EXPECT_GT(cmd.linear.x, 1.5);}
  }
}

TEST_F(TrackerTest, GridStaircaseRetainsCruise)
{
  std::vector<Point> path{{0, 0}};
  for (int i = 1; i <= 100; ++i) {
    path.push_back({0.05 * i, 0.05 * (i - 1)});
    path.push_back({0.05 * i, 0.05 * i});
  }
  tracker.setPlan(path);
  double minimum = 2.5;
  for (int i = 10; i < 120; ++i) {
    minimum = std::min(minimum, tracker.profileSpeed(i * 0.05));
  }
  EXPECT_GT(minimum, 2.3);
  Pose pose{};
  Twist cmd{};
  double cruise = 2.5;
  for (int i = 0; i < 110; ++i) {
    grid.origin.position = {pose.position.x - 4, pose.position.y - 4};
    cmd = tracker.track(pose, cmd, grid, {}, {}, i * 0.02);
    pose.position.x += cmd.linear.x * 0.02;
    pose.position.y += cmd.linear.y * 0.02;
    if (i >= 65) {cruise = std::min(cruise, std::hypot(cmd.linear.x, cmd.linear.y));}
  }
  EXPECT_GT(cruise, 2.0);
  RecordProperty("min_profile_m_s", std::to_string(minimum));
  RecordProperty("min_cruise_m_s", std::to_string(cruise));
}

TEST(ControlInputs, StaleProfileCannotRaiseLimitOrKeepSpin)
{
  SpinProfile profile{SpinMode::CRUISE, 1, 0, 0.6, 1, 0.8, true, true};
  EXPECT_EQ(profile.effective(1, 1.5).mode, SpinMode::CRUISE);
  for (double now : {0.9, 1.501}) {
    const auto stale = profile.effective(1, now);
    EXPECT_EQ(stale.mode, SpinMode::OFF);
    EXPECT_EQ(stale.max_speed_m_s, 0.8);
    EXPECT_FALSE(stale.power_boost || stale.spin_priority);
  }
  EXPECT_EQ(SpinProfile{}.effective(-1, 2).max_speed_m_s, 1.2);
}

TEST(CompetitionConfig, OnlySecondaryCloudsAreOptionalDuringFallback)
{
  const auto src = std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
  std::ifstream yaml(src / "mid360_nav_bringup/config/nav2_params_competition.yaml");
  ASSERT_TRUE(yaml);
  std::string line;
  bool secondary = false;
  unsigned optional = 0, required = 0;
  while (std::getline(yaml, line)) {
    if (line.find("topic: ") != std::string::npos) {
      secondary = line.find("/lidar/points_secondary") != std::string::npos;
    }
    const auto key = line.find("expected_update_rate:");
    if (key != std::string::npos) {
      const double seconds = std::stod(line.substr(line.find(':') + 1));
      if (secondary) {EXPECT_EQ(seconds, 0); ++optional;} else {EXPECT_GT(seconds, 0); ++required;}
    }
  }
  EXPECT_EQ(optional, 4u);
  EXPECT_EQ(required, 6u);
}

}  // namespace

TEST(ControlInputs, SpinAliasesAndInvalidModes)
{
  const auto spin = sentry_control::parseSpin(R"({"mode":"MODULATED","base_wz_rad_s":4.0,
    "amp_wz_rad_s":0.5,"freq_hz":0.6,"direction":-1,"max_speed_m_s":1.8,
    "spin_priority":true,"power_boost":true})");
  EXPECT_EQ(spin.mode, sentry_control::SpinMode::MODULATED);
  EXPECT_TRUE(spin.spin_priority && spin.power_boost);
  EXPECT_EQ(spin.direction, -1);
  EXPECT_THROW(sentry_control::parseSpin(R"({"mode":"unknown"})"), std::invalid_argument);
}

TEST(ControlInputs, TrackPredictionsAndRejectMalformedArrays)
{
  auto snapshot = sentry_control::parseObstacles(R"({
    "frame_id":"map","stamp_s":12.25,"obstacles":[{"id":1,"x":1,"y":0,"z":0.3,
    "vx":-1,"vy":0,"radius":0.4,"confidence":0.85,"predictions":[
    {"dt":0.5,"x":0.4,"y":0.2},{"dt":1.0,"x":0,"y":0.4}]}]})");
  EXPECT_EQ(snapshot.frame, "map");
  EXPECT_DOUBLE_EQ(snapshot.stamp_s, 12.25);
  ASSERT_EQ(snapshot.obstacles.size(), 1u);
  EXPECT_NEAR(snapshot.obstacles[0].at(0.75).y, 0.3, 1e-9);
  EXPECT_NEAR(snapshot.obstacles[0].at(1.25).x, -0.25, 1e-9);
  EXPECT_THROW(sentry_control::parseObstacles(
      R"({"frame_id":"map","stamp_s":1,"obstacles":null})"), std::invalid_argument);
}

TEST_F(TrackerTest, ContinuousEsdfRepelsWithoutInflationLayer)
{
  // Place a solid lethal wall (254) at y = +0.42 m ONLY (ZERO Nav2 inflation cells!).
  // Continuous 2D ESDF inside OmniMpcTracker must smoothly repel away (-y) using physical meters!
  for (int i = -10; i <= 40; ++i) {
    mark(i * 0.05 + 0.01, 0.42, 254);
  }
  const auto cmd = tracker.track({{0.0, 0.0}, 0.0}, {{0.5, 0.0}, 0.0}, grid, {}, {}, 0.0);
  EXPECT_GT(cmd.linear.x, 0.2);
  EXPECT_LT(cmd.linear.y, -0.01)
    << "Continuous ESDF must push away from nearby lethal wall even with zero InflationLayer!";
}
