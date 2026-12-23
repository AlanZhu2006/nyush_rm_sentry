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
  // Non-lethal InflationLayer cells (220) must NOT inject discontinuous lateral forces
  // that manufacture S-curves; obstacle clearance is governed purely by exact lethal geometry.
  for (int i = 0; i < 30; ++i) {
    mark(i * 0.05, 0.375, 220);
  }
  EXPECT_NEAR(tracker.track({}, {{1, 0}, 0}, grid, {}, {}, 0).linear.y, 0.0, 1e-9);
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
  mark(0.65, 0);
  EXPECT_EQ(tracker.track({}, cmd, grid, {behind}, spin, 0.30).linear.x, 0);
  mark(0.65, 0, 0);
  behind.velocity.x = 0;
  mark(0.24, 0);
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 1).linear.x, 0);
  mark(0.24, 0, 0);
  mark(0.45, 0);
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 2).linear.x, 0);
  mark(0.45, 0, 0);
  behind.velocity.x = 0.8;
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 3).linear.x, 0);
  tracker.setPlan({{0, 0}, {-2, 0}});
  EXPECT_EQ(tracker.track({}, {}, grid, {}, spin, 4).linear.x, 0);
  mark(-0.23, 0.02, 0);
  behind.velocity.x = 0;
  EXPECT_EQ(tracker.track({}, {}, grid, {behind}, spin, 5).linear.x, 0);
  tracker.setPlan({{0, 0}, {0, 2}});
  // Overlapping rear dynamic obstacle with tangent plan: must actively separate (+x > 0), never worsen!
  const auto tangent_escape = tracker.track({}, {}, grid, {behind}, spin, 6);
  EXPECT_GE(tangent_escape.linear.x, 0.0);
  if (std::abs(tangent_escape.linear.y) > 1e-6) {
    EXPECT_GT(tangent_escape.linear.x, 0.0) << "Must separate from overlapping rear obstacle when sliding";
  }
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
  // Place obstacle at x=0.82 (gap 0.525 m < stoppingDistance(1.0)=0.593 m so translation brakes
  // to 0, while full 0.25 s reaction-delay + braking + 1 rad/s spin remains genuinely clear!).
  mark(0.82, 0);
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

TEST_F(TrackerTest, RearLeftCornerWallSlidesSmoothlyIntoOpenSpace)
{
  // Reproduces real-robot arena_1 deadlock: obstacle 5.5 cm off rear-left corner (-0.25, +0.33),
  // while path starts toward (+0.83, +0.56) into wide-open space ahead!
  TrackerConfig indoor_cfg;
  indoor_cfg.cruise_m_s = 0.80;
  indoor_cfg.braking = {0.064, 3.5, 0.12, 0.054};
  OmniMpcTracker indoor(indoor_cfg);
  indoor.setPlan({{0.0, 0.0}, {3.0, 2.0}});
  for (double x = -0.40; x <= -0.10; x += 0.05) {
    for (double y = 0.33; y <= 0.55; y += 0.05) {
      mark(x, y, 254);
    }
  }
  Pose pose{{0.0, 0.0}, 0.0};
  Twist odom{};
  for (int i = 0; i < 45; ++i) {
    const auto cmd = indoor.track(pose, odom, grid, {}, {}, i * 0.02);
    ASSERT_GT(cmd.linear.x, i == 0 ? 0.045 : 0.05) << "CBF projection must slide past rear-left corner instead of deadlocking at tick " << i;
    odom.linear.x = cmd.linear.x;
    odom.linear.y = cmd.linear.y;
    pose.position.x += cmd.linear.x * 0.02;
    pose.position.y += cmd.linear.y * 0.02;
  }
  EXPECT_GT(pose.position.x, 0.35) << "Robot must smoothly clear the corner and advance toward goal!";
}

TEST_F(TrackerTest, StraightCorridorHasZeroDiscontinuityAndZeroSCurve)
{
  // Walls at y = +0.60 and y = -0.60 (with Nav2 inflation cells in between).
  // Moving down y = 0 must produce ZERO lateral command and smooth continuous response across d=0.525m!
  TrackerConfig indoor_cfg;
  indoor_cfg.cruise_m_s = 0.80;
  indoor_cfg.half_length_m = 0.285;  // Nav2 padded footprint
  indoor_cfg.half_width_m = 0.285;
  indoor_cfg.braking = {0.064, 3.5, 0.18, 0.054};
  for (int x = -10; x <= 75; ++x) {
    mark(x * 0.05 + 0.01, 0.61, 254);
    mark(x * 0.05 + 0.01, 0.56, 253);
    mark(x * 0.05 + 0.01, 0.46, 200);
    mark(x * 0.05 + 0.01, -0.61, 254);
    mark(x * 0.05 + 0.01, -0.56, 253);
    mark(x * 0.05 + 0.01, -0.46, 200);
  }
  // Sweep path y across the old 0.535 m cliff: lateral command change per 1 cm step must be tiny & smooth!
  double prev_vy = 0.0;
  for (int k = 0; k <= 12; ++k) {
    const double py = 0.02 + k * 0.01;
    OmniMpcTracker probe(indoor_cfg);
    probe.setPlan({{0.0, py}, {3.5, py}});
    const auto cmd = probe.track({{1.0, py}, 0.0}, {{0.5, 0.0}, 0.0}, grid, {}, {}, 0.0, 0.0, 0.80);
    if (k > 0) {
      EXPECT_LT(std::abs(cmd.linear.y - prev_vy), 0.03)
        << "Discontinuity detected at path_y=" << py;
    }
    prev_vy = cmd.linear.y;
  }
  // Closed-loop traverse along straight corridor at -45 deg yaw: must align square & stay straight!
  OmniMpcTracker runner(indoor_cfg);
  runner.setPlan({{0.0, 0.0}, {3.0, 0.0}});
  Pose pose{{0.0, 0.05}, -M_PI / 4.0};
  Twist odom{};
  double max_lat = 0.0;
  for (int i = 0; i < 250; ++i) {
    const auto cmd = runner.track(pose, odom, grid, {}, {}, i * 0.02, 0.0, 0.80);
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const double vx_w = c * cmd.linear.x - s * cmd.linear.y;
    const double vy_w = s * cmd.linear.x + c * cmd.linear.y;
    pose.position.x += vx_w * 0.02;
    pose.position.y += vy_w * 0.02;
    pose.yaw += cmd.wz * 0.02;
    odom = cmd;
    max_lat = std::max(max_lat, std::abs(pose.position.y));
    if (pose.position.x >= 2.85) {break;}
  }
  EXPECT_GT(pose.position.x, 2.80) << "Must traverse 1.2 m corridor cleanly starting at -45 deg yaw";
  EXPECT_LT(max_lat, 0.10) << "Must NOT weave an S-curve inside straight corridor";
  // Square must have aligned closer to 0 or -90 deg (saving ~23 cm of width)!
  const double err_to_90 = std::min(std::abs(pose.yaw), std::abs(pose.yaw + M_PI / 2.0));
  EXPECT_LT(err_to_90, 0.35) << "Chassis yaw should smoothly square up to corridor";
}

TEST_F(TrackerTest, PaddedWallOverlapAt45DegEscapesSmoothlyWithoutCycle)
{
  // Reproduces exact live arena_1 stopped pose: padded 0.285 m square at -44.2 deg yaw,
  // right wall grazing front-left corner by -1.1 mm overlap while corridor left is open!
  TrackerConfig indoor_cfg;
  indoor_cfg.cruise_m_s = 0.80;
  indoor_cfg.half_length_m = 0.285;
  indoor_cfg.half_width_m = 0.285;
  indoor_cfg.braking = {0.064, 3.5, 0.18, 0.054};
  // Wall along y = +0.40 m (robot center at y = 0, yaw = -44.2 deg -> corner reaches y = +0.403 m -> -3 mm overlap!)
  for (int x = -20; x <= 60; ++x) {
    mark(x * 0.05 + 0.01, 0.42, 254);
  }
  OmniMpcTracker indoor(indoor_cfg);
  indoor.setPlan({{0.0, 0.0}, {3.0, -0.10}});
  Pose pose{{0.0, 0.0}, -44.2 * M_PI / 180.0};
  Twist odom{};
  int zero_ticks = 0;
  for (int i = 0; i < 80; ++i) {
    // Inject +/-1 mm position noise & +/-0.5 deg yaw noise as required by pre-drive gate!
    Pose noisy = pose;
    noisy.position.x += ((i % 3) - 1) * 0.001;
    noisy.position.y += (((i + 1) % 3) - 1) * 0.001;
    noisy.yaw += ((i % 2) ? 0.5 : -0.5) * M_PI / 180.0;
    const auto cmd = indoor.track(noisy, odom, grid, {}, {}, i * 0.02, 0.0, 0.80);
    const double spd = std::hypot(cmd.linear.x, cmd.linear.y);
    if (spd < 0.015) {++zero_ticks;}
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    pose.position.x += (c * cmd.linear.x - s * cmd.linear.y) * 0.02;
    pose.position.y += (s * cmd.linear.x + c * cmd.linear.y) * 0.02;
    pose.yaw += cmd.wz * 0.02;
    odom = cmd;
  }
  EXPECT_EQ(zero_ticks, 0) << "Must never deadlock or produce 0.06->0 cycles under noisy corner overlap";
  EXPECT_GT(pose.position.x, 0.65) << "Must smoothly separate from wall and make steady forward progress";
  EXPECT_LT(pose.position.y, -0.02) << "Must gently push away from grazing wall into open space";
}

TEST_F(TrackerTest, CompetitionSpeedPasses90cmDoorwayAndRejectsDynamicSpinCollision)
{
  // Claude P1 #2 regression: at full competition 2.5 m/s (braking_margin_m=0.20),
  // a centered 0.90 m doorway (walls at y = +/-0.45 m, padded half-width 0.285 m -> 0.165 m/side)
  // must remain smoothly passable instead of freezing at the door jambs!
  TrackerConfig comp_cfg;
  comp_cfg.cruise_m_s = 2.5;
  comp_cfg.half_length_m = 0.285;
  comp_cfg.half_width_m = 0.285;
  comp_cfg.braking = {0.20, 3.5, 0.25, 0.15};
  for (int y = 9; y <= 30; ++y) {
    mark(1.52, y * 0.05 + 0.01, 254);   // wall starting at y = +0.45 m
    mark(1.52, -y * 0.05 - 0.01, 254);  // wall starting at y = -0.45 m
  }
  OmniMpcTracker comp(comp_cfg);
  comp.setPlan({{0.0, 0.0}, {3.0, 0.0}});
  Pose pose{{0.0, 0.0}, 0.0};
  Twist odom{};
  for (int i = 0; i < 180; ++i) {
    const auto cmd = comp.track(pose, odom, grid, {}, {}, i * 0.02, 0.0, 2.5);
    pose.position.x += cmd.linear.x * 0.02;
    pose.position.y += cmd.linear.y * 0.02;
    odom = cmd;
    if (pose.position.x >= 2.5) {break;}
  }
  EXPECT_GT(pose.position.x, 2.4) << "Competition tracker must glide cleanly through a 0.90 m doorway";

  // Codex P1 #4 regression: pure tactical spin must stop when an approaching dynamic obstacle
  // would strike a rotating chassis corner!
  DynamicObstacle approaching_corner{{0.55, 0.0}, {-0.5, 0.0}, 0.15, 1.0, {}};
  const SpinProfile spin{SpinMode::CRUISE, 2.0};
  OmniMpcTracker spin_check(comp_cfg);
  spin_check.setPlan({{0.0, 0.0}});
  const auto spin_cmd = spin_check.track({{0.0, 0.0}, 0.0}, {}, grid, {approaching_corner}, spin, 0.0);
  EXPECT_DOUBLE_EQ(spin_cmd.wz, 0.0) << "Spin must stop before sweeping a corner into an approaching dynamic obstacle";

  // Codex P1 #6 regression: teleportation inside a solid lethal block must stop cleanly!
  for (int y = -12; y <= 12; ++y) {
    for (int x = -12; x <= 12; ++x) {
      mark(x * 0.05 + 0.01, y * 0.05 + 0.01, 254);
    }
  }
  OmniMpcTracker solid_block(comp_cfg);
  solid_block.setPlan({{0.0, 0.0}, {2.0, 0.0}});
  const auto blocked_cmd = solid_block.track({{0.0, 0.0}, 0.0}, {}, grid, {}, {}, 0.0);
  EXPECT_DOUBLE_EQ(blocked_cmd.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(blocked_cmd.linear.y, 0.0);
}

TEST_F(TrackerTest, ThreeWayAuditRegressionsSpinBrakeRearChaseDoorway45AndMultiWall)
{
  TrackerConfig comp_cfg;
  comp_cfg.cruise_m_s = 2.5;
  comp_cfg.half_length_m = 0.285;
  comp_cfg.half_width_m = 0.285;
  comp_cfg.braking = {0.20, 3.5, 0.25, 0.15};

  // 1. Codex P0-1 regression: emergency braking inside stopping distance must NEVER retain spin!
  {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    for (int y = -20; y <= 20; ++y) {
      c[static_cast<int>((y * 0.05 + 4.0) / 0.05) * 160 + static_cast<int>((0.76 + 4.0) / 0.05)] = 254;
    }
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{0.0, 0.0}, {3.0, 0.0}});
    const SpinProfile spin{SpinMode::CRUISE, 2.0};
    const auto cmd = t.track({{0.0, 0.0}, 0.0}, {{1.0, 0.0}, 2.0}, g, {}, spin, 0.0);
    EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(cmd.linear.y, 0.0);
    EXPECT_DOUBLE_EQ(cmd.wz, 0.0) << "Codex P0-1: emergency braking must zero spin immediately";
  }

  // 2. Codex P0-2 regression: 20 ms rotational collision must be caught by Lipschitz continuous sweep!
  {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    DynamicObstacle grazing_spin{{0.526, 0.0}, {0.30, 0.0}, 0.15, 1.0, {}};
    const SpinProfile spin{SpinMode::CRUISE, 2.0 * M_PI};
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{0.0, 0.0}});
    const auto cmd = t.track({{0.0, 0.0}, 3.0 * M_PI / 16.0}, {}, g, {grazing_spin}, spin, 0.0);
    EXPECT_DOUBLE_EQ(cmd.wz, 0.0) << "Codex P0-2: Lipschitz sweep must catch 20 ms rotational hit";
  }

  // 3. Claude P1 #2 regression: chased from behind by a faster obstacle must NOT brake to zero!
  {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    // Robot at (0,0) moving +1.0 m/s; chaser behind at (-0.835, 0) moving +2.0 m/s (gap = 0.40 m).
    DynamicObstacle chaser{{-0.835, 0.0}, {2.0, 0.0}, 0.15, 1.0, {}};
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{0.0, 0.0}, {5.0, 0.0}});
    const auto cmd = t.track({{0.0, 0.0}, 0.0}, {{1.0, 0.0}, 0.0}, g, {chaser}, {}, 0.0);
    EXPECT_GT(cmd.linear.x, 0.9) << "Claude P1 #2: must keep accelerating away from rear chaser";
  }

  // 4. Claude P2 #4 + Codex P1 regression: starting at rest at (1.40, 0), yaw=45 deg before 0.90 m doorway!
  {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    for (int y = 9; y <= 30; ++y) {
      c[static_cast<int>((y * 0.05 + 0.01 + 4.0) / 0.05) * 160 + static_cast<int>((1.52 + 4.0) / 0.05)] = 254;
      c[static_cast<int>((-y * 0.05 - 0.01 + 4.0) / 0.05) * 160 + static_cast<int>((1.52 + 4.0) / 0.05)] = 254;
    }
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{1.40, 0.0}, {3.0, 0.0}});
    Pose pose{{1.40, 0.0}, M_PI / 4.0};
    Twist odom{};
    for (int i = 0; i < 220; ++i) {
      const auto cmd = t.track(pose, odom, g, {}, {}, i * 0.02, 0.0, 2.5);
      const double cs = std::cos(pose.yaw), sn = std::sin(pose.yaw);
      pose.position.x += (cs * cmd.linear.x - sn * cmd.linear.y) * 0.02;
      pose.position.y += (sn * cmd.linear.x + cs * cmd.linear.y) * 0.02;
      pose.yaw += cmd.wz * 0.02;
      odom = cmd;
      if (pose.position.x >= 2.4) {break;}
    }
    EXPECT_GT(pose.position.x, 2.2) << "Must rotate square from rest at 45 deg and pass 0.90 m doorway";
  }

  // 5. Codex P1 regression: opposing front corner overlaps must escape along -Y instead of deadlocking!
  {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    // Two cells grazing front-left and front-right corners symmetrically at y = +0.274
    c[static_cast<int>((0.30 + 4.0) / 0.05) * 160 + static_cast<int>((0.30 + 4.0) / 0.05)] = 254;
    c[static_cast<int>((0.30 + 4.0) / 0.05) * 160 + static_cast<int>((-0.30 + 4.0) / 0.05)] = 254;
    TrackerConfig cfg0 = comp_cfg;
    cfg0.half_length_m = 0.275;
    cfg0.half_width_m = 0.275;
    OmniMpcTracker t(cfg0);
    t.setPlan({{0.0, 0.0}, {2.0, 0.0}});
    const auto cmd = t.track({{0.0, 0.0}, 0.0}, {}, g, {}, {}, 0.0);
    EXPECT_LT(cmd.linear.y, -0.05) << "Codex P1: symmetric front corner overlap must retreat along -Y";
  }
}

TEST_F(TrackerTest, FinalThreeWayCounterexamplesAllClosed)
{
  TrackerConfig comp_cfg;
  comp_cfg.cruise_m_s = 2.5;
  comp_cfg.half_length_m = 0.285;
  comp_cfg.half_width_m = 0.285;
  comp_cfg.braking = {0.20, 3.5, 0.25, 0.15};

  // 1. Codex P0-1 exact counterexample: indoor emergency brake with opposite-sign yaw reversal
  //    (vx=0.70, yaw=-0.16, measured.wz=+2.40, wz_req=-0.25, wall x=0.588, delay=0.212).
  {
    TrackerConfig ind;
    ind.cruise_m_s = 0.80;
    ind.max_wz_rad_s = 2.40;
    ind.half_length_m = 0.275;
    ind.half_width_m = 0.275;
    ind.braking = {0.064, 3.5, 0.212, 0.054};
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4.0, -4.0}, 0.0}, true};
    // Wall starting near x = 0.588 m -> cell column x in [0.588, 0.638] via shifted origin
    g.origin.position.x = -4.0 + 0.038;
    for (int gy = 40; gy <= 120; ++gy) {
      c[gy * 160 + 91] = 254;  // left face at -3.962 + 91*0.05 = 0.588 m
    }
    OmniMpcTracker t(ind);
    t.setPlan({{0.0, 0.0}, {2.0, 0.0}});
    const SpinProfile rev_spin{SpinMode::CRUISE, 0.25, 0.0, 0.6, -1, 0.80, false, false};
    const double yaw = -0.16;
    const Point v_body{0.70 * std::cos(-yaw), 0.70 * std::sin(-yaw)};
    const auto cmd = t.track({{0.0, 0.0}, yaw}, {v_body, 2.40}, g, {}, rev_spin, 0.0, 0.0, 0.80);
    EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(cmd.linear.y, 0.0);
    EXPECT_DOUBLE_EQ(cmd.wz, 0.0) << "Codex P0-1: slewed yaw reversal during brake must zero spin";
  }

  // 2. Codex P1 exact leaf-tunneling counterexample: wz=2*pi, yaw=pi/512, circle at (0.553030865, 0), r=0.15.
  {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    DynamicObstacle micro_graze{{0.553030865, 0.0}, {0.0, 0.0}, 0.15, 1.0, {}};
    const SpinProfile spin{SpinMode::CRUISE, 2.0 * M_PI};
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{0.0, 0.0}});
    const auto cmd = t.track({{0.0, 0.0}, M_PI / 512.0}, {}, g, {micro_graze}, spin, 0.0);
    EXPECT_DOUBLE_EQ(cmd.wz, 0.0) << "Codex P1: uncertified leaf must fail closed (20 um hit)";
  }

  // 3. Codex P1 exact 20 ms dynamic sweep counterexample: vx=2.5, circle r=0.15 at (5.504851, -2.573953),
  //    vel=(-3.562178, 3.5) grazes bare box at t=0.85 s while 0.84/0.86 s look clear!
  {
    TrackerConfig bare = comp_cfg;
    bare.half_length_m = 0.275;
    bare.half_width_m = 0.275;
    std::vector<uint8_t> c(240 * 160, 0);
    CostGrid g{c.data(), 240, 160, 0.05, {{-2, -4}, 0}, true};
    DynamicObstacle fast_cross{{5.504851, -2.573953}, {-3.562178, 3.5}, 0.15, 1.0, {}};
    OmniMpcTracker t(bare);
    t.setPlan({{0.0, 0.0}, {6.0, 0.0}});
    const auto cmd = t.track({{0.0, 0.0}, 0.0}, {{2.5, 0.0}, 0.0}, g, {fast_cross}, {}, 0.0, 0.0, 2.5);
    // Continuous sweep catches t=0.85 s graze (old 20 ms sampled sweep stayed at 2.5 m/s and hit!)
    // and trims speed just enough (~2.31 m/s) so the robot passes > 5 cm clear behind the obstacle!
    EXPECT_LT(cmd.linear.x, 2.40)
      << "Codex P1: exact continuous circle-box sweep must catch t=0.85 s fast cross";
    double min_gap = 1e9;
    for (int k = 0; k <= 1500; ++k) {
      const double tt = k * 0.001;
      const double rx = cmd.linear.x * tt;
      const double ry = cmd.linear.y * tt;
      const double ox = fast_cross.position.x + fast_cross.velocity.x * tt;
      const double oy = fast_cross.position.y + fast_cross.velocity.y * tt;
      const double dx = std::max(0.0, std::abs(ox - rx) - bare.half_length_m);
      const double dy = std::max(0.0, std::abs(oy - ry) - bare.half_width_m);
      min_gap = std::min(min_gap, std::hypot(dx, dy) - fast_cross.radius);
    }
    EXPECT_GT(min_gap, 0.03) << "Commanded velocity must remain strictly collision-free at t=0.85 s!";
  }

  // 4. Claude P1-1 + Codex P1: CRUISE mode doorway square-up at 20, 45, 70 deg AND near-goal doorway!
  for (const double deg : {20.0, 45.0, 70.0}) {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    for (int y = 9; y <= 30; ++y) {
      c[static_cast<int>((y * 0.05 + 0.01 + 4.0) / 0.05) * 160 + static_cast<int>((1.52 + 4.0) / 0.05)] = 254;
      c[static_cast<int>((-y * 0.05 - 0.01 + 4.0) / 0.05) * 160 + static_cast<int>((1.52 + 4.0) / 0.05)] = 254;
    }
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{1.40, 0.0}, {3.0, 0.0}});
    const SpinProfile cruise{SpinMode::CRUISE, 0.6, 0.0, 0.6, 1, 2.2, false, false};
    Pose pose{{1.40, 0.0}, deg * M_PI / 180.0};
    Twist odom{};
    for (int i = 0; i < 240; ++i) {
      const auto cmd = t.track(pose, odom, g, {}, cruise, i * 0.02, 0.0, 2.5);
      const double cs = std::cos(pose.yaw), sn = std::sin(pose.yaw);
      pose.position.x += (cs * cmd.linear.x - sn * cmd.linear.y) * 0.02;
      pose.position.y += (sn * cmd.linear.x + cs * cmd.linear.y) * 0.02;
      pose.yaw += cmd.wz * 0.02;
      odom = cmd;
      if (pose.position.x >= 2.2) {break;}
    }
    EXPECT_GT(pose.position.x, 2.0) << "Claude P1-1: CRUISE must square up and pass 0.90 m door from " << deg << " deg";
  }

  // Near-goal 0.90 m doorway (goal at x=1.65 -> remaining=0.25 m > xy_goal_tolerance)
  {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    for (int y = 9; y <= 30; ++y) {
      c[static_cast<int>((y * 0.05 + 0.01 + 4.0) / 0.05) * 160 + static_cast<int>((1.52 + 4.0) / 0.05)] = 254;
      c[static_cast<int>((-y * 0.05 - 0.01 + 4.0) / 0.05) * 160 + static_cast<int>((1.52 + 4.0) / 0.05)] = 254;
    }
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{1.40, 0.0}, {1.65, 0.0}});
    const auto cmd = t.track({{1.40, 0.0}, M_PI / 4.0}, {}, g, {}, {}, 0.0, 0.0, 2.5);
    EXPECT_GT(std::abs(cmd.wz), 0.1) << "Codex P1: near-goal doorway (remaining=0.25 m) must still align";
  }

  // 5. Claude P1-2 + Codex P1: rear chaser (2.0 m/s at 0.40 m gap) under 0.8/1.0/1.3 m/s caps & EVADE spin!
  for (const double speed_cap : {0.8, 1.0, 1.3}) {
    std::vector<uint8_t> c(160 * 160, 0);
    CostGrid g{c.data(), 160, 160, 0.05, {{-4, -4}, 0}, true};
    DynamicObstacle chaser{{-0.835, 0.0}, {2.0, 0.0}, 0.15, 1.0, {}};
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{0.0, 0.0}, {5.0, 0.0}});
    const SpinProfile evade{SpinMode::MODULATED, 1.6, 0.75, 0.6, 1, speed_cap, false, false};
    const auto cmd = t.track({{0.0, 0.0}, 0.0}, {{speed_cap * 0.8, 0.0}, 0.0}, g, {chaser}, evade, 0.4, 0.0, speed_cap);
    EXPECT_GT(cmd.linear.x, 0.70 * speed_cap)
      << "Claude P1-2: must flee rear chaser at max safe speed under cap=" << speed_cap;
  }

  // 6. Codex P1 exact multi-wall shallow penetration (10 mm X / 20 mm Y -> nearest corners (+/-0.275, 0.265))
  {
    std::vector<uint8_t> c(160 * 160, 0);
    // For padded half_length=half_width=0.285:
    //   cell (85, 85) = [+0.275, +0.325] x [+0.265, +0.315] -> 10 mm X pen, 20 mm Y pen
    //   cell (73, 85) = [-0.325, -0.275] x [+0.265, +0.315] -> 10 mm X pen, 20 mm Y pen
    CostGrid g{c.data(), 160, 160, 0.05, {{-3.975, -3.985}, 0.0}, true};
    c[85 * 160 + 85] = 254;
    c[85 * 160 + 73] = 254;
    OmniMpcTracker t(comp_cfg);
    t.setPlan({{0.0, 0.0}, {2.0, 0.0}});
    const auto cmd = t.track({{0.0, 0.0}, 0.0}, {}, g, {}, {}, 0.0);
    EXPECT_LT(cmd.linear.y, -0.05) << "Codex P1: 10 mm X / 20 mm Y dual-corner penetration must escape -Y";
  }
}
