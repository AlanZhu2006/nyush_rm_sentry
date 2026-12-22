#ifndef SENTRY_CONTROL_OMNI_MPC_CORE_HPP
#define SENTRY_CONTROL_OMNI_MPC_CORE_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

namespace sentry_control
{

struct BrakingLimits
{
  double margin_m;
  double deceleration_m_s2;
  // Include the observation age, one sample period and actuator response time.
  double delay_s;
  // Extra proactive slowdown margin beyond margin_m (defaults to 0.15 m for 2.5 m/s competition).
  double proactive_margin_m{0.15};
};

/// Required free distance measured from the footprint along the velocity direction.
/// Returns positive infinity for invalid braking parameters or speed magnitude.
double stoppingDistance(double measured_speed_m_s, const BrakingLimits & limits) noexcept;

class BrakingGuard
{
public:
  explicit BrakingGuard(BrakingLimits limits) noexcept;

  /// Limit a requested speed magnitude using observed free distance from the footprint.
  /// Missing clearance stops motion. After a trip require 8 cm of extra clearance.
  double limitSpeed(double requested_speed_m_s, double measured_speed_m_s, double clearance_m) noexcept;
  static constexpr double proactive_margin_m = 0.15;

private:
  BrakingLimits limits_;
  bool braking_{false};
};

struct Point
{
  double x{}, y{};
};

struct Pose
{
  Point position;
  double yaw{};
};

struct Twist
{
  Point linear;
  double wz{};
};

enum class SpinMode { OFF, CRUISE, MODULATED };

struct SpinProfile
{
  SpinMode mode{SpinMode::OFF};
  double base_wz_rad_s{}, amp_wz_rad_s{}, freq_hz{0.6};
  int direction{1};
  double max_speed_m_s{2.5};
  bool power_boost{}, spin_priority{};

  /// Drop spin and boost on a publisher timeout without raising its speed cap.
  SpinProfile effective(double stamp_s, double now_s) const;
};

struct Prediction
{
  double dt;
  Point position;
};

struct DynamicObstacle
{
  Point position, velocity;
  double radius{}, confidence{1.0};
  std::vector<Prediction> predictions;

  /// Interpolate published predictions, then extrapolate with the reported velocity.
  Point at(double seconds) const;
};

/// Non-owning row-major Nav2 costmap, with the grid origin in the plan frame.
/// Unknown and off-map cells block travel. The caller holds the map lock.
struct CostGrid
{
  const uint8_t * cells{};
  unsigned width{}, height{};
  double resolution{};
  Pose origin;
  bool current{false};
};

struct TrackerConfig
{
  double cruise_m_s{2.5};
  double lateral_accel_m_s2{2.0};
  double accel_m_s2{3.0};
  double max_wz_rad_s{8.0};
  double max_wheel_rpm{7500.0};
  double half_length_m{0.275}, half_width_m{0.275};
  BrakingLimits braking{0.20, 3.5, 0.25};
};

/// Limit a body twist using the four physical lever arms, 60 mm wheel and 19:1 drive.
Twist saturateWheels(Twist body, double max_rpm, bool spin_priority);

class OmniMpcTracker
{
public:
  explicit OmniMpcTracker(TrackerConfig config = {});
  /// Resample a plan in metres. Replanning preserves the braking latch.
  void setPlan(const std::vector<Point> & path);
  /// Discard integration history on lifecycle or coordinate-frame changes.
  void resetMotion() {have_cmd_ = false;}
  double profileSpeed(double distance_m) const;
  /// At 50 Hz, supply pose, costmap and obstacles in the plan frame.
  /// Measured and returned twists are in base_link. Times are seconds.
  Twist track(
    Pose pose, Twist measured, const CostGrid & grid,
    const std::vector<DynamicObstacle> & obstacles, const SpinProfile & spin,
    double now_s, double obstacle_age_s = 0, double speed_limit_m_s = 2.5);

private:
  struct Sample
  {
    Point position;
    double s, speed;
  };
  Sample sample(double s) const;
  double project(Point position);

  TrackerConfig config_;
  BrakingGuard guard_;
  std::vector<Sample> path_;
  double progress_{};
  bool acquired_{false};
  Point last_cmd_world_{};
  Point last_position_{};
  double held_pose_s_{};
  double last_call_s_{};
  bool have_cmd_{false};
  // Exact O(W*H) continuous 2D Euclidean Signed Distance Field (ESDF) in meters
  // computed from lethal cells (>= 254), eliminating discrete InflationLayer sensitivity.
  std::vector<float> esdf_m_;
  std::vector<float> edt_tmp_;
  std::vector<int> edt_v_;
  std::vector<float> edt_z_;
  unsigned esdf_w_{0};
  unsigned esdf_h_{0};
};

}  // namespace sentry_control

#endif
