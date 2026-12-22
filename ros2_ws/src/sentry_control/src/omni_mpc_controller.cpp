#include "sentry_control/omni_mpc_controller.hpp"

#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/costmap_filters/filter_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace sentry_control
{
namespace
{
// Transform the grid origin, robot and tracks into the plan frame once per
// cycle. This keeps the resampled path valid across map-to-odom corrections.
struct Transform
{
  double x{}, y{}, yaw{};

  Point vector(Point v) const
  {
    return {std::cos(yaw) * v.x - std::sin(yaw) * v.y, std::sin(yaw) * v.x + std::cos(yaw) * v.y};
  }
  Point point(Point p) const
  {
    const auto v = vector(p);
    return {v.x + x, v.y + y};
  }
};
}  // namespace

void OmniMpcController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map)
{
  const auto node = parent.lock();
  if (!node || !map || !tf) {
    throw nav2_core::PlannerException("Missing controller dependencies");
  }
  node_ = parent;
  tf_ = std::move(tf);
  map_ = std::move(map);
  auto parameter = [&](const std::string & key, double value) {
      const auto full_name = name + "." + key;
      if (!node->has_parameter(full_name)) {
        node->declare_parameter<double>(full_name, value);
      }
      return node->get_parameter(full_name).as_double();
    };

  TrackerConfig config;
  config.cruise_m_s = parameter("max_speed_m_s", config.cruise_m_s);
  config.lateral_accel_m_s2 = parameter("lateral_accel_m_s2", config.lateral_accel_m_s2);
  config.accel_m_s2 = parameter("accel_m_s2", config.accel_m_s2);
  config.max_wz_rad_s = parameter("max_wz_rad_s", config.max_wz_rad_s);
  config.max_wheel_rpm = parameter("max_wheel_rpm", config.max_wheel_rpm);
  config.braking.margin_m = parameter("braking_margin_m", config.braking.margin_m);
  config.braking.deceleration_m_s2 = parameter("deceleration_m_s2", config.braking.deceleration_m_s2);
  config.braking.delay_s = parameter("reaction_delay_s", config.braking.delay_s);
  config.braking.proactive_margin_m =
    parameter("proactive_margin_m", config.braking.proactive_margin_m);
  for (const auto & p : map_->getRobotFootprint()) {
    config.half_length_m = std::max(config.half_length_m, std::abs(p.x));
    config.half_width_m = std::max(config.half_width_m, std::abs(p.y));
  }
  tracker_.emplace(config);
  cruise_ = limit_ = config.cruise_m_s;
  flags_pub_ = node->create_publisher<Flags>("/sentry/control_flags", 10);
  spin_sub_ = node->create_subscription<String>(
    "/decision/spin_profile", 10, [this](const String & msg) {
      const auto node = node_.lock();
      if (!node) {return;}
      try {
        const auto profile = parseSpin(msg.data);
        std::lock_guard<std::mutex> lock(mutex_);
        spin_ = profile;
        spin_stamp_ = node->now().seconds();
      } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000, "Spin profile: %s", e.what());
        std::lock_guard<std::mutex> lock(mutex_);
        spin_stamp_ = -1;
      }
    });
  obstacles_sub_ = node->create_subscription<String>(
    "/perception/dynamic_obstacles", 10, [this](const String & msg) {
      try {
        auto parsed = parseObstacles(msg.data);
        std::lock_guard<std::mutex> lock(mutex_);
        obstacles_ = std::move(parsed);
      } catch (const std::exception & e) {
        if (const auto node = node_.lock()) {
          RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000, "Obstacles: %s", e.what());
        }
      }
    });
}

void OmniMpcController::activate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  flags_pub_->on_activate();
  active_ = true;
}

void OmniMpcController::publishFlags(uint8_t flags)
{
  if (!flags && !last_flags_) {return;}
  Flags msg;
  msg.data = flags;
  flags_pub_->publish(msg);
  last_flags_ = flags;
}

void OmniMpcController::deactivate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
  if (tracker_) {tracker_->resetMotion();}
  publishFlags(0);
  flags_pub_->on_deactivate();
}

void OmniMpcController::cleanup()
{
  spin_sub_.reset();
  obstacles_sub_.reset();
  std::lock_guard<std::mutex> lock(mutex_);
  flags_pub_.reset();
  tracker_.reset();
  map_.reset();
  tf_.reset();
  plan_frame_.clear();
  spin_ = {};
  spin_stamp_ = -1;
  obstacles_ = {};
  active_ = false;
}

void OmniMpcController::setSpeedLimit(const double & limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    limit_ = cruise_;
  } else {
    limit_ = std::isfinite(limit) ?
      std::clamp(percentage ? cruise_ * limit / 100 : limit, 0.0, cruise_) : 0;
  }
}

void OmniMpcController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (tracker_ && plan_frame_ != path.header.frame_id) {tracker_->resetMotion();}
  plan_frame_.clear();
  if (!tracker_ || path.poses.empty() || path.header.frame_id.empty()) {
    throw nav2_core::PlannerException("Empty or unframed swerve plan");
  }
  std::vector<Point> points;
  points.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    if (!pose.header.frame_id.empty() && pose.header.frame_id != path.header.frame_id) {
      throw nav2_core::PlannerException("Mixed plan frames");
    }
    points.push_back({pose.pose.position.x, pose.pose.position.y});
  }
  try {
    tracker_->setPlan(points);
  } catch (const std::invalid_argument & e) {
    throw nav2_core::PlannerException(e.what());
  }
  plan_frame_ = path.header.frame_id;
}

geometry_msgs::msg::TwistStamped OmniMpcController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker *)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto node = node_.lock();
  if (!active_ || !tracker_ || !node || plan_frame_.empty()) {
    throw nav2_core::PlannerException("Swerve tracker not ready");
  }
  const auto stamp = node->now();
  const double now = stamp.seconds();
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = stamp;
  cmd.header.frame_id = map_->getBaseFrameID();
  const Twist measured{{velocity.linear.x, velocity.linear.y}, velocity.angular.z};
  const auto lookup = [&](const std::string & from) -> Transform {
      if (from == plan_frame_) {return {};}
      const auto transform = tf_->lookupTransform(plan_frame_, from, tf2::TimePointZero);
      const auto & t = transform.transform;
      return {t.translation.x, t.translation.y, tf2::getYaw(t.rotation)};
    };
  const double age = now - obstacles_.stamp_s;
  const bool recent = age >= -0.05 && age <= 0.5 && !obstacles_.obstacles.empty();
  const auto profile = spin_.effective(spin_stamp_, now);
  try {
    const std::string map_frame = map_->getGlobalFrameID();
    const auto grid_tf = lookup(map_frame);
    const auto robot_tf = pose.header.frame_id == map_frame ? grid_tf : lookup(pose.header.frame_id);
    const Pose robot{robot_tf.point({pose.pose.position.x, pose.pose.position.y}),
      robot_tf.yaw + tf2::getYaw(pose.pose.orientation)};
    std::vector<DynamicObstacle> obstacles;
    if (recent) {
      const auto obs_tf = obstacles_.frame == map_frame ? grid_tf : lookup(obstacles_.frame);
      obstacles = obstacles_.obstacles;
      for (auto & obstacle : obstacles) {
        obstacle.position = obs_tf.point(obstacle.position);
        obstacle.velocity = obs_tf.vector(obstacle.velocity);
        for (auto & prediction : obstacle.predictions) {
          prediction.position = obs_tf.point(prediction.position);
        }
      }
    }
    auto * map = map_->getCostmap();
    bool current = false;
    unsigned size_x = 0, size_y = 0;
    double resolution = 0.0;
    double origin_x = 0.0, origin_y = 0.0;
    {
      // Take an immutable ~25 KB snapshot under a minimal lock (~10 us) so 50 Hz tracking
      // never blocks 10 Hz costmap updates or clear_entirely_local_costmap services.
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
      current = map_->isCurrent();
      size_x = map->getSizeInCellsX();
      size_y = map->getSizeInCellsY();
      resolution = map->getResolution();
      origin_x = map->getOriginX();
      origin_y = map->getOriginY();
      const size_t nbytes = static_cast<size_t>(size_x) * static_cast<size_t>(size_y);
      costmap_snapshot_.resize(nbytes);
      if (nbytes > 0 && map->getCharMap() != nullptr) {
        std::copy_n(map->getCharMap(), nbytes, costmap_snapshot_.data());
      }
    }
    const CostGrid grid{
      costmap_snapshot_.empty() ? nullptr : costmap_snapshot_.data(),
      size_x, size_y, resolution,
      {grid_tf.point({origin_x, origin_y}), grid_tf.yaw},
      current};
    const Twist result = tracker_->track(
      robot, measured, grid, obstacles, profile, now,
      recent ? std::max(age, 0.0) : 0.0, limit_);
    cmd.twist.linear.x = result.linear.x;
    cmd.twist.linear.y = result.linear.y;
    cmd.twist.angular.z = result.wz;
    publishFlags(current ? (profile.power_boost ? 4 : 0) | (profile.spin_priority ? 8 : 0) : 0);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000, "Controller TF: %s", e.what());
    tracker_->resetMotion();
    publishFlags(0);
  }
  return cmd;
}

}  // namespace sentry_control

PLUGINLIB_EXPORT_CLASS(sentry_control::OmniMpcController, nav2_core::Controller)
