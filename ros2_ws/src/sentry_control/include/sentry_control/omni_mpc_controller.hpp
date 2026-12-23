#ifndef SENTRY_CONTROL_OMNI_MPC_CONTROLLER_HPP
#define SENTRY_CONTROL_OMNI_MPC_CONTROLLER_HPP

#include "sentry_control/control_inputs.hpp"

#include <nav2_core/controller.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <mutex>
#include <optional>
#include <vector>

namespace sentry_control
{
/// Nav2 lifecycle adapter for the 50 Hz swerve tracker.
class OmniMpcController final : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & limit, const bool & percentage) override;

private:
  using String = std_msgs::msg::String;
  using Flags = std_msgs::msg::UInt8;
  void publishFlags(uint8_t flags);
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  rclcpp::Subscription<String>::SharedPtr spin_sub_, obstacles_sub_;
  rclcpp_lifecycle::LifecyclePublisher<Flags>::SharedPtr flags_pub_;
  std::mutex mutex_;
  std::optional<OmniMpcTracker> tracker_;
  std::vector<uint8_t> costmap_snapshot_;
  std::string plan_frame_;
  SpinProfile spin_;
  double spin_stamp_{-1.0};
  ObstacleSnapshot obstacles_;
  double cruise_{}, limit_{};
  bool active_{false};
  uint8_t last_flags_{};
};

}  // namespace sentry_control
#endif
