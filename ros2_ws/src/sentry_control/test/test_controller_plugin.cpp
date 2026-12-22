#include <gtest/gtest.h>
#include <nav2_core/controller.hpp>
#include <pluginlib/class_loader.hpp>
#include <tf2_ros/buffer.h>

#include <cmath>

TEST(ControllerPlugin, LoadConfigureTransformLimitAndStop)
{
  rclcpp::init(0, nullptr);
  {
    pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
    auto controller = loader.createSharedInstance("sentry_control::OmniMpcController");
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_test");
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_costmap");
    map->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
    map->set_parameter(rclcpp::Parameter("global_frame", "odom"));
    map->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
    map->configure();
    map->getLayeredCostmap()->resizeMap(160, 160, 0.05, -4, -4);
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped fixed;
    fixed.header.frame_id = "map";
    fixed.child_frame_id = "odom";
    fixed.transform.translation.x = 2;
    fixed.transform.rotation.z = fixed.transform.rotation.w = std::sqrt(0.5);
    tf->setTransform(fixed, "test", true);
    controller->configure(node, "FollowPath", tf, map);
    controller->activate();

    nav_msgs::msg::Path plan;
    plan.header.frame_id = "map";
    plan.poses.resize(2);
    plan.poses[0].pose.position.x = plan.poses[1].pose.position.x = 2;
    plan.poses[1].pose.position.y = 6;
    controller->setPlan(plan);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.orientation.w = 1;
    geometry_msgs::msg::Twist measured;
    measured.linear.x = 1.2;
    auto run = [&]() {return controller->computeVelocityCommands(pose, measured, nullptr);};
    auto cmd = run();
    EXPECT_EQ(cmd.header.frame_id, "base_link");
    EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 1.2);  // No decision profile yet.
    EXPECT_NEAR(cmd.twist.linear.y, 0, 1e-8);
    controller->setSpeedLimit(20, true);
    EXPECT_NEAR(run().twist.linear.x, 0.5, 1e-8);
    controller->setSpeedLimit(0.35, false);
    EXPECT_NEAR(run().twist.linear.x, 0.35, 1e-8);
    controller->setSpeedLimit(0, false);
    const auto resumed = run().twist.linear.x;
    EXPECT_GT(resumed, 0.35);
    EXPECT_LE(resumed, 1.2);
    map->getCostmap()->setCost(92, 80, 254);
    EXPECT_DOUBLE_EQ(run().twist.linear.x, 0);
    controller->deactivate();
    controller->cleanup();
    map->cleanup();
  }
  rclcpp::shutdown();
}
