#include "sentry_decision/nav_dispatcher.hpp"
#include "sentry_decision/safety_tree.hpp"

#include <action_msgs/msg/goal_status_array.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <set>
#include <vector>

namespace sentry_decision {
namespace {

using Bool = std_msgs::msg::Bool;
using Bearing = std_msgs::msg::Float64;
using Grid = nav_msgs::msg::OccupancyGrid;
using String = std_msgs::msg::String;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Pose = geometry_msgs::msg::PoseStamped;
using Twist = geometry_msgs::msg::Twist;
using Navigate = nav2_msgs::action::NavigateToPose;
using NavClient = rclcpp_action::Client<Navigate>;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
using StatusArray = action_msgs::msg::GoalStatusArray;

double SteadySeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double Yaw(const geometry_msgs::msg::Quaternion &q) {
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (!std::isfinite(norm) || norm < 1e-12) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::atan2(2 * (q.w*q.z + q.x*q.y), norm - 2 * (q.y*q.y + q.z*q.z));
}

String JsonMessage(const nlohmann::json &value) {
  String message;
  message.data = value.dump();
  return message;
}

class DecisionNode : public rclcpp::Node {
public:
  DecisionNode() : Node("sentry_decision"), config_{
      declare_parameter("retreat_hp_ratio", 0.32), declare_parameter("recover_hp_ratio", 0.78),
      declare_parameter("data_timeout_s", 0.60), declare_parameter("map_cmd_timeout_s", 15.0),
      declare_parameter("referee_grace_s", 1.5)},
      engine_(config_), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false),
      dispatcher_(declare_parameter("nav_action_timeout_s", 3.0)) {
    const auto share = ament_index_cpp::get_package_share_directory("sentry_decision");
    BT::BehaviorTreeFactory factory;
    const bool dispatch = declare_parameter("enable_nav_dispatch", true);
    const auto zones_file = declare_parameter("zones_file", share + "/config/rmuc_arena_zones.yaml");
    SchedulerConfig settings{declare_parameter<std::string>("arena_profile", "auto"),
                             declare_parameter("switch_margin", 0.15),
                             declare_parameter("min_dwell_s", 3.0),
                             declare_parameter("cruise_wz_rad_s", 0.6)};
    const auto nav_action = declare_parameter<std::string>("nav_action_name", "/navigate_to_pose");
    const bool observer_mode = declare_parameter("observer_mode", false);
    if (observer_mode) {
      RegisterSafetyNodes(factory, mission_.safety, decision_);
    } else {
      scheduler_.emplace(LoadArenaZones(zones_file), settings);
      RegisterMissionNodes(factory, *scheduler_, mission_, decision_);
      bearings_ = create_publisher<Bearing>("/decision/threat_bearing", 10);
      if (dispatch) {
        nav_ = rclcpp_action::create_client<Navigate>(this, nav_action);
      }
    }
    tree_ = factory.createTreeFromFile(share + "/config/rmuc_tactical_bt.xml");
    states_ = create_publisher<String>("/decision/state", 10);
    // Isolate observer mode from live tactical spin control (fixes Codex P2!).
    profiles_ = create_publisher<String>(
      observer_mode ? "/decision/observer/spin_profile" : "/decision/spin_profile", 10);

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    const auto sensor = rclcpp::SensorDataQoS().keep_last(1);
    if (scheduler_) {
      subs_.push_back(create_subscription<Grid>("/map", latched, [this](Grid::UniquePtr msg) {
        const auto &info = msg->info;
        const auto &p = info.origin.position;
        const double yaw = Yaw(info.origin.orientation);
        if (msg->header.frame_id != "map" || !std::isfinite(p.x) || !std::isfinite(p.y) ||
            !std::isfinite(yaw) || !std::isfinite(info.resolution) || info.resolution <= 0 ||
            !info.width || !info.height ||
            msg->data.size() != static_cast<std::size_t>(info.width) * info.height) {
          RCLCPP_WARN(get_logger(), "Ignoring invalid static arena map");
          return;
        }
        mission_.map = ArenaMap{{p.x, p.y, yaw}, info.resolution, info.width, info.height,
                                std::move(msg->data)};
      }));
    }
    subs_.push_back(create_subscription<Bool>("/icp_probe/ready", latched,
      [this](const Bool &msg) { inputs_.icp_ready = msg.data; }));
    subs_.push_back(create_subscription<Odom>("/odom", sensor, [this](const Odom &msg) {
      const auto &vel = msg.twist.twist.linear;
      engine_.ObserveOdometry({std::hypot(vel.x, vel.y),
                               SampleTime(msg.header.stamp, config_.data_timeout_s)});
    }));
    const auto command_topic = declare_parameter<std::string>("command_topic", "/cmd_vel_nav_ready");
    subs_.push_back(create_subscription<Twist>(command_topic, 1, [this](const Twist &msg) {
      const double speed = std::hypot(msg.linear.x, msg.linear.y);
      const double stamp = SteadySeconds();
      engine_.ObserveCommand({speed, stamp});
      if (std::isfinite(speed) && speed > 0.0) {
        body_heading_ = std::atan2(msg.linear.y, msg.linear.x);
        heading_stamp_s_ = stamp;
      }
    }));
    subs_.push_back(create_subscription<Cloud>("/lidar/points_primary", sensor,
      [this](const Cloud &msg) {
        inputs_.primary_stamp_s = SampleTime(msg.header.stamp, config_.data_timeout_s);
      }));
    auto on_secondary_cloud = [this](const Cloud &msg) {
      // Require non-empty cloud so primary-only fallback keepalives cannot mask a dead secondary
      // LiDAR, while subscribing to BOTH /lidar/points_secondary and /lidar/points_secondary_clear
      // ensures a healthy secondary LiDAR looking at open floor (0 obstacles, >0 clear pts) never
      // falsely triggers the 1.0 m/s single-LiDAR cap (fixes Claude P2-3 & Codex P2!).
      if (static_cast<std::size_t>(msg.width) * msg.height > 0u) {
        inputs_.secondary_stamp_s = SampleTime(msg.header.stamp, config_.data_timeout_s);
      }
    };
    subs_.push_back(create_subscription<Cloud>("/lidar/points_secondary", sensor, on_secondary_cloud));
    subs_.push_back(create_subscription<Cloud>("/lidar/points_secondary_clear", sensor, on_secondary_cloud));
    subs_.push_back(create_subscription<String>("/referee/state", 10, [this](const String &msg) {
      if (!engine_.ObserveRefereePacket(msg.data, SteadySeconds())) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid /referee/state JSON fields");
      }
    }));
    subs_.push_back(create_subscription<String>("/sentry/health", 10, [this](const String &msg) {
      const auto health = ParseLinkHealth(msg.data);
      if (!health) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid /sentry/health JSON fields");
      }
      inputs_.link_ok = health.value_or(false);
      inputs_.link_stamp_s = SteadySeconds();
    }));
    subs_.push_back(create_subscription<String>("/perception/dynamic_obstacles", 10,
      [this](const String &msg) {
        auto sample = ParseObstacles(msg.data);
        if (!sample) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid map obstacle sample");
          return;
        }
        const double age = now().seconds() - sample->stamp_s;
        if (age >= -0.15 && age <= config_.data_timeout_s && sample->stamp_s > obstacle_source_s_) {
          obstacle_source_s_ = sample->stamp_s;
          obstacle_stamp_s_ = SteadySeconds() - std::max(0.0, age);
          mission_.obstacles = std::move(sample->obstacles);
        }
      }));
    subs_.push_back(create_subscription<Pose>("/referee/map_command", 10, [this](const Pose &msg) {
      const auto &p = msg.pose.position;
      const double yaw = Yaw(msg.pose.orientation);
      const double stamp = SampleTime(msg.header.stamp, config_.map_cmd_timeout_s);
      if (msg.header.frame_id != "map" || !std::isfinite(p.x) || !std::isfinite(p.y) ||
          !std::isfinite(yaw) || stamp == kUnseen) {
        return;
      }
      const double source = rclcpp::Time(msg.header.stamp).seconds();
      if (!mission_.operator_goal || source > mission_.operator_goal->stamp_s) {
        mission_.operator_goal = OperatorGoal{{p.x, p.y, yaw}, source};
        inputs_.operator_stamp_s = stamp;
      }
    }));
    subs_.push_back(create_subscription<StatusArray>(nav_action + "/_action/status", latched,
      [this](const StatusArray &msg) { ObserveGoalStatus(msg); }));
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { Tick(); });
  }

private:
  double SampleTime(const builtin_interfaces::msg::Time &stamp, double max_age_s) {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000 || (stamp.sec == 0 && stamp.nanosec == 0)) {
      return kUnseen;
    }
    const double age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
    if (age < -0.15 || age > max_age_s) {
      return kUnseen;
    }
    return SteadySeconds() - std::max(0.0, age);
  }

  void ObserveGoalStatus(const StatusArray &msg) {
    // The first transient-local snapshot can contain aborts that predate this process.
    decltype(aborted_goals_) aborted;
    for (const auto &item : msg.status_list) {
      const auto &id = item.goal_info.goal_id.uuid;
      // A terminal status can arrive even when the result service reply is lost.
      using Status = action_msgs::msg::GoalStatus;
      if (handle_ && id == handle_->get_goal_id() &&
          (item.status == Status::STATUS_SUCCEEDED || item.status == Status::STATUS_CANCELED ||
           item.status == Status::STATUS_ABORTED)) {
        dispatcher_.OnResult(item.status == Status::STATUS_SUCCEEDED, SteadySeconds());
        handle_.reset();
      }
      if (item.status == action_msgs::msg::GoalStatus::STATUS_ABORTED &&
          aborted.insert(id).second && have_status_snapshot_ && !aborted_goals_.count(id)) {
        engine_.ObserveGoalAbort(SteadySeconds());
      }
    }
    have_status_snapshot_ = true;
    aborted_goals_.swap(aborted);
  }

  // Retire only our own timed-out goal. A late acceptance may arrive during
  // another mission, so a blanket cancel would also stop the replacement.
  void CancelRetired(const GoalHandle::SharedPtr &handle) {
    if (handle) {
      try {
        nav_->async_cancel_goal(handle);
      } catch (const std::exception &e) {
        RCLCPP_WARN(get_logger(), "Retired Nav2 goal cancel failed: %s", e.what());
      }
    }
  }

  void CancelActive() {
    try {
      nav_->async_cancel_goal(handle_, [this, id = handle_->get_goal_id()](auto response) {
        if (handle_ && handle_->get_goal_id() == id && response->goals_canceling.empty()) {
          dispatcher_.OnCancelRejected();
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Nav2 cancellation not accepted");
        }
      });
    } catch (const std::exception &e) {
      dispatcher_.OnCancelRejected();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Nav2 cancel failed: %s", e.what());
    }
  }

  void Dispatch() {
    if (!nav_) {
      return;
    }
    const auto generation = dispatcher_.Generation();
    const auto request = dispatcher_.Update(decision_, nav_->action_server_is_ready(), mission_.now_s);
    if (generation != dispatcher_.Generation()) {
      RCLCPP_WARN(get_logger(), "Nav2 action request timed out, backing off");
      CancelRetired(handle_);
      handle_.reset();
      return;
    }
    if (request == NavDispatcher::Request::Cancel) {
      CancelActive();
    }
    if (request != NavDispatcher::Request::Send) {
      return;
    }
    const auto &pose = *decision_.target_pose;
    Navigate::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = pose.x;
    goal.pose.pose.position.y = pose.y;
    goal.pose.pose.orientation.z = std::sin(pose.yaw / 2);
    goal.pose.pose.orientation.w = std::cos(pose.yaw / 2);

    NavClient::SendGoalOptions options;
    options.goal_response_callback = [this, generation](GoalHandle::SharedPtr handle) {
      if (generation != dispatcher_.Generation()) {
        CancelRetired(handle);
        return;
      }
      handle_ = std::move(handle);
      const auto next = dispatcher_.OnResponse(handle_ != nullptr, SteadySeconds());
      if (!handle_) {
        RCLCPP_WARN(get_logger(), "Nav2 rejected waypoint");
      } else if (next == NavDispatcher::Request::Cancel) {
        CancelActive();
      }
    };
    options.result_callback = [this](const GoalHandle::WrappedResult &result) {
      if (!handle_ || result.goal_id != handle_->get_goal_id()) {
        return;
      }
      handle_.reset();
      dispatcher_.OnResult(result.code == rclcpp_action::ResultCode::SUCCEEDED, SteadySeconds());
      if (result.code == rclcpp_action::ResultCode::ABORTED ||
          result.code == rclcpp_action::ResultCode::UNKNOWN) {
        RCLCPP_WARN(get_logger(), "Nav2 waypoint ended with status %d", static_cast<int>(result.code));
      }
    };
    try {
      nav_->async_send_goal(goal, options);
    } catch (const std::exception &e) {
      dispatcher_.OnResponse(false, mission_.now_s);
      RCLCPP_WARN(get_logger(), "Nav2 send failed: %s", e.what());
    }
  }

  void Tick() {
    try {
      const auto tf = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
      const auto &p = tf.transform.translation;
      mission_.robot = {p.x, p.y, Yaw(tf.transform.rotation)};
      inputs_.map_tf_fresh = SampleTime(tf.header.stamp, config_.data_timeout_s) != kUnseen &&
          std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(mission_.robot.yaw);
    } catch (const tf2::TransformException &) {
      inputs_.map_tf_fresh = false;
    }
    mission_.now_s = SteadySeconds();
    if (mission_.now_s - obstacle_stamp_s_ > config_.data_timeout_s) {
      mission_.obstacles.clear();
    }
    mission_.command_heading_rad = mission_.robot.yaw;
    if (mission_.now_s - heading_stamp_s_ <= config_.data_timeout_s) {
      mission_.command_heading_rad += body_heading_;
    } else if (decision_.target_pose) {
      mission_.command_heading_rad = std::atan2(decision_.target_pose->y - mission_.robot.y,
                                                decision_.target_pose->x - mission_.robot.x);
    }
    mission_.completed_goal = dispatcher_.Completed();
    inputs_.robot_pose = mission_.robot;
    inputs_.active_goal = dispatcher_.ActiveGoal();
    mission_.safety = engine_.Evaluate(inputs_, mission_.now_s);
    mission_.referee = engine_.Referee().value_or(RefereeState{});
    if (tree_.tickRoot() != BT::NodeStatus::SUCCESS) {
      decision_ = {};
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "No mission branch succeeded");
    }
    Dispatch();
    if (bearings_ && mission_.safety.threat_bearing &&
        mission_.safety.contact_stamp_s != last_bearing_s_) {
      Bearing bearing;
      bearing.data = *mission_.safety.threat_bearing;
      bearings_->publish(bearing);
      last_bearing_s_ = mission_.safety.contact_stamp_s;
    }
    states_->publish(JsonMessage(StateMessage(mission_.safety, decision_)));
    profiles_->publish(JsonMessage(SpinMessage(decision_)));
  }

  SafetyConfig config_;
  TacticalEngine engine_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  SafetyInputs inputs_;
  MissionInputs mission_;
  std::optional<WaypointScheduler> scheduler_;
  MissionDecision decision_;
  double body_heading_ = 0.0, heading_stamp_s_ = kUnseen;
  double obstacle_source_s_ = kUnseen, obstacle_stamp_s_ = kUnseen;
  NavClient::SharedPtr nav_;
  GoalHandle::SharedPtr handle_;
  NavDispatcher dispatcher_;
  BT::Tree tree_;
  bool have_status_snapshot_ = false;
  std::set<std::array<std::uint8_t, 16>> aborted_goals_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Publisher<String>::SharedPtr states_, profiles_;
  rclcpp::Publisher<Bearing>::SharedPtr bearings_;
  double last_bearing_s_ = kUnseen;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace sentry_decision

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_decision::DecisionNode>());
  rclcpp::shutdown();
  return 0;
}
