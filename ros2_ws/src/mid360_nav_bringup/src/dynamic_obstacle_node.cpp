// ROS 2 wrapper around DynamicObstacleTracker.
//
// Subscribes to the non-ground cloud (base_link), transforms it into the map
// frame, subtracts the static PCD map, clusters and tracks robot-sized dynamic
// obstacles at a fixed rate and publishes:
//   /perception/dynamic_obstacles  std_msgs/String JSON (contract section 2.2)
//   /perception/dynamic_markers    visualization_msgs/MarkerArray
//   /perception/dynamic_cloud      sensor_msgs/PointCloud2 (cluster points +
//                                  predicted footprints, map frame)
// With no usable static map it stays alive as a warned no-op (unless
// require_static_map:=false, which tracks every non-ground cluster).
// Published stamps are those of the processed scan: when the input stalls nothing
// is re-published, and one empty list is sent once every track is older than
// max_coast_s.
#include "mid360_nav_bringup/dynamic_obstacle_tracker.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
using PointCloud = sensor_msgs::msg::PointCloud2;
using mid360_nav_bringup::DynamicObstacleTracker;
using mid360_nav_bringup::DynamicTrackerParams;
using mid360_nav_bringup::TrackOutput;
constexpr double kPi = 3.14159265358979323846;

Eigen::Affine3f ToEigen(const geometry_msgs::msg::TransformStamped & stamped)
{
  const auto & t = stamped.transform.translation;
  const auto & r = stamped.transform.rotation;
  Eigen::Quaternionf q(
    static_cast<float>(r.w), static_cast<float>(r.x), static_cast<float>(r.y),
    static_cast<float>(r.z));
  if (q.norm() < 1e-6F) {
    q = Eigen::Quaternionf::Identity();
  } else {
    q.normalize();
  }
  Eigen::Affine3f result = Eigen::Affine3f::Identity();
  result.linear() = q.toRotationMatrix();
  result.translation() = Eigen::Vector3f(
    static_cast<float>(t.x), static_cast<float>(t.y), static_cast<float>(t.z));
  return result;
}

PointCloud MakeXyzCloud(
  const std::vector<Eigen::Vector3f> & points, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp)
{
  PointCloud cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  cloud.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  if (points.empty()) {
    return cloud;   // iterators dereference the first byte of `data`
  }
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  for (const auto & p : points) {
    *x = p.x();
    *y = p.y();
    *z = p.z();
    ++x;
    ++y;
    ++z;
  }
  return cloud;
}
}  // namespace

class DynamicObstacleNode : public rclcpp::Node
{
public:
  DynamicObstacleNode()
  : Node("dynamic_obstacle_node"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/perception/non_ground");
    const auto map_path = declare_parameter<std::string>("map_path", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    const auto rate_hz = declare_parameter<double>("rate_hz", 10.0);
    require_static_map_ = declare_parameter<bool>("require_static_map", true);
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.05);
    input_max_range_ = declare_parameter<double>("input_max_range", 15.0);
    footprint_points_ = declare_parameter<int>("footprint_points", 16);
    min_publish_speed_ = declare_parameter<double>("min_publish_speed", 0.0);

    DynamicTrackerParams params;
    params.static_bg_radius = declare_parameter<double>("static_bg_radius", params.static_bg_radius);
    params.static_map_voxel = declare_parameter<double>("static_map_voxel", params.static_map_voxel);
    params.floor_clearance = declare_parameter<double>("floor_clearance", params.floor_clearance);
    params.cluster_cell = declare_parameter<double>("cluster_cell", params.cluster_cell);
    params.min_cluster_points = declare_parameter<int>(
      "min_cluster_points", params.min_cluster_points);
    params.min_cluster_diameter = declare_parameter<double>(
      "min_cluster_diameter", params.min_cluster_diameter);
    params.max_cluster_diameter = declare_parameter<double>(
      "max_cluster_diameter", params.max_cluster_diameter);
    params.min_cluster_height = declare_parameter<double>(
      "min_cluster_height", params.min_cluster_height);
    params.max_cluster_height = declare_parameter<double>(
      "max_cluster_height", params.max_cluster_height);
    params.max_gate = declare_parameter<double>("max_gate", params.max_gate);
    params.confirm_hits = declare_parameter<int>("confirm_hits", params.confirm_hits);
    params.max_misses = declare_parameter<int>("max_misses", params.max_misses);
    params.max_coast_s = declare_parameter<double>("max_coast_s", params.max_coast_s);
    params.max_speed = declare_parameter<double>("max_speed", params.max_speed);
    params.accel_noise = declare_parameter<double>("accel_noise", params.accel_noise);
    params.meas_noise = declare_parameter<double>("meas_noise", params.meas_noise);
    params.prediction_horizons = declare_parameter<std::vector<double>>(
      "prediction_horizons", params.prediction_horizons);

    if (input_topic_.empty() || map_frame_.empty() || !std::isfinite(rate_hz) ||
      rate_hz <= 0.0 || rate_hz > 100.0 || !std::isfinite(tf_timeout_s_) ||
      tf_timeout_s_ < 0.0 || tf_timeout_s_ > 0.5 || !(input_max_range_ > 0.0) ||
      footprint_points_ < 3 || footprint_points_ > 128 ||
      !std::isfinite(min_publish_speed_) || min_publish_speed_ < 0.0)
    {
      throw std::invalid_argument("dynamic_obstacle_node: invalid topic/rate/timeout parameters");
    }
    for (const double h : params.prediction_horizons) {
      if (!std::isfinite(h) || h <= 0.0 || h > 5.0) {
        throw std::invalid_argument("prediction_horizons must be within (0, 5] s");
      }
    }
    tracker_ = std::make_unique<DynamicObstacleTracker>(params);
    LoadStaticMap(map_path);

    obstacles_pub_ = create_publisher<std_msgs::msg::String>(
      "/perception/dynamic_obstacles", rclcpp::QoS(10));
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/perception/dynamic_markers", rclcpp::QoS(10));
    cloud_pub_ = create_publisher<PointCloud>(
      "/perception/dynamic_cloud", rclcpp::SensorDataQoS());
    cloud_sub_ = create_subscription<PointCloud>(
      input_topic_, rclcpp::SensorDataQoS(),
      [this](PointCloud::ConstSharedPtr message) {
        queue_.push_back(std::move(message));
        while (queue_.size() > 4u) {
          queue_.pop_front();
        }
      });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz), [this]() { Tick(); });

    RCLCPP_INFO(
      get_logger(),
      "Dynamic obstacle tracker: input=%s map_frame=%s static_points=%zu enabled=%s",
      input_topic_.c_str(), map_frame_.c_str(), static_points_, enabled_ ? "true" : "false");
  }

private:
  void LoadStaticMap(const std::string & map_path)
  {
    enabled_ = !require_static_map_;
    if (map_path.empty()) {
      RCLCPP_WARN(
        get_logger(), "map_path is empty: static background subtraction unavailable; %s",
        enabled_ ? "tracking all non-ground clusters" : "node is a no-op");
      return;
    }
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_path, cloud) != 0) {
      RCLCPP_WARN(
        get_logger(), "Failed to load static map '%s'; %s", map_path.c_str(),
        enabled_ ? "tracking all non-ground clusters" : "node is a no-op");
      return;
    }
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud.size());
    for (const auto & p : cloud) {
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        points.emplace_back(p.x, p.y, p.z);
      }
    }
    static_points_ = tracker_->SetStaticMap(points);
    if (static_points_ == 0) {
      RCLCPP_WARN(get_logger(), "Static map '%s' has no finite points", map_path.c_str());
      return;
    }
    enabled_ = true;
  }

  void Tick()
  {
    if (!enabled_ || ProcessLatest()) {
      return;
    }
    // No usable input: coasted tracks must not be re-published under a fresh stamp.
    const auto now = get_clock()->now();
    if (tracker_->ExpireStale(now.seconds()) && tracker_->tracker().tracks().empty()) {
      Publish(now);
    }
  }

  // Runs one tracking cycle on the newest queued cloud whose TF is ready,
  // avoiding starvation when 10 Hz clouds arrive faster than 70 ms TF latency (Codex P2!).
  bool ProcessLatest()
  {
    const auto now = get_clock()->now();
    while (!queue_.empty()) {
      const double age_s = (now - rclcpp::Time(queue_.front()->header.stamp)).seconds();
      if (age_s > 0.30) {
        queue_.pop_front();
      } else {
        break;
      }
    }
    if (queue_.empty()) {
      return false;
    }
    for (std::size_t idx = queue_.size(); idx-- > 0;) {
      const auto message = queue_[idx];
      std::vector<Eigen::Vector3f> points;
      if (!TransformToMap(*message, points)) {
        continue;
      }
      queue_.erase(queue_.begin(), queue_.begin() + static_cast<std::ptrdiff_t>(idx + 1));
      const rclcpp::Time stamp(message->header.stamp);
      tracker_->Process(points, stamp.seconds());
      Publish(stamp);
      return true;
    }
    return false;
  }

  // Finite map-frame points of `cloud`; an empty cloud is a valid empty scan.
  bool TransformToMap(const PointCloud & cloud, std::vector<Eigen::Vector3f> & points)
  {
    const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
    if (count == 0 || cloud.data.empty()) {
      return true;   // nothing to iterate; PointCloud2 iterators need a non-empty buffer
    }
    if (cloud.point_step == 0 || cloud.data.size() / cloud.point_step < count) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Skipping cloud: %zu bytes for %zu points of %u bytes",
        cloud.data.size(), count, cloud.point_step);
      return false;
    }
    Eigen::Affine3f map_from_input;
    try {
      map_from_input = ToEigen(tf_buffer_.lookupTransform(
          map_frame_, cloud.header.frame_id, rclcpp::Time(cloud.header.stamp),
          rclcpp::Duration::from_seconds(tf_timeout_s_)));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Skipping cloud: %s->%s TF unavailable: %s",
        map_frame_.c_str(), cloud.header.frame_id.c_str(), error.what());
      return false;
    }

    points.reserve(count);
    const auto max_range_sq = static_cast<float>(input_max_range_ * input_max_range_);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
      for (std::size_t i = 0; i < count; ++i, ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
          (*x) * (*x) + (*y) * (*y) > max_range_sq)
        {
          continue;
        }
        points.push_back(map_from_input * Eigen::Vector3f(*x, *y, *z));
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Cloud without float x/y/z fields: %s", error.what());
      return false;
    }
    return true;
  }

  void Publish(const rclcpp::Time & stamp)
  {
    const auto & raw_outputs = tracker_->outputs();
    std::vector<TrackOutput> filtered;
    const std::vector<TrackOutput> * outputs_ptr = &raw_outputs;
    if (min_publish_speed_ > 0.0) {
      filtered.reserve(raw_outputs.size());
      for (const auto & o : raw_outputs) {
        if (std::hypot(o.vx, o.vy) >= min_publish_speed_) {
          filtered.push_back(o);
        }
      }
      outputs_ptr = &filtered;
    }
    const auto & outputs = *outputs_ptr;
    std_msgs::msg::String json;
    json.data = mid360_nav_bringup::TracksToJson(outputs, stamp.seconds(), map_frame_).dump();
    obstacles_pub_->publish(json);
    if (markers_pub_->get_subscription_count() > 0) {
      markers_pub_->publish(BuildMarkers(outputs, stamp));
    }
    if (cloud_pub_->get_subscription_count() > 0) {
      cloud_pub_->publish(MakeXyzCloud(BuildDynamicCloud(outputs), map_frame_, stamp));
    }
  }

  std::vector<Eigen::Vector3f> BuildDynamicCloud(const std::vector<TrackOutput> & outputs) const
  {
    std::vector<Eigen::Vector3f> cloud;
    const auto & clusters = tracker_->clusters();
    const auto & points = tracker_->dynamic_points();
    const auto add_footprint = [&](double cx, double cy, double cz, double radius) {
        cloud.emplace_back(static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(cz));
        for (int k = 0; k < footprint_points_; ++k) {
          const double a = 2.0 * kPi * k / footprint_points_;
          cloud.emplace_back(
            static_cast<float>(cx + radius * std::cos(a)),
            static_cast<float>(cy + radius * std::sin(a)), static_cast<float>(cz));
        }
      };
    for (const auto & o : outputs) {
      if (o.cluster >= 0 && static_cast<std::size_t>(o.cluster) < clusters.size()) {
        for (const auto idx : clusters[static_cast<std::size_t>(o.cluster)].indices) {
          cloud.push_back(points[idx]);
        }
      } else {
        add_footprint(o.x, o.y, o.z, o.radius);
      }
      for (const auto & p : o.predictions) {
        add_footprint(p.x, p.y, o.z, o.radius);
      }
    }
    return cloud;
  }

  visualization_msgs::msg::MarkerArray BuildMarkers(
    const std::vector<TrackOutput> & outputs, const rclcpp::Time & stamp) const
  {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = map_frame_;
    clear.header.stamp = stamp;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    for (const auto & o : outputs) {
      visualization_msgs::msg::Marker base;
      base.header.frame_id = map_frame_;
      base.header.stamp = stamp;
      base.id = o.id;
      base.action = visualization_msgs::msg::Marker::ADD;
      base.pose.orientation.w = 1.0;
      base.color.r = 1.0F;
      base.color.g = static_cast<float>(1.0 - o.confidence) * 0.6F;
      base.color.b = 0.1F;
      base.color.a = 0.35F + 0.5F * static_cast<float>(o.confidence);
      base.lifetime = rclcpp::Duration::from_seconds(1.0);

      auto cylinder = base;
      cylinder.ns = "dynamic_obstacle";
      cylinder.type = visualization_msgs::msg::Marker::CYLINDER;
      cylinder.pose.position.x = o.x;
      cylinder.pose.position.y = o.y;
      cylinder.pose.position.z = o.z;
      cylinder.scale.x = cylinder.scale.y = 2.0 * o.radius;
      cylinder.scale.z = 0.5;
      array.markers.push_back(cylinder);

      auto arrow = base;
      arrow.ns = "dynamic_velocity";
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      geometry_msgs::msg::Point from;
      from.x = o.x;
      from.y = o.y;
      from.z = o.z;
      auto to = from;
      to.x += o.vx;
      to.y += o.vy;
      arrow.points = {from, to};
      arrow.scale.x = 0.05;
      arrow.scale.y = 0.12;
      arrow.scale.z = 0.12;
      array.markers.push_back(arrow);

      auto path = base;
      path.ns = "dynamic_prediction";
      path.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      path.scale.x = path.scale.y = path.scale.z = 0.15;
      for (const auto & p : o.predictions) {
        geometry_msgs::msg::Point point;
        point.x = p.x;
        point.y = p.y;
        point.z = o.z;
        path.points.push_back(point);
      }
      array.markers.push_back(path);
    }
    return array;
  }

  std::string input_topic_;
  std::string map_frame_;
  bool require_static_map_ = true;
  bool enabled_ = false;
  double tf_timeout_s_ = 0.05;
  double input_max_range_ = 15.0;
  int footprint_points_ = 16;
  double min_publish_speed_ = 0.0;
  std::size_t static_points_ = 0;
  std::unique_ptr<DynamicObstacleTracker> tracker_;
  std::deque<PointCloud::ConstSharedPtr> queue_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr obstacles_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<PointCloud>::SharedPtr cloud_pub_;
  rclcpp::Subscription<PointCloud>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<DynamicObstacleNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("dynamic_obstacle_node"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
