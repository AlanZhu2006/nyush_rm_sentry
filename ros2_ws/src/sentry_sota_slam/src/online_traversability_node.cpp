#include "sentry_sota_slam/online_traversability_mapper.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nlohmann/json.hpp>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <string>
#include <vector>

namespace {

Eigen::Isometry3d TransformToIso(const geometry_msgs::msg::TransformStamped &tf) {
  Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                       tf.transform.rotation.y, tf.transform.rotation.z);
  if (q.norm() < 1e-6) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.linear() = q.toRotationMatrix();
  iso.translation() = Eigen::Vector3d(tf.transform.translation.x,
                                      tf.transform.translation.y,
                                      tf.transform.translation.z);
  return iso;
}

}  // namespace

/**
 * @brief Online 2.5D/3D dynamic-aware traversability & ESDF mapping node.
 *
 * Supports true simultaneous mapping & navigation (mode="map_free") publishing live /map,
 * as well as RMUC competition hybrid mode (mode="hybrid_prior") fusing prior map + live obstacles.
 */
class OnlineTraversabilityNode : public rclcpp::Node {
 public:
  OnlineTraversabilityNode()
      : Node("online_traversability_node"),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_) {
    const auto mode_str = declare_parameter<std::string>("mode", "map_free");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    sensor_origin_frame_ = declare_parameter<std::string>("sensor_origin_frame", "livox_frame");
    sensor_height_fallback_m_ = std::max(0.0, declare_parameter<double>("sensor_height_fallback_m", 0.40));
    input_topic_ = declare_parameter<std::string>("input_topic", "/lidar/points_fused");
    map_topic_ = declare_parameter<std::string>("map_topic", "/map");
    prior_pcd_path_ = declare_parameter<std::string>("prior_pcd_path", "");
    publish_rate_hz_ = std::max(0.2, declare_parameter<double>("publish_rate_hz", 2.0));
    compute_esdf_ = declare_parameter<bool>("compute_esdf", false);

    sentry_sota_slam::OnlineMapperConfig cfg;
    cfg.mode = (mode_str == "hybrid_prior") ? sentry_sota_slam::MappingMode::HYBRID_PRIOR
                                            : sentry_sota_slam::MappingMode::MAP_FREE;
    cfg.resolution = std::max(0.02, declare_parameter<double>("resolution", 0.10));
    cfg.width_m = std::max(2.0, declare_parameter<double>("width_m", 36.0));
    cfg.height_m = std::max(2.0, declare_parameter<double>("height_m", 24.0));
    cfg.origin_x = declare_parameter<double>("origin_x", -18.0);
    cfg.origin_y = declare_parameter<double>("origin_y", -12.0);
    cfg.max_slope_deg = std::clamp(declare_parameter<double>("max_slope_deg", 24.0), 5.0, 60.0);
    cfg.max_step_m = std::max(0.02, declare_parameter<double>("max_step_m", 0.10));
    cfg.obstacle_min_h = std::max(0.02, declare_parameter<double>("obstacle_min_h", 0.08));
    cfg.robot_headroom_m = std::max(cfg.obstacle_min_h + 0.10, declare_parameter<double>("robot_headroom_m", 0.70));
    cfg.max_ray_range = std::max(1.0, declare_parameter<double>("max_ray_range", 12.0));
    cfg.static_confirm_frames =
        std::max<int>(1, static_cast<int>(declare_parameter<int>("static_confirm_frames", 4)));
    cfg.prior_min_obstacle_pts =
        std::max<int>(1, static_cast<int>(declare_parameter<int>("prior_min_obstacle_pts", 2)));
    mapper_.Reset(cfg);

    if (cfg.mode == sentry_sota_slam::MappingMode::HYBRID_PRIOR && !prior_pcd_path_.empty()) {
      pcl::PointCloud<pcl::PointXYZI>::Ptr raw(new pcl::PointCloud<pcl::PointXYZI>);
      if (pcl::io::loadPCDFile<pcl::PointXYZI>(prior_pcd_path_, *raw) == 0) {
        std::vector<int> indices;
        pcl::removeNaNFromPointCloud(*raw, *raw, indices);
        std::vector<Eigen::Vector3d> pts;
        pts.reserve(raw->size());
        for (const auto &p : *raw) {
          pts.emplace_back(p.x, p.y, p.z);
        }
        mapper_.LoadPriorStaticCloud(pts);
        RCLCPP_INFO(get_logger(), "Loaded hybrid prior skeleton (%zu pts) from %s",
                    pts.size(), prior_pcd_path_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Failed to load prior PCD %s; continuing map-free",
                    prior_pcd_path_.c_str());
      }
    }

    const auto map_qos = rclcpp::QoS(1).transient_local().reliable();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic_, map_qos);
    stats_pub_ = create_publisher<std_msgs::msg::String>("/sota_slam/traversability_stats", 10);

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { OnCloud(std::move(msg)); });

    const auto period_ms = static_cast<int>(1000.0 / std::max(0.2, publish_rate_hz_));
    pub_timer_ = create_wall_timer(
        std::chrono::milliseconds(period_ms), [this]() { PublishMap(); });
  }

 private:
  void OnCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    Eigen::Isometry3d map_to_src = Eigen::Isometry3d::Identity();
    try {
      const auto tf = tf_buffer_.lookupTransform(
          map_frame_, msg->header.frame_id, msg->header.stamp, tf2::durationFromSec(0.05));
      map_to_src = TransformToIso(tf);
    } catch (const tf2::TransformException &) {
      return;
    }

    // Fixes H9: raycast from the actual calibrated LiDAR optical origin (~0.40 m above floor),
    // falling back to base_link + sensor_height_fallback_m if sensor_origin_frame TF is unavailable.
    Eigen::Vector3d ray_origin =
        map_to_src.translation() + Eigen::Vector3d(0.0, 0.0, sensor_height_fallback_m_);
    if (!sensor_origin_frame_.empty()) {
      try {
        const auto tf_sensor = tf_buffer_.lookupTransform(
            map_frame_, sensor_origin_frame_, msg->header.stamp, tf2::durationFromSec(0.02));
        ray_origin = Eigen::Vector3d(tf_sensor.transform.translation.x,
                                     tf_sensor.transform.translation.y,
                                     tf_sensor.transform.translation.z);
      } catch (const tf2::TransformException &) {
        // Keep base_link + calibrated optical height fallback
      }
    }

    pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    pcl::fromROSMsg(*msg, pcl_cloud);
    std::vector<Eigen::Vector3d> pts_map;
    pts_map.reserve(pcl_cloud.size());
    for (const auto &p : pcl_cloud) {
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        pts_map.push_back(map_to_src * Eigen::Vector3d(p.x, p.y, p.z));
      }
    }
    mapper_.IntegrateScan(ray_origin, pts_map);
    dirty_ = true;
  }

  void PublishMap() {
    if (!dirty_ && published_once_) {
      return;
    }
    dirty_ = false;
    published_once_ = true;

    std::vector<std::int8_t> grid;
    sentry_sota_slam::TraversabilityStats stats;
    mapper_.BuildOccupancyGrid(grid, &stats);

    double esdf_ms = 0.0;
    if (compute_esdf_) {
      const auto t0 = std::chrono::steady_clock::now();
      std::vector<float> esdf;
      mapper_.ComputeEsdf(grid, esdf);
      esdf_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t0)
                    .count();
    }

    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = get_clock()->now();
    msg.header.frame_id = map_frame_;
    msg.info.resolution = static_cast<float>(mapper_.resolution());
    msg.info.width = static_cast<std::uint32_t>(mapper_.width());
    msg.info.height = static_cast<std::uint32_t>(mapper_.height());
    msg.info.origin.position.x = mapper_.origin_x();
    msg.info.origin.position.y = mapper_.origin_y();
    msg.info.origin.orientation.w = 1.0;
    msg.data = std::move(grid);
    map_pub_->publish(msg);

    nlohmann::json j;
    j["free_cells"] = stats.free_cells;
    j["occupied_cells"] = stats.occupied_cells;
    j["unknown_cells"] = stats.unknown_cells;
    j["dynamic_suppressed_cells"] = stats.dynamic_suppressed_cells;
    j["slope_rejected_cells"] = stats.slope_rejected_cells;
    j["step_rejected_cells"] = stats.step_rejected_cells;
    j["overhang_cleared_points"] = stats.overhang_cleared_points;
    j["clipped_out_of_bounds_points"] = stats.clipped_out_of_bounds_points;
    j["frame_z_offset_m"] = stats.frame_z_offset_m;
    j["esdf_ms"] = esdf_ms;
    std_msgs::msg::String smsg;
    smsg.data = j.dump();
    stats_pub_->publish(smsg);
  }

  std::string map_frame_;
  std::string sensor_origin_frame_;
  double sensor_height_fallback_m_ = 0.40;
  std::string input_topic_;
  std::string map_topic_;
  std::string prior_pcd_path_;
  double publish_rate_hz_ = 2.0;
  bool compute_esdf_ = true;
  bool dirty_ = false;
  bool published_once_ = false;

  sentry_sota_slam::OnlineTraversabilityMapper mapper_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<OnlineTraversabilityNode>());
  } catch (const std::exception &err) {
    RCLCPP_ERROR(rclcpp::get_logger("online_traversability_node"), "%s", err.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
