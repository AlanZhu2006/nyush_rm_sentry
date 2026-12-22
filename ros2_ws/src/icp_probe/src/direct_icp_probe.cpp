#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nlohmann/json.hpp>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr auto kTransformWait = std::chrono::milliseconds(200);
constexpr double kMinContinuousPeriodS = 0.10;

double NormalizeAngle(double angle) {
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double YawFromTransform(const Eigen::Matrix4f &transform) {
  return std::atan2(transform(1, 0), transform(0, 0));
}

double TiltDeltaDeg(const Eigen::Matrix4f &first,
                    const Eigen::Matrix4f &second) {
  const Eigen::Vector3f z1 = first.block<3, 1>(0, 2).normalized();
  const Eigen::Vector3f z2 = second.block<3, 1>(0, 2).normalized();
  const double dot = std::clamp(static_cast<double>(z1.dot(z2)), -1.0, 1.0);
  return std::acos(dot) * 180.0 / kPi;
}

// Planar (x, y, z, yaw) map->odom that puts base_link exactly where the full
// `map_to_odom` does: R = Rz(yaw(map_to_odom)), t = t_map_base - R * t_odom_base.
// Zeroing roll/pitch about the odom origin instead would displace the robot by
// tilt * distance travelled.
Eigen::Affine3d PlanarMapToOdom(double yaw, const Eigen::Vector3d &map_base,
                                const Eigen::Vector3d &odom_base) {
  Eigen::Affine3d planar = Eigen::Affine3d::Identity();
  planar.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  planar.translation() = map_base - planar.linear() * odom_base;
  return planar;
}

Eigen::Affine3f SolvePlanarMapToOdom(const Eigen::Affine3f &map_to_odom,
                                     const Eigen::Affine3f &odom_to_base) {
  const Eigen::Vector3d odom_base = odom_to_base.translation().cast<double>();
  const Eigen::Vector3d map_base = map_to_odom.cast<double>() * odom_base;
  return PlanarMapToOdom(YawFromTransform(map_to_odom.matrix()), map_base,
                         odom_base)
      .cast<float>();
}

// Moves the robot pose and the map->odom yaw a fraction `alpha` towards
// `target`; blending the odom origin instead would swing a distant robot.
Eigen::Affine3f BlendPlanarTransform(const Eigen::Affine3f &current,
                                     const Eigen::Affine3f &target,
                                     const Eigen::Affine3f &odom_to_base,
                                     double alpha) {
  const double a = std::clamp(alpha, 0.0, 1.0);
  const Eigen::Vector3d odom_base = odom_to_base.translation().cast<double>();
  const Eigen::Vector3d map_base =
      (1.0 - a) * (current.cast<double>() * odom_base) +
      a * (target.cast<double>() * odom_base);
  const double yaw_cur = YawFromTransform(current.matrix());
  const double yaw_tgt = YawFromTransform(target.matrix());
  const double yaw_new =
      NormalizeAngle(yaw_cur + a * NormalizeAngle(yaw_tgt - yaw_cur));
  return PlanarMapToOdom(yaw_new, map_base, odom_base).cast<float>();
}

Eigen::Affine3f TransformToEigen(
    const geometry_msgs::msg::TransformStamped &transform) {
  const auto &translation = transform.transform.translation;
  const auto &rotation = transform.transform.rotation;
  Eigen::Quaternionf quaternion(
      static_cast<float>(rotation.w), static_cast<float>(rotation.x),
      static_cast<float>(rotation.y), static_cast<float>(rotation.z));
  if (quaternion.norm() < 1e-6F) {
    quaternion = Eigen::Quaternionf::Identity();
  } else {
    quaternion.normalize();
  }

  Eigen::Affine3f result = Eigen::Affine3f::Identity();
  result.translation() = Eigen::Vector3f(
      static_cast<float>(translation.x), static_cast<float>(translation.y),
      static_cast<float>(translation.z));
  result.linear() = quaternion.toRotationMatrix();
  return result;
}

Eigen::Affine3f PoseToEigen(const geometry_msgs::msg::Pose &pose) {
  Eigen::Quaternionf quaternion(
      static_cast<float>(pose.orientation.w),
      static_cast<float>(pose.orientation.x),
      static_cast<float>(pose.orientation.y),
      static_cast<float>(pose.orientation.z));
  if (quaternion.norm() < 1e-6F) {
    quaternion = Eigen::Quaternionf::Identity();
  } else {
    quaternion.normalize();
  }

  Eigen::Affine3f result = Eigen::Affine3f::Identity();
  result.translation() = Eigen::Vector3f(
      static_cast<float>(pose.position.x), static_cast<float>(pose.position.y),
      static_cast<float>(pose.position.z));
  result.linear() = quaternion.toRotationMatrix();
  return result;
}

}  // namespace

class DirectIcpProbe : public rclcpp::Node {
 public:
  using Point = pcl::PointXYZI;
  using Cloud = pcl::PointCloud<Point>;

  struct MatchMetrics {
    std::size_t inliers = 0;
    double overlap = 0.0;
    double rmse = std::numeric_limits<double>::infinity();
    // Mean squared nearest-map distance over all points (PCL fitness score).
    double fitness = std::numeric_limits<double>::infinity();
  };

  // Static-map dynamic outlier rejection. `static_points` is always the measured
  // count; `cloud` is the unfiltered scan when `applied` is false.
  struct RejectionResult {
    Cloud::Ptr cloud;
    std::size_t input = 0;
    std::size_t static_points = 0;
    bool applied = false;
    double RejectedRatio() const {
      return input == 0 ? 0.0
                        : 1.0 - static_cast<double>(static_points) /
                                    static_cast<double>(input);
    }
  };

  struct RegistrationJob {
    Cloud::Ptr cloud;
    builtin_interfaces::msg::Time stamp;
    std::string source_frame;
    Eigen::Affine3f odom_to_source = Eigen::Affine3f::Identity();
    Eigen::Affine3f initial_to_source = Eigen::Affine3f::Identity();
    Eigen::Affine3f seed_map_to_initial = Eigen::Affine3f::Identity();
    Eigen::Affine3f current_map_to_odom = Eigen::Affine3f::Identity();
    Eigen::Matrix3f odom_tilt = Eigen::Matrix3f::Identity();
    // Map XY the robot must be near when the seed came from the referee team.
    std::optional<Eigen::Vector2f> team_roi_center;
    std::uint64_t generation = 0;
    bool is_continuous = false;

    Eigen::Affine3f OdomToBase() const {
      return odom_to_source * initial_to_source.inverse();
    }
  };

  DirectIcpProbe()
      : Node("direct_icp_probe"),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        tf_broadcaster_(*this) {
    const auto map_path = declare_parameter<std::string>("map_path", "");
    input_topic_ =
        declare_parameter<std::string>("input_topic", "/livox/lidar");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    initial_pose_frame_ =
        declare_parameter<std::string>("initial_pose_frame", "base_link");
    initial_pose_topic_ =
        declare_parameter<std::string>("initial_pose_topic", "/initialpose");
    publish_map_to_odom_ =
        declare_parameter<bool>("publish_map_to_odom", true);
    auto_start_ = declare_parameter<bool>("auto_start", true);
    const auto tf_publish_rate =
        declare_parameter<double>("tf_publish_rate", 20.0);
    frames_to_accumulate_ =
        declare_parameter<int>("frames_to_accumulate", 1);
    min_range_ = declare_parameter<double>("min_range", 0.50);
    voxel_leaf_ = declare_parameter<double>("voxel_leaf", 0.10);
    rough_voxel_leaf_ = declare_parameter<double>("rough_voxel_leaf", 0.40);
    max_range_ = declare_parameter<double>("max_range", 35.0);
    target_crop_radius_ =
        declare_parameter<double>("target_crop_radius", 0.0);
    max_correspondence_ =
        declare_parameter<double>("max_correspondence", 2.0);
    rough_max_correspondence_ =
        declare_parameter<double>("rough_max_correspondence", 3.0);
    evaluation_inlier_radius_ =
        declare_parameter<double>("evaluation_inlier_radius", 0.30);
    max_iterations_ = declare_parameter<int>("max_iterations", 25);
    rough_iterations_ = declare_parameter<int>("rough_iterations", 10);
    fitness_threshold_ = declare_parameter<double>("fitness_threshold", 0.10);
    map_min_z_ = declare_parameter<double>("map_min_z", -50.0);
    map_max_z_ = declare_parameter<double>("map_max_z", 50.0);
    auto_ground_z_ = declare_parameter<bool>("auto_ground_z", true);
    use_wall_z_band_ = declare_parameter<bool>("use_wall_z_band", true);
    wall_min_z_above_ground_ =
        declare_parameter<double>("wall_min_z_above_ground", 0.12);
    wall_max_z_above_ground_ =
        declare_parameter<double>("wall_max_z_above_ground", 2.00);
    min_overlap_ratio_ =
        declare_parameter<double>("min_overlap_ratio", 0.70);
    max_inlier_rmse_ = declare_parameter<double>("max_inlier_rmse", 0.15);
    max_seed_xy_correction_ =
        declare_parameter<double>("max_seed_xy_correction", 8.00);
    max_seed_z_correction_ =
        declare_parameter<double>("max_seed_z_correction", 0.50);
    max_seed_yaw_correction_deg_ =
        declare_parameter<double>("max_seed_yaw_correction_deg", 180.0);
    max_tilt_deg_ = declare_parameter<double>("max_tilt_deg", 8.0);
    enforce_planar_map_to_odom_ =
        declare_parameter<bool>("enforce_planar_map_to_odom", true);
    retry_on_failure_ = declare_parameter<bool>("retry_on_failure", true);
    retry_skip_frames_ = declare_parameter<int>("retry_skip_frames", 15);
    required_consistent_results_ =
        declare_parameter<int>("required_consistent_results", 1);
    consistency_translation_ =
        declare_parameter<double>("consistency_translation", 0.25);
    consistency_yaw_deg_ =
        declare_parameter<double>("consistency_yaw_deg", 5.0);
    xy_offset_ = declare_parameter<double>("xy_offset", 0.75);
    xy_search_steps_ = declare_parameter<int>("xy_search_steps", 3);
    yaw_offset_deg_ = declare_parameter<double>("yaw_offset_deg", 180.0);
    yaw_resolution_deg_ =
        declare_parameter<double>("yaw_resolution_deg", 15.0);
    top_k_rough_candidates_ =
        declare_parameter<int>("top_k_rough_candidates", 4);
    max_threads_ = declare_parameter<int>("max_threads", 8);

    // Continuous scan-to-map drift correction after initial localization.
    continuous_localization_ =
        declare_parameter<bool>("continuous_localization", true);
    continuous_period_s_ =
        declare_parameter<double>("continuous_period_s", 1.0);
    continuous_max_correspondence_ =
        declare_parameter<double>("continuous_max_correspondence", 0.60);
    continuous_max_iterations_ =
        declare_parameter<int>("continuous_max_iterations", 15);
    continuous_min_overlap_ =
        declare_parameter<double>("continuous_min_overlap", 0.65);
    continuous_max_rmse_ =
        declare_parameter<double>("continuous_max_rmse", 0.14);
    continuous_max_xy_jump_ =
        declare_parameter<double>("continuous_max_xy_jump", 0.45);
    continuous_max_z_jump_ =
        declare_parameter<double>("continuous_max_z_jump", 0.25);
    continuous_max_yaw_jump_deg_ =
        declare_parameter<double>("continuous_max_yaw_jump_deg", 10.0);
    continuous_alpha_ = declare_parameter<double>("continuous_alpha", 0.35);

    // Static-map dynamic outlier rejection (enemy robots must not drag ICP).
    enable_dynamic_rejection_ =
        declare_parameter<bool>("enable_dynamic_rejection", true);
    dynamic_reject_radius_ =
        declare_parameter<double>("dynamic_reject_radius", 0.40);
    dynamic_min_points_ = declare_parameter<int>("dynamic_min_points", 100);
    dynamic_max_reject_ratio_ =
        declare_parameter<double>("dynamic_max_reject_ratio", 0.35);
    health_topic_ =
        declare_parameter<std::string>("health_topic", "/icp_probe/health");

    // Red/blue start-zone seeding from /referee/state (opt-in).
    use_referee_start_zone_ =
        declare_parameter<bool>("use_referee_start_zone", false);
    referee_state_topic_ =
        declare_parameter<std::string>("referee_state_topic", "/referee/state");
    referee_state_max_age_s_ =
        declare_parameter<double>("referee_state_max_age_s", 5.0);
    team_roi_radius_ = declare_parameter<double>("team_roi_radius", 5.0);
    red_start_ = {declare_parameter<double>("red_start_x", 3.4),
                  declare_parameter<double>("red_start_y", 9.5),
                  declare_parameter<double>("red_start_z", 0.0),
                  declare_parameter<double>("red_start_yaw", 0.0)};
    blue_start_ = {declare_parameter<double>("blue_start_x", 25.6),
                   declare_parameter<double>("blue_start_y", 6.45),
                   declare_parameter<double>("blue_start_z", 0.0),
                   declare_parameter<double>("blue_start_yaw", kPi)};

    const auto initial_x = declare_parameter<double>("initial_x", 0.0);
    const auto initial_y = declare_parameter<double>("initial_y", 0.0);
    const auto initial_z = declare_parameter<double>("initial_z", 0.0);
    const auto initial_yaw = declare_parameter<double>("initial_yaw", 0.0);

    ValidateParameters();
    if (continuous_period_s_ < kMinContinuousPeriodS) {
      RCLCPP_WARN(get_logger(),
                  "continuous_period_s=%.3f s is below the supported %.2f s "
                  "(10 Hz); clamping",
                  continuous_period_s_, kMinContinuousPeriodS);
      continuous_period_s_ = kMinContinuousPeriodS;
    }

    Cloud::Ptr raw_map(new Cloud);
    if (pcl::io::loadPCDFile<Point>(map_path, *raw_map) != 0) {
      throw std::runtime_error("Failed to load PCD map: " + map_path);
    }
    std::vector<int> finite_indices;
    pcl::removeNaNFromPointCloud(*raw_map, *raw_map, finite_indices);

    estimated_map_ground_z_ = EstimateGroundZ(raw_map);
    effective_min_z_ = map_min_z_;
    effective_max_z_ = map_max_z_;
    if (use_wall_z_band_) {
      const double wall_min = estimated_map_ground_z_ + wall_min_z_above_ground_;
      const double wall_max = estimated_map_ground_z_ + wall_max_z_above_ground_;
      auto wall_map = FilterHeightBand(raw_map, wall_min, wall_max);
      if (wall_map->size() >= 500) {
        effective_min_z_ = wall_min;
        effective_max_z_ = wall_max;
        target_ = Downsample(wall_map, voxel_leaf_);
      } else {
        RCLCPP_WARN(
            get_logger(),
            "Wall Z band [%.2f, %.2f] retained only %zu points; falling back to "
            "[%.2f, %.2f]",
            wall_min, wall_max, wall_map->size(), map_min_z_, map_max_z_);
        auto fallback = FilterHeightBand(raw_map, map_min_z_, map_max_z_);
        target_ = Downsample(fallback, voxel_leaf_);
      }
    } else {
      auto height_filtered_map =
          FilterHeightBand(raw_map, map_min_z_, map_max_z_);
      target_ = Downsample(height_filtered_map, voxel_leaf_);
    }

    rough_target_ = Downsample(target_, rough_voxel_leaf_);
    target_kdtree_.setInputCloud(target_);

    const double startup_z =
        (auto_ground_z_ && std::abs(initial_z) < 1e-4)
            ? estimated_map_ground_z_
            : initial_z;
    seed_map_to_initial_frame_ = Eigen::Affine3f::Identity();
    seed_map_to_initial_frame_.translation() = Eigen::Vector3f(
        static_cast<float>(initial_x), static_cast<float>(initial_y),
        static_cast<float>(startup_z));
    seed_map_to_initial_frame_.rotate(Eigen::AngleAxisf(
        static_cast<float>(initial_yaw), Eigen::Vector3f::UnitZ()));

    RCLCPP_INFO(
        get_logger(),
        "Loaded map %s: %zu finite -> %zu voxel target (%zu rough), "
        "ground_z=%.3f m, active_z=[%.2f, %.2f] m, startup_z=%.3f m",
        map_path.c_str(), raw_map->size(), target_->size(),
        rough_target_->size(), estimated_map_ground_z_, effective_min_z_,
        effective_max_z_, startup_z);

    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "/icp_probe/pose", rclcpp::QoS(1).transient_local());
    aligned_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/icp_probe/aligned", rclcpp::QoS(1).transient_local());
    ready_publisher_ = create_publisher<std_msgs::msg::Bool>(
        "/icp_probe/ready", rclcpp::QoS(1).reliable().transient_local());
    health_publisher_ = create_publisher<std_msgs::msg::String>(
        health_topic_, rclcpp::QoS(10));
    PublishReady(false);

    worker_thread_ = std::thread(&DirectIcpProbe::WorkerLoop, this);

    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DirectIcpProbe::CloudCallback, this,
                  std::placeholders::_1));
    initial_pose_subscription_ = create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        initial_pose_topic_, rclcpp::QoS(10),
        std::bind(&DirectIcpProbe::InitialPoseCallback, this,
                  std::placeholders::_1));
    if (use_referee_start_zone_) {
      referee_subscription_ = create_subscription<std_msgs::msg::String>(
          referee_state_topic_, rclcpp::QoS(10),
          std::bind(&DirectIcpProbe::RefereeStateCallback, this,
                    std::placeholders::_1));
    }
    tf_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / std::max(tf_publish_rate, 0.1)),
        std::bind(&DirectIcpProbe::PublishMapToOdom, this));
    transform_retry_timer_ = create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&DirectIcpProbe::TryDispatchRegistration, this));
    transform_retry_timer_->cancel();

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      capture_enabled_ = auto_start_;
    }
    RCLCPP_INFO(
        get_logger(),
        "ICP ready: input=%s frames=%d auto_start=%s continuous=%s(%.2fs) "
        "eval_radius=%.2fm threads=%d dynamic_rejection=%s(%.2fm) "
        "referee_start_zone=%s",
        input_topic_.c_str(), frames_to_accumulate_,
        auto_start_ ? "true" : "false",
        continuous_localization_ ? "true" : "false", continuous_period_s_,
        evaluation_inlier_radius_, max_threads_,
        enable_dynamic_rejection_ ? "true" : "false", dynamic_reject_radius_,
        use_referee_start_zone_ ? referee_state_topic_.c_str() : "off");
  }

  ~DirectIcpProbe() override {
    {
      // Lock order everywhere: state_mutex_, then worker_mutex_.
      std::scoped_lock lock(state_mutex_, worker_mutex_);
      shutdown_ = true;
      ++seed_generation_;
    }
    worker_cv_.notify_all();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

 private:
  struct PendingCapture {
    builtin_interfaces::msg::Time stamp;
    std::chrono::steady_clock::time_point deadline;
    bool is_continuous = false;
  };

  struct RoughResult {
    double fitness = std::numeric_limits<double>::infinity();
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  };

  void ValidateParameters() const {
    if (frames_to_accumulate_ <= 0) {
      throw std::invalid_argument("frames_to_accumulate must be positive");
    }
    if (voxel_leaf_ <= 0.0 || rough_voxel_leaf_ <= 0.0) {
      throw std::invalid_argument("voxel leaf sizes must be positive");
    }
    if (min_range_ < 0.0 || max_range_ <= min_range_ ||
        max_correspondence_ <= 0.0 || rough_max_correspondence_ <= 0.0 ||
        evaluation_inlier_radius_ <= 0.0) {
      throw std::invalid_argument(
          "range and correspondence distances must be positive");
    }
    if (max_iterations_ <= 0 || rough_iterations_ <= 0 ||
        top_k_rough_candidates_ <= 0 || max_threads_ <= 0) {
      throw std::invalid_argument("ICP iteration/thread counts must be positive");
    }
    if (xy_search_steps_ < 0 || xy_search_steps_ > 10) {
      throw std::invalid_argument("xy_search_steps must be between 0 and 10");
    }
    if (yaw_offset_deg_ < 0.0 || yaw_offset_deg_ > 180.0 ||
        yaw_resolution_deg_ <= 0.0) {
      throw std::invalid_argument(
          "yaw search requires 0 <= yaw_offset_deg <= 180 and a positive "
          "yaw_resolution_deg");
    }
    if (map_min_z_ >= map_max_z_ ||
        wall_min_z_above_ground_ >= wall_max_z_above_ground_) {
      throw std::invalid_argument("Z bounds are invalid");
    }
    if (min_overlap_ratio_ < 0.0 || min_overlap_ratio_ > 1.0 ||
        max_inlier_rmse_ <= 0.0 || max_tilt_deg_ <= 0.0) {
      throw std::invalid_argument(
          "overlap must be within [0, 1] and RMSE/tilt limits must be positive");
    }
    if (max_seed_xy_correction_ <= 0.0 || max_seed_z_correction_ <= 0.0 ||
        max_seed_yaw_correction_deg_ <= 0.0 ||
        max_seed_yaw_correction_deg_ > 180.0) {
      throw std::invalid_argument("seed correction limits are invalid");
    }
    if (retry_skip_frames_ < 0 || required_consistent_results_ <= 0 ||
        consistency_translation_ <= 0.0 || consistency_yaw_deg_ <= 0.0) {
      throw std::invalid_argument("retry and consistency parameters are invalid");
    }
    if (continuous_period_s_ <= 0.0 || continuous_max_correspondence_ <= 0.0 ||
        continuous_max_iterations_ <= 0 || continuous_min_overlap_ < 0.0 ||
        continuous_min_overlap_ > 1.0 || continuous_max_rmse_ <= 0.0 ||
        continuous_alpha_ <= 0.0 || continuous_alpha_ > 1.0) {
      throw std::invalid_argument("continuous localization parameters are invalid");
    }
    if (!(dynamic_reject_radius_ > 0.0) || dynamic_min_points_ < 3 ||
        dynamic_max_reject_ratio_ < 0.0 || dynamic_max_reject_ratio_ > 1.0) {
      throw std::invalid_argument("dynamic rejection parameters are invalid");
    }
    if (!(team_roi_radius_ > 0.0) || !(referee_state_max_age_s_ > 0.0)) {
      throw std::invalid_argument(
          "team_roi_radius and referee_state_max_age_s must be positive");
    }
    for (const auto *start : {&red_start_, &blue_start_}) {
      for (const double value : *start) {
        if (!std::isfinite(value)) {
          throw std::invalid_argument("start-zone parameters must be finite");
        }
      }
    }
  }

  static double EstimateGroundZ(const Cloud::ConstPtr &cloud) {
    if (cloud->empty()) {
      return 0.0;
    }
    std::vector<float> zs;
    zs.reserve(cloud->size());
    for (const auto &pt : *cloud) {
      if (std::isfinite(pt.z)) {
        zs.push_back(pt.z);
      }
    }
    if (zs.empty()) {
      return 0.0;
    }
    const std::size_t idx =
        std::min(zs.size() - 1, static_cast<std::size_t>(zs.size() * 0.03));
    std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(idx),
                     zs.end());
    return static_cast<double>(zs[idx]);
  }

  static Cloud::Ptr FilterHeightBand(const Cloud::ConstPtr &input,
                                     double min_z, double max_z) {
    Cloud::Ptr output(new Cloud);
    output->reserve(input->size());
    for (const auto &point : *input) {
      if (point.z >= min_z && point.z <= max_z) {
        output->push_back(point);
      }
    }
    return output;
  }

  Cloud::Ptr FilterSourceHeight(
      const Cloud::ConstPtr &input,
      const Eigen::Affine3f &map_to_source_guess) const {
    Cloud::Ptr output(new Cloud);
    output->reserve(input->size());
    for (const auto &point : *input) {
      const Eigen::Vector3f map_point =
          map_to_source_guess * Eigen::Vector3f(point.x, point.y, point.z);
      if (map_point.z() >= effective_min_z_ &&
          map_point.z() <= effective_max_z_) {
        output->push_back(point);
      }
    }
    return output;
  }

  static Cloud::Ptr Downsample(const Cloud::ConstPtr &input, double leaf) {
    pcl::VoxelGrid<Point> voxel;
    const auto leaf_float = static_cast<float>(leaf);
    voxel.setLeafSize(leaf_float, leaf_float, leaf_float);
    voxel.setInputCloud(input);
    Cloud::Ptr output(new Cloud);
    voxel.filter(*output);
    return output;
  }

  Cloud::Ptr CropTarget(const Eigen::Vector3f &center) const {
    if (target_crop_radius_ <= 0.0) {
      return Cloud::Ptr(new Cloud(*target_));
    }
    const float radius_squared =
        static_cast<float>(target_crop_radius_ * target_crop_radius_);
    Cloud::Ptr output(new Cloud);
    output->reserve(target_->size());
    for (const auto &point : *target_) {
      const float dx = point.x - center.x();
      const float dy = point.y - center.y();
      if (dx * dx + dy * dy <= radius_squared) {
        output->push_back(point);
      }
    }
    if (output->size() < 100) {
      return Cloud::Ptr(new Cloud(*target_));
    }
    return output;
  }

  void InitialPoseCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message) {
    if (!message->header.frame_id.empty() &&
        message->header.frame_id != map_frame_) {
      RCLCPP_ERROR(get_logger(),
                   "Ignoring initial pose in frame '%s'; expected '%s'",
                   message->header.frame_id.c_str(), map_frame_.c_str());
      return;
    }

    Eigen::Affine3f seed = PoseToEigen(message->pose.pose);
    if (auto_ground_z_ && std::abs(seed.translation().z()) < 1e-4F) {
      seed.translation().z() = static_cast<float>(estimated_map_ground_z_);
    }
    const auto new_gen = ApplySeed(seed, std::nullopt);
    RCLCPP_INFO(
        get_logger(),
        "Initial pose received (gen=%lu, seed_z=%.3f m); collecting %d fresh "
        "frame(s) for ICP",
        static_cast<unsigned long>(new_gen), seed.translation().z(),
        frames_to_accumulate_);
  }

  // The team is trustworthy only while the referee link is up: the bridge keeps
  // publishing its last (or default) state after the link drops.
  bool IsRefereeStateLive(const nlohmann::json &state) {
    const auto online = state.find("referee_online");
    const auto stamp = state.find("stamp_s");
    if (online == state.end() || !online->is_boolean() || !online->get<bool>() ||
        stamp == state.end() || !stamp->is_number()) {
      return false;
    }
    const double age = now().seconds() - stamp->get<double>();
    return std::isfinite(age) && std::abs(age) <= referee_state_max_age_s_;
  }

  // Seeds the team's start zone once per team value while not yet localized.
  void RefereeStateCallback(const std_msgs::msg::String::SharedPtr message) {
    const auto state = nlohmann::json::parse(message->data, nullptr, false);
    if (state.is_discarded() || !state.is_object() || !state.contains("team") ||
        !state["team"].is_string()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                           "Ignoring malformed %s message",
                           referee_state_topic_.c_str());
      return;
    }
    const std::string team = state["team"].get<std::string>();
    if ((team != "red" && team != "blue") || team == referee_seeded_team_) {
      return;
    }
    if (!IsRefereeStateLive(state)) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000,
          "Ignoring referee team=%s: referee offline or state older than %.1f s",
          team.c_str(), referee_state_max_age_s_);
      return;
    }
    referee_seeded_team_ = team;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (have_map_to_odom_) {
        RCLCPP_INFO(get_logger(),
                    "Referee team=%s received after localization; keeping the "
                    "current map->odom",
                    team.c_str());
        return;
      }
    }
    const auto &start = team == "red" ? red_start_ : blue_start_;
    const double z = (auto_ground_z_ && std::abs(start[2]) < 1e-4)
                         ? estimated_map_ground_z_
                         : start[2];
    Eigen::Affine3f seed = Eigen::Affine3f::Identity();
    seed.translation() =
        Eigen::Vector3f(static_cast<float>(start[0]),
                        static_cast<float>(start[1]), static_cast<float>(z));
    seed.rotate(Eigen::AngleAxisf(static_cast<float>(start[3]),
                                  Eigen::Vector3f::UnitZ()));
    const auto new_gen =
        ApplySeed(seed, Eigen::Vector2f(seed.translation().head<2>()));
    RCLCPP_WARN(get_logger(),
                "Referee team=%s: seeding ICP at %s start zone x=%.2f y=%.2f "
                "z=%.3f yaw=%.3f rad, ROI radius %.1f m (gen=%lu)",
                team.c_str(), team.c_str(), start[0], start[1], z, start[3],
                team_roi_radius_, static_cast<unsigned long>(new_gen));
  }

  // True when no newer seed or shutdown superseded `job`. Results may only be
  // committed after checking this while holding state_mutex_ (which guards every
  // write to seed_generation_ and shutdown_); without the lock it is just a hint
  // to abandon work early.
  bool IsCurrent(const RegistrationJob &job) const {
    return !shutdown_.load() && seed_generation_.load() == job.generation;
  }

  // A referee-seeded global search stays inside the team's start zone, so a
  // symmetric arena cannot be matched at the opponent's end.
  bool InTeamRoi(const RegistrationJob &job,
                 const Eigen::Matrix4f &map_to_source) const {
    if (!job.team_roi_center) {
      return true;
    }
    const Eigen::Affine3f map_to_base =
        Eigen::Affine3f(map_to_source) * job.initial_to_source.inverse();
    return (map_to_base.translation().head<2>() - *job.team_roi_center).norm() <=
           static_cast<float>(team_roi_radius_);
  }

  // Replaces the seed and restarts capture; runs on the executor thread. The
  // generation, retry state and ready=false change in one critical section, so
  // a worker result for the old seed is either fully published before it or
  // discarded.
  std::uint64_t ApplySeed(const Eigen::Affine3f &seed,
                          const std::optional<Eigen::Vector2f> &team_roi_center) {
    std::uint64_t new_gen = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      new_gen = ++seed_generation_;
      seed_map_to_initial_frame_ = seed;
      team_roi_center_ = team_roi_center;
      consistent_results_ = 0;
      retry_frames_remaining_ = 0;
      capture_enabled_ = true;
      PublishReady(false);
    }
    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      if (pending_job_.has_value()) {
        // The worker never picked this job up, so it will not clear the flag.
        pending_job_.reset();
        worker_busy_.store(false);
      }
    }
    pending_capture_.reset();
    transform_retry_timer_->cancel();
    accumulated_->clear();
    received_frames_ = 0;
    source_frame_.clear();
    return new_gen;
  }

  // Keeps scan points within dynamic_reject_radius_ of the static map after
  // applying `map_from_source`; falls back to the unfiltered cloud when fewer
  // than dynamic_min_points_ remain (e.g. large drift).
  RejectionResult RejectDynamicPoints(
      const Cloud::Ptr &source, const Eigen::Affine3f &map_from_source,
      const pcl::KdTreeFLANN<Point> &tree) const {
    RejectionResult result;
    result.cloud = source;
    result.input = source->size();
    result.static_points = source->size();
    if (!enable_dynamic_rejection_ || source->empty()) {
      return result;
    }
    Cloud::Ptr kept(new Cloud);
    kept->reserve(source->size());
    std::vector<int> index(1);
    std::vector<float> distance_sq(1);
    const auto radius_sq =
        static_cast<float>(dynamic_reject_radius_ * dynamic_reject_radius_);
    for (const auto &point : *source) {
      Point query = point;
      query.getVector3fMap() = map_from_source * point.getVector3fMap();
      if (tree.nearestKSearch(query, 1, index, distance_sq) > 0 &&
          distance_sq.front() <= radius_sq) {
        kept->push_back(point);
      }
    }
    result.static_points = kept->size();
    if (kept->size() < static_cast<std::size_t>(dynamic_min_points_)) {
      return result;
    }
    result.cloud = kept;
    result.applied = true;
    return result;
  }

  void PublishHealth(const std::string &mode, bool accepted,
                     const std::string &reason, const MatchMetrics &metrics,
                     const RejectionResult &rejection, double elapsed_s,
                     const builtin_interfaces::msg::Time &stamp) {
    // Lock-free read: callers may already hold state_mutex_.
    const bool localized = have_map_to_odom_.load();
    nlohmann::json health;
    health["stamp_s"] = rclcpp::Time(stamp).seconds();
    health["mode"] = mode;
    health["localized"] = localized;
    health["accepted"] = accepted;
    health["reason"] = reason;
    health["overlap"] = metrics.overlap;
    health["rmse_m"] = std::isfinite(metrics.rmse) ? metrics.rmse : -1.0;
    health["fitness"] = std::isfinite(metrics.fitness) ? metrics.fitness : -1.0;
    health["inliers"] = metrics.inliers;
    health["source_points"] = rejection.input;
    health["dynamic_rejection_applied"] = rejection.applied;
    health["dynamic_rejected_ratio"] = rejection.RejectedRatio();
    health["elapsed_ms"] = elapsed_s * 1000.0;
    std_msgs::msg::String message;
    message.data = health.dump();
    health_publisher_->publish(message);
  }

  void CloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message) {
    if (pending_capture_) {
      return;
    }

    if (worker_busy_.load()) {
      return;
    }
    bool is_continuous = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!capture_enabled_) {
        if (!have_map_to_odom_ || !continuous_localization_ ||
            std::chrono::steady_clock::now() - last_continuous_dispatch_ <
                std::chrono::duration<double>(continuous_period_s_)) {
          return;
        }
        is_continuous = true;
      } else if (retry_frames_remaining_ > 0) {
        --retry_frames_remaining_;
        return;
      }
    }

    const auto &stamp = message->header.stamp;
    if (stamp.sec < 0 || (stamp.sec == 0 && stamp.nanosec == 0) ||
        message->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Skipping cloud without a valid stamp and frame");
      return;
    }

    if (is_continuous) {
      accumulated_->clear();
      received_frames_ = 0;
      source_frame_ = message->header.frame_id;
    } else if (source_frame_.empty()) {
      source_frame_ = message->header.frame_id;
    } else if (source_frame_ != message->header.frame_id) {
      RCLCPP_ERROR(get_logger(),
                   "Input frame changed from '%s' to '%s'; restarting capture",
                   source_frame_.c_str(), message->header.frame_id.c_str());
      accumulated_->clear();
      received_frames_ = 0;
      source_frame_ = message->header.frame_id;
    }

    Cloud frame;
    pcl::fromROSMsg(*message, frame);
    const float min_range_sq = static_cast<float>(min_range_ * min_range_);
    const float max_range_sq = static_cast<float>(max_range_ * max_range_);
    for (const auto &point : frame) {
      const float r2 = point.x * point.x + point.y * point.y + point.z * point.z;
      if (pcl::isFinite(point) && r2 >= min_range_sq && r2 <= max_range_sq) {
        accumulated_->push_back(point);
      }
    }
    ++received_frames_;
    const int target_frames = is_continuous ? 1 : frames_to_accumulate_;
    if (!is_continuous) {
      RCLCPP_INFO(get_logger(), "Accumulated frame %d/%d (%zu points)",
                  received_frames_, target_frames, accumulated_->size());
    }
    if (received_frames_ < target_frames) {
      return;
    }

    pending_capture_ = PendingCapture{
        stamp, std::chrono::steady_clock::now() + kTransformWait, is_continuous};
    transform_retry_timer_->reset();
    TryDispatchRegistration();
  }

  void TryDispatchRegistration() {
    if (!pending_capture_) {
      return;
    }
    const auto stamp = pending_capture_->stamp;
    const bool is_continuous = pending_capture_->is_continuous;
    const rclcpp::Time capture_time(stamp, get_clock()->get_clock_type());
    Eigen::Affine3f odom_to_source;
    Eigen::Affine3f initial_to_source = Eigen::Affine3f::Identity();
    try {
      odom_to_source = TransformToEigen(tf_buffer_.lookupTransform(
          odom_frame_, source_frame_, capture_time));
      if (initial_pose_frame_ != source_frame_) {
        initial_to_source = TransformToEigen(tf_buffer_.lookupTransform(
            initial_pose_frame_, source_frame_, capture_time));
      }
    } catch (const tf2::TransformException &error) {
      if (std::chrono::steady_clock::now() < pending_capture_->deadline) {
        return;
      }
      pending_capture_.reset();
      transform_retry_timer_->cancel();
      accumulated_->clear();
      received_frames_ = 0;
      source_frame_.clear();
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Skipping capture: TF unavailable at cloud stamp %d.%09u: %s",
          stamp.sec, stamp.nanosec, error.what());
      return;
    }

    pending_capture_.reset();
    transform_retry_timer_->cancel();

    RegistrationJob job;
    job.cloud = Cloud::Ptr(new Cloud(*accumulated_));
    job.stamp = stamp;
    job.source_frame = source_frame_;
    job.odom_to_source = odom_to_source;
    job.initial_to_source = initial_to_source;
    job.is_continuous = is_continuous;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      job.generation = seed_generation_;
      job.seed_map_to_initial = seed_map_to_initial_frame_;
      job.team_roi_center = team_roi_center_;
      job.current_map_to_odom = current_map_to_odom_eigen_;
      job.odom_tilt = odom_tilt_;
      if (!is_continuous) {
        capture_enabled_ = false;
      }
    }

    accumulated_->clear();
    received_frames_ = 0;
    source_frame_.clear();
    if (is_continuous) {
      last_continuous_dispatch_ = std::chrono::steady_clock::now();
    }

    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      pending_job_ = std::move(job);
      worker_busy_.store(true);
    }
    worker_cv_.notify_one();
  }

  void WorkerLoop() {
    while (true) {
      RegistrationJob job;
      {
        std::unique_lock<std::mutex> lock(worker_mutex_);
        worker_cv_.wait(lock, [this]() {
          return shutdown_ || pending_job_.has_value();
        });
        if (shutdown_) {
          return;
        }
        job = std::move(*pending_job_);
        pending_job_.reset();
      }

      if (job.is_continuous) {
        RunContinuousUpdate(job);
      } else {
        const bool localized = RunGlobalRegistration(job);
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!IsCurrent(job)) {
          RCLCPP_INFO(get_logger(), "Discarded superseded registration (gen=%lu)",
                      static_cast<unsigned long>(job.generation));
        } else if (!localized && retry_on_failure_) {
          retry_frames_remaining_ = retry_skip_frames_;
          capture_enabled_ = true;
          RCLCPP_WARN(
              get_logger(),
              "Localization not accepted; retrying with fresh scans after "
              "%d skipped frame(s)",
              retry_skip_frames_);
        }
      }
      worker_busy_.store(false);
    }
  }

  std::vector<Eigen::Matrix4f> BuildCandidates(
      const RegistrationJob &job, const Eigen::Affine3f &base_guess) const {
    const bool full_circle = yaw_offset_deg_ >= 180.0 - 1e-6;
    const int yaw_steps = static_cast<int>(
        std::floor(yaw_offset_deg_ / yaw_resolution_deg_ + 1e-9));
    const double yaw_resolution_rad = yaw_resolution_deg_ * kPi / 180.0;
    std::vector<int> yaw_indices;
    for (int step = -yaw_steps; step <= yaw_steps; ++step) {
      // Avoid duplicate -180 deg and +180 deg candidates in full-circle search.
      if (full_circle && step == yaw_steps &&
          std::abs(step * yaw_resolution_deg_ - 180.0) < 1e-6) {
        continue;
      }
      yaw_indices.push_back(step);
    }

    std::vector<Eigen::Matrix4f> candidates;
    candidates.reserve(
        static_cast<std::size_t>((2 * xy_search_steps_ + 1) *
                                 (2 * xy_search_steps_ + 1)) *
        yaw_indices.size());
    for (int x_step = -xy_search_steps_; x_step <= xy_search_steps_;
         ++x_step) {
      for (int y_step = -xy_search_steps_; y_step <= xy_search_steps_;
           ++y_step) {
        for (int yaw_step : yaw_indices) {
          Eigen::Affine3f candidate = base_guess;
          candidate.translation().x() +=
              static_cast<float>(x_step * xy_offset_);
          candidate.translation().y() +=
              static_cast<float>(y_step * xy_offset_);
          const Eigen::AngleAxisf yaw_delta(
              static_cast<float>(yaw_step * yaw_resolution_rad),
              Eigen::Vector3f::UnitZ());
          candidate.linear() =
              yaw_delta.toRotationMatrix() * base_guess.linear();
          if (InTeamRoi(job, candidate.matrix())) {
            candidates.push_back(candidate.matrix());
          }
        }
      }
    }
    return candidates;
  }

  std::vector<Eigen::Matrix4f> RunRoughSearchTopK(
      const Cloud::ConstPtr &source, const Cloud::ConstPtr &rough_target,
      const std::vector<Eigen::Matrix4f> &candidates,
      const RegistrationJob &job) const {
    if (candidates.size() <= 1) {
      return candidates;
    }

    auto rough_source = Downsample(source, rough_voxel_leaf_);
    if (rough_source->size() < 30 || rough_target->size() < 30) {
      return {candidates.front()};
    }

    std::vector<RoughResult> results(candidates.size());
    std::atomic<std::size_t> converged_count{0};

#ifdef _OPENMP
    const int threads =
        std::max(1, std::min(omp_get_max_threads(), max_threads_));
#pragma omp parallel num_threads(threads)
#endif
    {
      pcl::IterativeClosestPoint<Point, Point> registration;
      registration.setInputSource(rough_source);
      registration.setInputTarget(rough_target);
      registration.setMaximumIterations(rough_iterations_);
      registration.setMaxCorrespondenceDistance(rough_max_correspondence_);
      registration.setTransformationEpsilon(1e-3);
      registration.setEuclideanFitnessEpsilon(1e-3);

      Cloud aligned;
#ifdef _OPENMP
#pragma omp for schedule(dynamic, 4)
#endif
      for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (!IsCurrent(job)) {
          continue;
        }
        registration.align(aligned, candidates[i]);
        if (!registration.hasConverged()) {
          continue;
        }
        converged_count.fetch_add(1, std::memory_order_relaxed);
        results[i].fitness = registration.getFitnessScore();
        results[i].transform = registration.getFinalTransformation();
      }
    }

    if (!IsCurrent(job)) {
      return {};
    }

    std::vector<RoughResult> valid;
    valid.reserve(candidates.size());
    for (const auto &r : results) {
      if (std::isfinite(r.fitness) && InTeamRoi(job, r.transform)) {
        valid.push_back(r);
      }
    }
    if (valid.empty()) {
      RCLCPP_INFO(get_logger(),
                  "Rough search: %zu candidates, 0 usable",
                  candidates.size());
      return {candidates.front()};
    }

    std::sort(valid.begin(), valid.end(),
              [](const RoughResult &a, const RoughResult &b) {
                return a.fitness < b.fitness;
              });

    std::vector<Eigen::Matrix4f> selected;
    selected.reserve(static_cast<std::size_t>(top_k_rough_candidates_));
    for (const auto &r : valid) {
      bool distinct = true;
      for (const auto &existing : selected) {
        const double dxy = std::hypot(r.transform(0, 3) - existing(0, 3),
                                      r.transform(1, 3) - existing(1, 3));
        const double dyaw = std::abs(NormalizeAngle(
            YawFromTransform(r.transform) - YawFromTransform(existing)));
        if (dxy < 0.45 && dyaw < 20.0 * kPi / 180.0) {
          distinct = false;
          break;
        }
      }
      if (distinct) {
        selected.push_back(r.transform);
        if (static_cast<int>(selected.size()) >= top_k_rough_candidates_) {
          break;
        }
      }
    }
    if (selected.empty()) {
      selected.push_back(valid.front().transform);
    }

    RCLCPP_INFO(
        get_logger(),
        "Rough search: %zu candidates, %zu converged, best fitness=%.6f, "
        "passing top %zu distinct seed(s) to GICP",
        candidates.size(), converged_count.load(), valid.front().fitness,
        selected.size());
    return selected;
  }

  MatchMetrics MeasureAlignment(const Cloud::ConstPtr &aligned,
                                const pcl::KdTreeFLANN<Point> &tree) const {
    MatchMetrics metrics;
    if (aligned->empty()) {
      return metrics;
    }
    std::vector<int> nearest_index(1);
    std::vector<float> nearest_distance_squared(1);
    const float radius_sq =
        static_cast<float>(evaluation_inlier_radius_ * evaluation_inlier_radius_);
    double squared_error_sum = 0.0;
    double squared_distance_sum = 0.0;
    std::size_t matched = 0;
    for (const auto &point : *aligned) {
      if (tree.nearestKSearch(point, 1, nearest_index,
                              nearest_distance_squared) <= 0) {
        continue;
      }
      ++matched;
      squared_distance_sum += nearest_distance_squared.front();
      if (nearest_distance_squared.front() <= radius_sq) {
        ++metrics.inliers;
        squared_error_sum += nearest_distance_squared.front();
      }
    }
    if (matched > 0) {
      metrics.fitness = squared_distance_sum / static_cast<double>(matched);
    }
    metrics.overlap = static_cast<double>(metrics.inliers) /
                      static_cast<double>(aligned->size());
    if (metrics.inliers > 0) {
      metrics.rmse =
          std::sqrt(squared_error_sum / static_cast<double>(metrics.inliers));
    }
    return metrics;
  }

  bool IsPlausibleFromSeed(const Eigen::Matrix4f &base_guess,
                           const Eigen::Matrix4f &candidate) const {
    const double dx = candidate(0, 3) - base_guess(0, 3);
    const double dy = candidate(1, 3) - base_guess(1, 3);
    const double dz = candidate(2, 3) - base_guess(2, 3);
    const double xy_correction = std::hypot(dx, dy);
    const double yaw_correction = std::abs(NormalizeAngle(
        YawFromTransform(candidate) - YawFromTransform(base_guess)));
    const double tilt_deg = TiltDeltaDeg(base_guess, candidate);
    const double yaw_limit = max_seed_yaw_correction_deg_ * kPi / 180.0;

    RCLCPP_INFO(get_logger(),
                "Correction from seed: xy=%.3f m z=%.3f m yaw=%.2f deg "
                "tilt=%.2f deg",
                xy_correction, std::abs(dz), yaw_correction * 180.0 / kPi,
                tilt_deg);
    if (xy_correction > max_seed_xy_correction_ ||
        std::abs(dz) > max_seed_z_correction_ ||
        yaw_correction > yaw_limit || tilt_deg > max_tilt_deg_) {
      RCLCPP_ERROR(
          get_logger(),
          "Registration rejected: correction exceeds limits "
          "(xy<=%.2f m, z<=%.2f m, yaw<=%.1f deg, tilt<=%.1f deg)",
          max_seed_xy_correction_, max_seed_z_correction_,
          max_seed_yaw_correction_deg_, max_tilt_deg_);
      return false;
    }
    return true;
  }

  bool IsConsistent(const Eigen::Affine3f &first,
                    const Eigen::Affine3f &second) const {
    const double dx = second.translation().x() - first.translation().x();
    const double dy = second.translation().y() - first.translation().y();
    const double translation = std::hypot(dx, dy);
    const double yaw_delta = std::abs(NormalizeAngle(
        YawFromTransform(second.matrix()) - YawFromTransform(first.matrix())));
    RCLCPP_INFO(get_logger(),
                "Consistency delta: translation=%.3f m yaw=%.2f deg",
                translation, yaw_delta * 180.0 / kPi);
    return translation <= consistency_translation_ &&
           yaw_delta <= consistency_yaw_deg_ * kPi / 180.0;
  }

  void ResetConsistency(const RegistrationJob &job) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (IsCurrent(job)) {
      consistent_results_ = 0;
    }
  }

  bool RunGlobalRegistration(const RegistrationJob &job) {
    const Eigen::Affine3f base_guess =
        job.seed_map_to_initial * job.initial_to_source;
    auto height_filtered_source = FilterSourceHeight(job.cloud, base_guess);
    auto source = Downsample(height_filtered_source, voxel_leaf_);
    RCLCPP_INFO(
        get_logger(),
        "Source filtered: %zu -> %zu height-filtered -> %zu voxel points",
        job.cloud->size(), height_filtered_source->size(), source->size());
    if (source->size() < 80 || target_->size() < 100) {
      RCLCPP_ERROR(get_logger(), "Insufficient points for registration");
      ResetConsistency(job);
      return false;
    }

    const bool using_full_target = target_crop_radius_ <= 0.0;
    auto local_target =
        using_full_target ? target_ : CropTarget(base_guess.translation());
    auto rough_target = using_full_target
                            ? rough_target_
                            : Downsample(local_target, rough_voxel_leaf_);
    pcl::KdTreeFLANN<Point> local_kdtree;
    const pcl::KdTreeFLANN<Point> *eval_tree = &target_kdtree_;
    if (!using_full_target) {
      local_kdtree.setInputCloud(local_target);
      eval_tree = &local_kdtree;
    }

    const auto candidates = BuildCandidates(job, base_guess);
    RCLCPP_INFO(
        get_logger(),
        "Registration seed: x=%.3f y=%.3f z=%.3f; target=%zu points; "
        "candidates=%zu",
        base_guess.translation().x(), base_guess.translation().y(),
        base_guess.translation().z(), local_target->size(), candidates.size());

    const auto start = std::chrono::steady_clock::now();
    const auto rough_seeds =
        RunRoughSearchTopK(source, rough_target, candidates, job);
    if (rough_seeds.empty() || !IsCurrent(job)) {
      return false;
    }

    pcl::GeneralizedIterativeClosestPoint<Point, Point> registration;
    registration.setInputSource(source);
    registration.setInputTarget(local_target);
    registration.setMaximumIterations(max_iterations_);
    registration.setMaxCorrespondenceDistance(max_correspondence_);
    registration.setTransformationEpsilon(1e-4);
    registration.setEuclideanFitnessEpsilon(1e-4);

    bool best_converged = false;
    MatchMetrics best_metrics;
    Eigen::Matrix4f best_transform = rough_seeds.front();
    Cloud best_aligned;

    for (const auto &seed_tf : rough_seeds) {
      if (!IsCurrent(job)) {
        return false;
      }
      Cloud aligned;
      registration.align(aligned, seed_tf);
      if (!registration.hasConverged() ||
          !InTeamRoi(job, registration.getFinalTransformation())) {
        continue;
      }
      const Cloud::ConstPtr aligned_ptr(new Cloud(aligned));
      const MatchMetrics metrics = MeasureAlignment(aligned_ptr, *eval_tree);
      // Prefer higher overlap and lower RMSE among converged top-K seeds.
      const bool better =
          !best_converged ||
          (metrics.overlap > best_metrics.overlap + 0.05) ||
          (std::abs(metrics.overlap - best_metrics.overlap) <= 0.05 &&
           metrics.rmse < best_metrics.rmse);
      if (better) {
        best_converged = true;
        best_metrics = metrics;
        best_transform = registration.getFinalTransformation();
        best_aligned.swap(aligned);
      }
    }

    // Final refinement with dynamic (non-map) points removed. Quality gates
    // below still use the FULL scan, and the refinement is adopted only when
    // it does not degrade full-scan overlap/RMSE.
    RejectionResult rejection;
    rejection.cloud = source;
    rejection.input = source->size();
    rejection.static_points = source->size();
    if (best_converged && enable_dynamic_rejection_ && IsCurrent(job)) {
      rejection = RejectDynamicPoints(source, Eigen::Affine3f(best_transform),
                                      *eval_tree);
      if (rejection.applied && rejection.static_points < rejection.input) {
        pcl::GeneralizedIterativeClosestPoint<Point, Point> temporary;
        auto &refine = using_full_target ? ContinuousRegistration() : temporary;
        if (!using_full_target) {
          temporary.setInputTarget(local_target);
          temporary.setMaximumIterations(continuous_max_iterations_);
          temporary.setMaxCorrespondenceDistance(continuous_max_correspondence_);
          temporary.setTransformationEpsilon(1e-4);
          temporary.setEuclideanFitnessEpsilon(1e-4);
        }
        refine.setInputSource(rejection.cloud);
        Cloud refined_static;
        refine.align(refined_static, best_transform);
        if (refine.hasConverged()) {
          const Eigen::Matrix4f refined_tf = refine.getFinalTransformation();
          Cloud::Ptr refined_full(new Cloud);
          pcl::transformPointCloud(*source, *refined_full, refined_tf);
          const MatchMetrics refined_metrics =
              MeasureAlignment(refined_full, *eval_tree);
          const bool fitness_ok =
              fitness_threshold_ <= 0.0 ||
              refined_metrics.fitness <=
                  std::max(best_metrics.fitness, fitness_threshold_);
          if (refined_metrics.overlap + 0.02 >= best_metrics.overlap &&
              refined_metrics.rmse <= best_metrics.rmse + 0.005 && fitness_ok &&
              InTeamRoi(job, refined_tf)) {
            RCLCPP_INFO(
                get_logger(),
                "Dynamic-rejected refinement (%zu/%zu static points): "
                "overlap %.1f%% -> %.1f%%, RMSE %.4f -> %.4f m, "
                "fitness %.6f -> %.6f",
                rejection.static_points, rejection.input,
                best_metrics.overlap * 100.0, refined_metrics.overlap * 100.0,
                best_metrics.rmse, refined_metrics.rmse, best_metrics.fitness,
                refined_metrics.fitness);
            best_transform = refined_tf;
            best_metrics = refined_metrics;
            best_aligned.swap(*refined_full);
          }
        }
      }
    }

    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    const double yaw = YawFromTransform(best_transform);

    RCLCPP_INFO(
        get_logger(),
        "GICP result: converged=%s fitness=%.6f overlap@%.2fm=%.1f%% "
        "inlier_rmse=%.4f m (%zu/%zu) elapsed=%.3fs",
        best_converged ? "true" : "false", best_metrics.fitness,
        evaluation_inlier_radius_, best_metrics.overlap * 100.0,
        best_metrics.rmse, best_metrics.inliers, best_aligned.size(), elapsed);
    RCLCPP_INFO(
        get_logger(),
        "Candidate %s->%s: x=%.4f y=%.4f z=%.4f yaw=%.4f rad",
        map_frame_.c_str(), job.source_frame.c_str(), best_transform(0, 3),
        best_transform(1, 3), best_transform(2, 3), yaw);
    const auto report = [&](bool accepted, const char *reason) {
      PublishHealth("global", accepted, reason, best_metrics, rejection, elapsed,
                    job.stamp);
    };

    if (!best_converged) {
      RCLCPP_ERROR(get_logger(),
                   "Registration did not converge; keeping the previous TF");
      report(false, "not_converged");
      ResetConsistency(job);
      return false;
    }
    if (fitness_threshold_ > 0.0 && best_metrics.fitness > fitness_threshold_) {
      RCLCPP_ERROR(
          get_logger(),
          "Registration rejected: fitness %.6f exceeds threshold %.6f.",
          best_metrics.fitness, fitness_threshold_);
      report(false, "fitness");
      ResetConsistency(job);
      return false;
    }
    if (best_metrics.overlap < min_overlap_ratio_) {
      RCLCPP_ERROR(
          get_logger(),
          "Registration rejected: overlap %.1f%% (within %.2f m) is below %.1f%%",
          best_metrics.overlap * 100.0, evaluation_inlier_radius_,
          min_overlap_ratio_ * 100.0);
      report(false, "overlap");
      ResetConsistency(job);
      return false;
    }
    if (!std::isfinite(best_metrics.rmse) ||
        best_metrics.rmse > max_inlier_rmse_) {
      RCLCPP_ERROR(get_logger(),
                   "Registration rejected: inlier RMSE %.4f m exceeds %.4f m",
                   best_metrics.rmse, max_inlier_rmse_);
      report(false, "rmse");
      ResetConsistency(job);
      return false;
    }
    if (!IsPlausibleFromSeed(base_guess.matrix(), best_transform)) {
      report(false, "seed_correction");
      ResetConsistency(job);
      return false;
    }

    sensor_msgs::msg::PointCloud2 aligned_message;
    pcl::toROSMsg(best_aligned, aligned_message);
    aligned_message.header.stamp = job.stamp;
    aligned_message.header.frame_id = map_frame_;

    const Eigen::Affine3f odom_to_base = job.OdomToBase();
    Eigen::Affine3f candidate_map_to_odom =
        Eigen::Affine3f(best_transform) * job.odom_to_source.inverse();
    if (enforce_planar_map_to_odom_) {
      candidate_map_to_odom =
          SolvePlanarMapToOdom(candidate_map_to_odom, odom_to_base);
    }

    // Commit and publish in one critical section: a newer seed cannot slip in
    // between the generation check and ready=true.
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!IsCurrent(job)) {
      return false;
    }
    aligned_publisher_->publish(aligned_message);
    if (consistent_results_ == 0 ||
        !IsConsistent(pending_map_to_odom_, candidate_map_to_odom)) {
      consistent_results_ = 1;
    } else {
      ++consistent_results_;
    }
    pending_map_to_odom_ = candidate_map_to_odom;
    if (consistent_results_ < required_consistent_results_) {
      RCLCPP_WARN(get_logger(),
                  "Candidate passed quality gates (%d/%d consistent); "
                  "collecting fresh scans before publishing TF",
                  consistent_results_, required_consistent_results_);
      report(false, "awaiting_consistency");
      return false;
    }
    StoreMapToOdomLocked(candidate_map_to_odom);
    odom_tilt_ = MeasureOdomTilt(job, best_transform);
    PublishMapToOdomLocked();
    PublishBasePose(candidate_map_to_odom * odom_to_base, job.stamp);
    report(true, "accepted");
    if (publish_map_to_odom_) {
      PublishReady(true);
      RCLCPP_WARN(
          get_logger(),
          "Accepted localization (fitness %.6f, overlap@%.2fm %.1f%%, RMSE "
          "%.4f m, elapsed %.2fs) and publishing authoritative %s->%s TF",
          best_metrics.fitness, evaluation_inlier_radius_,
          best_metrics.overlap * 100.0, best_metrics.rmse, elapsed,
          map_frame_.c_str(), odom_frame_.c_str());
    } else {
      RCLCPP_INFO(get_logger(),
                  "Accepted diagnostic localization without publishing TF");
    }
    return true;
  }

  // Persistent continuous GICP against the full target: target covariances and
  // KD-tree are built once, so high-rate (0.1-0.25 s) updates only pay for the
  // source side. Only ever used from the worker thread.
  pcl::GeneralizedIterativeClosestPoint<Point, Point> &ContinuousRegistration() {
    if (!continuous_registration_) {
      continuous_registration_ = std::make_unique<
          pcl::GeneralizedIterativeClosestPoint<Point, Point>>();
      continuous_registration_->setInputTarget(target_);
      continuous_registration_->setMaximumIterations(continuous_max_iterations_);
      continuous_registration_->setMaxCorrespondenceDistance(
          continuous_max_correspondence_);
      continuous_registration_->setTransformationEpsilon(1e-4);
      continuous_registration_->setEuclideanFitnessEpsilon(1e-4);
    }
    return *continuous_registration_;
  }

  void RunContinuousUpdate(const RegistrationJob &job) {
    if (!IsCurrent(job)) {
      return;
    }
    const auto start = std::chrono::steady_clock::now();
    const Eigen::Affine3f odom_to_base = job.OdomToBase();
    // The planar map->odom omits the odometry tilt. Starting without it, GICP
    // would rotate the scan about its centroid on every update, and the height
    // of the robot, which upright walls hardly constrain, would creep away.
    Eigen::Affine3f base_guess = job.current_map_to_odom * odom_to_base;
    base_guess.linear() = job.odom_tilt * base_guess.linear();
    const Eigen::Affine3f guess = base_guess * job.initial_to_source;
    auto height_filtered_source = FilterSourceHeight(job.cloud, guess);
    auto source = Downsample(height_filtered_source, voxel_leaf_);
    if (source->size() < 80) {
      return;
    }
    const RejectionResult rejection =
        RejectDynamicPoints(source, guess, target_kdtree_);
    const auto elapsed_s = [&start]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                           start)
          .count();
    };
    const auto report = [&](bool accepted, const char *reason,
                            const MatchMetrics &metrics) {
      PublishHealth("continuous", accepted, reason, metrics, rejection,
                    elapsed_s(), job.stamp);
    };

    auto &registration = ContinuousRegistration();
    registration.setInputSource(rejection.cloud);
    Cloud aligned;
    registration.align(aligned, guess.matrix());
    if (!IsCurrent(job)) {
      return;
    }
    if (!registration.hasConverged()) {
      report(false, "not_converged", MatchMetrics());
      return;
    }

    const Eigen::Matrix4f map_to_source = registration.getFinalTransformation();
    const Cloud::ConstPtr aligned_ptr(new Cloud(aligned));
    // Overlap of the static (dynamic-rejected) scene; a large rejected share
    // means drift rather than enemies, so that is gated separately.
    const MatchMetrics metrics = MeasureAlignment(aligned_ptr, target_kdtree_);
    if (metrics.overlap < continuous_min_overlap_ ||
        !std::isfinite(metrics.rmse) || metrics.rmse > continuous_max_rmse_) {
      RCLCPP_DEBUG_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Continuous ICP skipped: overlap=%.1f%% rmse=%.4f m",
          metrics.overlap * 100.0, metrics.rmse);
      report(false, "quality", metrics);
      return;
    }
    if (rejection.applied &&
        rejection.RejectedRatio() > dynamic_max_reject_ratio_) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Continuous ICP skipped: %.1f%% of scan points are >%.2f m from the "
          "map (limit %.1f%%)",
          rejection.RejectedRatio() * 100.0, dynamic_reject_radius_,
          dynamic_max_reject_ratio_ * 100.0);
      report(false, "dynamic_ratio", metrics);
      return;
    }

    Eigen::Affine3f candidate_map_to_odom =
        Eigen::Affine3f(map_to_source) * job.odom_to_source.inverse();
    const double tilt_deg = TiltDeltaDeg(
        (job.current_map_to_odom * job.odom_to_source).matrix(), map_to_source);
    if (enforce_planar_map_to_odom_) {
      candidate_map_to_odom =
          SolvePlanarMapToOdom(candidate_map_to_odom, odom_to_base);
    }

    // Jump of the robot itself: at the odom origin a small yaw correction far
    // from the start would look like a large translation.
    const Eigen::Vector3f jump =
        (candidate_map_to_odom * odom_to_base).translation() -
        (job.current_map_to_odom * odom_to_base).translation();
    const double dxy = jump.head<2>().norm();
    const double dz = std::abs(jump.z());
    const double dyaw_deg =
        std::abs(NormalizeAngle(
            YawFromTransform(candidate_map_to_odom.matrix()) -
            YawFromTransform(job.current_map_to_odom.matrix()))) *
        180.0 / kPi;

    if (dxy > continuous_max_xy_jump_ || dz > continuous_max_z_jump_ ||
        dyaw_deg > continuous_max_yaw_jump_deg_ || tilt_deg > max_tilt_deg_) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Continuous ICP jump rejected (dxy=%.3fm dz=%.3fm dyaw=%.2fdeg "
          "tilt=%.2fdeg)",
          dxy, dz, dyaw_deg, tilt_deg);
      report(false, "jump", metrics);
      return;
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!have_map_to_odom_ || !IsCurrent(job)) {
        return;
      }
      const Eigen::Affine3f blended =
          BlendPlanarTransform(current_map_to_odom_eigen_, candidate_map_to_odom,
                               odom_to_base, continuous_alpha_);
      StoreMapToOdomLocked(blended);
      odom_tilt_ = MeasureOdomTilt(job, map_to_source);
      report(true, "accepted", metrics);
      PublishBasePose(blended * odom_to_base, job.stamp);
    }
    RCLCPP_DEBUG_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Continuous ICP refined map->odom (dxy=%.3fm dyaw=%.2fdeg "
        "overlap=%.1f%% rmse=%.4fm)",
        dxy, dyaw_deg, metrics.overlap * 100.0, metrics.rmse);
  }

  // Roll/pitch of the registered scan relative to a yaw-only map->odom.
  static Eigen::Matrix3f MeasureOdomTilt(const RegistrationJob &job,
                                         const Eigen::Matrix4f &map_to_source) {
    const Eigen::Affine3f map_to_odom =
        Eigen::Affine3f(map_to_source) * job.odom_to_source.inverse();
    const float yaw = static_cast<float>(YawFromTransform(map_to_odom.matrix()));
    return map_to_odom.rotation() *
           Eigen::AngleAxisf(-yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  }

  void StoreMapToOdomLocked(const Eigen::Affine3f &map_to_odom) {
    current_map_to_odom_eigen_ = map_to_odom;
    map_to_odom_.header.frame_id = map_frame_;
    map_to_odom_.child_frame_id = odom_frame_;
    map_to_odom_.transform.translation.x = map_to_odom.translation().x();
    map_to_odom_.transform.translation.y = map_to_odom.translation().y();
    map_to_odom_.transform.translation.z = map_to_odom.translation().z();
    Eigen::Quaternionf map_odom_rotation(map_to_odom.rotation());
    map_odom_rotation.normalize();
    map_to_odom_.transform.rotation.x = map_odom_rotation.x();
    map_to_odom_.transform.rotation.y = map_odom_rotation.y();
    map_to_odom_.transform.rotation.z = map_odom_rotation.z();
    map_to_odom_.transform.rotation.w = map_odom_rotation.w();
    have_map_to_odom_ = true;
  }

  void PublishBasePose(const Eigen::Affine3f &map_to_initial_frame,
                       const builtin_interfaces::msg::Time &stamp) {
    Eigen::Quaternionf quaternion(map_to_initial_frame.rotation());
    quaternion.normalize();
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_;
    pose.pose.position.x = map_to_initial_frame.translation().x();
    pose.pose.position.y = map_to_initial_frame.translation().y();
    pose.pose.position.z = map_to_initial_frame.translation().z();
    pose.pose.orientation.x = quaternion.x();
    pose.pose.orientation.y = quaternion.y();
    pose.pose.orientation.z = quaternion.z();
    pose.pose.orientation.w = quaternion.w();
    pose_publisher_->publish(pose);
  }

  void PublishReady(bool ready) {
    std_msgs::msg::Bool message;
    message.data = ready;
    ready_publisher_->publish(message);
  }

  void PublishMapToOdom() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    PublishMapToOdomLocked();
  }

  void PublishMapToOdomLocked() {
    if (!publish_map_to_odom_ || !have_map_to_odom_) {
      return;
    }
    map_to_odom_.header.stamp = now();
    tf_broadcaster_.sendTransform(map_to_odom_);
  }

  std::string input_topic_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string initial_pose_frame_;
  std::string initial_pose_topic_;
  std::string source_frame_;
  int frames_to_accumulate_;
  int received_frames_ = 0;
  int max_iterations_;
  int rough_iterations_;
  int xy_search_steps_;
  int retry_skip_frames_;
  int required_consistent_results_;
  int top_k_rough_candidates_;
  int max_threads_;
  double min_range_;
  double voxel_leaf_;
  double rough_voxel_leaf_;
  double max_range_;
  double target_crop_radius_;
  double max_correspondence_;
  double rough_max_correspondence_;
  double evaluation_inlier_radius_;
  double fitness_threshold_;
  double map_min_z_;
  double map_max_z_;
  double estimated_map_ground_z_ = 0.0;
  double effective_min_z_ = -50.0;
  double effective_max_z_ = 50.0;
  bool auto_ground_z_;
  bool use_wall_z_band_;
  double wall_min_z_above_ground_;
  double wall_max_z_above_ground_;
  double min_overlap_ratio_;
  double max_inlier_rmse_;
  double max_seed_xy_correction_;
  double max_seed_z_correction_;
  double max_seed_yaw_correction_deg_;
  double max_tilt_deg_;
  bool enforce_planar_map_to_odom_;
  double consistency_translation_;
  double consistency_yaw_deg_;
  double xy_offset_;
  double yaw_offset_deg_;
  double yaw_resolution_deg_;
  bool publish_map_to_odom_;
  bool auto_start_;
  bool retry_on_failure_;
  bool continuous_localization_;
  double continuous_period_s_;
  double continuous_max_correspondence_;
  int continuous_max_iterations_;
  double continuous_min_overlap_;
  double continuous_max_rmse_;
  double continuous_max_xy_jump_;
  double continuous_max_z_jump_;
  double continuous_max_yaw_jump_deg_;
  double continuous_alpha_;
  bool enable_dynamic_rejection_;
  double dynamic_reject_radius_;
  int dynamic_min_points_;
  double dynamic_max_reject_ratio_;
  std::string health_topic_;
  bool use_referee_start_zone_;
  std::string referee_state_topic_;
  double referee_state_max_age_s_;
  double team_roi_radius_;
  std::array<double, 4> red_start_{};
  std::array<double, 4> blue_start_{};
  std::string referee_seeded_team_;
  std::atomic<bool> worker_busy_{false};
  std::chrono::steady_clock::time_point last_continuous_dispatch_{};

  Cloud::Ptr target_;
  Cloud::Ptr rough_target_;
  pcl::KdTreeFLANN<Point> target_kdtree_;
  Cloud::Ptr accumulated_{new Cloud};
  std::optional<PendingCapture> pending_capture_;

  // Localization state shared by the executor and the worker, guarded by
  // state_mutex_. The atomics may also be read without it, as a hint.
  std::mutex state_mutex_;
  std::atomic<std::uint64_t> seed_generation_{0};
  std::atomic<bool> shutdown_{false};
  std::atomic<bool> have_map_to_odom_{false};
  bool capture_enabled_ = false;
  int retry_frames_remaining_ = 0;
  int consistent_results_ = 0;
  Eigen::Affine3f seed_map_to_initial_frame_ = Eigen::Affine3f::Identity();
  std::optional<Eigen::Vector2f> team_roi_center_;
  Eigen::Affine3f pending_map_to_odom_ = Eigen::Affine3f::Identity();
  Eigen::Affine3f current_map_to_odom_eigen_ = Eigen::Affine3f::Identity();
  Eigen::Matrix3f odom_tilt_ = Eigen::Matrix3f::Identity();
  geometry_msgs::msg::TransformStamped map_to_odom_;

  std::mutex worker_mutex_;
  std::optional<RegistrationJob> pending_job_;   // guarded by worker_mutex_
  std::condition_variable worker_cv_;
  std::thread worker_thread_;
  std::unique_ptr<pcl::GeneralizedIterativeClosestPoint<Point, Point>>
      continuous_registration_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      cloud_subscription_;
  rclcpp::Subscription<
      geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_pose_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr referee_subscription_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr transform_retry_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<DirectIcpProbe>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("direct_icp_probe"), "%s", error.what());
  }
  rclcpp::shutdown();
  return 0;
}
