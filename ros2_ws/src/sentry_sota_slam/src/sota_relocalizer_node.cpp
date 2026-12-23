#include "sentry_sota_slam/bbs_relocalizer.hpp"
#include "sentry_sota_slam/fast_vgicp.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nlohmann/json.hpp>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace {

double NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

double YawFromR(const Eigen::Matrix3d &R) {
  return std::atan2(R(1, 0), R(0, 0));
}

double YawFromIso(const Eigen::Isometry3d &iso) {
  return YawFromR(iso.rotation());
}

/**
 * @brief Exact planar map->odom anchoring that preserves solved base position WITHOUT
 * tilt-lever Z/XY corruption on ramps (fixes C3!).
 */
Eigen::Isometry3d SolvePlanarMapToOdom(const Eigen::Isometry3d &map_to_base,
                                       const Eigen::Isometry3d &odom_to_base) {
  const double yaw_mo = YawFromR(map_to_base.rotation() * odom_to_base.rotation().transpose());
  const Eigen::Matrix3d R_mo =
      Eigen::AngleAxisd(yaw_mo, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = R_mo;
  out.translation() = map_to_base.translation() - R_mo * odom_to_base.translation();
  return out;
}

Eigen::Isometry3d BlendPlanar(const Eigen::Isometry3d &cur,
                              const Eigen::Isometry3d &tgt,
                              double alpha) {
  const double a = std::clamp(alpha, 0.0, 1.0);
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = (1.0 - a) * cur.translation() + a * tgt.translation();
  const double y_cur = YawFromIso(cur);
  const double y_tgt = YawFromIso(tgt);
  const double y_new = NormalizeAngle(y_cur + a * NormalizeAngle(y_tgt - y_cur));
  out.linear() = Eigen::AngleAxisd(y_new, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return out;
}

bool TransformToIso(const geometry_msgs::msg::TransformStamped &tf, Eigen::Isometry3d &out) {
  const auto &tr = tf.transform.translation;
  const auto &rot = tf.transform.rotation;
  if (!std::isfinite(tr.x) || !std::isfinite(tr.y) || !std::isfinite(tr.z) ||
      !std::isfinite(rot.x) || !std::isfinite(rot.y) || !std::isfinite(rot.z) ||
      !std::isfinite(rot.w)) {
    return false;
  }
  Eigen::Quaterniond q(rot.w, rot.x, rot.y, rot.z);
  if (q.norm() < 1e-6) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }
  out = Eigen::Isometry3d::Identity();
  out.linear() = q.toRotationMatrix();
  out.translation() = Eigen::Vector3d(tr.x, tr.y, tr.z);
  return true;
}

double EstimateGroundZ(const std::vector<Eigen::Vector3d> &pts) {
  if (pts.empty()) return 0.0;
  std::vector<double> zs;
  zs.reserve(pts.size());
  for (const auto &p : pts) {
    if (p.allFinite()) zs.push_back(p.z());
  }
  if (zs.empty()) return 0.0;
  // Use 3rd percentile (matching pcd_to_pgm) so dense indoor ceiling clouds cannot bias floor Z upward.
  const std::size_t idx = std::min(zs.size() - 1, (zs.size() * 3u) / 100u);
  std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(idx), zs.end());
  return zs[idx];
}

}  // namespace

/**
 * @brief Hardened 2026 SOTA 10 Hz VGICP + BBS moving relocalization node.
 *
 * Incorporates ALL Claude Opus 5.6 audit fixes (C1, C2, C3, H1, H2, H3, H4, M1-M7):
 * - C1: Zero dead-zone divergence state machine; publishes /icp_probe/ready=false on divergence.
 * - C2: 180-deg RMUC symmetry guard (local-ROI-first recovery, tie-break margin + team/prior bias,
 *       2-frame consistency gate on large global jumps).
 * - C3: Gravity-leveled wall-band & BBS scan projection + exact tilt-free SolvePlanarMapToOdom().
 * - H1/H2: True quadratic Z prior + point-to-plane surface alignment RMSE gate.
 * - H4/M3/M4/M5/M6: Safe map_free /initialpose guard, base-pose jump gate, accepted-only pose pub,
 *       0.08 s jitter-tolerant throttle, and /initialpose yaw ±35 deg constraint.
 */
class SotaRelocalizerNode : public rclcpp::Node {
 public:
  SotaRelocalizerNode()
      : Node("sota_relocalizer_node"),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        tf_broadcaster_(*this) {
    map_path_ = declare_parameter<std::string>("map_path", "");
    input_topic_ = declare_parameter<std::string>("input_topic", "/lidar/points_fused");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_map_to_odom_ = declare_parameter<bool>("publish_map_to_odom", true);
    auto_start_ = declare_parameter<bool>("auto_start", true);
    tf_publish_rate_ = declare_parameter<double>("tf_publish_rate", 30.0);
    tracking_period_s_ = declare_parameter<double>("tracking_period_s", 0.08);  // Fixes M5!
    wall_min_z_above_ground_ = declare_parameter<double>("wall_min_z_above_ground", 0.12);
    wall_max_z_above_ground_ = declare_parameter<double>("wall_max_z_above_ground", 2.00);
    min_lock_overlap_ = declare_parameter<double>("min_lock_overlap", 0.55);
    cold_start_min_overlap_ = declare_parameter<double>("cold_start_min_overlap", 0.62);
    max_lock_rmse_ = declare_parameter<double>("max_lock_rmse", 0.18);          // Point-to-plane gate (H2!)
    min_info_gain_lock_ = declare_parameter<double>("min_info_gain_lock", 0.42);
    bayes_dominance_margin_ = declare_parameter<double>("bayes_dominance_margin", 0.04);
    submap_accum_frames_ = declare_parameter<int>("submap_accum_frames", 5);
    submap_window_s_ = declare_parameter<double>("submap_window_s", 0.60);
    use_eskf_fusion_ = declare_parameter<bool>("use_eskf_fusion", true);
    sentry_sota_slam::MapEskfConfig ecfg;
    ecfg.max_uncertainty_xy_m = declare_parameter<double>("eskf_max_uncertainty_xy_m", 0.45);
    ecfg.map_info_scale = declare_parameter<double>("eskf_map_info_scale", 0.15);
    ecfg.null_info_gain_floor = declare_parameter<double>("eskf_null_info_gain_floor", 0.18);
    eskf_.SetConfig(ecfg);
    divergence_frames_trigger_ = declare_parameter<int>("divergence_frames_trigger", 4);
    required_consistent_relocks_ = declare_parameter<int>("required_consistent_relocks", 2);
    localization_watchdog_s_ = declare_parameter<double>("localization_watchdog_s", 3.0);
    max_recovery_jump_m_ = declare_parameter<double>("max_recovery_jump_m", 6.0);
    symmetry_margin_ = declare_parameter<double>("symmetry_margin", 0.04);
    tracking_blend_alpha_ = declare_parameter<double>("tracking_blend_alpha", 0.45);
    max_tracking_xy_jump_ = declare_parameter<double>("max_tracking_xy_jump", 0.55);
    max_tracking_yaw_jump_deg_ = declare_parameter<double>("max_tracking_yaw_jump_deg", 15.0);
    use_referee_start_zone_ = declare_parameter<bool>("use_referee_start_zone", false);
    red_roi_x_ = declare_parameter<double>("red_start_x", 3.4);
    red_roi_y_ = declare_parameter<double>("red_start_y", 9.5);
    blue_roi_x_ = declare_parameter<double>("blue_start_x", 25.6);
    blue_roi_y_ = declare_parameter<double>("blue_start_y", 6.45);
    team_roi_radius_ = declare_parameter<double>("team_roi_radius", 5.0);

    sentry_sota_slam::VgicpConfig vcfg;
    vcfg.voxel_resolution = declare_parameter<double>("vgicp_voxel_resolution", 0.35);
    vcfg.source_voxel_leaf = declare_parameter<double>("vgicp_source_leaf", 0.15);
    vcfg.max_correspondence_dist = declare_parameter<double>("vgicp_max_corr_dist", 0.80);
    vcfg.evaluation_inlier_dist = declare_parameter<double>("vgicp_eval_inlier_dist", 0.20);
    vcfg.robust_cauchy_scale = declare_parameter<double>("vgicp_cauchy_scale", 2.5);
    vcfg.max_iterations = declare_parameter<int>("vgicp_max_iterations", 20);
    vcfg.num_threads = declare_parameter<int>("num_threads", 4);
    vcfg.enforce_planar = declare_parameter<bool>("enforce_planar", true);
    vcfg.planar_z_prior_weight = declare_parameter<double>("planar_z_prior_weight", 250.0);
    vgicp_.SetConfig(vcfg);

    sentry_sota_slam::BbsConfig bcfg;
    bcfg.base_resolution = declare_parameter<double>("bbs_base_resolution", 0.10);
    bcfg.num_levels = declare_parameter<int>("bbs_num_levels", 5);
    bcfg.yaw_step_deg = declare_parameter<double>("bbs_yaw_step_deg", 2.0);
    bcfg.max_scan_range_m = declare_parameter<double>("bbs_max_scan_range_m", 10.0);
    bcfg.scan_voxel_leaf = declare_parameter<double>("bbs_scan_voxel_leaf", 0.16);
    bcfg.hit_sigma_m = declare_parameter<double>("bbs_hit_sigma_m", 0.12);
    bcfg.top_k = static_cast<std::size_t>(declare_parameter<int>("bbs_top_k", 8));
    bcfg.num_threads = vcfg.num_threads;
    bcfg.time_budget_ms = declare_parameter<double>("bbs_time_budget_ms", 1200.0);
    bbs_.SetConfig(bcfg);

    if (!map_path_.empty()) {
      LoadPriorMap(map_path_);
    } else {
      RCLCPP_INFO(get_logger(), "map_path empty: running in map-free passthrough (map == odom).");
      localized_ = true;
    }

    const auto latched = rclcpp::QoS(1).transient_local();
    ready_pub_ = create_publisher<std_msgs::msg::Bool>("/icp_probe/ready", latched);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/icp_probe/pose", latched);
    status_pub_ = create_publisher<std_msgs::msg::String>("/sota_slam/localization_status", 10);

    PublishReady(localized_);

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { OnCloud(std::move(msg)); });
    init_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
          OnInitialPose(std::move(msg));
        });
    referee_sub_ = create_subscription<std_msgs::msg::String>(
        "/referee/state", 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) { OnRefereeState(std::move(msg)); });

    const auto tf_period = std::chrono::duration<double>(1.0 / std::max(1.0, tf_publish_rate_));
    tf_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(tf_period),
        [this]() { PublishMapToOdom(); });

    worker_ = std::thread([this]() { WorkerLoop(); });
  }

  ~SotaRelocalizerNode() override {
    {
      std::lock_guard<std::mutex> lock(job_mutex_);
      shutdown_ = true;
    }
    job_cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

 private:
  struct Job {
    std::vector<Eigen::Vector3d> scan_base;
    std::vector<Eigen::Vector3d> scan_leveled;
    double scan_floor_z = 0.0;
    double stamp_s = 0.0;
    int submap_frames = 1;
    builtin_interfaces::msg::Time stamp;
    Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
    Eigen::Matrix3d R_tilt = Eigen::Matrix3d::Identity();
    Eigen::Isometry3d current_map_to_odom = Eigen::Isometry3d::Identity();
    bool force_global_bbs = false;
    bool has_prior_pose = false;
    Eigen::Isometry3d prior_map_to_base = Eigen::Isometry3d::Identity();
    bool use_roi = false;
    double roi_cx = 0.0, roi_cy = 0.0, roi_radius = 0.0;
    bool use_yaw_window = false;
    double yaw_center = 0.0, yaw_half_window = M_PI;
    std::uint64_t generation = 0;
  };

  void PublishReady(bool value) {
    std_msgs::msg::Bool r;
    r.data = value;
    ready_pub_->publish(r);
  }

  void LoadPriorMap(const std::string &path) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr raw(new pcl::PointCloud<pcl::PointXYZI>);
    if (pcl::io::loadPCDFile<pcl::PointXYZI>(path, *raw) != 0) {
      throw std::runtime_error("SotaRelocalizerNode failed to load map: " + path);
    }
    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*raw, *raw, indices);

    std::vector<Eigen::Vector3d> all_pts;
    all_pts.reserve(raw->size());
    for (const auto &pt : *raw) {
      all_pts.emplace_back(pt.x, pt.y, pt.z);
    }
    map_ground_z_ = EstimateGroundZ(all_pts);

    std::vector<Eigen::Vector3d> wall_pts;
    wall_pts.reserve(all_pts.size());
    const double z_lo = map_ground_z_ + wall_min_z_above_ground_;
    const double z_hi = map_ground_z_ + wall_max_z_above_ground_;
    for (const auto &p : all_pts) {
      if (p.z() >= z_lo && p.z() <= z_hi) {
        wall_pts.push_back(p);
      }
    }
    if (wall_pts.size() < 200) {
      wall_pts = all_pts;
    }

    vgicp_.SetTargetPoints(wall_pts);
    bbs_.BuildMapPyramid(wall_pts);
    BuildLocalGroundGrid(all_pts);

    RCLCPP_INFO(get_logger(),
                "SOTA Relocalizer loaded %s: %zu raw -> %zu wall pts -> %zu VGICP voxels, "
                "%zu ground cells, ground_z=%.3f m",
                path.c_str(), all_pts.size(), wall_pts.size(), vgicp_.TargetVoxelCount(),
                local_ground_z_.size(), map_ground_z_);
  }

  static std::uint64_t PackGroundKey(int cx, int cy) noexcept {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32) |
           static_cast<std::uint64_t>(static_cast<std::uint32_t>(cy));
  }

  void BuildLocalGroundGrid(const std::vector<Eigen::Vector3d> &all_pts) {
    local_ground_z_.clear();
    constexpr double kInvCell = 1.0 / kGroundGridCellM;
    std::unordered_map<std::uint64_t, std::vector<double>> bins;
    bins.reserve(all_pts.size() / 16 + 64);
    const double z_min = map_ground_z_ - 0.15;
    const double z_max = map_ground_z_ + 1.50;
    for (const auto &p : all_pts) {
      if (!p.allFinite() || p.z() < z_min || p.z() > z_max) continue;
      const int cx = static_cast<int>(std::floor(p.x() * kInvCell));
      const int cy = static_cast<int>(std::floor(p.y() * kInvCell));
      bins[PackGroundKey(cx, cy)].push_back(p.z());
    }
    local_ground_z_.reserve(bins.size());
    for (auto &kv : bins) {
      auto &zs = kv.second;
      if (zs.size() < 3u) continue;
      const std::size_t idx = std::min(zs.size() - 1u, (zs.size() * 5u) / 100u);
      std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(idx), zs.end());
      local_ground_z_[kv.first] = zs[idx];
    }
  }

  double LookupLocalGroundZ(double x, double y) const {
    if (local_ground_z_.empty() || !std::isfinite(x) || !std::isfinite(y)) {
      return map_ground_z_;
    }
    constexpr double kInvCell = 1.0 / kGroundGridCellM;
    const int cx = static_cast<int>(std::floor(x * kInvCell));
    const int cy = static_cast<int>(std::floor(y * kInvCell));
    std::vector<double> vals;
    vals.reserve(9);
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        auto it = local_ground_z_.find(PackGroundKey(cx + dx, cy + dy));
        if (it != local_ground_z_.end()) {
          vals.push_back(it->second);
        }
      }
    }
    if (vals.empty()) {
      return map_ground_z_;
    }
    const std::size_t mid = vals.size() / 2u;
    std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid), vals.end());
    return vals[mid];
  }

  void OnRefereeState(std_msgs::msg::String::ConstSharedPtr msg) {
    if (!use_referee_start_zone_) return;
    try {
      const auto j = nlohmann::json::parse(msg->data);
      const std::string team = j.value("team", "unknown");
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (team == "red" || team == "blue") {
        detected_team_ = team;
      }
    } catch (const std::exception &) {
    }
  }

  void OnInitialPose(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
    // Fixes H4: ignore /initialpose in map_free mode so map->odom is never killed!
    if (map_path_.empty()) {
      RCLCPP_WARN(get_logger(), "Ignoring /initialpose in map-free passthrough mode.");
      return;
    }
    // Fixes M6: validate frame_id & extract yaw to break 180-deg RMUC symmetry!
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "Ignoring /initialpose in unsupported frame '%s' (expected '%s')",
                  msg->header.frame_id.c_str(), map_frame_.c_str());
      return;
    }
    const auto &p = msg->pose.pose.position;
    const auto &q_msg = msg->pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return;
    Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
    const bool has_yaw = q.norm() > 1e-3 && std::isfinite(q.norm());
    const double yaw = has_yaw ? YawFromR(q.normalized().toRotationMatrix()) : 0.0;

    {
      std::lock_guard<std::mutex> sub_lock(submap_mutex_);
      scan_buffer_.clear();
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    manual_seed_active_ = true;
    manual_seed_x_ = p.x;
    manual_seed_y_ = p.y;
    manual_seed_has_yaw_ = has_yaw;
    manual_seed_yaw_ = yaw;
    manual_seed_failures_ = 0;
    localized_ = false;
    relocalizing_ = true;
    consecutive_bad_frames_ = 0;
    consistent_relock_streak_ = 0;
    pending_relock_.reset();
    eskf_.Reset();
    ++generation_;

    PublishReady(false);
    RCLCPP_INFO(get_logger(),
                "Received /initialpose (%.2f, %.2f, yaw=%.1f deg); triggering SOTA BBS+VGICP lock",
                manual_seed_x_, manual_seed_y_, yaw * 180.0 / M_PI);
  }

  void RecordBadFrameLocked(const char *reason) {
    consistent_relock_streak_ = 0;
    pending_relock_.reset();
    if (!localized_) return;
    ++consecutive_bad_frames_;
    if (consecutive_bad_frames_ >= divergence_frames_trigger_ && !relocalizing_) {
      relocalizing_ = true;
      PublishReady(false);  // Fixes C1 & H8: signal ready=false & stop broadcasting stale TF!
      RCLCPP_WARN(get_logger(),
                  "Localization divergence (%s, streak=%d): signalling ready=false & triggering BBS!",
                  reason, consecutive_bad_frames_);
    }
  }

  void OnCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    if (map_path_.empty() || !vgicp_.TargetVoxelCount()) return;

    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_dispatch_).count() < tracking_period_s_) {
      return;
    }

    Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d base_to_source = Eigen::Isometry3d::Identity();
    try {
      const auto tf_ob = tf_buffer_.lookupTransform(
          odom_frame_, base_frame_, msg->header.stamp, tf2::durationFromSec(0.05));
      if (!TransformToIso(tf_ob, odom_to_base)) return;
      if (!msg->header.frame_id.empty() && msg->header.frame_id != base_frame_) {
        const auto tf_bs = tf_buffer_.lookupTransform(
            base_frame_, msg->header.frame_id, tf2::TimePointZero);
        if (!TransformToIso(tf_bs, base_to_source)) return;
      }
    } catch (const tf2::TransformException &) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      RecordBadFrameLocked("TF lookup failed");
      return;
    }

    // Fixes C3: gravity-level scan using odom_to_base tilt before wall Z-band filtering & BBS!
    const Eigen::Matrix3d Ro = odom_to_base.rotation();
    const Eigen::Matrix3d R_tilt =
        Eigen::AngleAxisd(YawFromR(Ro), Eigen::Vector3d::UnitZ()).toRotationMatrix().transpose() * Ro;

    pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    pcl::fromROSMsg(*msg, pcl_cloud);
    std::vector<Eigen::Vector3d> scan_base;
    std::vector<Eigen::Vector3d> scan_leveled;
    std::vector<double> floor_zs;
    scan_base.reserve(pcl_cloud.size());
    scan_leveled.reserve(pcl_cloud.size());
    floor_zs.reserve(1024);

    for (const auto &pt : pcl_cloud) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
      const Eigen::Vector3d p_base = base_to_source * Eigen::Vector3d(pt.x, pt.y, pt.z);
      const Eigen::Vector3d p_lvl = R_tilt * p_base;
      const double r2 = p_lvl.x() * p_lvl.x() + p_lvl.y() * p_lvl.y();
      if (r2 < 0.16 || r2 > 625.0) continue;
      if (r2 <= 9.0 && p_lvl.z() >= -0.25 && p_lvl.z() <= 0.25) {
        floor_zs.push_back(p_lvl.z());
      }
      if (p_lvl.z() >= wall_min_z_above_ground_ && p_lvl.z() <= wall_max_z_above_ground_) {
        scan_base.push_back(p_base);
        scan_leveled.push_back(p_lvl);
      }
    }
    if (scan_base.size() < 30) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      RecordBadFrameLocked("insufficient wall points");
      return;
    }

    double scan_floor_z = 0.0;
    if (floor_zs.size() >= 30u) {
      const std::size_t idx = std::min(floor_zs.size() - 1u, (floor_zs.size() * 10u) / 100u);
      std::nth_element(floor_zs.begin(), floor_zs.begin() + static_cast<std::ptrdiff_t>(idx),
                       floor_zs.end());
      scan_floor_z = std::clamp(floor_zs[idx], -0.12, 0.12);
    }

    const double stamp_s =
        static_cast<double>(msg->header.stamp.sec) +
        static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    // Reject non-increasing scan timestamps so duplicate clouds can never falsely accumulate
    // consistent_relock_streak_ (Codex P1!).
    if (stamp_s <= 0.0) return;
    if (last_cloud_stamp_s_ > 0.0 && stamp_s <= last_cloud_stamp_s_) {
      if (last_cloud_stamp_s_ - stamp_s > 1.0) {
        last_cloud_stamp_s_ = stamp_s;
      } else {
        return;
      }
    } else {
      last_cloud_stamp_s_ = stamp_s;
    }

    // Maintain a 0.5 s motion-compensated rolling scan buffer for dense multi-frame global relocalization.
    {
      std::lock_guard<std::mutex> lock(submap_mutex_);
      if (!scan_buffer_.empty() && stamp_s < scan_buffer_.back().stamp_s - 0.5) {
        scan_buffer_.clear();
      }
      scan_buffer_.push_back(TimedScan{odom_to_base, scan_base, stamp_s});
      while (static_cast<int>(scan_buffer_.size()) > std::max(1, submap_accum_frames_) ||
             (!scan_buffer_.empty() && (stamp_s - scan_buffer_.front().stamp_s) > submap_window_s_)) {
        scan_buffer_.pop_front();
      }
    }

    Job job;
    job.scan_base = std::move(scan_base);
    job.scan_leveled = std::move(scan_leveled);
    job.scan_floor_z = scan_floor_z;
    job.stamp_s = stamp_s;
    job.stamp = msg->header.stamp;
    job.odom_to_base = odom_to_base;
    job.R_tilt = R_tilt;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!auto_start_ && !localized_ && !manual_seed_active_) return;

      job.current_map_to_odom = map_to_odom_;
      job.generation = generation_;
      job.force_global_bbs = !localized_ || relocalizing_;
      // Never enforce the old pose's 6 m jump gate during an explicit manual /initialpose!
      job.has_prior_pose = ever_locked_ && !manual_seed_active_;
      if (job.has_prior_pose) {
        job.prior_map_to_base = map_to_odom_ * odom_to_base;
      }

      if (manual_seed_active_) {
        job.use_roi = true;
        job.roi_cx = manual_seed_x_;
        job.roi_cy = manual_seed_y_;
        job.roi_radius = 3.0;
        // Start with +/-35 deg yaw window; after 2 failed attempts (e.g. un-dragged click in
        // Foxglove), widen to 360 deg inside the 3 m ROI (which already breaks 180-deg symmetry!).
        if (manual_seed_has_yaw_ && manual_seed_failures_ < 2) {
          job.use_yaw_window = true;
          job.yaw_center = manual_seed_yaw_;
          job.yaw_half_window = 35.0 * M_PI / 180.0;
        }
      } else if (relocalizing_ && ever_locked_) {
        // Fixes C2: search expanding local ROI around predicted pose first to defeat 180-deg symmetry!
        const int extra = std::max(0, consecutive_bad_frames_ - divergence_frames_trigger_);
        const double radius = 3.5 + 1.5 * static_cast<double>(extra);
        if (radius <= 9.0) {
          job.use_roi = true;
          job.roi_cx = job.prior_map_to_base.translation().x();
          job.roi_cy = job.prior_map_to_base.translation().y();
          job.roi_radius = radius;
        }
      } else if (use_referee_start_zone_ && !localized_ &&
                 (detected_team_ == "red" || detected_team_ == "blue")) {
        job.use_roi = true;
        job.roi_cx = (detected_team_ == "red") ? red_roi_x_ : blue_roi_x_;
        job.roi_cy = (detected_team_ == "red") ? red_roi_y_ : blue_roi_y_;
        job.roi_radius = team_roi_radius_;
      }
    }

    // For global BBS relocalization, assemble the 0.5 s motion-compensated multi-frame submap
    // transformed into the current base_link frame (5x denser 360-deg geometry for MID-360!).
    if (job.force_global_bbs && submap_accum_frames_ > 1) {
      std::lock_guard<std::mutex> lock(submap_mutex_);
      if (scan_buffer_.size() > 1u) {
        const Eigen::Isometry3d base_cur_from_odom = odom_to_base.inverse();
        std::vector<Eigen::Vector3d> merged_base;
        std::vector<Eigen::Vector3d> merged_lvl;
        std::size_t total_sz = 0;
        for (const auto &s : scan_buffer_) total_sz += s.scan_base.size();
        merged_base.reserve(total_sz);
        merged_lvl.reserve(total_sz);
        for (const auto &s : scan_buffer_) {
          const Eigen::Isometry3d T_cur_from_i = base_cur_from_odom * s.odom_to_base;
          for (const auto &p : s.scan_base) {
            const Eigen::Vector3d pb = T_cur_from_i * p;
            merged_base.push_back(pb);
            merged_lvl.push_back(R_tilt * pb);
          }
        }
        job.scan_base = std::move(merged_base);
        job.scan_leveled = std::move(merged_lvl);
        job.submap_frames = static_cast<int>(scan_buffer_.size());
      }
    }

    {
      std::lock_guard<std::mutex> lock(job_mutex_);
      if (worker_busy_) return;
      pending_job_ = std::move(job);
      has_pending_job_ = true;
      last_dispatch_ = now;
    }
    job_cv_.notify_one();
  }

  void WorkerLoop() {
    while (true) {
      Job job;
      {
        std::unique_lock<std::mutex> lock(job_mutex_);
        job_cv_.wait(lock, [this]() { return shutdown_ || has_pending_job_; });
        if (shutdown_) return;
        job = std::move(pending_job_);
        has_pending_job_ = false;
        worker_busy_ = true;
      }
      ProcessJob(job);
      {
        std::lock_guard<std::mutex> lock(job_mutex_);
        worker_busy_ = false;
      }
    }
  }

  void ProcessJob(const Job &job) {
    std::vector<Eigen::Vector3d> src_pts;
    std::vector<Eigen::Matrix3d> src_covs;
    vgicp_.PrepareSourceScan(job.scan_base, src_pts, src_covs);
    if (src_pts.size() < 20) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      RecordBadFrameLocked("too few downsampled source points");
      return;
    }

    sentry_sota_slam::VgicpResult best_res;
    sentry_sota_slam::MapPoseEskf::UpdateOutcome eskf_out;
    bool used_global_bbs = false;
    bool bbs_complete = true;
    bool ambiguous_symmetry = false;
    double bbs_ms = 0.0;

    if (job.force_global_bbs) {
      used_global_bbs = true;
      const double y_ctr = job.use_yaw_window ? job.yaw_center : 0.0;
      const double y_hw = job.use_yaw_window ? job.yaw_half_window : M_PI;
      const auto bbs_res = job.use_roi
                               ? bbs_.SearchGlobal(job.scan_leveled,
                                                   job.roi_cx - job.roi_radius,
                                                   job.roi_cx + job.roi_radius,
                                                   job.roi_cy - job.roi_radius,
                                                   job.roi_cy + job.roi_radius,
                                                   y_ctr, y_hw)
                               : bbs_.SearchGlobal(job.scan_leveled,
                                                   -std::numeric_limits<double>::infinity(),
                                                   std::numeric_limits<double>::infinity(),
                                                   -std::numeric_limits<double>::infinity(),
                                                   std::numeric_limits<double>::infinity(),
                                                   y_ctr, y_hw);
      bbs_ms = bbs_res.elapsed_ms;
      bbs_complete = bbs_res.complete;

      struct ScoredCand {
        sentry_sota_slam::VgicpResult res;
        double metric = -1e9;
        double prior_dist = 0.0;
      };
      std::vector<ScoredCand> cands;
      cands.reserve(bbs_res.hypotheses.size());

      for (const auto &hyp : bbs_res.hypotheses) {
        Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
        // Anchor global hypothesis Z to local prior-map floor elevation (supports ramps & prevents Z drift!).
        const double z_anchor = LookupLocalGroundZ(hyp.x, hyp.y) - job.scan_floor_z;
        guess.translation() = Eigen::Vector3d(hyp.x, hyp.y, z_anchor);
        // Fixes C3: preserve real gravity tilt on ramps!
        guess.linear() =
            Eigen::AngleAxisd(hyp.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * job.R_tilt;
        const auto res = vgicp_.AlignPrepared(src_pts, src_covs, guess, z_anchor);
        // Dimensionless Bayesian Cauchy NLL information gain replaces hard overlap/RMSE tuning!
        if (res.inliers >= 20 && res.normalized_info_gain >= min_info_gain_lock_) {
          const double metric = res.normalized_info_gain;
          const double pdist = job.has_prior_pose
                                   ? (res.pose.translation().head<2>() -
                                      job.prior_map_to_base.translation().head<2>())
                                         .norm()
                                   : 0.0;
          if (job.has_prior_pose && job.use_roi && max_recovery_jump_m_ > 0.0 &&
              pdist > max_recovery_jump_m_) {
            continue;
          }
          cands.push_back({res, metric, pdist});
        }
      }

      if (!cands.empty()) {
        std::sort(cands.begin(), cands.end(),
                  [](const ScoredCand &a, const ScoredCand &b) { return a.metric > b.metric; });
        // Cluster post-VGICP converged candidates into distinct SE(2) physical modes!
        std::vector<ScoredCand> modes;
        modes.reserve(cands.size());
        for (const auto &c : cands) {
          bool same_mode = false;
          for (const auto &m : modes) {
            const double dxy =
                (c.res.pose.translation().head<2>() - m.res.pose.translation().head<2>()).norm();
            const double dyaw = std::abs(NormalizeAngle(
                YawFromIso(c.res.pose) - YawFromIso(m.res.pose)));
            if (dxy < 0.50 && dyaw < 15.0 * M_PI / 180.0) {
              same_mode = true;
              break;
            }
          }
          if (!same_mode) {
            modes.push_back(c);
          }
        }

        const double dom_margin = std::max(symmetry_margin_, bayes_dominance_margin_);
        if (modes.size() >= 2 && (modes[0].metric - modes[1].metric) < dom_margin) {
          if (job.has_prior_pose) {
            auto nearest = std::min_element(
                modes.begin(), modes.end(),
                [&](const ScoredCand &a, const ScoredCand &b) {
                  return (modes[0].metric - a.metric < dom_margin ? a.prior_dist : 1e9) <
                         (modes[0].metric - b.metric < dom_margin ? b.prior_dist : 1e9);
                });
            best_res = nearest->res;
          } else if (job.use_roi) {
            best_res = modes[0].res;
          } else {
            best_res = modes[0].res;
            ambiguous_symmetry = true;
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Global BBS ambiguous between %zu distinct modes: #0=(%.2f,%.2f,%.1fdeg eta=%.3f) "
                "vs #1=(%.2f,%.2f,%.1fdeg eta=%.3f)",
                modes.size(),
                modes[0].res.pose.translation().x(), modes[0].res.pose.translation().y(),
                YawFromIso(modes[0].res.pose) * 180.0 / M_PI, modes[0].metric,
                modes[1].res.pose.translation().x(), modes[1].res.pose.translation().y(),
                YawFromIso(modes[1].res.pose) * 180.0 / M_PI, modes[1].metric);
          }
        } else {
          best_res = modes[0].res;
        }
      }
    } else if (use_eskf_fusion_) {
      // Principled SE(3) Information-Matrix MAP/ESKF tracking with SuperLoc localizability projection:
      // ZERO overlap/RMSE cliffs, ZERO heuristic alpha blending, ZERO manual ground_z_grid hack!
      const Eigen::Isometry3d seed_map_to_base = job.current_map_to_odom * job.odom_to_base;
      sentry_sota_slam::PosePriorFactor prior_factor;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // Reject stale job before mutating shared ESKF or tracking timestamp (fixes race on /initialpose).
        if (job.generation != generation_) return;
        const double dt_s =
            (last_track_stamp_s_ > 0.0 && job.stamp_s > last_track_stamp_s_)
                ? (job.stamp_s - last_track_stamp_s_)
                : tracking_period_s_;
        last_track_stamp_s_ = job.stamp_s;
        if (!eskf_.IsInitialized()) {
          eskf_.Initialize(job.odom_to_base);
        } else {
          eskf_.Predict(job.odom_to_base, dt_s);
        }
        prior_factor = eskf_.MakePriorFactor(seed_map_to_base, vgicp_.config().enforce_planar);
      }
      best_res = vgicp_.AlignPrepared(
          src_pts, src_covs, seed_map_to_base,
          std::numeric_limits<double>::quiet_NaN(), prior_factor);
    } else {
      const Eigen::Isometry3d seed_map_to_base = job.current_map_to_odom * job.odom_to_base;
      const double z_anchor = LookupLocalGroundZ(seed_map_to_base.translation().x(),
                                                 seed_map_to_base.translation().y()) -
                              job.scan_floor_z;
      const double z_prior =
          (std::abs(seed_map_to_base.translation().z() - z_anchor) <= 0.25)
              ? z_anchor
              : seed_map_to_base.translation().z();
      best_res = vgicp_.AlignPrepared(src_pts, src_covs, seed_map_to_base, z_prior);
    }

    const bool vgicp_settled =
        best_res.converged || (best_res.last_trans_step < 0.03 && best_res.last_rot_step < 0.03);
    // Reject any incomplete unconstrained global search so an unsearched symmetric half of the
    // arena can never be silently ignored (Codex P1!).
    const bool incomplete_bbs_rejected =
        used_global_bbs && !bbs_complete && !job.use_roi;
    if (used_global_bbs && !bbs_complete) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "BBS global search hit budget (%.1f ms, eta=%.3f)%s",
          bbs_ms, best_res.normalized_info_gain,
          incomplete_bbs_rejected ? " -> rejected incomplete lock" : "");
    }
    const bool global_accepted =
        !ambiguous_symmetry && !incomplete_bbs_rejected && vgicp_settled &&
        best_res.inliers >= 20 && best_res.normalized_info_gain >= min_info_gain_lock_;

    std::lock_guard<std::mutex> lock(state_mutex_);
    if (job.generation != generation_) return;

    bool pose_accepted_for_pub = false;
    Eigen::Isometry3d authoritative_base = best_res.pose;
    if (used_global_bbs) {
      if (global_accepted) {
        const Eigen::Isometry3d solved_map_to_odom =
            SolvePlanarMapToOdom(best_res.pose, job.odom_to_base);
        const bool unconstrained_cold_start = !job.use_roi && !job.has_prior_pose;
        const int need_consistent =
            ((relocalizing_ && ever_locked_) || unconstrained_cold_start || !bbs_complete)
                ? std::max(2, required_consistent_relocks_)
                : 1;
        bool commit_lock = (need_consistent <= 1);
        if (!commit_lock) {
          if (pending_relock_.has_value()) {
            // Compare actual robot pose in map frame (NOT map->odom origin translation, which
            // cancels rotation errors at large odom offsets; Codex P1!).
            const Eigen::Isometry3d cur_base = solved_map_to_odom * job.odom_to_base;
            const Eigen::Isometry3d prev_base = (*pending_relock_) * job.odom_to_base;
            const double dxy =
                (cur_base.translation().head<2>() - prev_base.translation().head<2>()).norm();
            const double dyaw = std::abs(NormalizeAngle(
                YawFromIso(cur_base) - YawFromIso(prev_base)));
            if (dxy < 0.35 && dyaw < 10.0 * M_PI / 180.0) {
              ++consistent_relock_streak_;
            } else {
              consistent_relock_streak_ = 1;
            }
          } else {
            consistent_relock_streak_ = 1;
          }
          pending_relock_ = solved_map_to_odom;
          commit_lock = (consistent_relock_streak_ >= need_consistent);
        }

        if (commit_lock) {
          map_to_odom_ = solved_map_to_odom;
          eskf_.Initialize(job.odom_to_base);
          last_track_stamp_s_ = job.stamp_s;
          const bool was_not_ready = !localized_ || relocalizing_;
          localized_ = true;
          ever_locked_ = true;
          relocalizing_ = false;
          manual_seed_active_ = false;
          consecutive_bad_frames_ = 0;
          consistent_relock_streak_ = 0;
          last_good_track_time_ = std::chrono::steady_clock::now();
          pending_relock_.reset();
          pose_accepted_for_pub = true;
          authoritative_base = map_to_odom_ * job.odom_to_base;

          if (was_not_ready) {
            PublishReady(true);
          }
          RCLCPP_INFO(get_logger(),
                      "ICP ready: SOTA BBS+VGICP lock (submap=%df) eta=%.3f overlap=%.1f%% "
                      "plane_rmse=%.1f mm vgicp=%.1f ms bbs=%.1f ms pose=(%.2f, %.2f, z=%.2f, yaw=%.1f deg)",
                      job.submap_frames, best_res.normalized_info_gain, best_res.overlap * 100.0,
                      best_res.inlier_rmse * 1000.0, best_res.elapsed_ms, bbs_ms,
                      authoritative_base.translation().x(), authoritative_base.translation().y(),
                      authoritative_base.translation().z(),
                      YawFromIso(authoritative_base) * 180.0 / M_PI);
        }
      } else {
        if (manual_seed_active_) {
          ++manual_seed_failures_;
        }
        RecordBadFrameLocked(ambiguous_symmetry
                                 ? "distinct symmetric modes tie"
                                 : (incomplete_bbs_rejected
                                        ? "incomplete BBS search"
                                        : (!vgicp_settled ? "VGICP unconverged"
                                                          : "insufficient map info gain")));
      }
    } else if (use_eskf_fusion_) {
      // Exact Information-Matrix MAP/ESKF posterior commit:
      // Require an actual valid, settled Gauss-Newton solve with >= 15 inliers and nonzero Hessian
      // AND bounded posterior uncertainty before refreshing last_good_track_time_ (Codex P1!).
      const Eigen::Isometry3d predicted_base = map_to_odom_ * job.odom_to_base;
      const bool vgicp_valid_solve =
          best_res.gn_valid && vgicp_settled && best_res.inliers >= 15 &&
          best_res.map_hessian.diagonal().tail<3>().maxCoeff() > 1.0;
      const double eff_info_gain = vgicp_valid_solve ? best_res.normalized_info_gain : 0.0;
      eskf_out = eskf_.CommitMapSolve(
          predicted_base, best_res.pose, best_res.map_hessian,
          eff_info_gain, vgicp_.config().enforce_planar);
      if (eskf_out.uncertainty_exceeded) {
        // Genuine prolonged loss of observability / kidnapped robot -> trigger clean global relock!
        relocalizing_ = true;
        consistent_relock_streak_ = 0;
        pending_relock_.reset();
        PublishReady(false);
        RCLCPP_WARN(get_logger(),
                    "ESKF physical uncertainty exceeded (sigma_xy=%.2fm, sigma_yaw=%.1fdeg, "
                    "eta=%.2f, chi2=%.1f): triggering autonomous BBS relocalization!",
                    eskf_out.sigma_xy_m, eskf_out.sigma_yaw_rad * 180.0 / M_PI,
                    best_res.normalized_info_gain, eskf_out.mahalanobis_sq);
      } else if (eskf_out.accepted) {
        map_to_odom_ = SolvePlanarMapToOdom(best_res.pose, job.odom_to_base);
        consecutive_bad_frames_ = 0;
        last_good_track_time_ = std::chrono::steady_clock::now();
        pose_accepted_for_pub = true;
        authoritative_base = map_to_odom_ * job.odom_to_base;
      } else {
        // Transient occlusion / single outlier frame: gracefully coast on LIO prior
        // WITHOUT refreshing last_good_track_time_ so the localization watchdog remains truthful.
        authoritative_base = predicted_base;
        pose_accepted_for_pub = true;
      }
    } else {
      // Legacy heuristic tracking fallback (only if use_eskf_fusion:=false)
      const bool legacy_ok = vgicp_settled && best_res.inliers >= 20 &&
                             best_res.overlap >= min_lock_overlap_ &&
                             best_res.inlier_rmse <= max_lock_rmse_;
      if (legacy_ok) {
        const Eigen::Isometry3d solved_map_to_odom =
            SolvePlanarMapToOdom(best_res.pose, job.odom_to_base);
        const Eigen::Isometry3d prev_base = map_to_odom_ * job.odom_to_base;
        const double dxy = (best_res.pose.translation().head<2>() -
                            prev_base.translation().head<2>())
                               .norm();
        const double dyaw_deg =
            std::abs(NormalizeAngle(YawFromIso(best_res.pose) - YawFromIso(prev_base))) *
            180.0 / M_PI;
        if (dxy <= max_tracking_xy_jump_ && dyaw_deg <= max_tracking_yaw_jump_deg_) {
          map_to_odom_ = BlendPlanar(map_to_odom_, solved_map_to_odom, tracking_blend_alpha_);
          consecutive_bad_frames_ = 0;
          last_good_track_time_ = std::chrono::steady_clock::now();
          pose_accepted_for_pub = true;
          authoritative_base = map_to_odom_ * job.odom_to_base;
        } else {
          RecordBadFrameLocked("base pose jump exceeded gate");
        }
      } else {
        RecordBadFrameLocked("low overlap or high RMSE");
      }
    }

    PublishPoseAndStatus(job.stamp, authoritative_base, best_res, eskf_out, job.submap_frames,
                         used_global_bbs, bbs_complete, bbs_ms, pose_accepted_for_pub);
  }

  void PublishPoseAndStatus(const builtin_interfaces::msg::Time &stamp,
                            const Eigen::Isometry3d &authoritative_base,
                            const sentry_sota_slam::VgicpResult &res,
                            const sentry_sota_slam::MapPoseEskf::UpdateOutcome &eskf_out,
                            int submap_frames,
                            bool used_bbs, bool bbs_complete, double bbs_ms, bool publish_pose) {
    if (publish_pose && localized_ && !relocalizing_) {
      geometry_msgs::msg::PoseStamped p;
      p.header.stamp = stamp;
      p.header.frame_id = map_frame_;
      p.pose.position.x = authoritative_base.translation().x();
      p.pose.position.y = authoritative_base.translation().y();
      p.pose.position.z = authoritative_base.translation().z();
      Eigen::Quaterniond q(authoritative_base.rotation());
      q.normalize();
      p.pose.orientation.x = q.x();
      p.pose.orientation.y = q.y();
      p.pose.orientation.z = q.z();
      p.pose.orientation.w = q.w();
      pose_pub_->publish(p);
    }

    nlohmann::json j;
    j["localized"] = localized_ && !relocalizing_;
    j["relocalizing"] = relocalizing_;
    j["used_global_bbs"] = used_bbs;
    j["bbs_complete"] = bbs_complete;
    j["submap_frames"] = submap_frames;
    j["info_gain"] = res.normalized_info_gain;
    j["overlap"] = res.overlap;
    j["plane_rmse_m"] = std::isfinite(res.inlier_rmse) ? res.inlier_rmse : -1.0;
    j["dynamic_outlier_ratio"] = res.dynamic_outlier_ratio;
    j["sigma_xy_m"] = eskf_.SigmaXY();
    j["sigma_z_m"] = eskf_.SigmaZ();
    j["sigma_yaw_deg"] = eskf_.SigmaYaw() * 180.0 / M_PI;
    j["mahalanobis_sq"] = eskf_out.mahalanobis_sq;
    j["loc_trans_min"] = res.localizability.min_trans_ratio;
    j["loc_rot_min"] = res.localizability.min_rot_ratio;
    j["vgicp_ms"] = res.elapsed_ms;
    j["bbs_ms"] = bbs_ms;
    j["bad_streak"] = consecutive_bad_frames_;
    j["pose_z"] = authoritative_base.translation().z();
    j["map_ground_z"] = map_ground_z_;
    std_msgs::msg::String s;
    s.data = j.dump();
    status_pub_->publish(s);
  }

  void PublishMapToOdom() {
    if (!publish_map_to_odom_) return;
    Eigen::Isometry3d tf_iso;
    bool ready = false;
    bool watchdog_tripped = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      // Fixes H8: in prior-map mode, check localization freshness watchdog and stop
      // refreshing authoritative map->odom TF while diverged/relocalizing!
      if (!map_path_.empty() && localized_ && !relocalizing_ && localization_watchdog_s_ > 0.0) {
        const double stale_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - last_good_track_time_)
                .count();
        if (stale_s > localization_watchdog_s_) {
          relocalizing_ = true;
          pending_relock_.reset();
          consistent_relock_streak_ = 0;
          watchdog_tripped = true;
        }
      }
      ready = localized_ && !relocalizing_;
      tf_iso = map_to_odom_;
    }
    if (watchdog_tripped) {
      PublishReady(false);
      RCLCPP_WARN(get_logger(),
                  "Localization watchdog expired (> %.1f s without valid scan): ready=false!",
                  localization_watchdog_s_);
    }
    if (!ready) return;

    geometry_msgs::msg::TransformStamped ts;
    ts.header.stamp = get_clock()->now();
    ts.header.frame_id = map_frame_;
    ts.child_frame_id = odom_frame_;
    ts.transform.translation.x = tf_iso.translation().x();
    ts.transform.translation.y = tf_iso.translation().y();
    ts.transform.translation.z = tf_iso.translation().z();
    Eigen::Quaterniond q(tf_iso.rotation());
    q.normalize();
    ts.transform.rotation.x = q.x();
    ts.transform.rotation.y = q.y();
    ts.transform.rotation.z = q.z();
    ts.transform.rotation.w = q.w();
    tf_broadcaster_.sendTransform(ts);
  }

  std::string map_path_, input_topic_, map_frame_, odom_frame_, base_frame_;
  bool publish_map_to_odom_ = true, auto_start_ = true;
  double tf_publish_rate_ = 30.0, tracking_period_s_ = 0.08;
  double wall_min_z_above_ground_ = 0.12, wall_max_z_above_ground_ = 2.00;
  struct TimedScan {
    Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
    std::vector<Eigen::Vector3d> scan_base;
    double stamp_s = 0.0;
  };

  static constexpr double kGroundGridCellM = 0.50;
  double min_lock_overlap_ = 0.55, cold_start_min_overlap_ = 0.62, max_lock_rmse_ = 0.18;
  double min_info_gain_lock_ = 0.42, bayes_dominance_margin_ = 0.04;
  int submap_accum_frames_ = 5;
  double submap_window_s_ = 0.60;
  bool use_eskf_fusion_ = true;
  int divergence_frames_trigger_ = 4, required_consistent_relocks_ = 2;
  double localization_watchdog_s_ = 3.0;
  double max_recovery_jump_m_ = 6.0;
  double symmetry_margin_ = 0.04;
  double tracking_blend_alpha_ = 0.45;
  double max_tracking_xy_jump_ = 0.55, max_tracking_yaw_jump_deg_ = 15.0;
  bool use_referee_start_zone_ = false;
  double red_roi_x_ = 3.4, red_roi_y_ = 9.5;
  double blue_roi_x_ = 25.6, blue_roi_y_ = 6.45;
  double team_roi_radius_ = 5.0;
  double map_ground_z_ = 0.0;
  double last_track_stamp_s_ = 0.0;
  double last_cloud_stamp_s_ = 0.0;
  std::unordered_map<std::uint64_t, double> local_ground_z_;

  sentry_sota_slam::FastVGICP vgicp_;
  sentry_sota_slam::BbsRelocalizer bbs_;
  sentry_sota_slam::MapPoseEskf eskf_;

  std::mutex submap_mutex_;
  std::deque<TimedScan> scan_buffer_;

  std::mutex state_mutex_;
  Eigen::Isometry3d map_to_odom_ = Eigen::Isometry3d::Identity();
  bool localized_ = false, ever_locked_ = false, relocalizing_ = false;
  bool manual_seed_active_ = false, manual_seed_has_yaw_ = false;
  double manual_seed_x_ = 0.0, manual_seed_y_ = 0.0, manual_seed_yaw_ = 0.0;
  int manual_seed_failures_ = 0;
  std::string detected_team_ = "unknown";
  int consecutive_bad_frames_ = 0;
  int consistent_relock_streak_ = 0;
  std::chrono::steady_clock::time_point last_good_track_time_{std::chrono::steady_clock::now()};
  std::optional<Eigen::Isometry3d> pending_relock_;
  std::uint64_t generation_ = 0;

  std::mutex job_mutex_;
  std::condition_variable job_cv_;
  Job pending_job_;
  bool has_pending_job_ = false, worker_busy_ = false, shutdown_ = false;
  std::chrono::steady_clock::time_point last_dispatch_{};
  std::thread worker_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr referee_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SotaRelocalizerNode>());
  } catch (const std::exception &err) {
    RCLCPP_ERROR(rclcpp::get_logger("sota_relocalizer_node"), "%s", err.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
