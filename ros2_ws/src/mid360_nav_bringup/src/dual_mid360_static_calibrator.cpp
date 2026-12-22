#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace {

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRad2Deg = 180.0 / kPi;

struct ImuSummary {
  size_t count = 0;
  Eigen::Vector3d accel_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_std = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_std = Eigen::Vector3d::Zero();
  Eigen::Vector3d g_hat = Eigen::Vector3d(0.0, 0.0, 1.0);
  double roll_rad = 0.0;
  double pitch_rad = 0.0;
  double median_stamp_minus_host_ms = 0.0;
};

struct GroundPlane {
  bool valid = false;
  // Plane equation in sensor frame: normal.dot(p) + d = 0, with normal pointing UP (+g direction).
  // Height of sensor optical center (0,0,0) above the floor is +d.
  Eigen::Vector3d normal_sensor = Eigen::Vector3d::Zero();
  double height_m = 0.0;
  size_t inliers = 0;
  double rmse_m = 0.0;
  double tilt_vs_imu_deg = 0.0;
  double near_height_m = 0.0;
  double far_height_m = 0.0;
  bool has_near_far = false;
};

Eigen::Matrix3d RotFromRpy(double roll, double pitch, double yaw) {
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

// Extract URDF extrinsic XYZ (= intrinsic ZYX) roll, pitch, yaw from rotation matrix.
Eigen::Vector3d RpyFromRot(const Eigen::Matrix3d &R) {
  const double sy = std::clamp(-R(2, 0), -1.0, 1.0);
  const double pitch = std::asin(sy);
  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(std::cos(pitch)) > 1e-6) {
    roll = std::atan2(R(2, 1), R(2, 2));
    yaw = std::atan2(R(1, 0), R(0, 0));
  } else {
    roll = std::atan2(-R(1, 2), R(1, 1));
    yaw = 0.0;
  }
  return Eigen::Vector3d(roll, pitch, yaw);
}

Eigen::Matrix4d MakeTransform(const Eigen::Vector3d &t, const Eigen::Vector3d &rpy) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = RotFromRpy(rpy.x(), rpy.y(), rpy.z());
  T.block<3, 1>(0, 3) = t;
  return T;
}

double AngleBetweenDeg(const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
  const double na = a.norm();
  const double nb = b.norm();
  if (na < 1e-9 || nb < 1e-9) {
    return 0.0;
  }
  const double c = std::clamp(a.dot(b) / (na * nb), -1.0, 1.0);
  return std::acos(c) * kRad2Deg;
}

double Median(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  const size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  return values[mid];
}

Cloud::Ptr Downsample(const Cloud::Ptr &input, float leaf) {
  Cloud::Ptr out(new Cloud);
  if (!input || input->empty()) {
    return out;
  }
  pcl::VoxelGrid<Point> vg;
  vg.setInputCloud(input);
  vg.setLeafSize(leaf, leaf, leaf);
  vg.filter(*out);
  return out;
}

GroundPlane FitGroundPlaneInSensorFrame(
    const Cloud::Ptr &cloud_sensor,
    const Eigen::Vector3d &g_hat_sensor,
    double roll_imu,
    double pitch_imu) {
  GroundPlane result;
  if (!cloud_sensor || cloud_sensor->size() < 200) {
    return result;
  }

  // Level the sensor cloud with yaw=0 using its IMU gravity estimate purely for
  // selecting horizontal candidate ground points.
  const Eigen::Matrix3d R_lvl = RotFromRpy(roll_imu, pitch_imu, 0.0);

  std::vector<Eigen::Vector3d> pts_lvl;
  pts_lvl.reserve(cloud_sensor->size());
  std::vector<double> z_values;
  z_values.reserve(cloud_sensor->size());

  for (const auto &pt : cloud_sensor->points) {
    const Eigen::Vector3d p_s(pt.x, pt.y, pt.z);
    const Eigen::Vector3d p_l = R_lvl * p_s;
    const double r_xy = std::hypot(p_l.x(), p_l.y());
    if (r_xy < 0.50 || r_xy > 6.50) {
      continue;
    }
    pts_lvl.push_back(p_l);
    z_values.push_back(p_l.z());
  }
  if (pts_lvl.size() < 150) {
    return result;
  }

  // Keep points near the lower envelope (20th percentile + 18 cm) so RANSAC
  // focuses on the floor rather than tables or ceiling.
  std::vector<double> z_sorted = z_values;
  const size_t p20_idx = z_sorted.size() / 5;
  std::nth_element(z_sorted.begin(), z_sorted.begin() + p20_idx, z_sorted.end());
  const double z_cut = z_sorted[p20_idx] + 0.18;

  std::vector<Eigen::Vector3d> cand;
  cand.reserve(pts_lvl.size() / 2);
  for (const auto &p : pts_lvl) {
    if (p.z() <= z_cut) {
      cand.push_back(p);
    }
  }
  if (cand.size() < 100) {
    return result;
  }

  std::mt19937 rng(42);
  std::uniform_int_distribution<size_t> dist_idx(0, cand.size() - 1);

  size_t best_count = 0;
  Eigen::Vector3d best_n = Eigen::Vector3d::UnitZ();
  double best_d = 0.0;

  for (int iter = 0; iter < 600; ++iter) {
    const size_t i0 = dist_idx(rng);
    const size_t i1 = dist_idx(rng);
    const size_t i2 = dist_idx(rng);
    if (i0 == i1 || i1 == i2 || i0 == i2) {
      continue;
    }
    Eigen::Vector3d n = (cand[i1] - cand[i0]).cross(cand[i2] - cand[i0]);
    const double norm = n.norm();
    if (norm < 1e-6) {
      continue;
    }
    n /= norm;
    if (n.z() < 0.0) {
      n = -n;
    }
    if (n.z() < 0.92) {
      continue;
    }
    const double d = -n.dot(cand[i0]);
    size_t count = 0;
    for (const auto &p : cand) {
      if (std::abs(n.dot(p) + d) < 0.022) {
        ++count;
      }
    }
    if (count > best_count) {
      best_count = count;
      best_n = n;
      best_d = d;
    }
  }

  if (best_count < 80) {
    return result;
  }

  // SVD plane refinement on all inliers.
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> inliers;
  inliers.reserve(best_count);
  for (const auto &p : cand) {
    if (std::abs(best_n.dot(p) + best_d) < 0.025) {
      inliers.push_back(p);
      centroid += p;
    }
  }
  if (inliers.size() < 80) {
    return result;
  }
  centroid /= static_cast<double>(inliers.size());

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto &p : inliers) {
    const Eigen::Vector3d q = p - centroid;
    cov += q * q.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
  Eigen::Vector3d n_lvl = eig.eigenvectors().col(0);
  if (n_lvl.z() < 0.0) {
    n_lvl = -n_lvl;
  }
  const double d_lvl = -n_lvl.dot(centroid);

  double sq_err = 0.0;
  std::vector<double> near_z, far_z;
  for (const auto &p : inliers) {
    const double e = n_lvl.dot(p) + d_lvl;
    sq_err += e * e;
    const double r_xy = std::hypot(p.x(), p.y());
    if (r_xy < 1.5) {
      near_z.push_back(-p.z());
    } else if (r_xy > 2.0 && r_xy < 5.0) {
      far_z.push_back(-p.z());
    }
  }

  result.valid = true;
  // Convert floor normal back into native sensor frame: n_s = R_lvl^T * n_lvl.
  result.normal_sensor = (R_lvl.transpose() * n_lvl).normalized();
  result.height_m = d_lvl;  // Rotation around origin preserves signed distance from origin to plane.
  result.inliers = inliers.size();
  result.rmse_m = std::sqrt(sq_err / static_cast<double>(inliers.size()));
  result.tilt_vs_imu_deg = AngleBetweenDeg(result.normal_sensor, g_hat_sensor);
  if (near_z.size() >= 30 && far_z.size() >= 30) {
    result.near_height_m = Median(near_z);
    result.far_height_m = Median(far_z);
    result.has_near_far = true;
  }
  return result;
}

void EvaluateAlignment(
    const Cloud::Ptr &src_in_target,
    const pcl::KdTreeFLANN<Point> &target_kdtree,
    double radius_m,
    double &overlap_out,
    double &rmse_out) {
  if (!src_in_target || src_in_target->empty()) {
    overlap_out = 0.0;
    rmse_out = std::numeric_limits<double>::infinity();
    return;
  }
  const float r2_max = static_cast<float>(radius_m * radius_m);
  std::vector<int> idx(1);
  std::vector<float> sq_dist(1);
  size_t inliers = 0;
  double sum_sq = 0.0;
  for (const auto &pt : src_in_target->points) {
    if (target_kdtree.nearestKSearch(pt, 1, idx, sq_dist) > 0 && sq_dist[0] <= r2_max) {
      ++inliers;
      sum_sq += static_cast<double>(sq_dist[0]);
    }
  }
  overlap_out = static_cast<double>(inliers) / static_cast<double>(src_in_target->size());
  rmse_out = inliers > 0 ? std::sqrt(sum_sq / static_cast<double>(inliers))
                         : std::numeric_limits<double>::infinity();
}

class DualMid360StaticCalibrator : public rclcpp::Node {
 public:
  DualMid360StaticCalibrator() : Node("dual_mid360_static_calibrator") {
    primary_lidar_topic_ = declare_parameter<std::string>(
        "primary_lidar_topic", "/livox/lidar_192_168_1_182");
    secondary_lidar_topic_ = declare_parameter<std::string>(
        "secondary_lidar_topic", "/livox/lidar_192_168_1_3");
    primary_imu_topic_ = declare_parameter<std::string>(
        "primary_imu_topic", "/livox/imu_192_168_1_182");
    secondary_imu_topic_ = declare_parameter<std::string>(
        "secondary_imu_topic", "/livox/imu_192_168_1_3");

    capture_seconds_ = declare_parameter<double>("capture_seconds", 4.0);
    min_range_ = declare_parameter<double>("min_range", 0.45);
    max_range_ = declare_parameter<double>("max_range", 20.0);
    max_tag_noise_ = declare_parameter<int>("max_tag_noise_level", 1);
    voxel_leaf_ = declare_parameter<double>("voxel_leaf", 0.03);
    output_yaml_ = declare_parameter<std::string>("output_yaml", "");

    // Current configured mounts (used as GICP initial guess & before/after audit).
    p_xyz_ = declare_parameter<std::vector<double>>("primary_xyz", {0.0106, -0.2073, 0.3916});
    p_rpy_ = declare_parameter<std::vector<double>>("primary_rpy", {0.00536, 1.04879, -1.51511});
    s_xyz_ = declare_parameter<std::vector<double>>("secondary_xyz", {-0.0185, 0.1781, 0.4031});
    s_rpy_ = declare_parameter<std::vector<double>>("secondary_rpy", {0.02159, 1.02640, 1.63640});

    raw_primary_.reset(new Cloud);
    raw_secondary_.reset(new Cloud);

    auto qos = rclcpp::SensorDataQoS();
    sub_imu1_ = create_subscription<sensor_msgs::msg::Imu>(
        primary_imu_topic_, qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          OnImu(msg, imu1_acc_, imu1_gyr_, imu1_lag_ms_);
        });
    sub_imu2_ = create_subscription<sensor_msgs::msg::Imu>(
        secondary_imu_topic_, qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          OnImu(msg, imu2_acc_, imu2_gyr_, imu2_lag_ms_);
        });
    sub_pts1_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        primary_lidar_topic_, qos,
        [this](const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
          OnCloud(msg, raw_primary_, scan1_lag_ms_, scan1_count_, scan1_stamps_ns_);
        });
    sub_pts2_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        secondary_lidar_topic_, qos,
        [this](const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
          OnCloud(msg, raw_secondary_, scan2_lag_ms_, scan2_count_, scan2_stamps_ns_);
        });

    RCLCPP_INFO(
        get_logger(),
        "Capturing stationary dual MID-360 IMU + point clouds for %.1f s (keep robot completely still)...",
        capture_seconds_);
  }

  double capture_seconds() const { return capture_seconds_; }

  bool RunCalibration() {
    if (imu1_acc_.size() < 50 || imu2_acc_.size() < 50) {
      RCLCPP_ERROR(
          get_logger(),
          "Insufficient IMU data: primary=%zu, secondary=%zu (need >= 50 each).",
          imu1_acc_.size(), imu2_acc_.size());
      return false;
    }
    if (raw_primary_->size() < 2000 || raw_secondary_->size() < 2000) {
      RCLCPP_ERROR(
          get_logger(),
          "Insufficient point clouds: primary=%zu, secondary=%zu.",
          raw_primary_->size(), raw_secondary_->size());
      return false;
    }

    const ImuSummary imu1 = SummarizeImu(imu1_acc_, imu1_gyr_, imu1_lag_ms_);
    const ImuSummary imu2 = SummarizeImu(imu2_acc_, imu2_gyr_, imu2_lag_ms_);

    if (imu1.gyro_std.norm() > 0.03 || imu2.gyro_std.norm() > 0.03) {
      RCLCPP_ERROR(
          get_logger(),
          "Robot was moving during capture (gyro std: p=%.4f, s=%.4f rad/s)! Aborting.",
          imu1.gyro_std.norm(), imu2.gyro_std.norm());
      return false;
    }

    // 1. Clock sync audit
    double nearest_phase_ms = 0.0;
    if (!scan1_stamps_ns_.empty() && !scan2_stamps_ns_.empty()) {
      std::vector<double> phases;
      for (int64_t t1 : scan1_stamps_ns_) {
        double best = 1e9;
        for (int64_t t2 : scan2_stamps_ns_) {
          const double d = static_cast<double>(t1 - t2) * 1e-6;
          if (std::abs(d) < std::abs(best)) {
            best = d;
          }
        }
        phases.push_back(best);
      }
      nearest_phase_ms = Median(phases);
    }

    // 2. Downsample & fit independent ground planes
    auto cloud1 = Downsample(raw_primary_, static_cast<float>(voxel_leaf_));
    auto cloud2 = Downsample(raw_secondary_, static_cast<float>(voxel_leaf_));
    const GroundPlane gp1 =
        FitGroundPlaneInSensorFrame(cloud1, imu1.g_hat, imu1.roll_rad, imu1.pitch_rad);
    const GroundPlane gp2 =
        FitGroundPlaneInSensorFrame(cloud2, imu2.g_hat, imu2.roll_rad, imu2.pitch_rad);

    // 3. Configured transforms & initial guess T_{L1, L2}
    const Eigen::Vector3d p_xyz_cfg(p_xyz_[0], p_xyz_[1], p_xyz_[2]);
    const Eigen::Vector3d p_rpy_cfg(p_rpy_[0], p_rpy_[1], p_rpy_[2]);
    const Eigen::Vector3d s_xyz_cfg(s_xyz_[0], s_xyz_[1], s_xyz_[2]);
    const Eigen::Vector3d s_rpy_cfg(s_rpy_[0], s_rpy_[1], s_rpy_[2]);

    const Eigen::Matrix4d T_base_L1_cfg = MakeTransform(p_xyz_cfg, p_rpy_cfg);
    const Eigen::Matrix4d T_base_L2_cfg = MakeTransform(s_xyz_cfg, s_rpy_cfg);
    const Eigen::Matrix4d T_L1_L2_cfg = T_base_L1_cfg.inverse() * T_base_L2_cfg;

    // Build a gravity-leveled initial guess using fresh IMU/floor tilt + old relative yaw & XY.
    const Eigen::Vector3d n1_up = gp1.valid ? gp1.normal_sensor : imu1.g_hat;
    const Eigen::Vector3d n2_up = gp2.valid ? gp2.normal_sensor : imu2.g_hat;
    const double p1_pitch = std::asin(std::clamp(-n1_up.x(), -1.0, 1.0));
    const double p1_roll = std::atan2(n1_up.y(), n1_up.z());
    const double p2_pitch = std::asin(std::clamp(-n2_up.x(), -1.0, 1.0));
    const double p2_roll = std::atan2(n2_up.y(), n2_up.z());

    const Eigen::Matrix4d T_lvl_L1_fresh = MakeTransform(
        Eigen::Vector3d(p_xyz_cfg.x(), p_xyz_cfg.y(), gp1.valid ? gp1.height_m : p_xyz_cfg.z()),
        Eigen::Vector3d(p1_roll, p1_pitch, p_rpy_cfg.z()));
    const Eigen::Matrix4d T_lvl_L2_fresh = MakeTransform(
        Eigen::Vector3d(s_xyz_cfg.x(), s_xyz_cfg.y(), gp2.valid ? gp2.height_m : s_xyz_cfg.z()),
        Eigen::Vector3d(p2_roll, p2_pitch, s_rpy_cfg.z()));
    const Eigen::Matrix4d T_L1_L2_fresh_seed = T_lvl_L1_fresh.inverse() * T_lvl_L2_fresh;

    // 4. Evaluate BEFORE alignment
    pcl::KdTreeFLANN<Point> kdtree1;
    kdtree1.setInputCloud(cloud1);

    Cloud::Ptr cloud2_before(new Cloud);
    pcl::transformPointCloud(*cloud2, *cloud2_before, T_L1_L2_cfg.cast<float>());
    double ov5_before = 0.0, rmse5_before = 0.0, ov10_before = 0.0, rmse10_before = 0.0;
    EvaluateAlignment(cloud2_before, kdtree1, 0.05, ov5_before, rmse5_before);
    EvaluateAlignment(cloud2_before, kdtree1, 0.10, ov10_before, rmse10_before);

    // 5. Multi-seed 2-stage GICP (coarse -> fine) registering Secondary into Primary frame!
    auto cloud1_coarse = Downsample(cloud1, 0.05f);
    auto cloud2_coarse = Downsample(cloud2, 0.05f);

    std::vector<Eigen::Matrix4d> seeds = {T_L1_L2_fresh_seed, T_L1_L2_cfg};
    // Also test +/- 10 deg yaw perturbations around fresh seed in case yaw drifted.
    for (double dyaw_deg : {-10.0, 10.0}) {
      Eigen::Matrix4d T_alt = T_lvl_L2_fresh;
      T_alt.block<3, 3>(0, 0) =
          RotFromRpy(p2_roll, p2_pitch, s_rpy_cfg.z() + dyaw_deg / kRad2Deg);
      seeds.push_back(T_lvl_L1_fresh.inverse() * T_alt);
    }

    Eigen::Matrix4d best_T = T_L1_L2_fresh_seed;
    double best_score = -1.0;

    for (const auto &seed : seeds) {
      pcl::GeneralizedIterativeClosestPoint<Point, Point> gicp_coarse;
      gicp_coarse.setInputSource(cloud2_coarse);
      gicp_coarse.setInputTarget(cloud1_coarse);
      gicp_coarse.setMaxCorrespondenceDistance(0.40);
      gicp_coarse.setMaximumIterations(40);
      gicp_coarse.setTransformationEpsilon(1e-6);
      gicp_coarse.setEuclideanFitnessEpsilon(1e-6);
      Cloud aligned_c;
      gicp_coarse.align(aligned_c, seed.cast<float>());
      if (!gicp_coarse.hasConverged()) {
        continue;
      }

      pcl::GeneralizedIterativeClosestPoint<Point, Point> gicp_fine;
      gicp_fine.setInputSource(cloud2);
      gicp_fine.setInputTarget(cloud1);
      gicp_fine.setMaxCorrespondenceDistance(0.12);
      gicp_fine.setMaximumIterations(80);
      gicp_fine.setTransformationEpsilon(1e-7);
      gicp_fine.setEuclideanFitnessEpsilon(1e-7);
      Cloud::Ptr aligned_f(new Cloud);
      gicp_fine.align(*aligned_f, gicp_coarse.getFinalTransformation());
      if (!gicp_fine.hasConverged()) {
        continue;
      }

      double ov5 = 0.0, rmse5 = 0.0;
      EvaluateAlignment(aligned_f, kdtree1, 0.05, ov5, rmse5);
      const double score = ov5 / std::max(rmse5, 0.005);
      if (score > best_score) {
        best_score = score;
        best_T = gicp_fine.getFinalTransformation().cast<double>();
      }
    }

    // Evaluate AFTER alignment
    Cloud::Ptr cloud2_after(new Cloud);
    pcl::transformPointCloud(*cloud2, *cloud2_after, best_T.cast<float>());
    double ov5_after = 0.0, rmse5_after = 0.0, ov10_after = 0.0, rmse10_after = 0.0;
    EvaluateAlignment(cloud2_after, kdtree1, 0.05, ov5_after, rmse5_after);
    EvaluateAlignment(cloud2_after, kdtree1, 0.10, ov10_after, rmse10_after);

    const Eigen::Matrix3d R_12_cfg = T_L1_L2_cfg.block<3, 3>(0, 0);
    const Eigen::Matrix3d R_12_cal = best_T.block<3, 3>(0, 0);
    const Eigen::Vector3d t_12_cal = best_T.block<3, 1>(0, 3);
    const Eigen::Vector3d rpy_12_cal = RpyFromRot(R_12_cal);

    // Cross-checks in L1 frame
    const double imu_consistency_before = AngleBetweenDeg(imu1.g_hat, R_12_cfg * imu2.g_hat);
    const double imu_consistency_after = AngleBetweenDeg(imu1.g_hat, R_12_cal * imu2.g_hat);

    double floor_ang_before = 0.0, floor_ang_after = 0.0;
    double floor_step_before_m = 0.0, floor_step_after_m = 0.0;
    if (gp1.valid && gp2.valid) {
      // Plane in L2: n2·p2 + h2 = 0. With p1 = R_12 * p2 + t_12 => p2 = R_12^T * (p1 - t_12):
      // (R_12 * n2)·p1 + (h2 - (R_12 * n2)·t_12) = 0
      const Eigen::Vector3d n2_in_1_before = R_12_cfg * gp2.normal_sensor;
      const double h2_in_1_before = gp2.height_m - n2_in_1_before.dot(T_L1_L2_cfg.block<3, 1>(0, 3));
      floor_ang_before = AngleBetweenDeg(gp1.normal_sensor, n2_in_1_before);
      floor_step_before_m = h2_in_1_before - gp1.height_m;

      const Eigen::Vector3d n2_in_1_after = R_12_cal * gp2.normal_sensor;
      const double h2_in_1_after = gp2.height_m - n2_in_1_after.dot(t_12_cal);
      floor_ang_after = AngleBetweenDeg(gp1.normal_sensor, n2_in_1_after);
      floor_step_after_m = h2_in_1_after - gp1.height_m;
    }

    // Express calibrated L1 & L2 in base_link using Floor-Plane-leveled Primary (keeps yaw_1 = p_rpy_cfg.z)
    // and ALSO compute IMU-leveled Primary for side-by-side comparison.
    const double z1_cal = gp1.valid ? gp1.height_m : p_xyz_cfg.z();
    const Eigen::Matrix4d T_base_L1_cal = MakeTransform(
        Eigen::Vector3d(p_xyz_cfg.x(), p_xyz_cfg.y(), z1_cal),
        Eigen::Vector3d(p1_roll, p1_pitch, p_rpy_cfg.z()));
    const Eigen::Matrix4d T_base_L2_cal = T_base_L1_cal * best_T;
    const Eigen::Vector3d s_xyz_cal = T_base_L2_cal.block<3, 1>(0, 3);
    const Eigen::Vector3d s_rpy_cal = RpyFromRot(T_base_L2_cal.block<3, 3>(0, 0));

    // Inter-LiDAR baseline vector in leveled base_link frame
    const Eigen::Vector3d baseline_base = s_xyz_cal - Eigen::Vector3d(p_xyz_cfg.x(), p_xyz_cfg.y(), z1_cal);

    // Print comprehensive report
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "\n======================================================================\n";
    std::cout << "  DUAL MID-360 STATIC CALIBRATION REPORT (IMU + Ground Plane + GICP)\n";
    std::cout << "======================================================================\n";
    std::cout << "Captured: primary=" << imu1.count << " IMU / " << scan1_count_
              << " scans (" << cloud1->size() << " voxels), secondary=" << imu2.count
              << " IMU / " << scan2_count_ << " scans (" << cloud2->size() << " voxels)\n";

    std::cout << "\n[1] Clock & Sync Diagnostics (C++ zero-lag):\n";
    std::cout << std::setprecision(2)
              << "  Primary   IMU stamp-host: " << imu1.median_stamp_minus_host_ms
              << " ms | scan stamp-host: " << Median(scan1_lag_ms_) << " ms\n"
              << "  Secondary IMU stamp-host: " << imu2.median_stamp_minus_host_ms
              << " ms | scan stamp-host: " << Median(scan2_lag_ms_) << " ms\n"
              << "  Inter-LiDAR IMU clock delta (primary - secondary): "
              << (imu1.median_stamp_minus_host_ms - imu2.median_stamp_minus_host_ms)
              << " ms | nearest scan phase: " << nearest_phase_ms << " ms\n";

    std::cout << "\n[2] Independent Tilt (IMU Gravity vs 3D LiDAR Floor Plane) & Height:\n";
    std::cout << std::setprecision(5)
              << "  Primary (.182):\n"
              << "    IMU gravity  : roll=" << imu1.roll_rad << " rad (" << std::setprecision(2)
              << imu1.roll_rad * kRad2Deg << " deg), pitch=" << std::setprecision(5)
              << imu1.pitch_rad << " rad (" << std::setprecision(2) << imu1.pitch_rad * kRad2Deg
              << " deg) | |g|=" << std::setprecision(4) << imu1.accel_mean.norm()
              << " | gyro_bias=(" << imu1.gyro_mean.x() << ", " << imu1.gyro_mean.y() << ", "
              << imu1.gyro_mean.z() << ") rad/s\n";
    if (gp1.valid) {
      std::cout << std::setprecision(5)
                << "    Floor plane  : roll=" << p1_roll << " rad (" << std::setprecision(2)
                << p1_roll * kRad2Deg << " deg), pitch=" << std::setprecision(5) << p1_pitch
                << " rad (" << std::setprecision(2) << p1_pitch * kRad2Deg << " deg) | height z1="
                << std::setprecision(4) << gp1.height_m << " m (inliers=" << gp1.inliers
                << ", RMSE=" << std::setprecision(1) << gp1.rmse_m * 1000.0
                << " mm, IMU-vs-floor=" << std::setprecision(2) << gp1.tilt_vs_imu_deg << " deg)\n";
      if (gp1.has_near_far) {
        std::cout << std::setprecision(4)
                  << "    Floor z check: near(<1.5m)=" << gp1.near_height_m
                  << " m vs far(2-5m)=" << gp1.far_height_m << " m (diff="
                  << (gp1.near_height_m - gp1.far_height_m) * 1000.0 << " mm)\n";
      }
    }
    std::cout << std::setprecision(5)
              << "  Secondary (.3):\n"
              << "    IMU gravity  : roll=" << imu2.roll_rad << " rad (" << std::setprecision(2)
              << imu2.roll_rad * kRad2Deg << " deg), pitch=" << std::setprecision(5)
              << imu2.pitch_rad << " rad (" << std::setprecision(2) << imu2.pitch_rad * kRad2Deg
              << " deg) | |g|=" << std::setprecision(4) << imu2.accel_mean.norm()
              << " | gyro_bias=(" << imu2.gyro_mean.x() << ", " << imu2.gyro_mean.y() << ", "
              << imu2.gyro_mean.z() << ") rad/s\n";
    if (gp2.valid) {
      std::cout << std::setprecision(5)
                << "    Floor plane  : roll=" << p2_roll << " rad (" << std::setprecision(2)
                << p2_roll * kRad2Deg << " deg), pitch=" << std::setprecision(5) << p2_pitch
                << " rad (" << std::setprecision(2) << p2_pitch * kRad2Deg << " deg) | height z2="
                << std::setprecision(4) << gp2.height_m << " m (inliers=" << gp2.inliers
                << ", RMSE=" << std::setprecision(1) << gp2.rmse_m * 1000.0
                << " mm, IMU-vs-floor=" << std::setprecision(2) << gp2.tilt_vs_imu_deg << " deg)\n";
    }

    std::cout << "\n[3] Inter-LiDAR 6-DoF Alignment (BEFORE vs AFTER GICP):\n";
    std::cout << std::setprecision(1)
              << "  Overlap @0.05m : " << ov5_before * 100.0 << "% (RMSE " << rmse5_before * 1000.0
              << " mm)  -->  " << ov5_after * 100.0 << "% (RMSE " << rmse5_after * 1000.0 << " mm)\n"
              << "  Overlap @0.10m : " << ov10_before * 100.0 << "% (RMSE " << rmse10_before * 1000.0
              << " mm)  -->  " << ov10_after * 100.0 << "% (RMSE " << rmse10_after * 1000.0 << " mm)\n"
              << std::setprecision(3)
              << "  Inter-IMU g err: " << imu_consistency_before << " deg  -->  "
              << imu_consistency_after << " deg\n";
    if (gp1.valid && gp2.valid) {
      std::cout << std::setprecision(3)
                << "  Floor angle err: " << floor_ang_before << " deg  -->  " << floor_ang_after
                << " deg\n"
                << std::setprecision(1)
                << "  Floor Z step   : " << floor_step_before_m * 1000.0 << " mm  -->  "
                << floor_step_after_m * 1000.0 << " mm\n";
    }

    std::cout << "\n[4] Calibrated Relative Transform T_{L1 -> L2} (sensor frames):\n";
    std::cout << std::setprecision(5)
              << "  t_L1_L2 = [" << t_12_cal.x() << ", " << t_12_cal.y() << ", " << t_12_cal.z()
              << "] m (|t|=" << t_12_cal.norm() << " m)\n"
              << "  rpy_L1_L2 = [" << rpy_12_cal.x() << ", " << rpy_12_cal.y() << ", "
              << rpy_12_cal.z() << "] rad\n"
              << "  Baseline in leveled base_link = [" << baseline_base.x() << ", "
              << baseline_base.y() << ", " << baseline_base.z()
              << "] m (|baseline|=" << baseline_base.norm() << " m)\n";

    std::cout << "\n[5] Calibrated Mounts in base_link (preserving current primary x, y, yaw):\n";
    std::cout << std::setprecision(5)
              << "  Primary   xyz = [" << p_xyz_cfg.x() << ", " << p_xyz_cfg.y() << ", " << z1_cal
              << "] | rpy = [" << p1_roll << ", " << p1_pitch << ", " << p_rpy_cfg.z() << "]\n"
              << "  Secondary xyz = [" << s_xyz_cal.x() << ", " << s_xyz_cal.y() << ", "
              << s_xyz_cal.z() << "] | rpy = [" << s_rpy_cal.x() << ", " << s_rpy_cal.y() << ", "
              << s_rpy_cal.z() << "]\n";
    std::cout << "  (Note: x1, y1, yaw1 relative to true 4-swerve rotation center require Stage 2\n"
              << "   kinematic spin+straight calibration via calibrate_base_extrinsics.py!)\n";
    std::cout << "======================================================================\n"
              << std::flush;

    if (!output_yaml_.empty()) {
      std::ofstream out(output_yaml_);
      if (!out.is_open()) {
        RCLCPP_ERROR(get_logger(), "Failed to open output_yaml: %s", output_yaml_.c_str());
        return false;
      }
      out << std::fixed << std::setprecision(5);
      out << "# Generated by dual_mid360_static_calibrator (IMU + Ground Plane + GICP)\n";
      out << "primary_in_base:\n";
      out << "  xyz: [" << p_xyz_cfg.x() << ", " << p_xyz_cfg.y() << ", " << z1_cal << "]\n";
      out << "  rpy: [" << p1_roll << ", " << p1_pitch << ", " << p_rpy_cfg.z() << "]\n";
      out << "  imu_rpy: [" << imu1.roll_rad << ", " << imu1.pitch_rad << ", " << p_rpy_cfg.z() << "]\n";
      out << "secondary_in_base:\n";
      out << "  xyz: [" << s_xyz_cal.x() << ", " << s_xyz_cal.y() << ", " << s_xyz_cal.z() << "]\n";
      out << "  rpy: [" << s_rpy_cal.x() << ", " << s_rpy_cal.y() << ", " << s_rpy_cal.z() << "]\n";
      out << "secondary_in_primary:\n";
      out << "  xyz: [" << t_12_cal.x() << ", " << t_12_cal.y() << ", " << t_12_cal.z() << "]\n";
      out << "  rpy: [" << rpy_12_cal.x() << ", " << rpy_12_cal.y() << ", " << rpy_12_cal.z() << "]\n";
      out << "metrics:\n";
      out << "  overlap_5cm: " << ov5_after << "\n";
      out << "  rmse_5cm_m: " << rmse5_after << "\n";
      out << "  floor_angle_err_deg: " << floor_ang_after << "\n";
      out << "  floor_step_m: " << floor_step_after_m << "\n";
      out << "  inter_imu_g_err_deg: " << imu_consistency_after << "\n";
      out.close();
      RCLCPP_INFO(get_logger(), "Wrote static calibration result to %s", output_yaml_.c_str());
    }
    return true;
  }

 private:
  void OnImu(
      const sensor_msgs::msg::Imu::SharedPtr &msg,
      std::vector<Eigen::Vector3d> &acc_buf,
      std::vector<Eigen::Vector3d> &gyr_buf,
      std::vector<double> &lag_buf) {
    const int64_t host_ns = now().nanoseconds();
    const int64_t msg_ns =
        static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
        static_cast<int64_t>(msg->header.stamp.nanosec);
    lag_buf.push_back(static_cast<double>(msg_ns - host_ns) * 1e-6);
    acc_buf.emplace_back(
        msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    gyr_buf.emplace_back(
        msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  }

  void OnCloud(
      const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg,
      Cloud::Ptr &cloud,
      std::vector<double> &lag_buf,
      size_t &scan_count,
      std::vector<int64_t> &stamps_ns) {
    const int64_t host_ns = now().nanoseconds();
    const int64_t msg_ns =
        static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
        static_cast<int64_t>(msg->header.stamp.nanosec);
    lag_buf.push_back(static_cast<double>(msg_ns - host_ns) * 1e-6);
    stamps_ns.push_back(msg_ns);
    ++scan_count;

    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;
    cloud->points.reserve(cloud->points.size() + msg->points.size());
    for (const auto &pt : msg->points) {
      const int ret = (pt.tag >> 4) & 0x03;
      const int sp_noise = (pt.tag >> 2) & 0x03;
      const int in_noise = pt.tag & 0x03;
      if (ret > 1 || sp_noise > max_tag_noise_ || in_noise > max_tag_noise_) {
        continue;
      }
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      const double r2 =
          static_cast<double>(pt.x) * pt.x +
          static_cast<double>(pt.y) * pt.y +
          static_cast<double>(pt.z) * pt.z;
      if (r2 < min_r2 || r2 > max_r2) {
        continue;
      }
      cloud->points.emplace_back(pt.x, pt.y, pt.z);
    }
    cloud->width = static_cast<uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = true;
  }

  static ImuSummary SummarizeImu(
      const std::vector<Eigen::Vector3d> &acc,
      const std::vector<Eigen::Vector3d> &gyr,
      const std::vector<double> &lags_ms) {
    ImuSummary s;
    s.count = acc.size();
    for (size_t i = 0; i < acc.size(); ++i) {
      s.accel_mean += acc[i];
      s.gyro_mean += gyr[i];
    }
    s.accel_mean /= static_cast<double>(acc.size());
    s.gyro_mean /= static_cast<double>(gyr.size());

    Eigen::Vector3d a_var = Eigen::Vector3d::Zero();
    Eigen::Vector3d g_var = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < acc.size(); ++i) {
      a_var += (acc[i] - s.accel_mean).cwiseAbs2();
      g_var += (gyr[i] - s.gyro_mean).cwiseAbs2();
    }
    s.accel_std = (a_var / static_cast<double>(acc.size())).cwiseSqrt();
    s.gyro_std = (g_var / static_cast<double>(gyr.size())).cwiseSqrt();

    s.g_hat = s.accel_mean.normalized();
    s.pitch_rad = std::asin(std::clamp(-s.g_hat.x(), -1.0, 1.0));
    s.roll_rad = std::atan2(s.g_hat.y(), s.g_hat.z());
    s.median_stamp_minus_host_ms = Median(lags_ms);
    return s;
  }

  std::string primary_lidar_topic_;
  std::string secondary_lidar_topic_;
  std::string primary_imu_topic_;
  std::string secondary_imu_topic_;
  double capture_seconds_ = 4.0;
  double min_range_ = 0.45;
  double max_range_ = 20.0;
  int max_tag_noise_ = 1;
  double voxel_leaf_ = 0.03;
  std::string output_yaml_;

  std::vector<double> p_xyz_, p_rpy_, s_xyz_, s_rpy_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu1_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu2_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pts1_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pts2_;

  std::vector<Eigen::Vector3d> imu1_acc_, imu1_gyr_;
  std::vector<Eigen::Vector3d> imu2_acc_, imu2_gyr_;
  std::vector<double> imu1_lag_ms_, imu2_lag_ms_;
  std::vector<double> scan1_lag_ms_, scan2_lag_ms_;
  std::vector<int64_t> scan1_stamps_ns_, scan2_stamps_ns_;
  size_t scan1_count_ = 0;
  size_t scan2_count_ = 0;
  Cloud::Ptr raw_primary_;
  Cloud::Ptr raw_secondary_;
};

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DualMid360StaticCalibrator>();
  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(node->capture_seconds()));
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  const bool ok = node->RunCalibration();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
