#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace sentry_sota_slam {

/**
 * @brief Exact SO(3) logarithm map returning rotation vector omega in R^3 such that Exp(omega) = R.
 */
inline Eigen::Vector3d LogSO3(const Eigen::Matrix3d &R) {
  const double cos_theta = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
  const double theta = std::acos(cos_theta);
  const Eigen::Vector3d v(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  if (theta < 1e-6) {
    return 0.5 * v;
  }
  const double sin_theta = std::sin(theta);
  if (std::abs(sin_theta) < 1e-6) {
    // Near pi: extract unit axis from diagonal of (R + I) / 2.
    Eigen::Vector3d axis(
        std::sqrt(std::max(0.0, 0.5 * (R(0, 0) + 1.0))),
        std::sqrt(std::max(0.0, 0.5 * (R(1, 1) + 1.0))),
        std::sqrt(std::max(0.0, 0.5 * (R(2, 2) + 1.0))));
    if (R(2, 1) - R(1, 2) < 0.0) axis.x() = -axis.x();
    if (R(0, 2) - R(2, 0) < 0.0) axis.y() = -axis.y();
    if (R(1, 0) - R(0, 1) < 0.0) axis.z() = -axis.z();
    const double n = axis.norm();
    if (n > 1e-9) {
      return (theta / n) * axis;
    }
    return Eigen::Vector3d::Zero();
  }
  return (0.5 * theta / sin_theta) * v;
}

/**
 * @brief Left-perturbation SE(3) pose prior factor in map frame:
 *   delta_xi = [delta_omega_x, delta_omega_y, delta_omega_z, delta_tx, delta_ty, delta_tz]^T
 *   such that T_updated = Exp(delta_xi) * T_current.
 */
struct PosePriorFactor {
  bool enabled = false;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
};

/**
 * @brief SuperLoc (ICRA 2025) / X-ICP (T-RO 2024) directional localizability metrics.
 * Evaluates translational (m^-2) and rotational (rad^-2) observability independently
 * so rad and meters are never mixed in one eigendecomposition.
 */
struct LocalizabilityReport {
  Eigen::Vector3d trans_eigvals = Eigen::Vector3d::Zero();  // Ascending: l0 <= l1 <= l2
  Eigen::Vector3d rot_eigvals = Eigen::Vector3d::Zero();    // Ascending: l0 <= l1 <= l2
  Eigen::Vector3d trans_weights = Eigen::Vector3d::Ones();  // Smooth C^inf observability in [0, 1]
  Eigen::Vector3d rot_weights = Eigen::Vector3d::Ones();
  double min_trans_ratio = 0.0;
  double min_rot_ratio = 0.0;
};

/**
 * @brief Applies smooth C^inf SuperLoc / X-ICP directional localizability projection to
 * the 6x6 map Hessian H and gradient b, preserving strict symmetry and positive semi-definiteness:
 *   H_eff = P * H * P,   b_eff = P * b
 * where P = diag(P_rot, P_trans) attenuates degenerate directions (e.g., Z on vertical-wall maps,
 * longitudinal X in featureless corridors) smoothly toward zero so the odometry/IMU prior
 * seamlessly governs unobservable DoFs without hard eigenvalue thresholds or hacks!
 */
inline LocalizabilityReport ApplySuperLocProjection(
    Eigen::Matrix<double, 6, 6> &H,
    Eigen::Matrix<double, 6, 1> &b,
    double rel_degeneracy_ratio = 0.04,
    double min_trans_info = 40.0,
    double min_rot_info = 40.0) {
  LocalizabilityReport rep;

  auto build_block_proj = [](const Eigen::Matrix3d &H_blk,
                             double rel_ratio,
                             double min_abs_info,
                             Eigen::Vector3d &out_eigs,
                             Eigen::Vector3d &out_weights,
                             double &out_min_ratio) -> Eigen::Matrix3d {
    const Eigen::Matrix3d sym = 0.5 * (H_blk + H_blk.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(sym);
    if (solver.info() != Eigen::Success) {
      out_eigs.setZero();
      out_weights.setOnes();
      out_min_ratio = 0.0;
      return Eigen::Matrix3d::Identity();
    }
    const Eigen::Vector3d ev = solver.eigenvalues().cwiseMax(0.0);
    const Eigen::Matrix3d &V = solver.eigenvectors();
    out_eigs = ev;
    const double l_max = std::max(ev[2], 1e-9);
    out_min_ratio = ev[0] / l_max;
    // Scale-free degeneracy knee: both relative (fraction of dominant curvature)
    // and physical floor (minimum Fisher information from real planar surfaces).
    const double knee = std::max(rel_ratio * l_max, min_abs_info);
    const double knee2 = knee * knee;
    Eigen::Vector3d sqrt_s;
    for (int i = 0; i < 3; ++i) {
      const double l2 = ev[i] * ev[i];
      const double s = l2 / (l2 + knee2);
      out_weights[i] = s;
      sqrt_s[i] = std::sqrt(s);
    }
    return V * sqrt_s.asDiagonal() * V.transpose();
  };

  const Eigen::Matrix3d P_r = build_block_proj(
      H.topLeftCorner<3, 3>(), rel_degeneracy_ratio, min_rot_info,
      rep.rot_eigvals, rep.rot_weights, rep.min_rot_ratio);
  const Eigen::Matrix3d P_t = build_block_proj(
      H.bottomRightCorner<3, 3>(), rel_degeneracy_ratio, min_trans_info,
      rep.trans_eigvals, rep.trans_weights, rep.min_trans_ratio);

  Eigen::Matrix<double, 6, 6> P = Eigen::Matrix<double, 6, 6>::Zero();
  P.topLeftCorner<3, 3>() = P_r;
  P.bottomRightCorner<3, 3>() = P_t;

  H = P * H * P;
  H = 0.5 * (H + H.transpose());
  // Scale b by P^2 = V * diag(s) * V^T to match H = P * H * P (fixes Claude P2-2 & Codex P2!).
  b = P * (P * b);
  return rep;
}

/**
 * @brief Principled SE(3) Information-Matrix ESKF for continuous map->odom fusion.
 *
 * Replaces heuristic alpha-blending (BlendPlanar) and hard overlap/RMSE divergence cliffs:
 * - Predicts covariance growth from real FAST-LIO / Point-LIO relative motion (drift per m & rad).
 * - Supplies an exact MAP prior factor (T_prior, Sigma_prior^-1) directly into FastVGICP.
 * - Updates posterior covariance via exact information addition: Sigma = (H_map_eff + Sigma_prior^-1)^-1.
 * - Evaluates dimensionless Mahalanobis innovation chi^2_6 and physical pose uncertainty sigma_xy.
 */
struct MapEskfConfig {
  // Odometry drift rates (physically derived from LIO accuracy: ~1.5 cm/m, ~0.8 deg/rad)
  double odom_xy_drift_per_m = 0.02;        // m std per m traveled
  double odom_z_drift_per_m = 0.006;        // m std per m traveled (IMU gravity-anchored LIO)
  double odom_yaw_drift_per_rad = 0.015;    // rad std per rad rotated
  double odom_rp_drift_per_rad = 0.005;     // rad std per rad rotated (gravity-anchored)
  // Tiny stationary diffusion per second so filter stays responsive to real map corrections
  // (Z is gravity/floor-anchored in LIO, so zero stationary Z diffusion!)
  double stationary_xy_std_per_sqrt_s = 0.008;
  double stationary_z_std_per_sqrt_s = 0.0;
  double stationary_yaw_std_per_sqrt_s = 0.006;
  double stationary_rp_std_per_sqrt_s = 0.0;
  // Physical bounds preventing covariance collapse (overconfidence) or unobservable Z blow-up
  double min_xy_std = 0.012;                // 12 mm floor (LiDAR sensor precision)
  double min_z_std = 0.008;                 // 8 mm floor
  double max_z_std = 0.08;                  // 8 cm ceiling (LIO gravity + floor bound)
  double min_yaw_std = 0.006;               // 0.35 deg floor
  double min_rp_std = 0.004;                // 0.23 deg floor
  // Physical uncertainty threshold triggering autonomous global relocalization (NOT an overlap cliff!)
  double max_uncertainty_xy_m = 0.45;
  double max_uncertainty_yaw_rad = 0.35;    // ~20 deg
  // Information scaling converting raw VGICP point-summed Hessian into calibrated physical covariance
  // (accounts for spatial correlation of nearby LiDAR points on the same wall).
  double map_info_scale = 0.15;
  // Chi-squared (6-DoF) outlier rejection gate (p = 0.001 -> ~22.5; generous 36.0 for real dynamics)
  double mahalanobis_sq_gate = 36.0;
  // Information-gain floor below which scan matches the null outlier model (kidnapped / blind)
  double null_info_gain_floor = 0.18;
};

class MapPoseEskf {
 public:
  explicit MapPoseEskf(const MapEskfConfig &cfg = MapEskfConfig()) : cfg_(cfg) {
    Reset();
  }

  void SetConfig(const MapEskfConfig &cfg) { cfg_ = cfg; }
  const MapEskfConfig &config() const { return cfg_; }
  bool IsInitialized() const { return initialized_; }

  void Reset() {
    initialized_ = false;
    has_prev_odom_ = false;
    cov_ = Eigen::Matrix<double, 6, 6>::Identity();
    cov_.diagonal() << 0.04, 0.04, 0.09, 0.25, 0.25, 0.04;
  }

  void Initialize(const Eigen::Isometry3d &odom_to_base,
                  double init_xy_std = 0.04,
                  double init_z_std = 0.02,
                  double init_yaw_std = 0.025) {
    initialized_ = true;
    prev_odom_to_base_ = odom_to_base;
    has_prev_odom_ = true;
    cov_.setZero();
    cov_(0, 0) = cfg_.min_rp_std * cfg_.min_rp_std;
    cov_(1, 1) = cfg_.min_rp_std * cfg_.min_rp_std;
    cov_(2, 2) = init_yaw_std * init_yaw_std;
    cov_(3, 3) = init_xy_std * init_xy_std;
    cov_(4, 4) = init_xy_std * init_xy_std;
    cov_(5, 5) = init_z_std * init_z_std;
  }

  /**
   * @brief Propagate pose uncertainty forward using real LIO odometry increment and elapsed dt.
   */
  void Predict(const Eigen::Isometry3d &odom_to_base, double dt_s) {
    if (!initialized_) return;
    double dist = 0.0;
    double d_ang = 0.0;
    if (has_prev_odom_) {
      const Eigen::Isometry3d delta = prev_odom_to_base_.inverse() * odom_to_base;
      dist = delta.translation().norm();
      d_ang = LogSO3(delta.rotation()).norm();
    }
    prev_odom_to_base_ = odom_to_base;
    has_prev_odom_ = true;

    const double dt = std::clamp(dt_s, 0.0, 2.0);
    const double q_xy = (cfg_.odom_xy_drift_per_m * dist) * (cfg_.odom_xy_drift_per_m * dist) +
                        (cfg_.stationary_xy_std_per_sqrt_s * cfg_.stationary_xy_std_per_sqrt_s) * dt;
    const double q_z = (cfg_.odom_z_drift_per_m * dist) * (cfg_.odom_z_drift_per_m * dist) +
                       (cfg_.stationary_z_std_per_sqrt_s * cfg_.stationary_z_std_per_sqrt_s) * dt;
    const double q_yaw =
        (cfg_.odom_yaw_drift_per_rad * d_ang) * (cfg_.odom_yaw_drift_per_rad * d_ang) +
        (cfg_.stationary_yaw_std_per_sqrt_s * cfg_.stationary_yaw_std_per_sqrt_s) * dt +
        (0.005 * dist) * (0.005 * dist);
    const double q_rp =
        (cfg_.odom_rp_drift_per_rad * d_ang) * (cfg_.odom_rp_drift_per_rad * d_ang) +
        (cfg_.stationary_rp_std_per_sqrt_s * cfg_.stationary_rp_std_per_sqrt_s) * dt;

    cov_(0, 0) += q_rp;
    cov_(1, 1) += q_rp;
    cov_(2, 2) += q_yaw;
    cov_(3, 3) += q_xy;
    cov_(4, 4) += q_xy;
    cov_(5, 5) = std::min(cov_(5, 5) + q_z, cfg_.max_z_std * cfg_.max_z_std);
  }

  /**
   * @brief Build an exact SE(3) prior factor to inject directly into FastVGICP's MAP objective.
   */
  PosePriorFactor MakePriorFactor(const Eigen::Isometry3d &predicted_map_to_base,
                                  bool enforce_planar) const {
    PosePriorFactor pf;
    pf.enabled = initialized_;
    pf.pose = predicted_map_to_base;
    if (!initialized_) return pf;

    Eigen::Matrix<double, 6, 6> P = 0.5 * (cov_ + cov_.transpose());
    P.diagonal().array() += 1e-9;
    // Scale prior information inversely by map_info_scale so raw VGICP Hessian H_map
    // and prior information share calibrated physical units inside Gauss-Newton!
    const double inv_scale = 1.0 / std::max(1e-3, cfg_.map_info_scale);
    Eigen::Matrix<double, 6, 6> info = P.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());
    if (!info.allFinite()) {
      info = Eigen::Matrix<double, 6, 6>::Identity() * 100.0;
    }
    pf.information = 0.5 * (info + info.transpose()) * inv_scale;
    if (enforce_planar) {
      // Strong gravity lock on world roll/pitch; Z is governed by prior covariance & SuperLoc!
      pf.information(0, 0) = std::max(pf.information(0, 0), 1e6);
      pf.information(1, 1) = std::max(pf.information(1, 1), 1e6);
    }
    return pf;
  }

  struct UpdateOutcome {
    bool accepted = false;
    double mahalanobis_sq = 0.0;
    double sigma_xy_m = 0.0;
    double sigma_z_m = 0.0;
    double sigma_yaw_rad = 0.0;
    bool uncertainty_exceeded = false;
  };

  /**
   * @brief Update posterior covariance from a joint MAP VGICP solve and compute dimensionless
   * Mahalanobis innovation check + physical uncertainty state.
   */
  UpdateOutcome CommitMapSolve(const Eigen::Isometry3d &predicted_map_to_base,
                               const Eigen::Isometry3d &solved_map_to_base,
                               const Eigen::Matrix<double, 6, 6> &raw_map_hessian_eff,
                               double normalized_info_gain,
                               bool enforce_planar) {
    UpdateOutcome out;
    if (!initialized_) return out;

    // Innovation in left-perturbation SE(3) tangent space
    Eigen::Matrix<double, 6, 1> innov;
    innov.head<3>() = LogSO3(solved_map_to_base.rotation() * predicted_map_to_base.rotation().transpose());
    innov.tail<3>() = solved_map_to_base.translation() - predicted_map_to_base.translation();

    // Scale raw point-summed map Hessian to physical information units
    const Eigen::Matrix<double, 6, 6> H_phys =
        cfg_.map_info_scale * 0.5 * (raw_map_hessian_eff + raw_map_hessian_eff.transpose());

    Eigen::Matrix<double, 6, 6> P_prior = 0.5 * (cov_ + cov_.transpose());
    P_prior.diagonal().array() += 1e-9;
    const Eigen::Matrix<double, 6, 6> info_prior =
        P_prior.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());

    // Dimensionless chi^2 innovation against prior covariance (with floor so normal motion passes)
    Eigen::Matrix<double, 6, 6> S_innov = P_prior;
    S_innov(2, 2) += 0.01;  // (0.1 rad)^2 safety floor for dynamic maneuvering
    S_innov(3, 3) += 0.02;  // (0.14 m)^2 safety floor
    S_innov(4, 4) += 0.02;
    S_innov(5, 5) += 0.01;
    if (enforce_planar) {
      // Evaluate 4-DoF innovation (yaw, x, y, z)
      const Eigen::Matrix<double, 4, 4> S4 = S_innov.bottomRightCorner<4, 4>();
      const Eigen::Matrix<double, 4, 1> d4 = innov.tail<4>();
      out.mahalanobis_sq = d4.dot(S4.ldlt().solve(d4));
    } else {
      out.mahalanobis_sq = innov.dot(S_innov.ldlt().solve(innov));
    }

    const bool has_map_information =
        std::isfinite(normalized_info_gain) && normalized_info_gain >= cfg_.null_info_gain_floor;
    if (has_map_information && std::isfinite(out.mahalanobis_sq) &&
        out.mahalanobis_sq <= cfg_.mahalanobis_sq_gate) {
      out.accepted = true;
      Eigen::Matrix<double, 6, 6> info_post = info_prior + H_phys;
      info_post = 0.5 * (info_post + info_post.transpose());
      info_post.diagonal().array() += 1e-6;
      Eigen::Matrix<double, 6, 6> P_post =
          info_post.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());
      if (P_post.allFinite()) {
        cov_ = 0.5 * (P_post + P_post.transpose());
        // Apply physical covariance floors (prevents filter overconfidence!)
        cov_(0, 0) = std::max(cov_(0, 0), cfg_.min_rp_std * cfg_.min_rp_std);
        cov_(1, 1) = std::max(cov_(1, 1), cfg_.min_rp_std * cfg_.min_rp_std);
        cov_(2, 2) = std::max(cov_(2, 2), cfg_.min_yaw_std * cfg_.min_yaw_std);
        cov_(3, 3) = std::max(cov_(3, 3), cfg_.min_xy_std * cfg_.min_xy_std);
        cov_(4, 4) = std::max(cov_(4, 4), cfg_.min_xy_std * cfg_.min_xy_std);
        cov_(5, 5) = std::clamp(cov_(5, 5), cfg_.min_z_std * cfg_.min_z_std,
                                cfg_.max_z_std * cfg_.max_z_std);
      }
    } else {
      // Scan disagrees with prior map (kidnapped / heavy sustained occlusion):
      // inflate XY/yaw variance smoothly so physical uncertainty triggers clean global relock!
      cov_(2, 2) += 0.04 * 0.04;
      cov_(3, 3) += 0.12 * 0.12;
      cov_(4, 4) += 0.12 * 0.12;
    }

    out.sigma_xy_m = std::sqrt(std::max(0.0, cov_(3, 3) + cov_(4, 4)));
    out.sigma_z_m = std::sqrt(std::max(0.0, cov_(5, 5)));
    out.sigma_yaw_rad = std::sqrt(std::max(0.0, cov_(2, 2)));
    out.uncertainty_exceeded = (out.sigma_xy_m > cfg_.max_uncertainty_xy_m) ||
                               (out.sigma_yaw_rad > cfg_.max_uncertainty_yaw_rad);
    return out;
  }

  double SigmaXY() const { return std::sqrt(std::max(0.0, cov_(3, 3) + cov_(4, 4))); }
  double SigmaZ() const { return std::sqrt(std::max(0.0, cov_(5, 5))); }
  double SigmaYaw() const { return std::sqrt(std::max(0.0, cov_(2, 2))); }
  const Eigen::Matrix<double, 6, 6> &covariance() const { return cov_; }

 private:
  MapEskfConfig cfg_;
  bool initialized_ = false;
  bool has_prev_odom_ = false;
  Eigen::Isometry3d prev_odom_to_base_ = Eigen::Isometry3d::Identity();
  Eigen::Matrix<double, 6, 6> cov_ = Eigen::Matrix<double, 6, 6>::Identity();
};

}  // namespace sentry_sota_slam
