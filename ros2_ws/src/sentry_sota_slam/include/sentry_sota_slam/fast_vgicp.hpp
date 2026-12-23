#pragma once

#include "sentry_sota_slam/map_pose_fusion.hpp"

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace sentry_sota_slam {

inline Eigen::Matrix3d SkewSymmetric(const Eigen::Vector3d &v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
      -v.y(), v.x(), 0.0;
  return m;
}

inline Eigen::Matrix3d ExpSO3(const Eigen::Vector3d &omega) {
  const double theta = omega.norm();
  if (theta < 1e-8) {
    return Eigen::Matrix3d::Identity() + SkewSymmetric(omega);
  }
  const Eigen::Matrix3d K = SkewSymmetric(omega / theta);
  return Eigen::Matrix3d::Identity() + std::sin(theta) * K +
         (1.0 - std::cos(theta)) * (K * K);
}

inline bool InvertSymmetric3x3(const Eigen::Matrix3d &m, Eigen::Matrix3d &inv) {
  const double a00 = m(0, 0), a01 = m(0, 1), a02 = m(0, 2);
  const double a11 = m(1, 1), a12 = m(1, 2), a22 = m(2, 2);

  const double c00 = a11 * a22 - a12 * a12;
  const double c01 = a02 * a12 - a01 * a22;
  const double c02 = a01 * a12 - a02 * a11;
  const double c11 = a00 * a22 - a02 * a02;
  const double c12 = a01 * a02 - a00 * a12;
  const double c22 = a00 * a11 - a01 * a01;

  const double det = a00 * c00 + a01 * c01 + a02 * c02;
  if (!std::isfinite(det) || std::abs(det) < 1e-12) {
    return false;
  }
  const double inv_det = 1.0 / det;
  inv(0, 0) = c00 * inv_det;
  inv(0, 1) = c01 * inv_det;
  inv(0, 2) = c02 * inv_det;
  inv(1, 0) = c01 * inv_det;
  inv(1, 1) = c11 * inv_det;
  inv(1, 2) = c12 * inv_det;
  inv(2, 0) = c02 * inv_det;
  inv(2, 1) = c12 * inv_det;
  inv(2, 2) = c22 * inv_det;
  return true;
}

struct SurfaceCovInfo {
  Eigen::Matrix3d cov = Eigen::Matrix3d::Identity() * 0.25;
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  bool is_planar = false;
};

/**
 * @brief Eigenvalue-ratio guarded surface covariance regularization (fixes M2:
 * collinear single-line clusters or spherical blobs keep isotropic covariance
 * instead of receiving a spurious razor-sharp plane normal).
 */
inline SurfaceCovInfo RegularizeSurfaceCovariance(
    const Eigen::Matrix3d &raw_cov, double min_eig_ratio = 1e-3) {
  SurfaceCovInfo out;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(raw_cov);
  if (solver.info() != Eigen::Success) {
    return out;
  }
  // Eigenvalues sorted ascending: l0 <= l1 <= l2.
  const Eigen::Vector3d evals = solver.eigenvalues();
  const Eigen::Matrix3d &evecs = solver.eigenvectors();
  const double l0 = std::max(0.0, evals[0]);
  const double l1 = std::max(0.0, evals[1]);
  const double l2 = std::max(0.0, evals[2]);

  // Planar surface test: two large spread directions (l1/l2 > 0.08) and thin normal (l0/l1 < 0.25).
  if (l2 > 1e-4 && (l1 / l2) > 0.08 && (l0 / std::max(1e-9, l1)) < 0.25) {
    out.is_planar = true;
    out.normal = evecs.col(0).normalized();
    Eigen::Vector3d reg_eigs(min_eig_ratio, 1.0, 1.0);
    out.cov = evecs * reg_eigs.asDiagonal() * evecs.transpose();
  } else {
    out.is_planar = false;
    out.normal = evecs.col(0).normalized();
    out.cov = Eigen::Matrix3d::Identity() * 0.25;
  }
  return out;
}

struct VoxelKey {
  std::int32_t x = 0;
  std::int32_t y = 0;
  std::int32_t z = 0;

  bool operator==(const VoxelKey &other) const noexcept {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey &k) const noexcept {
    const std::uint64_t ux = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.x));
    const std::uint64_t uy = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y));
    const std::uint64_t uz = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.z));
    return static_cast<std::size_t>(
        (ux * 73856093ULL) ^ (uy * 19349663ULL) ^ (uz * 83492791ULL));
  }
};

struct VoxelGaussian {
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  Eigen::Matrix3d cov = Eigen::Matrix3d::Identity() * 0.25;
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  std::uint32_t count = 0;
  bool is_planar = false;
};

struct VgicpConfig {
  double voxel_resolution = 0.35;          // Fine target voxel size [m]
  double coarse_voxel_resolution = 0.85;   // Coarse capture-basin voxel size [m] (<=0 disables)
  double source_voxel_leaf = 0.15;         // Downsample leaf for incoming scan [m]
  double max_correspondence_dist = 0.80;   // Fine association gate [m]
  double coarse_max_corr_dist = 1.80;      // Coarse association gate [m]
  double evaluation_inlier_dist = 0.25;    // Strict overlap evaluation radius [m]
  // Unitless Mahalanobis Cauchy scale (fixes M1: 2.5 fine / 6.0 coarse instead of 0.35!)
  double robust_cauchy_scale = 2.5;
  double coarse_cauchy_scale = 6.0;
  double lm_damping = 1e-3;
  double translation_eps = 1e-4;
  double rotation_eps = 1e-4;
  double surface_cov_eps = 1e-3;
  int max_iterations = 15;
  int coarse_iterations = 5;
  int min_voxel_points = 3;
  int num_threads = 4;
  bool search_neighbors = true;
  bool enforce_planar = false;             // Lock world roll & pitch (exact 4-DoF reduced solve)
  double planar_z_prior_weight = 0.0;      // True quadratic prior anchoring Z toward initial_guess.z()
  bool use_superloc_projection = true;     // SuperLoc (ICRA 2025) directional localizability projection
  double superloc_rel_ratio = 0.04;        // Smooth degeneracy knee (fraction of dominant curvature)
};

struct VgicpResult {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::Matrix<double, 6, 6> map_hessian = Eigen::Matrix<double, 6, 6>::Zero();
  LocalizabilityReport localizability;
  double overlap = 0.0;
  double normalized_info_gain = 0.0;       // Dimensionless Cauchy NLL gain over null in [0, 1]
  double inlier_rmse = std::numeric_limits<double>::infinity();       // Point-to-plane RMSE (fixes H2!)
  double centroid_rmse = std::numeric_limits<double>::infinity();     // Raw voxel-centroid RMSE
  double dynamic_outlier_ratio = 0.0;
  double elapsed_ms = 0.0;
  double last_trans_step = 0.0;
  double last_rot_step = 0.0;
  std::size_t inliers = 0;
  std::size_t total_source = 0;
  int iterations = 0;
  bool converged = false;
  bool gn_valid = false;  // True iff at least one Gauss-Newton step had >= 10 valid correspondences
};

/**
 * @brief small_gicp-grade 2-level coarse-to-fine CPU OpenMP Voxelized GICP with:
 * - Eigenvalue-ratio plane/blob covariance regularization (M2)
 * - Properly scaled Mahalanobis Cauchy M-estimator (M1)
 * - Exact reduced 4-DoF planar solve + true quadratic Z prior (H1, L3)
 * - Point-to-plane surface alignment RMSE evaluation (H2)
 */
class FastVGICP {
 public:
  explicit FastVGICP(const VgicpConfig &config = VgicpConfig()) : config_(config) {}

  void SetConfig(const VgicpConfig &config) { config_ = config; }
  const VgicpConfig &config() const { return config_; }
  std::size_t TargetVoxelCount() const { return target_voxels_.size(); }

  void SetTargetPoints(const std::vector<Eigen::Vector3d> &points) {
    BuildVoxelTable(points, config_.voxel_resolution, target_voxels_);
    coarse_voxels_.clear();
    if (config_.coarse_voxel_resolution > config_.voxel_resolution * 1.2) {
      BuildVoxelTable(points, config_.coarse_voxel_resolution, coarse_voxels_);
    }
  }

  void PrepareSourceScan(const std::vector<Eigen::Vector3d> &raw_scan,
                         std::vector<Eigen::Vector3d> &out_points,
                         std::vector<Eigen::Matrix3d> &out_covs) const {
    out_points.clear();
    out_covs.clear();
    if (raw_scan.empty()) {
      return;
    }

    const double leaf = std::max(0.05, config_.source_voxel_leaf);
    const double inv_leaf = 1.0 / leaf;
    struct SrcAccum {
      Eigen::Vector3d sum = Eigen::Vector3d::Zero();
      Eigen::Matrix3d sum_sq = Eigen::Matrix3d::Zero();
      std::uint32_t count = 0;
    };
    std::unordered_map<VoxelKey, SrcAccum, VoxelKeyHash> grid;
    grid.reserve(raw_scan.size() / 3 + 64);

    for (const auto &p : raw_scan) {
      VoxelKey key;
      if (!SafePointToKey(p, inv_leaf, key)) {
        continue;
      }
      auto &cell = grid[key];
      cell.sum += p;
      cell.sum_sq.noalias() += p * p.transpose();
      ++cell.count;
    }

    out_points.reserve(grid.size());
    out_covs.reserve(grid.size());

    for (const auto &kv : grid) {
      const auto &cell = kv.second;
      const double inv_n = 1.0 / static_cast<double>(cell.count);
      const Eigen::Vector3d mean = cell.sum * inv_n;
      out_points.push_back(mean);

      if (cell.count >= 4) {
        Eigen::Matrix3d cov = cell.sum_sq * inv_n - mean * mean.transpose();
        cov = 0.5 * (cov + cov.transpose());
        out_covs.push_back(RegularizeSurfaceCovariance(cov, config_.surface_cov_eps).cov);
      } else {
        Eigen::Vector3d pooled_sum = cell.sum;
        Eigen::Matrix3d pooled_sq = cell.sum_sq;
        std::uint32_t pooled_n = cell.count;
        static constexpr int kOffsets[6][3] = {
            {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        for (const auto &off : kOffsets) {
          const VoxelKey nk{kv.first.x + off[0], kv.first.y + off[1], kv.first.z + off[2]};
          auto it = grid.find(nk);
          if (it != grid.end()) {
            pooled_sum += it->second.sum;
            pooled_sq += it->second.sum_sq;
            pooled_n += it->second.count;
          }
        }
        if (pooled_n >= 4) {
          const double inv_pn = 1.0 / static_cast<double>(pooled_n);
          const Eigen::Vector3d pmean = pooled_sum * inv_pn;
          Eigen::Matrix3d pcov = pooled_sq * inv_pn - pmean * pmean.transpose();
          pcov = 0.5 * (pcov + pcov.transpose());
          out_covs.push_back(RegularizeSurfaceCovariance(pcov, config_.surface_cov_eps).cov);
        } else {
          out_covs.push_back(Eigen::Matrix3d::Identity() * 0.25);
        }
      }
    }
  }

  VgicpResult Align(const std::vector<Eigen::Vector3d> &raw_scan,
                    const Eigen::Isometry3d &initial_guess) const {
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<Eigen::Vector3d> src_pts;
    std::vector<Eigen::Matrix3d> src_covs;
    PrepareSourceScan(raw_scan, src_pts, src_covs);
    auto res = AlignPrepared(src_pts, src_covs, initial_guess);
    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return res;
  }

  VgicpResult AlignPrepared(
      const std::vector<Eigen::Vector3d> &src_pts,
      const std::vector<Eigen::Matrix3d> &src_covs,
      const Eigen::Isometry3d &initial_guess,
      double z_prior_override = std::numeric_limits<double>::quiet_NaN(),
      const PosePriorFactor &prior_factor = PosePriorFactor()) const {
    const auto t0 = std::chrono::steady_clock::now();
    VgicpResult result;
    result.pose = initial_guess;
    result.total_source = src_pts.size();
    if (target_voxels_.empty() || src_pts.size() < 10 || src_pts.size() != src_covs.size()) {
      return result;
    }

    Eigen::Matrix3d R = initial_guess.rotation();
    Eigen::Vector3d t = initial_guess.translation();
    const double z_prior = std::isfinite(z_prior_override)
                               ? z_prior_override
                               : initial_guess.translation().z();
    Eigen::Matrix<double, 6, 6> final_H = Eigen::Matrix<double, 6, 6>::Identity();
    Eigen::Matrix<double, 6, 6> final_map_H = Eigen::Matrix<double, 6, 6>::Zero();
    LocalizabilityReport final_loc;
    int total_iters = 0;

    double last_trans_step = 0.0;
    double last_rot_step = 0.0;
    if (!coarse_voxels_.empty() && config_.coarse_iterations > 0 && !prior_factor.enabled) {
      RunGaussNewtonStage(coarse_voxels_, config_.coarse_voxel_resolution,
                          config_.coarse_max_corr_dist, config_.coarse_cauchy_scale,
                          config_.coarse_iterations, /*use_26_neighbors=*/true,
                          z_prior, prior_factor, src_pts, src_covs, R, t, final_H, final_map_H,
                          final_loc, total_iters, last_trans_step, last_rot_step);
    }

    // Use 26-neighbor lookup in fine stage too to avoid diagonal voxel boundary misses (fixes M9!).
    bool fine_gn_valid = false;
    result.converged = RunGaussNewtonStage(
        target_voxels_, config_.voxel_resolution, config_.max_correspondence_dist,
        config_.robust_cauchy_scale, config_.max_iterations, /*use_26_neighbors=*/true,
        z_prior, prior_factor, src_pts, src_covs, R, t, final_H, final_map_H,
        final_loc, total_iters, last_trans_step, last_rot_step, &fine_gn_valid);
    result.gn_valid = fine_gn_valid;
    result.last_trans_step = last_trans_step;
    result.last_rot_step = last_rot_step;
    result.iterations = total_iters;
    result.map_hessian = final_map_H;
    result.localizability = final_loc;

    result.pose = Eigen::Isometry3d::Identity();
    result.pose.linear() = R;
    result.pose.translation() = t;

    // Evaluate strict overlap, point-to-plane RMSE, and dimensionless Cauchy NLL info gain!
    const double inv_res = 1.0 / config_.voxel_resolution;
    const double eval_dist_sq = config_.evaluation_inlier_dist * config_.evaluation_inlier_dist;
    // Allow slightly wider voxel centroid lookup (radius + 0.5*res) then gate by true plane distance.
    const double lookup_dist_sq =
        (config_.evaluation_inlier_dist + 0.6 * config_.voxel_resolution) *
        (config_.evaluation_inlier_dist + 0.6 * config_.voxel_resolution);
    const double max_corr_sq = config_.max_correspondence_dist * config_.max_correspondence_dist;
    const double nll_sigma = std::max(0.05, 0.5 * config_.evaluation_inlier_dist);  // ~0.10 m surface scale
    const double inv_nll_sig2 = 1.0 / (nll_sigma * nll_sigma);
    const double null_nll = std::log1p(max_corr_sq * inv_nll_sig2);
    double nll_sum = 0.0;
    std::size_t inlier_cnt = 0;
    std::size_t outlier_cnt = 0;
    double plane_sq_sum = 0.0;
    double centroid_sq_sum = 0.0;
    const std::size_t n_pts = src_pts.size();

    for (std::size_t idx = 0; idx < n_pts; ++idx) {
      const Eigen::Vector3d q = R * src_pts[idx] + t;
      const VoxelGaussian *target =
          LookupNearestVoxel(target_voxels_, q, inv_res, max_corr_sq, /*use_26=*/true);
      if (target != nullptr) {
        const Eigen::Vector3d diff = target->mean - q;
        const double d2_cent = diff.squaredNorm();
        const double d_plane = target->is_planar ? std::abs(target->normal.dot(diff)) : std::sqrt(d2_cent);
        const double d2_plane = d_plane * d_plane;
        const double pt_nll = std::min(null_nll, std::log1p(d2_plane * inv_nll_sig2));
        nll_sum += pt_nll;
        if (d2_plane <= eval_dist_sq && d2_cent <= lookup_dist_sq) {
          ++inlier_cnt;
          plane_sq_sum += d2_plane;
          centroid_sq_sum += d2_cent;
          continue;
        }
      } else {
        nll_sum += null_nll;
      }
      ++outlier_cnt;
    }

    result.inliers = inlier_cnt;
    result.overlap = static_cast<double>(inlier_cnt) / static_cast<double>(n_pts);
    result.normalized_info_gain =
        (n_pts > 0 && null_nll > 1e-9)
            ? std::clamp(1.0 - (nll_sum / static_cast<double>(n_pts)) / null_nll, 0.0, 1.0)
            : 0.0;
    result.dynamic_outlier_ratio = static_cast<double>(outlier_cnt) / static_cast<double>(n_pts);
    result.inlier_rmse =
        inlier_cnt > 0 ? std::sqrt(plane_sq_sum / static_cast<double>(inlier_cnt))
                       : std::numeric_limits<double>::infinity();
    result.centroid_rmse =
        inlier_cnt > 0 ? std::sqrt(centroid_sq_sum / static_cast<double>(inlier_cnt))
                       : std::numeric_limits<double>::infinity();

    if (config_.enforce_planar) {
      result.covariance = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 4, 4> H4 = final_H.bottomRightCorner<4, 4>();
      H4.diagonal().array() += 1e-6;
      const Eigen::Matrix<double, 4, 4> cov4 = H4.ldlt().solve(Eigen::Matrix<double, 4, 4>::Identity());
      if (cov4.allFinite()) {
        result.covariance.bottomRightCorner<4, 4>() = cov4;
      }
    } else {
      Eigen::FullPivLU<Eigen::Matrix<double, 6, 6>> lu(final_H);
      if (lu.isInvertible()) {
        result.covariance = lu.inverse();
      }
    }

    const auto t1 = std::chrono::steady_clock::now();
    result.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
  }

  std::vector<Eigen::Vector3d> ExtractStaticInliers(
      const std::vector<Eigen::Vector3d> &scan_local,
      const Eigen::Isometry3d &pose_map_from_local,
      double max_static_dist) const {
    std::vector<Eigen::Vector3d> filtered;
    filtered.reserve(scan_local.size());
    const double inv_res = 1.0 / config_.voxel_resolution;
    const double max_d2 = max_static_dist * max_static_dist;
    for (const auto &p : scan_local) {
      if (!p.allFinite()) {
        continue;
      }
      const Eigen::Vector3d q = pose_map_from_local * p;
      if (LookupNearestVoxel(target_voxels_, q, inv_res, max_d2, /*use_26=*/false) != nullptr) {
        filtered.push_back(p);
      }
    }
    return filtered;
  }

 private:
  using VoxelTable = std::unordered_map<VoxelKey, VoxelGaussian, VoxelKeyHash>;

  static bool SafePointToKey(const Eigen::Vector3d &p, double inv_res, VoxelKey &out) noexcept {
    if (!p.allFinite()) {
      return false;
    }
    const double sx = std::floor(p.x() * inv_res);
    const double sy = std::floor(p.y() * inv_res);
    const double sz = std::floor(p.z() * inv_res);
    constexpr double kBound = 1e8;
    if (std::abs(sx) > kBound || std::abs(sy) > kBound || std::abs(sz) > kBound) {
      return false;
    }
    out = VoxelKey{static_cast<std::int32_t>(sx),
                   static_cast<std::int32_t>(sy),
                   static_cast<std::int32_t>(sz)};
    return true;
  }

  void BuildVoxelTable(const std::vector<Eigen::Vector3d> &points,
                       double resolution, VoxelTable &out_table) const {
    out_table.clear();
    if (points.empty() || resolution <= 1e-4) {
      return;
    }
    struct Accum {
      Eigen::Vector3d sum = Eigen::Vector3d::Zero();
      Eigen::Matrix3d sum_sq = Eigen::Matrix3d::Zero();
      std::uint32_t count = 0;
    };
    const double inv_res = 1.0 / resolution;
    std::unordered_map<VoxelKey, Accum, VoxelKeyHash> accum_map;
    accum_map.reserve(points.size() / 4 + 64);

    for (const auto &p : points) {
      VoxelKey key;
      if (!SafePointToKey(p, inv_res, key)) {
        continue;
      }
      auto &acc = accum_map[key];
      acc.sum += p;
      acc.sum_sq.noalias() += p * p.transpose();
      ++acc.count;
    }

    out_table.reserve(accum_map.size());
    for (const auto &kv : accum_map) {
      const auto &acc = kv.second;
      if (acc.count == 0) {
        continue;
      }
      if (static_cast<int>(acc.count) < config_.min_voxel_points) {
        VoxelGaussian vg;
        vg.mean = acc.sum / static_cast<double>(acc.count);
        vg.cov = Eigen::Matrix3d::Identity() * 0.25;
        vg.is_planar = false;
        vg.count = acc.count;
        out_table.emplace(kv.first, vg);
        continue;
      }
      const double inv_n = 1.0 / static_cast<double>(acc.count);
      const Eigen::Vector3d mean = acc.sum * inv_n;
      Eigen::Matrix3d raw_cov = acc.sum_sq * inv_n - mean * mean.transpose();
      raw_cov = 0.5 * (raw_cov + raw_cov.transpose());

      const SurfaceCovInfo info = RegularizeSurfaceCovariance(raw_cov, config_.surface_cov_eps);
      VoxelGaussian vg;
      vg.mean = mean;
      vg.cov = info.cov;
      vg.normal = info.normal;
      vg.is_planar = info.is_planar;
      vg.count = acc.count;
      out_table.emplace(kv.first, vg);
    }
  }

  bool RunGaussNewtonStage(const VoxelTable &table,
                           double voxel_res,
                           double max_corr_dist,
                           double cauchy_scale,
                           int max_iters,
                           bool use_26_neighbors,
                           double z_prior,
                           const PosePriorFactor &prior_factor,
                           const std::vector<Eigen::Vector3d> &src_pts,
                           const std::vector<Eigen::Matrix3d> &src_covs,
                           Eigen::Matrix3d &R,
                           Eigen::Vector3d &t,
                           Eigen::Matrix<double, 6, 6> &final_H,
                           Eigen::Matrix<double, 6, 6> &final_map_H,
                           LocalizabilityReport &final_loc,
                           int &total_iters,
                           double &last_trans_step,
                           double &last_rot_step,
                           bool *out_gn_valid = nullptr) const {
    const double inv_res = 1.0 / voxel_res;
    const double max_dist_sq = max_corr_dist * max_corr_dist;
    const double cauchy_scale_sq = std::max(1e-4, cauchy_scale * cauchy_scale);
    const int threads = std::max(1, config_.num_threads);
    const std::size_t n_pts = src_pts.size();
    if (out_gn_valid != nullptr) {
      *out_gn_valid = false;
    }

    for (int iter = 0; iter < max_iters; ++iter) {
      ++total_iters;
      Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
      std::size_t valid_corrs = 0;

#ifdef _OPENMP
      // Deterministic per-thread accumulators (fixes OpenMP arrival-order nondeterminism!).
      std::vector<Eigen::Matrix<double, 6, 6>> H_threads(
          static_cast<std::size_t>(threads), Eigen::Matrix<double, 6, 6>::Zero());
      std::vector<Eigen::Matrix<double, 6, 1>> b_threads(
          static_cast<std::size_t>(threads), Eigen::Matrix<double, 6, 1>::Zero());
      std::vector<std::size_t> corr_threads(static_cast<std::size_t>(threads), 0);

#pragma omp parallel num_threads(threads)
      {
        const int tid = omp_get_thread_num();
        Eigen::Matrix<double, 6, 6> H_loc = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b_loc = Eigen::Matrix<double, 6, 1>::Zero();
        std::size_t corr_loc = 0;

#pragma omp for schedule(static)
        for (std::int64_t idx = 0; idx < static_cast<std::int64_t>(n_pts); ++idx) {
          // Robot-centered tangent parameterization: R' = Exp(d_omega) * R, t' = t + d_t.
          // Ensures exact translation-invariance of H_map, SuperLoc projection, and ESKF priors
          // anywhere on the 28 m RMUC arena (fixes 3-way P0 far-origin lever-arm distortion!).
          const Eigen::Vector3d q_rel = R * src_pts[idx];
          const Eigen::Vector3d q = q_rel + t;
          const VoxelGaussian *target =
              LookupNearestVoxel(table, q, inv_res, max_dist_sq, use_26_neighbors);
          if (target == nullptr) {
            continue;
          }
          const Eigen::Vector3d r = target->mean - q;
          const Eigen::Matrix3d C = target->cov + R * src_covs[idx] * R.transpose();
          Eigen::Matrix3d omega;
          if (!InvertSymmetric3x3(C, omega)) {
            continue;
          }

          const double mahal_sq = std::max(0.0, r.dot(omega * r));
          const double weight = 1.0 / (1.0 + mahal_sq / cauchy_scale_sq);

          Eigen::Matrix<double, 3, 6> J;
          J.block<3, 3>(0, 0) = SkewSymmetric(q_rel);
          J.block<3, 3>(0, 3) = -Eigen::Matrix3d::Identity();

          const Eigen::Matrix<double, 6, 3> Jt_W = (weight * J.transpose()) * omega;
          H_loc.noalias() += Jt_W * J;
          b_loc.noalias() -= Jt_W * r;
          ++corr_loc;
        }

        H_threads[static_cast<std::size_t>(tid)] = H_loc;
        b_threads[static_cast<std::size_t>(tid)] = b_loc;
        corr_threads[static_cast<std::size_t>(tid)] = corr_loc;
      }
      for (int tid = 0; tid < threads; ++tid) {
        H += H_threads[static_cast<std::size_t>(tid)];
        b += b_threads[static_cast<std::size_t>(tid)];
        valid_corrs += corr_threads[static_cast<std::size_t>(tid)];
      }
#else
      for (std::size_t idx = 0; idx < n_pts; ++idx) {
        const Eigen::Vector3d q_rel = R * src_pts[idx];
        const Eigen::Vector3d q = q_rel + t;
        const VoxelGaussian *target =
            LookupNearestVoxel(table, q, inv_res, max_dist_sq, use_26_neighbors);
        if (target == nullptr) {
          continue;
        }
        const Eigen::Vector3d r = target->mean - q;
        const Eigen::Matrix3d C = target->cov + R * src_covs[idx] * R.transpose();
        Eigen::Matrix3d omega;
        if (!InvertSymmetric3x3(C, omega)) {
          continue;
        }

        const double mahal_sq = std::max(0.0, r.dot(omega * r));
        const double weight = 1.0 / (1.0 + mahal_sq / cauchy_scale_sq);

        Eigen::Matrix<double, 3, 6> J;
        J.block<3, 3>(0, 0) = SkewSymmetric(q_rel);
        J.block<3, 3>(0, 3) = -Eigen::Matrix3d::Identity();

        const Eigen::Matrix<double, 6, 3> Jt_W = (weight * J.transpose()) * omega;
        H.noalias() += Jt_W * J;
        b.noalias() -= Jt_W * r;
        ++valid_corrs;
      }
#endif

      if (valid_corrs < 10) {
        if (out_gn_valid != nullptr) {
          *out_gn_valid = false;
        }
        return false;
      }

      // SuperLoc (ICRA 2025) / X-ICP (T-RO 2024) directional localizability projection:
      // smoothly attenuates unobservable DoFs (e.g. Z on vertical walls, corridor longitudinal axis)
      // when fusing with an odometry/IMU MAP prior factor!
      if (prior_factor.enabled && config_.use_superloc_projection) {
        final_loc = ApplySuperLocProjection(H, b, config_.superloc_rel_ratio);
      }
      final_map_H = H;

      // Joint MAP odometry/IMU prior factor directly in SE(3) Gauss-Newton normal equations!
      if (prior_factor.enabled) {
        Eigen::Matrix<double, 6, 1> e_prior;
        e_prior.head<3>() = LogSO3(prior_factor.pose.rotation() * R.transpose());
        e_prior.tail<3>() = prior_factor.pose.translation() - t;
        H.noalias() += prior_factor.information;
        b.noalias() += prior_factor.information * e_prior;
      } else if (config_.enforce_planar && config_.planar_z_prior_weight > 0.0) {
        // Standalone global cold-start Z anchor when no prior factor is active.
        const double w_z = config_.planar_z_prior_weight * static_cast<double>(valid_corrs);
        H(5, 5) += w_z;
        b(5) += w_z * (z_prior - t.z());
      }

      H.diagonal().array() += config_.lm_damping;

      Eigen::Matrix<double, 6, 1> xi = Eigen::Matrix<double, 6, 1>::Zero();
      if (config_.enforce_planar) {
        // Exact reduced 4-DoF solve over (d_yaw, dx, dy, dz) with zero roll/pitch leakage (fixes L3!).
        const Eigen::Matrix<double, 4, 4> H4 = H.bottomRightCorner<4, 4>();
        const Eigen::Matrix<double, 4, 1> b4 = b.tail<4>();
        const Eigen::Matrix<double, 4, 1> xi4 = H4.ldlt().solve(b4);
        if (!xi4.allFinite()) {
          if (out_gn_valid != nullptr) {
            *out_gn_valid = false;
          }
          return false;
        }
        xi.tail<4>() = xi4;
      } else {
        xi = H.ldlt().solve(b);
        if (!xi.allFinite()) {
          if (out_gn_valid != nullptr) {
            *out_gn_valid = false;
          }
          return false;
        }
      }
      if (out_gn_valid != nullptr) {
        *out_gn_valid = true;
      }

      const Eigen::Vector3d d_omega = xi.head<3>();
      const Eigen::Vector3d d_t = xi.tail<3>();
      const Eigen::Matrix3d dR = ExpSO3(d_omega);
      R = dR * R;
      t += d_t;

      Eigen::Quaterniond q_norm(R);
      q_norm.normalize();
      R = q_norm.toRotationMatrix();
      final_H = H;

      last_rot_step = d_omega.norm();
      last_trans_step = d_t.norm();
      if (last_rot_step < config_.rotation_eps && last_trans_step < config_.translation_eps) {
        return true;
      }
    }
    return false;
  }

  const VoxelGaussian *LookupNearestVoxel(const VoxelTable &table,
                                          const Eigen::Vector3d &q,
                                          double inv_res,
                                          double max_dist_sq,
                                          bool use_26_neighbors) const {
    VoxelKey center;
    if (!SafePointToKey(q, inv_res, center)) {
      return nullptr;
    }
    const VoxelGaussian *best = nullptr;
    double best_d2 = max_dist_sq;

    auto it = table.find(center);
    if (it != table.end()) {
      const double d2 = (it->second.mean - q).squaredNorm();
      if (d2 <= best_d2) {
        best = &it->second;
        best_d2 = d2;
      }
    }

    if (!config_.search_neighbors) {
      return best;
    }

    if (use_26_neighbors) {
      for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0 && dz == 0) continue;
            const VoxelKey nk{center.x + dx, center.y + dy, center.z + dz};
            auto nit = table.find(nk);
            if (nit != table.end()) {
              const double d2 = (nit->second.mean - q).squaredNorm();
              if (d2 < best_d2) {
                best = &nit->second;
                best_d2 = d2;
              }
            }
          }
        }
      }
      return best;
    }

    static constexpr int kFace[6][3] = {
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    for (const auto &off : kFace) {
      const VoxelKey nk{center.x + off[0], center.y + off[1], center.z + off[2]};
      auto nit = table.find(nk);
      if (nit != table.end()) {
        const double d2 = (nit->second.mean - q).squaredNorm();
        if (d2 < best_d2) {
          best = &nit->second;
          best_d2 = d2;
        }
      }
    }
    return best;
  }

  VgicpConfig config_;
  VoxelTable target_voxels_;
  VoxelTable coarse_voxels_;
};

}  // namespace sentry_sota_slam
