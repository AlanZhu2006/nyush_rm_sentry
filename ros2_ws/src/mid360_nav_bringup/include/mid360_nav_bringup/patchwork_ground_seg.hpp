// Patchwork++-style ground segmentation for tilted dual MID-360 clouds.
//
// Header-only, C++17, depends on Eigen3 only (no ROS / PCL) so it can be unit
// tested and reused by any node. Input points are expected in the robot frame
// (base_link: +Z up, floor near `nominal_ground_z`). On an incline that frame is
// tilted, so callers pass GravityLevelingRotation(R_odom_base): every slope and
// height gate then runs in a gravity-levelled working copy (heading unchanged),
// while labels and heights stay index-aligned with the caller's original points.
//
// Pipeline (per frame):
//   1. Concentric Zone Model (CZM): 4 radial zones split into rings x sectors.
//   2. Per-bin ground plane fitting: lowest-point-representative (LPR) seeds,
//      PCA via Eigen::SelfAdjointEigenSolver, `num_iter` re-fits on points
//      within `th_fit` of the plane; wall-dominated bins retry after removing
//      the vertical plane (RVPF). A plane bridging the floor and a curb top is
//      replaced by the floor level (PreferLevelGround).
//   3. Ground Likelihood Estimation (GLE): uprightness (|n_z| >= cos(max_slope)),
//      flatness (residual variance) and elevation continuity (the plane must
//      meet the inner neighbour, the nominal floor, or a validated same-ring
//      neighbour). Rejected / sparse bins inherit the nearest valid concentric
//      neighbour plane (ramp slopes included), or the plane under the chassis.
//   4. Secondary surfaces: bins straddling two ground surfaces (ramp sides,
//      crests) fit a second plane that must pass the same gates.
//   5. Neighbour rescue: kink-seam points within `rescue_margin` of a bin border
//      that lie on the adjacent valid ground plane are labelled ground.
//   6. Wall-base suppression: ground points sharing a small XY column with a
//      continuous low obstacle base become non-ground.
//   7. Height above local ground h = (p - mean) . n_up (nearest surface below);
//      obstacles are non-ground points with h in [min_h, max_h], so bridges and
//      ceilings above robot headroom never block passage.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

namespace mid360_nav_bringup
{

struct PatchworkParams
{
  // Concentric Zone Model. Zone k covers [zone_min_range[k], zone_min_range[k+1])
  // and the last zone ends at max_range.
  std::array<double, 4> zone_min_range{{0.30, 2.5, 5.5, 10.0}};
  double max_range = 20.0;
  std::array<int, 4> num_rings{{2, 4, 4, 4}};
  std::array<int, 4> num_sectors{{16, 32, 54, 32}};

  // Hard vertical gates in the input frame (low reflections / ceilings).
  double min_z = -1.5;
  double max_z = 1.8;
  double nominal_ground_z = 0.0;

  // Region-wise plane fitting.
  int num_iter = 3;
  int num_lpr = 20;
  int num_min_points = 10;
  double th_seeds = 0.06;
  // Refit band. Seeds and refits must stay below the lowest curb (0.08 m), or a
  // tilted plane creeps up until it straddles the floor and the curb top.
  double th_fit = 0.045;
  // Ground/obstacle decision height: floor noise up to 0.05 m stays ground,
  // curbs from 0.08 m up are non-ground.
  double th_dist = 0.06;

  // Ground likelihood estimation.
  double max_slope_deg = 26.0;
  double max_flatness = 0.0010;       // residual variance [m^2] within flatness_band (~3 cm std)
  double flatness_band = 0.08;        // [m]
  double elevation_margin = 0.15;     // max height gap where neighbouring ground planes meet [m]
  // Two near-parallel surfaces further apart than this are a step (curb), never
  // one continuous ground; only a ramp may connect different levels.
  double max_ground_step = 0.05;
  double fallback_max_tilt_deg = 8.0; // steeper planes need evidence to be inherited (InheritPlane)

  // Kink handling and wall-base suppression.
  bool neighbor_rescue = true;
  double rescue_margin = 0.30;        // only rescue within this distance of the shared border [m]
  bool suppress_wall_base = true;
  double column_cell = 0.10;          // XY column size [m]
  // A column is a wall/obstacle base only if it holds >= column_min_points
  // non-ground points in this band above ground (continuous from the floor).
  // Overhangs (tables, bridges) leave the band empty and keep their floor.
  double column_band_min = 0.12;
  double column_band_max = 0.40;
  int column_min_points = 2;

  // Region-wise vertical plane fitting (RVPF): bins failing uprightness get up
  // to `rvpf_iter` retries after removing points near the vertical plane.
  int rvpf_iter = 2;
  double rvpf_dist = 0.10;

  // Headroom obstacle band (height above local ground, contract section 2.2).
  // Only non-ground points qualify, so th_dist is the effective lower bound.
  double min_obstacle_height = 0.04;
  double max_obstacle_height = 0.85;
};

// Roll/pitch-only rotation taking base-frame vectors into a gravity-aligned frame
// with the robot heading preserved: Rz(yaw)^T * R. Identity when `world_from_base`
// is unusable (not a rotation) or tilted beyond `max_tilt_deg`.
inline Eigen::Matrix3f GravityLevelingRotation(
  const Eigen::Matrix3f & world_from_base, double max_tilt_deg = 45.0)
{
  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  if (!world_from_base.allFinite() || !world_from_base.isUnitary(1e-3F) ||
    world_from_base(2, 2) < static_cast<float>(std::cos(max_tilt_deg * kDegToRad)))
  {
    return Eigen::Matrix3f::Identity();
  }
  const float yaw = std::atan2(world_from_base(1, 0), world_from_base(0, 0));
  const float c = std::cos(yaw);
  const float s = std::sin(yaw);
  Eigen::Matrix3f unyaw;
  unyaw << c, s, 0.0F, -s, c, 0.0F, 0.0F, 0.0F, 1.0F;
  return unyaw * world_from_base;
}

class PatchworkGroundSegmenter
{
public:
  enum Label : std::uint8_t { kInvalid = 0, kGround = 1, kNonGround = 2 };

  enum class BinStatus : std::uint8_t
  {
    kEmpty = 0,
    kSparse,
    kGround,
    kRejectedUpright,
    kRejectedElevation,
    kRejectedFlatness,
  };

  struct Plane
  {
    Eigen::Vector3f normal{0.0F, 0.0F, 1.0F};
    Eigen::Vector3f mean{0.0F, 0.0F, 0.0F};
    // XY point the plane was estimated around (used for continuity distances).
    Eigen::Vector2f anchor{0.0F, 0.0F};

    float Height(const Eigen::Vector3f & p) const { return (p - mean).dot(normal); }
    float ZAt(float x, float y) const
    {
      return mean.z() - (normal.x() * (x - mean.x()) + normal.y() * (y - mean.y())) / normal.z();
    }
  };

  struct Stats
  {
    std::size_t input = 0;
    std::size_t valid = 0;
    std::size_t ground = 0;
    std::size_t non_ground = 0;
    std::size_t obstacles = 0;
    std::size_t rescued = 0;
    std::size_t wall_base_suppressed = 0;
    std::size_t bins_ground = 0;
    std::size_t bins_secondary = 0;
    std::size_t bins_sparse = 0;
    std::size_t bins_rejected_upright = 0;
    std::size_t bins_rejected_elevation = 0;
    std::size_t bins_rejected_flatness = 0;
    double elapsed_ms = 0.0;
  };

  explicit PatchworkGroundSegmenter(const PatchworkParams & params = PatchworkParams())
  : params_(params)
  {
    Validate(params_);
    cos_max_slope_ = static_cast<float>(std::cos(params_.max_slope_deg * kPi / 180.0));
    cos_fallback_tilt_ = static_cast<float>(std::cos(params_.fallback_max_tilt_deg * kPi / 180.0));
    BuildBins();
    column_dim_ = static_cast<int>(std::ceil(2.0 * params_.max_range / params_.column_cell)) + 1;
  }

  const PatchworkParams & params() const { return params_; }
  const Stats & stats() const { return stats_; }
  const std::vector<std::uint8_t> & labels() const { return labels_; }
  // Height above the local ground plane; NaN for invalid points.
  const std::vector<float> & heights() const { return heights_; }

  bool IsGround(std::size_t i) const { return labels_[i] == kGround; }
  bool IsNonGround(std::size_t i) const { return labels_[i] == kNonGround; }
  bool IsObstacle(std::size_t i) const
  {
    return labels_[i] == kNonGround &&
           heights_[i] >= static_cast<float>(params_.min_obstacle_height) &&
           heights_[i] <= static_cast<float>(params_.max_obstacle_height);
  }

  // Ground height of the last segmented frame at (x, y), both in the levelled
  // working frame; the plane under the chassis outside the CZM.
  float GroundZAt(float x, float y) const
  {
    const int bin = BinIndex(x, y);
    if (bin < 0 || effective_.empty()) {
      return nominal_.ZAt(x, y);
    }
    return effective_[static_cast<std::size_t>(bin)].ZAt(x, y);
  }

  BinStatus BinStatusAt(float x, float y) const
  {
    const int bin = BinIndex(x, y);
    return (bin < 0 || status_.empty()) ? BinStatus::kEmpty : status_[static_cast<std::size_t>(bin)];
  }

  // `level_from_input`: see GravityLevelingRotation(); identity segments in the input frame.
  template<std::size_t N>
  void Segment(
    const std::vector<std::array<float, N>> & points,
    const Eigen::Matrix3f & level_from_input = Eigen::Matrix3f::Identity())
  {
    static_assert(N >= 3, "points need x, y, z");
    static_assert(sizeof(std::array<float, N>) == N * sizeof(float), "unexpected padding");
    Segment(points.empty() ? nullptr : points.front().data(), points.size(), N, level_from_input);
  }

  // `data` points to `count` records of `stride` floats each, x/y/z first.
  void Segment(
    const float * data, std::size_t count, std::size_t stride,
    const Eigen::Matrix3f & level_from_input = Eigen::Matrix3f::Identity())
  {
    const auto start = std::chrono::steady_clock::now();
    if (stride < 3 || (count > 0 && data == nullptr)) {
      throw std::invalid_argument("PatchworkGroundSegmenter: invalid point buffer");
    }
    if (!level_from_input.allFinite() || !level_from_input.isUnitary(1e-3F)) {
      throw std::invalid_argument("PatchworkGroundSegmenter: invalid levelling rotation");
    }
    stats_ = Stats();
    stats_.input = count;
    LoadPoints(data, count, stride, level_from_input);
    labels_.assign(count, kInvalid);
    heights_.assign(count, std::numeric_limits<float>::quiet_NaN());
    point_bin_.assign(count, -1);

    AssignBins(count);
    FitAllBins();
    FitSecondarySurfaces();
    LabelPoints();
    if (params_.suppress_wall_base) {
      SuppressWallBases();
    }
    for (std::size_t i = 0; i < count; ++i) {
      if (labels_[i] == kGround) {
        ++stats_.ground;
      } else if (labels_[i] == kNonGround) {
        ++stats_.non_ground;
        if (IsObstacle(i)) {
          ++stats_.obstacles;
        }
      }
    }
    stats_.elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  }

  static void Validate(const PatchworkParams & p)
  {
    bool ok = std::isfinite(p.max_range) && p.max_range > 0.0 &&
      std::isfinite(p.min_z) && std::isfinite(p.max_z) && p.min_z < p.max_z &&
      std::isfinite(p.nominal_ground_z) && p.num_iter >= 1 && p.num_lpr >= 3 &&
      p.num_min_points >= 3 && p.th_seeds > 0.0 && p.th_dist > 0.0 &&
      p.th_fit > 0.0 && p.flatness_band > 0.0 &&
      p.max_slope_deg > 0.0 && p.max_slope_deg < 89.0 && p.max_flatness > 0.0 &&
      p.fallback_max_tilt_deg >= 0.0 && p.fallback_max_tilt_deg < 89.0 &&
      p.elevation_margin >= 0.0 && p.max_ground_step > 0.0 && p.rescue_margin >= 0.0 &&
      p.column_cell > 0.01 && p.column_band_min > 0.0 &&
      p.column_band_max > p.column_band_min && p.column_min_points >= 1 &&
      p.column_min_points <= 255 && p.rvpf_iter >= 0 && p.rvpf_dist > 0.0 &&
      std::isfinite(p.min_obstacle_height) && std::isfinite(p.max_obstacle_height) &&
      p.min_obstacle_height < p.max_obstacle_height;
    for (std::size_t z = 0; z < 4 && ok; ++z) {
      const double upper = z + 1 < 4 ? p.zone_min_range[z + 1] : p.max_range;
      ok = p.zone_min_range[z] >= 0.0 && upper > p.zone_min_range[z] &&
        p.num_rings[z] >= 1 && p.num_sectors[z] >= 1 && p.num_sectors[z] <= 720;
    }
    if (!ok) {
      throw std::invalid_argument("PatchworkGroundSegmenter: invalid parameters");
    }
  }

private:
  static constexpr double kPi = 3.14159265358979323846;
  static constexpr float kTwoPi = 6.28318530717958647692F;
  static constexpr float kParallelCos = 0.99756405F;   // 4 deg
  static constexpr float kLevelCos = 0.99965732F;      // 1.5 deg

  struct BinMeta
  {
    int zone = 0;
    int ring = 0;
    int sector = 0;
    int inner = -1;   // radially inner neighbour (same angle)
    int outer = -1;   // radially outer neighbour (same angle)
    int left = -1;    // angular neighbours in the same ring
    int right = -1;
    float r_lo = 0.0F;
    float r_hi = 0.0F;
    float theta_lo = 0.0F;
    float theta_hi = 0.0F;
  };

  // Max abs error ~1e-5 rad; deterministic and much cheaper than std::atan2.
  // Written with selects only: scan points arrive in scattered quadrants, so
  // branches here mispredict constantly.
  static float FastAtan2(float y, float x)
  {
    const float ax = std::fabs(x);
    const float ay = std::fabs(y);
    const float mx = std::max(ax, ay);
    const float mn = std::min(ax, ay);
    const float a = mx > 0.0F ? mn / mx : 0.0F;
    const float s = a * a;
    float r = ((-0.0464964749F * s + 0.15931422F) * s - 0.327622764F) * s * a + a;
    r = ay > ax ? 1.57079637F - r : r;
    r = x < 0.0F ? 3.14159274F - r : r;
    return y < 0.0F ? -r : r;
  }

  void BuildBins()
  {
    ring_base_.clear();
    ring_zone_.clear();
    metas_.clear();
    max_r2_ = static_cast<float>(params_.max_range * params_.max_range);
    for (int z = 0; z < 4; ++z) {
      const double lo = params_.zone_min_range[static_cast<std::size_t>(z)];
      const double hi = z < 3 ? params_.zone_min_range[static_cast<std::size_t>(z + 1)] :
        params_.max_range;
      const auto zs = static_cast<std::size_t>(z);
      zone_ring_width_[zs] = (hi - lo) / params_.num_rings[zs];
      zone_min_r_[zs] = static_cast<float>(lo);
      zone_min_r2_[zs] = static_cast<float>(lo * lo);
      zone_inv_ring_width_[zs] = static_cast<float>(1.0 / zone_ring_width_[zs]);
      zone_sector_scale_[zs] = static_cast<float>(params_.num_sectors[zs] / (2.0 * kPi));
      zone_first_ring_[zs] = static_cast<int>(ring_base_.size());
      for (int r = 0; r < params_.num_rings[static_cast<std::size_t>(z)]; ++r) {
        ring_base_.push_back(static_cast<int>(metas_.size()));
        ring_zone_.push_back(z);
        const int ns = params_.num_sectors[static_cast<std::size_t>(z)];
        for (int s = 0; s < ns; ++s) {
          BinMeta meta;
          meta.zone = z;
          meta.ring = r;
          meta.sector = s;
          meta.r_lo = static_cast<float>(lo + r * zone_ring_width_[static_cast<std::size_t>(z)]);
          meta.r_hi = static_cast<float>(lo + (r + 1) * zone_ring_width_[static_cast<std::size_t>(z)]);
          meta.theta_lo = static_cast<float>(s * 2.0 * kPi / ns);
          meta.theta_hi = static_cast<float>((s + 1) * 2.0 * kPi / ns);
          metas_.push_back(meta);
        }
      }
    }
    const int num_rings_total = static_cast<int>(ring_base_.size());
    for (int ring = 0; ring < num_rings_total; ++ring) {
      const int z = ring_zone_[static_cast<std::size_t>(ring)];
      const int ns = params_.num_sectors[static_cast<std::size_t>(z)];
      for (int s = 0; s < ns; ++s) {
        auto & meta = metas_[static_cast<std::size_t>(ring_base_[static_cast<std::size_t>(ring)] + s)];
        meta.left = ring_base_[static_cast<std::size_t>(ring)] + (s + ns - 1) % ns;
        meta.right = ring_base_[static_cast<std::size_t>(ring)] + (s + 1) % ns;
        const double center = (s + 0.5) * 2.0 * kPi / ns;
        if (ring > 0) {
          const int zi = ring_zone_[static_cast<std::size_t>(ring - 1)];
          const int nsi = params_.num_sectors[static_cast<std::size_t>(zi)];
          const int si = std::min(nsi - 1, static_cast<int>(center / (2.0 * kPi / nsi)));
          meta.inner = ring_base_[static_cast<std::size_t>(ring - 1)] + si;
        }
        if (ring + 1 < num_rings_total) {
          const int zo = ring_zone_[static_cast<std::size_t>(ring + 1)];
          const int nso = params_.num_sectors[static_cast<std::size_t>(zo)];
          const int so = std::min(nso - 1, static_cast<int>(center / (2.0 * kPi / nso)));
          meta.outer = ring_base_[static_cast<std::size_t>(ring + 1)] + so;
        }
      }
    }
  }

  int BinIndex(float x, float y) const
  {
    const float r2 = x * x + y * y;
    if (!(r2 >= zone_min_r2_[0]) || r2 >= max_r2_) {
      return -1;
    }
    const std::size_t zs = static_cast<std::size_t>(r2 >= zone_min_r2_[1]) +
      static_cast<std::size_t>(r2 >= zone_min_r2_[2]) +
      static_cast<std::size_t>(r2 >= zone_min_r2_[3]);
    const float r = std::sqrt(r2);
    const int ring_in_zone = std::min(
      params_.num_rings[zs] - 1,
      static_cast<int>((r - zone_min_r_[zs]) * zone_inv_ring_width_[zs]));
    float theta = FastAtan2(y, x);
    if (theta < 0.0F) {
      theta += kTwoPi;
    }
    const int ns = params_.num_sectors[zs];
    const int sector = std::min(ns - 1, static_cast<int>(theta * zone_sector_scale_[zs]));
    return ring_base_[static_cast<std::size_t>(zone_first_ring_[zs] + ring_in_zone)] + sector;
  }

  Eigen::Vector3f PointAt(std::size_t i) const
  {
    const float * p = data_ + i * stride_;
    return Eigen::Vector3f(p[0], p[1], p[2]);
  }

  // Points the per-frame stages at the caller's buffer, or at a levelled copy.
  void LoadPoints(
    const float * data, std::size_t count, std::size_t stride, const Eigen::Matrix3f & level)
  {
    nominal_ = Plane();
    if (level.isIdentity(1e-6F)) {
      data_ = data;
      stride_ = stride;
    } else {
      leveled_.resize(3 * count);
      for (std::size_t i = 0; i < count; ++i) {
        const float * p = data + i * stride;
        Eigen::Map<Eigen::Vector3f>(&leveled_[3 * i]).noalias() =
          level * Eigen::Map<const Eigen::Vector3f>(p);
      }
      data_ = leveled_.data();
      stride_ = 3;
      // The wheels rest on the chassis plane, so it is the prior for the ground
      // next to the robot even when that ground is a ramp.
      const Eigen::Vector3f up = level.col(2);
      if (up.z() >= cos_max_slope_) {
        nominal_.normal = up;
      }
    }
    nominal_.mean = static_cast<float>(params_.nominal_ground_z) * nominal_.normal;
  }

  void AssignBins(std::size_t count)
  {
    const std::size_t num_bins = metas_.size();
    bin_count_.assign(num_bins + 1, 0);
    const auto min_z = static_cast<float>(params_.min_z);
    const auto max_z = static_cast<float>(params_.max_z);
    for (std::size_t i = 0; i < count; ++i) {
      const float * p = data_ + i * stride_;
      if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]) ||
        p[2] < min_z || p[2] > max_z)
      {
        continue;
      }
      const int bin = BinIndex(p[0], p[1]);
      if (bin < 0) {
        continue;
      }
      point_bin_[i] = bin;
      ++bin_count_[static_cast<std::size_t>(bin) + 1];
      ++stats_.valid;
    }
    for (std::size_t b = 0; b < num_bins; ++b) {
      bin_count_[b + 1] += bin_count_[b];
    }
    bin_points_.resize(stats_.valid);
    cursor_.assign(bin_count_.begin(), bin_count_.end() - 1);
    for (std::size_t i = 0; i < count; ++i) {
      const int bin = point_bin_[i];
      if (bin >= 0) {
        bin_points_[cursor_[static_cast<std::size_t>(bin)]++] = static_cast<std::uint32_t>(i);
      }
    }
  }

  // Single-pass PCA plane over the points of `pts` accepted by `keep`;
  // returns false when fewer than 3 points or degenerate.
  template<typename Predicate>
  static bool FitPlane(const std::vector<Eigen::Vector3f> & pts, Predicate keep, Plane & plane)
  {
    // Accumulate around the first point to keep the moments well conditioned.
    if (pts.empty()) {
      return false;
    }
    // Scalar moments (6 unique second moments) vectorize far better than a
    // generic Matrix3d outer-product accumulation.
    const Eigen::Vector3f origin = pts.front();
    double sx = 0.0, sy = 0.0, sz = 0.0;
    double sxx = 0.0, sxy = 0.0, sxz = 0.0, syy = 0.0, syz = 0.0, szz = 0.0;
    std::size_t n = 0;
    for (const auto & p : pts) {
      if (!keep(p)) {
        continue;
      }
      const double x = p.x() - origin.x();
      const double y = p.y() - origin.y();
      const double z = p.z() - origin.z();
      sx += x;
      sy += y;
      sz += z;
      sxx += x * x;
      sxy += x * y;
      sxz += x * z;
      syy += y * y;
      syz += y * z;
      szz += z * z;
      ++n;
    }
    if (n < 3) {
      return false;
    }
    const double inv_n = 1.0 / static_cast<double>(n);
    const Eigen::Vector3d mean(sx * inv_n, sy * inv_n, sz * inv_n);
    Eigen::Matrix3d cov;
    cov(0, 0) = sxx * inv_n - mean.x() * mean.x();
    cov(0, 1) = cov(1, 0) = sxy * inv_n - mean.x() * mean.y();
    cov(0, 2) = cov(2, 0) = sxz * inv_n - mean.x() * mean.z();
    cov(1, 1) = syy * inv_n - mean.y() * mean.y();
    cov(1, 2) = cov(2, 1) = syz * inv_n - mean.y() * mean.z();
    cov(2, 2) = szz * inv_n - mean.z() * mean.z();
    // Closed-form 3x3 solve (in double for accuracy on near-planar bins);
    // the iterative solver dominated the per-frame cost.
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
    solver.computeDirect(cov);
    if (solver.info() != Eigen::Success) {
      return false;
    }
    Eigen::Vector3f normal = solver.eigenvectors().col(0).cast<float>();
    if (!normal.allFinite() || normal.norm() < 1e-6F) {
      return false;
    }
    normal.normalize();
    if (normal.z() < 0.0F) {
      normal = -normal;
    }
    plane.normal = normal;
    plane.mean = mean.cast<float>() + origin;
    plane.anchor = plane.mean.head<2>();
    return true;
  }

  // Region-wise ground plane fit for one bin. Returns false if too few points.
  bool FitBin(std::size_t bin, const Plane & reference, Plane & plane, float & variance)
  {
    const std::size_t begin = bin_count_[bin];
    const std::size_t end = bin_count_[bin + 1];
    const std::size_t n = end - begin;
    if (n < static_cast<std::size_t>(params_.num_min_points)) {
      return false;
    }
    local_.clear();
    for (std::size_t k = begin; k < end; ++k) {
      local_.push_back(PointAt(bin_points_[k]));
    }
    if (!FitLocal(plane, variance)) {
      return false;
    }
    // RVPF: a wall dominating the bin yields a vertical plane; strip it and
    // refit so the floor in front of the wall can still be found.
    const auto rvpf_dist = static_cast<float>(params_.rvpf_dist);
    for (int round = 0; round < params_.rvpf_iter && plane.normal.z() < cos_max_slope_; ++round) {
      const Plane vertical = plane;
      local_.erase(
        std::remove_if(local_.begin(), local_.end(), [&](const Eigen::Vector3f & p) {
          return std::fabs(vertical.Height(p)) < rvpf_dist;
        }), local_.end());
      Plane retry;
      float retry_variance = 0.0F;
      if (local_.size() < static_cast<std::size_t>(params_.num_min_points) ||
        !FitLocal(retry, retry_variance))
      {
        break;
      }
      plane = retry;
      variance = retry_variance;
    }
    PreferLevelGround(reference, plane, variance);
    return true;
  }

  // Fills z_scratch_ / surface_heights_ with the heights over `reference` / `surface`
  // of the local_ points accepted by `keep` and lying outside vertical faces;
  // returns their number. A face is an XY column whose returns (of any kind)
  // spread vertically relative to `surface`; it would blur a curb into a ramp.
  template<typename Predicate>
  std::size_t HeightsWithoutFaces(
    const Plane & surface, const Plane & reference, Predicate keep)
  {
    const auto inv_cell = static_cast<float>(1.0 / params_.column_cell);
    const auto max_spread = static_cast<float>(0.8 * params_.max_ground_step);
    z_scratch_.clear();
    surface_heights_.clear();
    if (local_.empty()) {
      return 0;
    }
    Eigen::Vector2f lo = local_.front().head<2>();
    Eigen::Vector2f hi = lo;
    for (const auto & p : local_) {
      lo = lo.cwiseMin(p.head<2>());
      hi = hi.cwiseMax(p.head<2>());
    }
    const auto columns_x = static_cast<std::size_t>((hi.x() - lo.x()) * inv_cell) + 1;
    const auto columns_y = static_cast<std::size_t>((hi.y() - lo.y()) * inv_cell) + 1;
    const auto column = [&](const Eigen::Vector3f & p) {
        return static_cast<std::size_t>((p.y() - lo.y()) * inv_cell) * columns_x +
               static_cast<std::size_t>((p.x() - lo.x()) * inv_cell);
      };
    column_span_.assign(
      columns_x * columns_y, {std::numeric_limits<float>::max(), std::numeric_limits<float>::lowest()});
    for (const auto & p : local_) {
      auto & span = column_span_[column(p)];
      const float h = surface.Height(p);
      span.first = std::min(span.first, h);
      span.second = std::max(span.second, h);
    }
    for (const auto & p : local_) {
      const auto & span = column_span_[column(p)];
      if (span.second - span.first < max_spread && keep(p)) {
        z_scratch_.push_back(reference.Height(p));
        surface_heights_.push_back(surface.Height(p));
      }
    }
    return z_scratch_.size();
  }

  // A low curb crossing a bin puts returns on the adjoining ground `reference` and on
  // a parallel level above it; one tilted plane through both passes every noise gate.
  // Judged without the face returns, the bin's ground is therefore level with
  // `reference` unless the fitted plane explains clearly more returns, and the lower
  // of two levels when two levels at least max_ground_step apart fit better than the
  // plane. Heights on a ramp vary continuously, so ramps keep their fitted plane.
  void PreferLevelGround(const Plane & reference, Plane & plane, float & variance)
  {
    const auto min_step = static_cast<float>(params_.max_ground_step);
    // Untilted planes with less residual than a straddled minimum step are fine.
    if (variance < min_step * min_step / 16.0F &&
      plane.normal.dot(reference.normal) > kLevelCos)
    {
      return;
    }
    HeightsWithoutFaces(plane, reference, [](const Eigen::Vector3f &) {return true;});
    const auto th = static_cast<float>(params_.th_fit);
    // Ground has no returns beneath it (a ramp crest dips below its extension).
    const auto is_lowest = [&](float height) {
        return 20 * std::count_if(z_scratch_.begin(), z_scratch_.end(), [&](float h) {
                   return h < height - th;
                 }) <= static_cast<std::ptrdiff_t>(z_scratch_.size());
      };
    const auto set_level = [&](float height, float mean_square) {
        plane.mean += (height - reference.Height(plane.mean)) * reference.normal;
        plane.normal = reference.normal;
        plane.anchor = plane.mean.head<2>();
        variance = mean_square;
      };

    const auto truncated = [th](float h) {return std::min(h * h, th * th);};
    const std::size_t n = z_scratch_.size();

    // Two levels (1-D 2-means near the reference), by truncated residuals.
    const auto band = static_cast<float>(2.0 * params_.elevation_margin);
    std::array<float, 2> mean{{0.0F, static_cast<float>(params_.flatness_band)}};
    bool two_levels = true;
    for (int iter = 0; iter < 5 && two_levels; ++iter) {
      const float split = 0.5F * (mean[0] + mean[1]);
      std::array<float, 2> sum{{0.0F, 0.0F}};
      std::array<std::size_t, 2> count{{0, 0}};
      for (const float h : z_scratch_) {
        if (std::fabs(h) < band) {
          const std::size_t upper = h > split ? 1 : 0;
          sum[upper] += h;
          ++count[upper];
        }
      }
      two_levels = count[0] > 0 && count[1] > 0;
      if (two_levels) {
        mean = {{sum[0] / static_cast<float>(count[0]), sum[1] / static_cast<float>(count[1])}};
      }
    }
    if (two_levels) {
      float tilted_residual = 0.0F;
      for (std::size_t k = 0; k < n; ++k) {
        tilted_residual += truncated(surface_heights_[k]);
      }
      // Few floor returns next to a curb average with its face, so also try the
      // unshifted reference as the lower level.
      for (const float lower : {mean[0], 0.0F}) {
        if (mean[1] - lower < min_step || std::fabs(lower) > min_step || !is_lowest(lower)) {
          continue;
        }
        float residual = 0.0F;
        for (const float h : z_scratch_) {
          residual += std::min(truncated(h - lower), truncated(h - mean[1]));
        }
        if (residual <= tilted_residual) {
          set_level(lower, residual / static_cast<float>(n));
          return;
        }
      }
    }

    // One level: the adjoining ground continued, re-centred on the bin's returns.
    float level = 0.0F;
    float level_variance = 0.0F;
    std::size_t level_hits = 0;
    for (int iter = 0; iter < 2; ++iter) {
      float sum = 0.0F;
      float sum_sq = 0.0F;
      level_hits = 0;
      for (const float h : z_scratch_) {
        if (std::fabs(h - level) < th) {
          sum += h;
          sum_sq += h * h;
          ++level_hits;
        }
      }
      if (level_hits == 0) {
        break;
      }
      level = sum / static_cast<float>(level_hits);
      level_variance = std::max(0.0F, sum_sq / static_cast<float>(level_hits) - level * level);
    }
    const auto tilted_hits = static_cast<std::size_t>(std::count_if(
        surface_heights_.begin(), surface_heights_.end(),
        [th](float h) {return std::fabs(h) < th;}));
    if (level_hits >= 3 && 4 * level_hits >= 3 * tilted_hits && std::fabs(level) <= min_step &&
      is_lowest(level))
    {
      set_level(level, level_variance);
    }
  }

  // LPR seeding + iterative PCA plane fit over local_. `variance`: height
  // variance around the plane within flatness_band.
  bool FitLocal(Plane & plane, float & variance)
  {
    const std::size_t n = local_.size();
    z_scratch_.clear();
    for (const auto & p : local_) {
      z_scratch_.push_back(p.z());
    }
    // Lowest point representative; at most a quarter of the bin so that a curb
    // sharing a small bin cannot raise it.
    const std::size_t num_lpr = std::min<std::size_t>(
      std::max<std::size_t>(n / 4, std::min<std::size_t>(n, 3)),
      static_cast<std::size_t>(params_.num_lpr));
    std::nth_element(
      z_scratch_.begin(), z_scratch_.begin() + static_cast<std::ptrdiff_t>(num_lpr - 1),
      z_scratch_.end());
    double lpr = 0.0;
    for (std::size_t k = 0; k < num_lpr; ++k) {
      lpr += z_scratch_[k];
    }
    lpr /= static_cast<double>(num_lpr);
    const auto seed_z = static_cast<float>(lpr + params_.th_seeds);
    if (!FitPlane(local_, [seed_z](const Eigen::Vector3f & p) {return p.z() < seed_z;}, plane)) {
      return false;
    }
    const auto th = static_cast<float>(params_.th_fit);
    for (int iter = 0; iter < params_.num_iter; ++iter) {
      const Plane current = plane;
      Plane refined;
      if (!FitPlane(local_, [&current, th](const Eigen::Vector3f & p) {
          return std::fabs(current.Height(p)) < th;
        }, refined))
      {
        break;
      }
      const bool converged = refined.normal == current.normal && refined.mean == current.mean;
      plane = refined;
      if (converged) {
        break;   // same plane -> same inlier set -> every further refit is identical
      }
    }
    // Flatness over a band wider than the refit band: clutter fills it evenly,
    // real ground does not.
    const auto band = static_cast<float>(params_.flatness_band);
    float sum = 0.0F;
    float sum_sq = 0.0F;
    std::size_t near = 0;
    for (const auto & p : local_) {
      const float h = plane.Height(p);
      if (std::fabs(h) < band) {
        sum += h;
        sum_sq += h * h;
        ++near;
      }
    }
    if (near < 3) {
      return false;
    }
    const float mean = sum / static_cast<float>(near);
    variance = std::max(0.0F, sum_sq / static_cast<float>(near) - mean * mean);
    return true;
  }

  // Elevation continuity: along the segment from the reference anchor to this
  // bin's anchor (extended by 25 % each way) the two ground planes must meet
  // within elevation_margin. A ramp meets the floor at its kink; a table top
  // or floating ceiling stays parallel and elevated, so it is rejected. Planes
  // within kParallelCos of each other never "meet": their offset is a step.
  bool IsContinuous(const Plane & plane, const Plane & reference) const
  {
    if (plane.normal.dot(reference.normal) > kParallelCos) {
      return std::fabs(reference.Height(plane.mean)) <= static_cast<float>(params_.max_ground_step);
    }
    const Eigen::Vector2f a = reference.anchor;
    const Eigen::Vector2f b = plane.mean.head<2>();
    const auto gap = [&](float t) {
        const Eigen::Vector2f p = a + t * (b - a);
        return plane.ZAt(p.x(), p.y()) - reference.ZAt(p.x(), p.y());
      };
    const float d0 = gap(-0.25F);
    const float d1 = gap(1.25F);
    if ((d0 <= 0.0F && d1 >= 0.0F) || (d0 >= 0.0F && d1 <= 0.0F)) {
      return true;
    }
    return std::min(std::fabs(d0), std::fabs(d1)) <= static_cast<float>(params_.elevation_margin);
  }

  // Number of returns in `bin` lying on `plane`.
  std::size_t Support(std::size_t bin, const Plane & plane) const
  {
    const auto th = static_cast<float>(params_.th_dist);
    std::size_t hits = 0;
    for (std::size_t k = bin_count_[bin]; k < bin_count_[bin + 1]; ++k) {
      hits += std::fabs(plane.Height(PointAt(bin_points_[k]))) < th ? 1U : 0U;
    }
    return hits;
  }

  // Gives `bin` (no valid fit of its own) the plane of neighbour `source`. A slope
  // is kept when `source` is a validated fit, so ramps continue into sparse bins;
  // a slope that was itself inherited is levelled instead of being extrapolated
  // bin after bin. The few returns of a sparse bin override that default when at
  // least 60 % of them lie on another neighbouring surface: `source` as is,
  // `source` levelled, or a validated plane in `alternatives`.
  void InheritPlane(std::size_t bin, std::size_t source, const std::array<int, 3> & alternatives)
  {
    const Plane sloped = effective_[source];
    Plane level = sloped;
    level.normal = Eigen::Vector3f::UnitZ();
    const bool steep = sloped.normal.z() < cos_fallback_tilt_;
    Plane chosen = steep && !valid_fit_[source] ? level : sloped;
    if (status_[bin] == BinStatus::kSparse) {
      const std::size_t returns = bin_count_[bin + 1] - bin_count_[bin];
      std::size_t best = Support(bin, chosen);
      const auto consider = [&](const Plane & candidate) {
          const std::size_t hits = Support(bin, candidate);
          if (hits > best && 10 * hits >= 6 * returns) {
            chosen = candidate;
            best = hits;
          }
        };
      if (steep) {
        consider(sloped);
        consider(level);
      }
      for (const int nb : alternatives) {
        if (nb >= 0 && static_cast<std::size_t>(nb) != bin &&
          static_cast<std::size_t>(nb) != source && valid_fit_[static_cast<std::size_t>(nb)])
        {
          consider(effective_[static_cast<std::size_t>(nb)]);
        }
      }
    }
    effective_[bin] = chosen;
  }

  void FitAllBins()
  {
    const std::size_t num_bins = metas_.size();
    effective_.assign(num_bins, Plane());
    status_.assign(num_bins, BinStatus::kEmpty);
    valid_fit_.assign(num_bins, 0);
    candidate_.assign(num_bins, 0);

    for (std::size_t ring = 0; ring < ring_base_.size(); ++ring) {
      const auto ring_begin = static_cast<std::size_t>(ring_base_[ring]);
      const std::size_t ring_end = ring + 1 < ring_base_.size() ?
        static_cast<std::size_t>(ring_base_[ring + 1]) : num_bins;
      // Phase A: fit every sector; uprightness and flatness gates.
      for (std::size_t bin = ring_begin; bin < ring_end; ++bin) {
        if (bin_count_[bin + 1] == bin_count_[bin]) {
          status_[bin] = BinStatus::kEmpty;
          continue;
        }
        Plane plane;
        float variance = 0.0F;
        const int inner = metas_[bin].inner;
        const Plane & reference =
          inner >= 0 ? effective_[static_cast<std::size_t>(inner)] : nominal_;
        if (!FitBin(bin, reference, plane, variance)) {
          status_[bin] = BinStatus::kSparse;
          ++stats_.bins_sparse;
          continue;
        }
        if (plane.normal.z() < cos_max_slope_) {
          status_[bin] = BinStatus::kRejectedUpright;
          ++stats_.bins_rejected_upright;
          continue;
        }
        if (variance > static_cast<float>(params_.max_flatness)) {
          status_[bin] = BinStatus::kRejectedFlatness;
          ++stats_.bins_rejected_flatness;
          continue;
        }
        effective_[bin] = plane;
        candidate_[bin] = 1;
      }
      // Phase B: elevation continuity with the inner neighbour or the nominal
      // floor, then propagation along the ring through validated neighbours.
      for (std::size_t bin = ring_begin; bin < ring_end; ++bin) {
        if (!candidate_[bin]) {
          continue;
        }
        const int inner = metas_[bin].inner;
        const Plane & reference =
          inner >= 0 ? effective_[static_cast<std::size_t>(inner)] : nominal_;
        if (IsContinuous(effective_[bin], reference) || IsContinuous(effective_[bin], nominal_)) {
          valid_fit_[bin] = 1;
        }
      }
      for (bool changed = true; changed; ) {
        changed = false;
        for (std::size_t bin = ring_begin; bin < ring_end; ++bin) {
          if (!candidate_[bin] || valid_fit_[bin]) {
            continue;
          }
          for (const int nb : {metas_[bin].left, metas_[bin].right}) {
            if (nb >= 0 && static_cast<std::size_t>(nb) != bin &&
              valid_fit_[static_cast<std::size_t>(nb)] &&
              IsContinuous(effective_[bin], effective_[static_cast<std::size_t>(nb)]))
            {
              valid_fit_[bin] = 1;
              changed = true;
              break;
            }
          }
        }
      }
      for (std::size_t bin = ring_begin; bin < ring_end; ++bin) {
        if (valid_fit_[bin]) {
          status_[bin] = BinStatus::kGround;
          ++stats_.bins_ground;
        } else if (candidate_[bin]) {
          status_[bin] = BinStatus::kRejectedElevation;
          ++stats_.bins_rejected_elevation;
        }
      }
      // Phase C: reverted / neighbour fallback for bins without a valid plane.
      for (std::size_t bin = ring_begin; bin < ring_end; ++bin) {
        if (valid_fit_[bin]) {
          continue;
        }
        const auto & meta = metas_[bin];
        const int left = meta.left;
        const int right = meta.right;
        const bool left_ok = left >= 0 && static_cast<std::size_t>(left) != bin &&
          valid_fit_[static_cast<std::size_t>(left)];
        const bool right_ok = right >= 0 && static_cast<std::size_t>(right) != bin &&
          valid_fit_[static_cast<std::size_t>(right)];
        int source = meta.inner;
        if (left_ok && right_ok) {
          // Deterministic tie-break: lower ground of the two neighbours.
          source = effective_[static_cast<std::size_t>(left)].mean.z() <=
            effective_[static_cast<std::size_t>(right)].mean.z() ? left : right;
        } else if (left_ok) {
          source = left;
        } else if (right_ok) {
          source = right;
        }
        if (source >= 0) {
          InheritPlane(bin, static_cast<std::size_t>(source), {{left, right, meta.inner}});
        } else {
          effective_[bin] = nominal_;
        }
      }
    }
  }

  // True when the `surface` returns in local_ (the bin's points) not explained by
  // `primary` continue `reference` (same plane) or climb away from it like a ramp.
  // A curb top sits at one offset; it is too narrow to tell by its normal alone.
  bool RampsFrom(const Plane & surface, const Plane & primary, const Plane & reference)
  {
    const auto th = static_cast<float>(params_.th_dist);
    if (HeightsWithoutFaces(surface, reference, [&](const Eigen::Vector3f & p) {
        return std::fabs(surface.Height(p)) < th && std::fabs(primary.Height(p)) >= th;
      }) < 4)
    {
      return false;
    }
    const auto quantile = [this](std::size_t tenths) {
        const auto it = z_scratch_.begin() +
          static_cast<std::ptrdiff_t>((z_scratch_.size() - 1) * tenths / 10);
        std::nth_element(z_scratch_.begin(), it, z_scratch_.end());
        return *it;
      };
    if (std::fabs(quantile(5)) < static_cast<float>(params_.max_ground_step)) {
      return true;
    }
    const float lo = quantile(1);
    const float hi = quantile(9);
    return lo * hi <= 0.0F ||
           std::min(std::fabs(lo), std::fabs(hi)) <= 0.5F * std::max(std::fabs(lo), std::fabs(hi));
  }

  // Bins holding two ground surfaces (ramp side edges, kinks, plateaus) get a
  // secondary plane fitted to the points the primary plane does not explain.
  // It must pass the same upright/flat gates and meet a valid neighbour plane.
  void FitSecondarySurfaces()
  {
    const std::size_t num_bins = metas_.size();
    has_secondary_.assign(num_bins, 0);
    secondary_.resize(num_bins);
    const auto th = static_cast<float>(params_.th_dist);
    const auto min_points = static_cast<std::size_t>(params_.num_min_points);
    for (std::size_t bin = 0; bin < num_bins; ++bin) {
      if (bin_count_[bin + 1] - bin_count_[bin] < 2 * min_points) {
        continue;
      }
      local_.clear();
      for (std::size_t k = bin_count_[bin]; k < bin_count_[bin + 1]; ++k) {
        const Eigen::Vector3f p = PointAt(bin_points_[k]);
        if (std::fabs(effective_[bin].Height(p)) >= th) {
          local_.push_back(p);
        }
      }
      if (local_.size() < min_points) {
        continue;
      }
      Plane surface;
      float variance = 0.0F;
      if (!FitLocal(surface, variance) || surface.normal.z() < cos_max_slope_ ||
        variance > static_cast<float>(params_.max_flatness))
      {
        continue;
      }
      const auto inliers = static_cast<std::size_t>(std::count_if(
          local_.begin(), local_.end(), [&](const Eigen::Vector3f & p) {
            return std::fabs(surface.Height(p)) < th;
          }));
      if (inliers < min_points) {
        continue;
      }
      local_.clear();
      for (std::size_t k = bin_count_[bin]; k < bin_count_[bin + 1]; ++k) {
        local_.push_back(PointAt(bin_points_[k]));
      }
      const auto & meta = metas_[bin];
      for (const int nb : {meta.inner, meta.outer, meta.left, meta.right}) {
        if (nb >= 0 && static_cast<std::size_t>(nb) != bin &&
          valid_fit_[static_cast<std::size_t>(nb)] &&
          IsContinuous(surface, effective_[static_cast<std::size_t>(nb)]) &&
          RampsFrom(surface, effective_[bin], effective_[static_cast<std::size_t>(nb)]))
        {
          secondary_[bin] = surface;
          has_secondary_[bin] = 1;
          ++stats_.bins_secondary;
          break;
        }
      }
    }
  }

  void LabelPoints()
  {
    const auto th = static_cast<float>(params_.th_dist);
    const auto margin = static_cast<float>(params_.rescue_margin);
    const std::size_t num_bins = metas_.size();
    for (std::size_t bin = 0; bin < num_bins; ++bin) {
      const Plane & plane = effective_[bin];
      const Plane * second = has_secondary_[bin] ? &secondary_[bin] : nullptr;
      const auto & meta = metas_[bin];
      for (std::size_t k = bin_count_[bin]; k < bin_count_[bin + 1]; ++k) {
        const std::uint32_t i = bin_points_[k];
        const Eigen::Vector3f p = PointAt(i);
        float h = plane.Height(p);
        std::uint8_t label = std::fabs(h) < th ? kGround : kNonGround;
        if (label == kNonGround && second != nullptr) {
          const float hs = second->Height(p);
          if (std::fabs(hs) < th) {
            label = kGround;
            h = hs;
          } else if (hs > -th && (h <= -th || hs < h)) {
            h = hs;   // height above the nearest surface underneath
          }
        }
        if (label == kNonGround && params_.neighbor_rescue) {
          // Kink seams only: rescue near the border shared with a valid neighbour.
          const float r = std::sqrt(p.x() * p.x() + p.y() * p.y());
          float theta = FastAtan2(p.y(), p.x());
          if (theta < 0.0F) {
            theta += kTwoPi;
          }
          const std::array<std::pair<int, float>, 4> borders{{
            {meta.inner, r - meta.r_lo}, {meta.outer, meta.r_hi - r},
            {meta.left, r * (theta - meta.theta_lo)}, {meta.right, r * (meta.theta_hi - theta)}}};
          for (const auto & [nb, distance] : borders) {
            if (nb < 0 || static_cast<std::size_t>(nb) == bin || distance > margin ||
              !valid_fit_[static_cast<std::size_t>(nb)])
            {
              continue;
            }
            const float hn = effective_[static_cast<std::size_t>(nb)].Height(p);
            if (std::fabs(hn) < th) {
              label = kGround;
              h = hn;
              ++stats_.rescued;
              break;
            }
          }
        }
        labels_[i] = label;
        heights_[i] = h;
      }
    }
  }

  void SuppressWallBases()
  {
    const auto inv_cell = static_cast<float>(1.0 / params_.column_cell);
    const auto origin = static_cast<float>(-params_.max_range);
    const auto min_h = static_cast<float>(params_.column_band_min);
    const auto max_h = static_cast<float>(params_.column_band_max);
    const auto min_points = static_cast<std::uint8_t>(params_.column_min_points);
    column_.assign(static_cast<std::size_t>(column_dim_) * static_cast<std::size_t>(column_dim_), 0);
    const auto column_index = [&](std::size_t i) -> long {
        const float * p = data_ + i * stride_;
        const float fx = (p[0] - origin) * inv_cell;
        const float fy = (p[1] - origin) * inv_cell;
        if (!(fx >= 0.0F) || !(fy >= 0.0F)) {
          return -1;   // truncation below equals floor only for non-negative values
        }
        const long cx = static_cast<long>(fx);
        const long cy = static_cast<long>(fy);
        if (cx >= column_dim_ || cy >= column_dim_) {
          return -1;
        }
        return cy * column_dim_ + cx;
      };
    for (std::size_t i = 0; i < labels_.size(); ++i) {
      if (labels_[i] == kNonGround && heights_[i] >= min_h && heights_[i] <= max_h) {
        const long idx = column_index(i);
        if (idx >= 0 && column_[static_cast<std::size_t>(idx)] < 255) {
          ++column_[static_cast<std::size_t>(idx)];
        }
      }
    }
    for (std::size_t i = 0; i < labels_.size(); ++i) {
      if (labels_[i] == kGround) {
        const long idx = column_index(i);
        if (idx >= 0 && column_[static_cast<std::size_t>(idx)] >= min_points) {
          labels_[i] = kNonGround;
          ++stats_.wall_base_suppressed;
        }
      }
    }
  }

  PatchworkParams params_;
  float cos_max_slope_ = 0.0F;
  float cos_fallback_tilt_ = 0.0F;
  std::array<double, 4> zone_ring_width_{{1.0, 1.0, 1.0, 1.0}};
  // Float lookup constants for BinIndex (derived from params_ in BuildBins).
  std::array<float, 4> zone_min_r_{{0.0F, 0.0F, 0.0F, 0.0F}};
  std::array<float, 4> zone_min_r2_{{0.0F, 0.0F, 0.0F, 0.0F}};
  std::array<float, 4> zone_inv_ring_width_{{1.0F, 1.0F, 1.0F, 1.0F}};
  std::array<float, 4> zone_sector_scale_{{1.0F, 1.0F, 1.0F, 1.0F}};
  std::array<int, 4> zone_first_ring_{{0, 0, 0, 0}};
  float max_r2_ = 0.0F;
  std::vector<int> ring_base_;
  std::vector<int> ring_zone_;
  std::vector<BinMeta> metas_;
  int column_dim_ = 0;

  // Per-frame state (buffers are reused between frames to avoid allocations).
  const float * data_ = nullptr;
  std::size_t stride_ = 0;
  std::vector<float> leveled_;
  Plane nominal_;   // plane under the chassis, in the levelled frame
  Stats stats_;
  std::vector<std::uint8_t> labels_;
  std::vector<float> heights_;
  std::vector<int> point_bin_;
  std::vector<std::size_t> bin_count_;
  std::vector<std::size_t> cursor_;
  std::vector<std::uint32_t> bin_points_;
  std::vector<Plane> effective_;
  std::vector<BinStatus> status_;
  std::vector<std::uint8_t> valid_fit_;
  std::vector<std::uint8_t> candidate_;
  std::vector<Plane> secondary_;
  std::vector<std::uint8_t> has_secondary_;
  std::vector<std::uint8_t> column_;
  std::vector<Eigen::Vector3f> local_;
  std::vector<float> z_scratch_;
  std::vector<float> surface_heights_;
  std::vector<std::pair<float, float>> column_span_;   // min / max height per XY column
};

}  // namespace mid360_nav_bringup
