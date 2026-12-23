// Static-map background subtraction + grid clustering + Kalman multi-object
// tracking for dynamic obstacles (enemy / ally robots, moved objects).
//
// Header-only C++17; depends on Eigen3 and nlohmann_json only (no ROS / PCL),
// so the whole pipeline is unit testable. All inputs are in the map frame.
//
//   1. StaticMapIndex: voxel-downsampled static map in a hashed grid with cell
//      size == query radius, so subtraction checks at most 27 cells per point.
//      Map points on horizontal surfaces (floor, ramps, decks) remove only scan
//      points up to `floor_clearance` above that surface; walls and other
//      structure remove everything within `static_bg_radius`. A low robot on a
//      mapped floor therefore keeps its full height.
//   2. ClusterPoints: O(N) XY grid hash + 8-connected flood fill; clusters are
//      gated on point count, XY diameter and vertical extent (robot sized).
//   3. MultiObjectTracker: 4-state constant-velocity Kalman filter per track,
//      Mahalanobis + Euclidean gating, minimum-cost (Hungarian) assignment,
//      tentative -> confirmed after `confirm_hits`, coasting for at most
//      `max_coast_s` seconds and `max_misses` frames, speed clamping and a
//      [0, 1] confidence score.
//   4. TracksToJson: exact `/perception/dynamic_obstacles` contract schema.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <nlohmann/json.hpp>

namespace mid360_nav_bringup
{

struct DynamicTrackerParams
{
  // Background subtraction.
  double static_bg_radius = 0.30;
  double static_map_voxel = 0.10;
  double floor_clearance = 0.08;     // removed height above mapped floors [m]

  // Clustering.
  double cluster_cell = 0.20;
  int min_cluster_points = 8;
  int max_cluster_points = 20000;
  double min_cluster_diameter = 0.15;
  double max_cluster_diameter = 1.20;
  double min_cluster_height = 0.15;
  double max_cluster_height = 1.10;

  // Tracking.
  double max_gate = 1.2;             // Euclidean gate [m]
  double mahalanobis_gate = 13.8;    // chi2(2 dof) 99.9 %
  int confirm_hits = 2;
  int max_misses = 5;
  double max_coast_s = 0.5;          // max age of the last detection [s]
  double max_speed = 5.0;            // [m/s]
  double accel_noise = 2.0;          // white-noise acceleration std [m/s^2]
  double meas_noise = 0.06;          // position measurement std [m]
  double init_vel_std = 2.5;         // initial velocity std [m/s]
  double max_dt = 1.0;               // larger gaps reset the tracker [s]
  double min_radius = 0.15;
  double max_radius = 0.80;
  std::vector<double> prediction_horizons{0.5, 1.0, 1.5};
};

namespace detail
{
inline std::uint64_t PackKey(std::int64_t ix, std::int64_t iy, std::int64_t iz)
{
  constexpr std::int64_t kOffset = 1 << 20;
  constexpr std::uint64_t kMask = (1ULL << 21) - 1ULL;
  return ((static_cast<std::uint64_t>(ix + kOffset) & kMask) << 42) |
         ((static_cast<std::uint64_t>(iy + kOffset) & kMask) << 21) |
         (static_cast<std::uint64_t>(iz + kOffset) & kMask);
}

// Minimum-cost assignment (Hungarian / Kuhn-Munkres with potentials, O(n^2 m)).
// `cost` is a row-major rows x cols matrix with rows <= cols; returns the column
// of every row. Deterministic for equal costs.
inline std::vector<std::size_t> SolveAssignment(
  const std::vector<double> & cost, std::size_t rows, std::size_t cols)
{
  if (rows > cols || cost.size() != rows * cols) {
    throw std::invalid_argument("SolveAssignment: need rows <= cols and a full cost matrix");
  }
  constexpr double kInf = std::numeric_limits<double>::infinity();
  // 1-based; column 0 is the virtual start column, row 0 means "unassigned".
  std::vector<double> row_potential(rows + 1, 0.0);
  std::vector<double> col_potential(cols + 1, 0.0);
  std::vector<std::size_t> row_of(cols + 1, 0);
  std::vector<std::size_t> previous(cols + 1, 0);
  for (std::size_t row = 1; row <= rows; ++row) {
    row_of[0] = row;
    std::size_t col = 0;
    std::vector<double> slack(cols + 1, kInf);
    std::vector<std::uint8_t> used(cols + 1, 0);
    do {
      used[col] = 1;
      const std::size_t r = row_of[col];
      double delta = kInf;
      std::size_t next = 0;
      for (std::size_t c = 1; c <= cols; ++c) {
        if (used[c]) {
          continue;
        }
        const double reduced =
          cost[(r - 1) * cols + (c - 1)] - row_potential[r] - col_potential[c];
        if (reduced < slack[c]) {
          slack[c] = reduced;
          previous[c] = col;
        }
        if (slack[c] < delta) {
          delta = slack[c];
          next = c;
        }
      }
      for (std::size_t c = 0; c <= cols; ++c) {
        if (used[c]) {
          row_potential[row_of[c]] += delta;
          col_potential[c] -= delta;
        } else {
          slack[c] -= delta;
        }
      }
      col = next;
    } while (row_of[col] != 0);
    while (col != 0) {
      row_of[col] = row_of[previous[col]];
      col = previous[col];
    }
  }
  std::vector<std::size_t> column(rows, 0);
  for (std::size_t c = 1; c <= cols; ++c) {
    if (row_of[c] != 0) {
      column[row_of[c] - 1] = c - 1;
    }
  }
  return column;
}
}  // namespace detail

class StaticMapIndex
{
public:
  StaticMapIndex() = default;

  // Builds the index; returns the number of retained (voxelized) points.
  std::size_t Build(
    const std::vector<Eigen::Vector3f> & points, double radius, double voxel,
    double floor_clearance)
  {
    if (!(radius > 0.0) || !(voxel > 0.0) || !(floor_clearance >= 0.0)) {
      throw std::invalid_argument(
              "StaticMapIndex: radius and voxel must be positive, floor_clearance >= 0");
    }
    floor_clearance_ = static_cast<float>(floor_clearance);
    radius_ = static_cast<float>(radius);
    radius_sq_ = radius_ * radius_;
    cell_ = radius_;
    // Voxel-grid centroid downsampling.
    std::unordered_map<std::uint64_t, std::pair<Eigen::Vector3d, int>> voxels;
    voxels.reserve(points.size() / 2 + 1);
    const auto inv_voxel = 1.0 / voxel;
    for (const auto & p : points) {
      if (!p.allFinite()) {
        continue;
      }
      const auto key = detail::PackKey(
        static_cast<std::int64_t>(std::floor(p.x() * inv_voxel)),
        static_cast<std::int64_t>(std::floor(p.y() * inv_voxel)),
        static_cast<std::int64_t>(std::floor(p.z() * inv_voxel)));
      auto & acc = voxels[key];
      if (acc.second == 0) {
        acc.first.setZero();
      }
      acc.first += p.cast<double>();
      ++acc.second;
    }
    std::vector<std::pair<std::uint64_t, Eigen::Vector3f>> keyed;
    keyed.reserve(voxels.size());
    for (const auto & kv : voxels) {
      const Eigen::Vector3f c = (kv.second.first / kv.second.second).cast<float>();
      keyed.emplace_back(CellKey(c), c);
    }
    std::sort(keyed.begin(), keyed.end(), [](const auto & a, const auto & b) {
        if (a.first != b.first) {
          return a.first < b.first;
        }
        return std::make_tuple(a.second.x(), a.second.y(), a.second.z()) <
               std::make_tuple(b.second.x(), b.second.y(), b.second.z());
      });
    points_.clear();
    points_.reserve(keyed.size());
    cells_.clear();
    cells_.reserve(keyed.size());
    for (std::size_t i = 0; i < keyed.size(); ++i) {
      if (i == 0 || keyed[i].first != keyed[i - 1].first) {
        cells_[keyed[i].first] = {static_cast<std::uint32_t>(i), 0U};
      }
      ++cells_[keyed[i].first].second;
      points_.push_back(keyed[i].second);
    }
    ClassifyFloor(static_cast<float>(voxel));
    return points_.size();
  }

  bool empty() const { return points_.empty(); }
  std::size_t size() const { return points_.size(); }

  // True when `p` belongs to the static map: within `radius` of mapped structure,
  // or not higher than floor_clearance above the nearest mapped floor surface.
  bool IsStatic(const Eigen::Vector3f & p) const
  {
    bool near_structure = false;
    std::uint32_t floor = kNone;
    float floor_distance_sq = radius_sq_;
    ForEachCandidate(p, radius_, radius_, [&](std::uint32_t k) {
        const Eigen::Vector3f offset = points_[k] - p;
        if (IsFloor(k)) {
          const float distance_sq = offset.head<2>().squaredNorm();
          if (distance_sq <= floor_distance_sq && std::fabs(offset.z()) <= radius_) {
            floor_distance_sq = distance_sq;
            floor = k;
          }
        } else if (offset.squaredNorm() <= radius_sq_) {
          near_structure = true;
        }
        return !near_structure;
      });
    return near_structure ||
           (floor != kNone && (p - points_[floor]).dot(normals_[floor]) <= floor_clearance_);
  }

private:
  static constexpr std::uint32_t kNone = std::numeric_limits<std::uint32_t>::max();

  // Structure points have a zero normal.
  bool IsFloor(std::uint32_t k) const { return normals_[k].z() > 0.0F; }

  // Calls `visit(index)` for the points of every cell overlapping the box
  // p +- (reach_xy, reach_xy, reach_z) until it returns false.
  template<typename Visitor>
  void ForEachCandidate(
    const Eigen::Vector3f & p, float reach_xy, float reach_z, Visitor visit) const
  {
    const auto cell = [this](float v) {return static_cast<std::int64_t>(std::floor(v / cell_));};
    for (std::int64_t ix = cell(p.x() - reach_xy); ix <= cell(p.x() + reach_xy); ++ix) {
      for (std::int64_t iy = cell(p.y() - reach_xy); iy <= cell(p.y() + reach_xy); ++iy) {
        for (std::int64_t iz = cell(p.z() - reach_z); iz <= cell(p.z() + reach_z); ++iz) {
          const auto it = cells_.find(detail::PackKey(ix, iy, iz));
          if (it == cells_.end()) {
            continue;
          }
          const std::uint32_t end = it->second.first + it->second.second;
          for (std::uint32_t k = it->second.first; k < end; ++k) {
            if (!visit(k)) {
              return;
            }
          }
        }
      }
    }
  }

  // Marks points on flat, near-horizontal surfaces as floor and stores their
  // surface normal. Everything else, including isolated points, is structure.
  void ClassifyFloor(float voxel)
  {
    constexpr float kMinNormalZ = 0.82F;     // <= 35 deg
    constexpr float kMaxRoughness = 0.04F;   // [m]
    constexpr int kMinNeighbors = 5;
    // Wall-like: other map points directly above or below. Floors under a bridge
    // are further than max_dz from the deck.
    const float column_radius = 1.2F * voxel;
    const float min_dz = 1.5F * voxel;
    const float max_dz = 5.0F * voxel;
    const float patch_radius = 2.5F * voxel;
    std::vector<std::uint8_t> vertical(points_.size(), 0);
    for (std::uint32_t i = 0; i < points_.size(); ++i) {
      ForEachCandidate(points_[i], column_radius, max_dz, [&](std::uint32_t k) {
          const Eigen::Vector3f offset = points_[k] - points_[i];
          const float dz = std::fabs(offset.z());
          vertical[i] = dz >= min_dz && dz <= max_dz && offset.head<2>().norm() <= column_radius;
          return vertical[i] == 0;
        });
    }
    normals_.assign(points_.size(), Eigen::Vector3f::Zero());
    for (std::uint32_t i = 0; i < points_.size(); ++i) {
      if (vertical[i]) {
        continue;
      }
      Eigen::Vector3f sum = Eigen::Vector3f::Zero();
      Eigen::Matrix3f sum_sq = Eigen::Matrix3f::Zero();
      int n = 0;
      ForEachCandidate(points_[i], patch_radius, min_dz, [&](std::uint32_t k) {
          const Eigen::Vector3f offset = points_[k] - points_[i];
          if (!vertical[k] && std::fabs(offset.z()) <= min_dz &&
          offset.head<2>().norm() <= patch_radius)
          {
            sum += offset;
            sum_sq += offset * offset.transpose();
            ++n;
          }
          return true;
        });
      if (n < kMinNeighbors) {
        continue;
      }
      const Eigen::Vector3f mean = sum / static_cast<float>(n);
      const Eigen::Matrix3f cov = sum_sq / static_cast<float>(n) - mean * mean.transpose();
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(cov);
      Eigen::Vector3f normal = solver.eigenvectors().col(0);
      if (normal.z() < 0.0F) {
        normal = -normal;
      }
      // A line of points has no unique normal: require spread in two directions.
      if (solver.info() == Eigen::Success && normal.z() >= kMinNormalZ &&
        solver.eigenvalues()(0) <= kMaxRoughness * kMaxRoughness &&
        solver.eigenvalues()(1) >= 0.25F * voxel * voxel)
      {
        normals_[i] = normal;
      }
    }
  }

  std::uint64_t CellKey(const Eigen::Vector3f & p) const
  {
    return detail::PackKey(
      static_cast<std::int64_t>(std::floor(p.x() / cell_)),
      static_cast<std::int64_t>(std::floor(p.y() / cell_)),
      static_cast<std::int64_t>(std::floor(p.z() / cell_)));
  }

  float radius_ = 0.3F;
  float radius_sq_ = 0.09F;
  float cell_ = 0.3F;
  float floor_clearance_ = 0.08F;
  std::vector<Eigen::Vector3f> points_;
  std::vector<Eigen::Vector3f> normals_;   // floor surface normal; zero for structure
  std::unordered_map<std::uint64_t, std::pair<std::uint32_t, std::uint32_t>> cells_;
};

struct ObstacleCluster
{
  Eigen::Vector3f center = Eigen::Vector3f::Zero();   // XY bbox centre, mean Z
  Eigen::Vector2f min_xy = Eigen::Vector2f::Zero();
  Eigen::Vector2f max_xy = Eigen::Vector2f::Zero();
  float min_z = 0.0F;
  float max_z = 0.0F;
  float radius = 0.0F;
  std::vector<std::uint32_t> indices;   // indices into the clustered point vector
};

// O(N) XY grid flood fill (8-connected). Deterministic: clusters are emitted in
// ascending cell-key order of their first cell.
inline std::vector<ObstacleCluster> ClusterPoints(
  const std::vector<Eigen::Vector3f> & points, const DynamicTrackerParams & params)
{
  std::vector<ObstacleCluster> clusters;
  if (points.empty()) {
    return clusters;
  }
  const double inv_cell = 1.0 / params.cluster_cell;
  std::vector<std::pair<std::uint64_t, std::uint32_t>> keyed;
  keyed.reserve(points.size());
  for (std::uint32_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    if (!p.allFinite()) {
      continue;
    }
    keyed.emplace_back(
      detail::PackKey(
        static_cast<std::int64_t>(std::floor(p.x() * inv_cell)),
        static_cast<std::int64_t>(std::floor(p.y() * inv_cell)), 0), i);
  }
  std::sort(keyed.begin(), keyed.end());
  struct Cell
  {
    std::uint64_t key;
    std::uint32_t begin;
    std::uint32_t end;
  };
  std::vector<Cell> cells;
  std::unordered_map<std::uint64_t, std::uint32_t> lookup;
  lookup.reserve(keyed.size());
  for (std::uint32_t k = 0; k < keyed.size(); ++k) {
    if (k == 0 || keyed[k].first != keyed[k - 1].first) {
      lookup[keyed[k].first] = static_cast<std::uint32_t>(cells.size());
      cells.push_back({keyed[k].first, k, k + 1});
    } else {
      cells.back().end = k + 1;
    }
  }
  constexpr std::int64_t kOffset = 1 << 20;
  constexpr std::uint64_t kMask = (1ULL << 21) - 1ULL;
  std::vector<std::uint8_t> visited(cells.size(), 0);
  std::vector<std::uint32_t> frontier;
  for (std::uint32_t seed = 0; seed < cells.size(); ++seed) {
    if (visited[seed]) {
      continue;
    }
    ObstacleCluster cluster;
    frontier.assign(1, seed);
    visited[seed] = 1;
    while (!frontier.empty()) {
      const std::uint32_t c = frontier.back();
      frontier.pop_back();
      for (std::uint32_t k = cells[c].begin; k < cells[c].end; ++k) {
        cluster.indices.push_back(keyed[k].second);
      }
      const auto ix = static_cast<std::int64_t>((cells[c].key >> 42) & kMask) - kOffset;
      const auto iy = static_cast<std::int64_t>((cells[c].key >> 21) & kMask) - kOffset;
      for (std::int64_t dx = -1; dx <= 1; ++dx) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const auto it = lookup.find(detail::PackKey(ix + dx, iy + dy, 0));
          if (it != lookup.end() && !visited[it->second]) {
            visited[it->second] = 1;
            frontier.push_back(it->second);
          }
        }
      }
    }
    if (cluster.indices.size() < static_cast<std::size_t>(params.min_cluster_points) ||
      cluster.indices.size() > static_cast<std::size_t>(params.max_cluster_points))
    {
      continue;
    }
    std::sort(cluster.indices.begin(), cluster.indices.end());
    Eigen::Vector2f lo = points[cluster.indices.front()].head<2>();
    Eigen::Vector2f hi = lo;
    float zmin = points[cluster.indices.front()].z();
    float zmax = zmin;
    double zsum = 0.0;
    for (const auto idx : cluster.indices) {
      const auto & p = points[idx];
      lo = lo.cwiseMin(p.head<2>());
      hi = hi.cwiseMax(p.head<2>());
      zmin = std::min(zmin, p.z());
      zmax = std::max(zmax, p.z());
      zsum += p.z();
    }
    const Eigen::Vector2f extent = hi - lo;
    const float diameter = extent.maxCoeff();
    const float height = zmax - zmin;
    if (diameter < params.min_cluster_diameter || diameter > params.max_cluster_diameter ||
      height < params.min_cluster_height || height > params.max_cluster_height)
    {
      continue;
    }
    cluster.min_xy = lo;
    cluster.max_xy = hi;
    cluster.min_z = zmin;
    cluster.max_z = zmax;
    const Eigen::Vector2f mid = 0.5F * (lo + hi);
    cluster.center = Eigen::Vector3f(
      mid.x(), mid.y(), static_cast<float>(zsum / static_cast<double>(cluster.indices.size())));
    cluster.radius = std::clamp(
      0.5F * extent.norm(), static_cast<float>(params.min_radius),
      static_cast<float>(params.max_radius));
    clusters.push_back(std::move(cluster));
  }
  return clusters;
}

struct TrackPrediction
{
  double dt = 0.0;
  double x = 0.0;
  double y = 0.0;
};

struct TrackOutput
{
  int id = 0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double radius = 0.0;
  double confidence = 0.0;
  int cluster = -1;   // index into the current frame's clusters, -1 when coasting
  std::vector<TrackPrediction> predictions;
};

class MultiObjectTracker
{
public:
  using Vector4 = Eigen::Matrix<double, 4, 1>;
  using Matrix4 = Eigen::Matrix<double, 4, 4>;

  struct Track
  {
    int id = 0;
    Vector4 state = Vector4::Zero();
    Matrix4 cov = Matrix4::Identity();
    double z = 0.0;
    double radius = 0.3;
    int hits = 0;
    int misses = 0;
    double last_seen_stamp_s = 0.0;   // stamp of the last associated detection
    int cluster = -1;
  };

  explicit MultiObjectTracker(const DynamicTrackerParams & params = DynamicTrackerParams())
  : params_(params) {}

  void Reset()
  {
    tracks_.clear();
    have_stamp_ = false;
  }

  const std::vector<Track> & tracks() const { return tracks_; }

  // Runs one predict/associate/update cycle at `stamp_s` (seconds).
  void Step(const std::vector<ObstacleCluster> & detections, double stamp_s)
  {
    double dt = have_stamp_ ? stamp_s - last_stamp_ : 0.0;
    if (have_stamp_ && (dt < 0.0 || dt > params_.max_dt)) {
      tracks_.clear();
      dt = 0.0;
    }
    have_stamp_ = true;
    last_stamp_ = stamp_s;
    for (auto & track : tracks_) {
      Predict(track, dt);
      track.cluster = -1;
    }

    const std::vector<int> assignment = Associate(detections);
    std::vector<std::uint8_t> det_used(detections.size(), 0);
    for (std::size_t t = 0; t < tracks_.size(); ++t) {
      if (assignment[t] < 0) {
        ++tracks_[t].misses;
        continue;
      }
      det_used[static_cast<std::size_t>(assignment[t])] = 1;
      Update(tracks_[t], detections[static_cast<std::size_t>(assignment[t])], stamp_s);
      tracks_[t].cluster = assignment[t];
    }
    // Delete stale tracks: tentative tracks die on their first miss.
    tracks_.erase(
      std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & tr) {
        const bool confirmed = tr.hits >= params_.confirm_hits;
        return confirmed ? tr.misses > params_.max_misses || IsExpired(tr, stamp_s) :
               tr.misses > 0;
      }),
      tracks_.end());
    for (std::size_t d = 0; d < detections.size(); ++d) {
      if (!det_used[d]) {
        tracks_.push_back(Birth(detections[d], static_cast<int>(d), stamp_s));
      }
    }
  }

  // Drops tracks last seen more than max_coast_s before `now_s`, without running
  // a tracking cycle (input stalled). Returns true when any track was dropped.
  bool ExpireStale(double now_s)
  {
    const auto keep_end = std::remove_if(
      tracks_.begin(), tracks_.end(), [&](const Track & tr) {return IsExpired(tr, now_s);});
    const bool dropped = keep_end != tracks_.end();
    tracks_.erase(keep_end, tracks_.end());
    return dropped;
  }

  // Confirmed tracks with forward predictions.
  std::vector<TrackOutput> Outputs() const
  {
    std::vector<TrackOutput> out;
    for (const auto & tr : tracks_) {
      if (tr.hits < params_.confirm_hits) {
        continue;
      }
      TrackOutput o;
      o.id = tr.id;
      o.x = tr.state(0);
      o.y = tr.state(1);
      o.z = tr.z;
      o.vx = tr.state(2);
      o.vy = tr.state(3);
      o.radius = tr.radius;
      o.cluster = tr.cluster;
      const double hit_score = std::min(1.0, static_cast<double>(tr.hits) /
          static_cast<double>(params_.confirm_hits + 3));
      const double miss_score = 1.0 - static_cast<double>(tr.misses) /
        static_cast<double>(params_.max_misses + 1);
      const double pos_std = std::sqrt(std::max(0.0, 0.5 * (tr.cov(0, 0) + tr.cov(1, 1))));
      const double precision_score = 1.0 / (1.0 + 2.0 * pos_std);
      o.confidence = std::clamp(hit_score * miss_score * precision_score, 0.0, 1.0);
      for (const double h : params_.prediction_horizons) {
        o.predictions.push_back({h, o.x + o.vx * h, o.y + o.vy * h});
      }
      out.push_back(std::move(o));
    }
    return out;
  }

private:
  bool IsExpired(const Track & tr, double now_s) const
  {
    return now_s - tr.last_seen_stamp_s > params_.max_coast_s + 1e-6;
  }

  // Detection index per track, or -1. Minimises the summed squared Mahalanobis
  // distance over all gated pairs, charging `mahalanobis_gate` for every track
  // and every detection left unmatched, so one close pair cannot starve another
  // track of its only candidate.
  std::vector<int> Associate(const std::vector<ObstacleCluster> & detections) const
  {
    const std::size_t rows = tracks_.size();
    const std::size_t cols = detections.size() + rows;   // one "unmatched" slot per track
    std::vector<int> assignment(rows, -1);
    if (rows == 0 || detections.empty()) {
      return assignment;
    }
    constexpr double kForbidden = 1e9;
    const double unmatched_pair = 2.0 * params_.mahalanobis_gate;
    std::vector<double> cost(rows * cols, kForbidden);
    const double r2 = params_.meas_noise * params_.meas_noise;
    for (std::size_t t = 0; t < rows; ++t) {
      const auto & tr = tracks_[t];
      cost[t * cols + detections.size() + t] = 0.0;
      Eigen::Matrix2d s = tr.cov.topLeftCorner<2, 2>();
      s(0, 0) += r2;
      s(1, 1) += r2;
      const Eigen::Matrix2d s_inv = s.inverse();
      for (std::size_t d = 0; d < detections.size(); ++d) {
        const Eigen::Vector2d innovation(
          detections[d].center.x() - tr.state(0), detections[d].center.y() - tr.state(1));
        const double d2 = innovation.dot(s_inv * innovation);
        if (innovation.norm() <= params_.max_gate && d2 <= params_.mahalanobis_gate) {
          cost[t * cols + d] = d2 - unmatched_pair;
        }
      }
    }
    const auto column = detail::SolveAssignment(cost, rows, cols);
    for (std::size_t t = 0; t < rows; ++t) {
      if (column[t] < detections.size() && cost[t * cols + column[t]] < kForbidden) {
        assignment[t] = static_cast<int>(column[t]);
      }
    }
    return assignment;
  }

  void Predict(Track & tr, double dt) const
  {
    if (dt <= 0.0) {
      return;
    }
    Matrix4 f = Matrix4::Identity();
    f(0, 2) = dt;
    f(1, 3) = dt;
    const double q = params_.accel_noise * params_.accel_noise;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    Matrix4 qm = Matrix4::Zero();
    qm(0, 0) = qm(1, 1) = q * dt3 / 3.0;
    qm(0, 2) = qm(2, 0) = qm(1, 3) = qm(3, 1) = q * dt2 / 2.0;
    qm(2, 2) = qm(3, 3) = q * dt;
    tr.state = f * tr.state;
    tr.cov = f * tr.cov * f.transpose() + qm;
  }

  void Update(Track & tr, const ObstacleCluster & det, double stamp_s) const
  {
    Eigen::Matrix<double, 2, 4> h = Eigen::Matrix<double, 2, 4>::Zero();
    h(0, 0) = 1.0;
    h(1, 1) = 1.0;
    const double r2 = params_.meas_noise * params_.meas_noise;
    Eigen::Matrix2d s = h * tr.cov * h.transpose();
    s(0, 0) += r2;
    s(1, 1) += r2;
    const Eigen::Matrix<double, 4, 2> k = tr.cov * h.transpose() * s.inverse();
    const Eigen::Vector2d innovation(
      det.center.x() - tr.state(0), det.center.y() - tr.state(1));
    tr.state += k * innovation;
    // Joseph form keeps the covariance symmetric positive definite.
    const Matrix4 ikh = Matrix4::Identity() - k * h;
    tr.cov = ikh * tr.cov * ikh.transpose() + k * (r2 * Eigen::Matrix2d::Identity()) * k.transpose();
    ClampSpeed(tr);
    tr.z = 0.7 * tr.z + 0.3 * det.center.z();
    tr.radius = 0.7 * tr.radius + 0.3 * det.radius;
    ++tr.hits;
    tr.misses = 0;
    tr.last_seen_stamp_s = stamp_s;
  }

  void ClampSpeed(Track & tr) const
  {
    const double speed = std::hypot(tr.state(2), tr.state(3));
    if (speed > params_.max_speed && speed > 0.0) {
      const double scale = params_.max_speed / speed;
      tr.state(2) *= scale;
      tr.state(3) *= scale;
    }
  }

  Track Birth(const ObstacleCluster & det, int cluster_index, double stamp_s)
  {
    Track tr;
    tr.id = next_id_++;
    tr.state << det.center.x(), det.center.y(), 0.0, 0.0;
    const double p = params_.meas_noise * params_.meas_noise;
    const double v = params_.init_vel_std * params_.init_vel_std;
    tr.cov = Matrix4::Zero();
    tr.cov(0, 0) = tr.cov(1, 1) = p;
    tr.cov(2, 2) = tr.cov(3, 3) = v;
    tr.z = det.center.z();
    tr.radius = det.radius;
    tr.hits = 1;
    tr.misses = 0;
    tr.last_seen_stamp_s = stamp_s;
    tr.cluster = cluster_index;
    return tr;
  }

  DynamicTrackerParams params_;
  std::vector<Track> tracks_;
  int next_id_ = 1;
  bool have_stamp_ = false;
  double last_stamp_ = 0.0;
};

// Full pipeline: background subtraction -> clustering -> tracking.
class DynamicObstacleTracker
{
public:
  explicit DynamicObstacleTracker(const DynamicTrackerParams & params = DynamicTrackerParams())
  : params_(params), mot_(params)
  {
    if (!(params.static_bg_radius > 0.0) || !(params.static_map_voxel > 0.0) ||
      !(params.floor_clearance >= 0.0) || !(params.max_coast_s > 0.0) ||
      !(params.cluster_cell > 0.0) || params.min_cluster_points < 1 ||
      params.max_cluster_points < params.min_cluster_points ||
      params.min_cluster_diameter > params.max_cluster_diameter ||
      params.min_cluster_height > params.max_cluster_height || !(params.max_gate > 0.0) ||
      !(params.mahalanobis_gate > 0.0) || params.confirm_hits < 1 || params.max_misses < 0 ||
      !(params.max_speed > 0.0) || !(params.accel_noise > 0.0) || !(params.meas_noise > 0.0) ||
      !(params.init_vel_std > 0.0) || !(params.max_dt > 0.0))
    {
      throw std::invalid_argument("DynamicObstacleTracker: invalid parameters");
    }
  }

  const DynamicTrackerParams & params() const { return params_; }

  std::size_t SetStaticMap(const std::vector<Eigen::Vector3f> & map_points)
  {
    return static_map_.Build(
      map_points, params_.static_bg_radius, params_.static_map_voxel, params_.floor_clearance);
  }

  bool HasStaticMap() const { return !static_map_.empty(); }

  // Points that do not belong to the static map (see StaticMapIndex::IsStatic).
  std::vector<Eigen::Vector3f> SubtractBackground(const std::vector<Eigen::Vector3f> & scan) const
  {
    std::vector<Eigen::Vector3f> dynamic_points;
    dynamic_points.reserve(scan.size() / 4 + 1);
    for (const auto & p : scan) {
      if (p.allFinite() && !static_map_.IsStatic(p)) {
        dynamic_points.push_back(p);
      }
    }
    return dynamic_points;
  }

  // One full cycle; the dynamic points and clusters stay available afterwards.
  const std::vector<TrackOutput> & Process(
    const std::vector<Eigen::Vector3f> & scan_map_frame, double stamp_s)
  {
    dynamic_points_ = SubtractBackground(scan_map_frame);
    clusters_ = ClusterPoints(dynamic_points_, params_);
    mot_.Step(clusters_, stamp_s);
    outputs_ = mot_.Outputs();
    return outputs_;
  }

  // Input stalled at `now_s`: drops tracks not seen for max_coast_s. Returns true
  // when outputs() changed; the remaining tracks keep their last estimate.
  bool ExpireStale(double now_s)
  {
    if (!mot_.ExpireStale(now_s)) {
      return false;
    }
    outputs_ = mot_.Outputs();
    return true;
  }

  void Reset() { mot_.Reset(); }

  const std::vector<Eigen::Vector3f> & dynamic_points() const { return dynamic_points_; }
  const std::vector<ObstacleCluster> & clusters() const { return clusters_; }
  const std::vector<TrackOutput> & outputs() const { return outputs_; }
  const MultiObjectTracker & tracker() const { return mot_; }

private:
  DynamicTrackerParams params_;
  StaticMapIndex static_map_;
  MultiObjectTracker mot_;
  std::vector<Eigen::Vector3f> dynamic_points_;
  std::vector<ObstacleCluster> clusters_;
  std::vector<TrackOutput> outputs_;
};

// `/perception/dynamic_obstacles` JSON (contract section 2.2).
inline nlohmann::json TracksToJson(
  const std::vector<TrackOutput> & tracks, double stamp_s, const std::string & frame_id)
{
  nlohmann::json root;
  root["stamp_s"] = stamp_s;
  root["frame_id"] = frame_id;
  root["obstacles"] = nlohmann::json::array();
  for (const auto & t : tracks) {
    nlohmann::json obstacle;
    obstacle["id"] = t.id;
    obstacle["x"] = t.x;
    obstacle["y"] = t.y;
    obstacle["z"] = t.z;
    obstacle["vx"] = t.vx;
    obstacle["vy"] = t.vy;
    obstacle["radius"] = t.radius;
    obstacle["confidence"] = t.confidence;
    obstacle["predictions"] = nlohmann::json::array();
    for (const auto & p : t.predictions) {
      obstacle["predictions"].push_back({{"dt", p.dt}, {"x", p.x}, {"y", p.y}});
    }
    root["obstacles"].push_back(std::move(obstacle));
  }
  return root;
}

}  // namespace mid360_nav_bringup
