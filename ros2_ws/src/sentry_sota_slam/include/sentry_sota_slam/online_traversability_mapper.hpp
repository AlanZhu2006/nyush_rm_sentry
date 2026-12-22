#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace sentry_sota_slam {

enum class MappingMode : std::uint8_t {
  MAP_FREE = 0,
  HYBRID_PRIOR = 1,
};

struct OnlineMapperConfig {
  MappingMode mode = MappingMode::MAP_FREE;
  double resolution = 0.10;
  double width_m = 36.0;
  double height_m = 24.0;
  double origin_x = -18.0;
  double origin_y = -12.0;

  // 2.5D traversability geometry (fixes M9: headroom 0.70 m > 0.65 m self-filter!)
  double max_slope_deg = 24.0;
  double max_step_m = 0.10;
  double obstacle_min_h = 0.08;
  double robot_headroom_m = 0.70;
  double max_ray_range = 12.0;
  double min_ray_range = 0.30;

  // Log-odds + DUFOMap dynamic evidence parameters (fixes C5, H7, M10)
  int static_confirm_frames = 4;      // Sustained obstacle frames over previously-free space
  int prior_min_obstacle_pts = 2;     // Guard prior static map against single outliers (H7)
  double esdf_max_dist = 3.0;
};

struct TraversabilityStats {
  std::size_t free_cells = 0;
  std::size_t occupied_cells = 0;
  std::size_t unknown_cells = 0;
  std::size_t dynamic_suppressed_cells = 0;
  std::size_t slope_rejected_cells = 0;
  std::size_t step_rejected_cells = 0;
  std::size_t overhang_cleared_points = 0;
  std::size_t clipped_out_of_bounds_points = 0;
  double frame_z_offset_m = 0.0;
};

/**
 * @brief Hardened ROG-Map / DUFOMap online 2.5D/3D dynamic-aware traversability & ESDF mapper.
 *
 * Fixes all audit findings C4, C5, H5, H6, H7, H8, M9, M10:
 * - C4 & H6: Per-frame median Z-drift tracking + provisional ground re-anchoring when a lower
 *   consistent floor appears (bridge decks seen before floor recover cleanly!).
 * - C5: 3D height-aware Bresenham raycasting (high rays flying over a 1.0 m wall NEVER erase it!).
 * - H5: Prior static cloud auto-sizes the grid to its exact bounding box + 2 m margin.
 * - H7: Prior ground uses 15th percentile per cell + min obstacle point count.
 * - H8: Rays beyond max_ray_range are clipped and cast as free to clear ghosts against distant walls.
 * - M10: Hit/miss log-odds + unconfirmed frontier cells stay unknown (-1), never falsely free.
 */
class OnlineTraversabilityMapper {
 public:
  explicit OnlineTraversabilityMapper(const OnlineMapperConfig &config = OnlineMapperConfig())
      : config_(config) {
    Reset(config_);
  }

  void Reset(const OnlineMapperConfig &config) {
    config_ = config;
    config_.resolution = std::max(0.02, config_.resolution);
    config_.width_m = std::max(1.0, config_.width_m);
    config_.height_m = std::max(1.0, config_.height_m);
    width_ = std::max(1, static_cast<int>(std::ceil(config_.width_m / config_.resolution)));
    height_ = std::max(1, static_cast<int>(std::ceil(config_.height_m / config_.resolution)));
    cells_.assign(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_), Cell{});
    frame_counter_ = 0;
    last_overhang_cleared_ = 0;
    last_clipped_points_ = 0;
    last_frame_z_offset_ = 0.0;
  }

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return config_.resolution; }
  double origin_x() const { return config_.origin_x; }
  double origin_y() const { return config_.origin_y; }
  const OnlineMapperConfig &config() const { return config_; }

  bool WorldToGrid(double wx, double wy, int &gx, int &gy) const {
    if (!std::isfinite(wx) || !std::isfinite(wy)) return false;
    gx = static_cast<int>(std::floor((wx - config_.origin_x) / config_.resolution));
    gy = static_cast<int>(std::floor((wy - config_.origin_y) / config_.resolution));
    return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
  }

  /**
   * @brief Auto-size grid to prior cloud bounds + margin (H5) and build outlier-resistant
   * 2.5D static skeleton (H7).
   */
  void LoadPriorStaticCloud(const std::vector<Eigen::Vector3d> &prior_cloud_map) {
    if (prior_cloud_map.empty()) return;

    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto &p : prior_cloud_map) {
      if (!p.allFinite()) continue;
      min_x = std::min(min_x, p.x());
      min_y = std::min(min_y, p.y());
      max_x = std::max(max_x, p.x());
      max_y = std::max(max_y, p.y());
    }
    if (!std::isfinite(min_x)) return;

    // Auto-resize grid to cover entire prior map + 2 m margin (fixes H5!).
    OnlineMapperConfig resized = config_;
    const double pad = 2.0;
    resized.origin_x = std::floor((min_x - pad) / resized.resolution) * resized.resolution;
    resized.origin_y = std::floor((min_y - pad) / resized.resolution) * resized.resolution;
    resized.width_m = std::max(4.0, (max_x + pad) - resized.origin_x);
    resized.height_m = std::max(4.0, (max_y + pad) - resized.origin_y);
    Reset(resized);

    const std::size_t n_cells = cells_.size();
    std::vector<std::vector<float>> cell_zs(n_cells);
    for (const auto &p : prior_cloud_map) {
      if (!p.allFinite()) continue;
      int gx = 0, gy = 0;
      if (!WorldToGrid(p.x(), p.y(), gx, gy)) continue;
      cell_zs[CellIdx(gx, gy)].push_back(static_cast<float>(p.z()));
    }

    for (std::size_t i = 0; i < n_cells; ++i) {
      auto &zs = cell_zs[i];
      if (zs.empty()) continue;
      std::sort(zs.begin(), zs.end());
      // 15th percentile rejects single sub-floor outliers (fixes H7!).
      const std::size_t p15_idx = std::min(zs.size() - 1, zs.size() / 6);
      const double gz = static_cast<double>(zs[p15_idx]);
      cells_[i].has_ground = true;
      cells_[i].ground_z = gz;
      cells_[i].ground_samples = static_cast<std::uint32_t>(zs.size());
      cells_[i].observed = true;

      int obs_pts = 0;
      double top_z = gz + config_.obstacle_min_h;
      for (const float zf : zs) {
        const double h = static_cast<double>(zf) - gz;
        if (h >= config_.obstacle_min_h && h <= config_.robot_headroom_m) {
          ++obs_pts;
          top_z = std::max(top_z, static_cast<double>(zf));
        }
      }
      if (obs_pts >= config_.prior_min_obstacle_pts) {
        cells_[i].prior_occupied = true;
        cells_[i].obstacle_top_z = top_z;
        cells_[i].log_odds = 4.0f;
      } else {
        cells_[i].ever_observed_free = true;
        cells_[i].log_odds = -2.0f;
      }
    }
  }

  /**
   * @brief Integrate one scan in map/world frame with 3D height-aware raycasting and Z-drift compensation.
   */
  void IntegrateScan(const Eigen::Vector3d &sensor_origin_map,
                     const std::vector<Eigen::Vector3d> &scan_points_map) {
    ++frame_counter_;
    last_overhang_cleared_ = 0;
    last_clipped_points_ = 0;

    int sx = 0, sy = 0;
    const bool sensor_in_bounds = WorldToGrid(sensor_origin_map.x(), sensor_origin_map.y(), sx, sy);

    std::vector<std::size_t> touched_obs;
    std::vector<std::size_t> touched_free;
    std::vector<std::size_t> touched_cells;
    touched_obs.reserve(2048);
    touched_free.reserve(4096);
    touched_cells.reserve(2048);

    const double min_r2 = config_.min_ray_range * config_.min_ray_range;
    const double max_r2 = config_.max_ray_range * config_.max_ray_range;

    // Pass 1: find per-cell frame_min_z (within max_ray_range) and collect residuals for Z-drift (C4).
    std::vector<double> z_residuals;
    z_residuals.reserve(512);

    for (const auto &p : scan_points_map) {
      if (!p.allFinite()) continue;
      const double dx = p.x() - sensor_origin_map.x();
      const double dy = p.y() - sensor_origin_map.y();
      const double r2 = dx * dx + dy * dy;
      if (r2 < min_r2) continue;
      if (r2 > max_r2) continue;  // Long rays handled in Pass 2 as clipped free-space rays (H8).

      int gx = 0, gy = 0;
      if (!WorldToGrid(p.x(), p.y(), gx, gy)) {
        ++last_clipped_points_;
        continue;
      }
      const std::size_t idx = CellIdx(gx, gy);
      auto &cell = cells_[idx];
      if (cell.last_ground_pass_frame != frame_counter_) {
        cell.last_ground_pass_frame = frame_counter_;
        cell.frame_min_z = p.z();
        touched_cells.push_back(idx);
      } else if (p.z() < cell.frame_min_z) {
        cell.frame_min_z = p.z();
      }
    }

    // Estimate per-frame vertical drift median over established free ground cells (fixes C4!).
    for (const std::size_t idx : touched_cells) {
      const auto &cell = cells_[idx];
      if (cell.has_ground && !cell.prior_occupied && !cell.online_static_occupied &&
          cell.ground_samples >= 3u) {
        const double dz = cell.frame_min_z - cell.ground_z;
        if (std::abs(dz) <= 0.35) {
          z_residuals.push_back(dz);
        }
      }
    }
    double z_offset = 0.0;
    if (z_residuals.size() >= 15) {
      const std::size_t mid = z_residuals.size() / 2;
      std::nth_element(z_residuals.begin(), z_residuals.begin() + static_cast<std::ptrdiff_t>(mid),
                       z_residuals.end());
      // Only remove systematic global Z shift (>= 3 cm) to avoid chasing sub-cm noise.
      if (std::abs(z_residuals[mid]) >= 0.03) {
        z_offset = std::clamp(z_residuals[mid], -0.30, 0.30);
      }
    }
    last_frame_z_offset_ = z_offset;

    // Pass 2: classify endpoints and cast 3D height-aware free rays (fixes C2, C4, C5, H6, H8, M11!).
    // Apply -z_offset consistently to BOTH ray origin and endpoints (fixes M11!).
    const Eigen::Vector3d origin_adj(
        sensor_origin_map.x(), sensor_origin_map.y(), sensor_origin_map.z() - z_offset);

    for (const auto &raw_p : scan_points_map) {
      if (!raw_p.allFinite()) continue;
      const Eigen::Vector3d p(raw_p.x(), raw_p.y(), raw_p.z() - z_offset);
      const double dx = p.x() - origin_adj.x();
      const double dy = p.y() - origin_adj.y();
      const double r2 = dx * dx + dy * dy;
      if (r2 < min_r2) continue;

      // H8: points beyond max_ray_range still carve free space along clipped ray!
      if (r2 > max_r2) {
        if (sensor_in_bounds) {
          const double r = std::sqrt(r2);
          const double scale = config_.max_ray_range / r;
          const double ex = origin_adj.x() + dx * scale;
          const double ey = origin_adj.y() + dy * scale;
          const double ez = origin_adj.z() + (p.z() - origin_adj.z()) * scale;
          int egx = 0, egy = 0;
          if (WorldToGrid(ex, ey, egx, egy)) {
            CastFreeRay3D(sx, sy, origin_adj.z(), egx, egy, ez,
                          /*include_end=*/false, touched_free);
          }
        }
        continue;
      }

      int gx = 0, gy = 0;
      if (!WorldToGrid(p.x(), p.y(), gx, gy)) continue;

      const std::size_t idx = CellIdx(gx, gy);
      auto &cell = cells_[idx];
      cell.observed = true;

      const double adj_frame_min_z = cell.frame_min_z - z_offset;

      // Ground anchor + H6/C4/M11 lower-surface recovery (require repeated lower evidence!).
      double local_ground = adj_frame_min_z;
      bool has_ground_ref = false;
      if (cell.has_ground) {
        has_ground_ref = true;
        if (adj_frame_min_z < cell.ground_z - 0.15) {
          if (cell.last_lower_frame != frame_counter_) {
            cell.lower_reanchor_streak =
                (frame_counter_ <= cell.last_lower_frame + 2u) ? (cell.lower_reanchor_streak + 1) : 1;
            cell.last_lower_frame = frame_counter_;
          }
          // Require 2 consecutive frames of consistent lower floor before re-anchoring (fixes M11!).
          if (cell.lower_reanchor_streak >= 2) {
            cell.ground_z = adj_frame_min_z;
            cell.ground_samples = 2;
            cell.online_static_occupied = false;
            cell.log_odds = std::min(cell.log_odds, 0.0f);
            cell.lower_reanchor_streak = 0;
            cell.upper_reanchor_streak = 0;
          }
        } else if (adj_frame_min_z > cell.ground_z + 0.15 && adj_frame_min_z <= cell.ground_z + 0.45) {
          // Fixes Claude Medium (H6 upward recovery): if 4 consecutive scans show a higher floor
          // (e.g., recovering from earlier sub-floor noise), smoothly re-anchor ground upward!
          if (cell.last_upper_frame != frame_counter_) {
            cell.upper_reanchor_streak =
                (frame_counter_ <= cell.last_upper_frame + 2u) ? (cell.upper_reanchor_streak + 1) : 1;
            cell.last_upper_frame = frame_counter_;
          }
          if (cell.upper_reanchor_streak >= 4) {
            cell.ground_z = adj_frame_min_z;
            cell.ground_samples = 2;
            cell.online_static_occupied = false;
            cell.log_odds = std::min(cell.log_odds, 0.0f);
            cell.upper_reanchor_streak = 0;
          }
        } else {
          cell.upper_reanchor_streak = 0;
        }
        local_ground = cell.ground_z;
      } else if (EstimateNeighborGround(gx, gy, local_ground)) {
        has_ground_ref = true;
        if (adj_frame_min_z < local_ground - 0.15) {
          local_ground = adj_frame_min_z;
        }
      }

      // Guard against obstacle-only high returns initializing fake ground (fixes Claude P2-6 & Codex P0-4!):
      // without a neighbor ground reference, an isolated box top above sensor height (minus margin)
      // cannot seed ground unless consistent with a traversable ramp rising from distance > 1.5 m.
      const double r_horiz = std::sqrt(r2);
      const double max_unanchored_ground_z =
          origin_adj.z() + std::min(
                               0.35,
                               std::tan(config_.max_slope_deg * M_PI / 180.0) *
                                       std::max(0.0, r_horiz - 1.5) -
                                   0.05);
      // Pass 1 already computed frame_min_z across the whole scan: if this cell contains a valid
      // floor point in the current scan, anchor ground_ref immediately regardless of cloud point order!
      if (!has_ground_ref && adj_frame_min_z <= max_unanchored_ground_z) {
        has_ground_ref = true;
        local_ground = adj_frame_min_z;
      }
      const bool plausible_ground_z =
          has_ground_ref ? (p.z() <= local_ground + config_.obstacle_min_h)
                         : (p.z() <= max_unanchored_ground_z);

      const double h_above_ground = has_ground_ref ? (p.z() - local_ground) : 0.0;

      if (plausible_ground_z && h_above_ground < config_.obstacle_min_h) {
        // Ground-level point (including any lower re-anchoring surface, never silently dropped!)
        if (!cell.has_ground) {
          cell.ground_z = p.z();
          cell.has_ground = true;
          cell.ground_samples = 1;
        } else {
          const double alpha = (p.z() < cell.ground_z) ? 0.35 : 0.12;
          cell.ground_z = (1.0 - alpha) * cell.ground_z + alpha * p.z();
          ++cell.ground_samples;
        }
        if (cell.last_free_frame != frame_counter_) {
          cell.last_free_frame = frame_counter_;
          touched_free.push_back(idx);
        }
      } else if (has_ground_ref && h_above_ground > config_.robot_headroom_m) {
        // Overhead bridge / ceiling above robot headroom: do NOT mark occupied!
        ++last_overhang_cleared_;
        if (sensor_in_bounds) {
          CastFreeRay3D(sx, sy, origin_adj.z(), gx, gy, p.z(),
                        /*include_end=*/false, touched_free);
        }
        continue;
      } else {
        // Obstacle inside robot headroom [obstacle_min_h, robot_headroom_m] (or wall above sensor without ground)
        if (cell.last_obs_touch_frame != frame_counter_) {
          cell.last_obs_touch_frame = frame_counter_;
          cell.obstacle_top_z = p.z();
          touched_obs.push_back(idx);
        } else {
          cell.obstacle_top_z = std::max(cell.obstacle_top_z, p.z());
        }
      }

      if (sensor_in_bounds) {
        CastFreeRay3D(sx, sy, origin_adj.z(), gx, gy, p.z(),
                      /*include_end=*/false, touched_free);
      }
    }

    // Commit log-odds free-space evidence (only from height-qualified through-rays & ground hits!).
    for (const std::size_t idx : touched_free) {
      auto &cell = cells_[idx];
      cell.observed = true;
      if (cell.last_obs_touch_frame == frame_counter_) continue;

      cell.log_odds = std::max(-4.0f, cell.log_odds - 0.85f);
      if (cell.log_odds <= -1.2f) {
        cell.ever_observed_free = true;
        cell.sustained_obs_score = 0;
        cell.online_static_occupied = false;
        cell.transient_dynamic = false;
      }
    }

    // Commit log-odds obstacle evidence (tolerates occasional missed LiDAR scan lines — fixes M10!).
    for (const std::size_t idx : touched_obs) {
      auto &cell = cells_[idx];
      cell.log_odds = std::min(6.0f, cell.log_odds + 1.15f);
      // Increment sustained score if seen within last 2 frames (tolerant to 1 missed sweep).
      if (frame_counter_ <= cell.last_obs_commit_frame + 2u) {
        ++cell.sustained_obs_score;
      } else {
        cell.sustained_obs_score = 1;
      }
      cell.last_obs_commit_frame = frame_counter_;

      if (cell.prior_occupied) {
        cell.online_static_occupied = true;
        cell.transient_dynamic = false;
      } else if (cell.ever_observed_free) {
        // DUFOMap rule: previously free cell requires sustained evidence before becoming static wall!
        if (cell.sustained_obs_score >= config_.static_confirm_frames && cell.log_odds >= 1.5f) {
          cell.online_static_occupied = true;
          cell.transient_dynamic = false;
        } else {
          cell.transient_dynamic = true;
        }
      } else {
        const int confirm_needed = (config_.mode == MappingMode::MAP_FREE) ? 2 : config_.static_confirm_frames;
        if (cell.sustained_obs_score >= confirm_needed && cell.log_odds >= 1.5f) {
          cell.online_static_occupied = true;
          cell.transient_dynamic = false;
        } else {
          cell.transient_dynamic = true;
        }
      }
    }

    // Seed ground support strictly underneath the robot's own LiDAR self-filter blind spot
    // (r <= 0.40 m) ONLY when surrounded by validated floor ring [0.40, 1.30] m.
    // Preserves C2 pit safety ahead of the robot while preventing UNKNOWN-cell start deadlock
    // with strict controllers like OmniMpcController.
    if (sensor_in_bounds) {
      const double res = config_.resolution;
      const int r_outer = static_cast<int>(std::ceil(1.30 / res));
      std::vector<double> ring_z;
      ring_z.reserve(64);
      for (int dy = -r_outer; dy <= r_outer; ++dy) {
        const int gy = sy + dy;
        if (gy < 0 || gy >= height_) continue;
        for (int dx = -r_outer; dx <= r_outer; ++dx) {
          const int gx = sx + dx;
          if (gx < 0 || gx >= width_) continue;
          const double d = std::hypot(dx, dy) * res;
          if (d < 0.40 || d > 1.30) continue;
          const auto &c = cells_[CellIdx(gx, gy)];
          if (c.has_ground && !c.prior_occupied && !c.online_static_occupied) {
            ring_z.push_back(c.ground_z);
          }
        }
      }
      if (ring_z.size() >= 6u) {
        const std::size_t mid = ring_z.size() / 2u;
        std::nth_element(ring_z.begin(), ring_z.begin() + static_cast<std::ptrdiff_t>(mid), ring_z.end());
        const double local_floor_z = ring_z[mid];
        const int r_self = static_cast<int>(std::ceil(0.40 / res));
        for (int dy = -r_self; dy <= r_self; ++dy) {
          const int gy = sy + dy;
          if (gy < 0 || gy >= height_) continue;
          for (int dx = -r_self; dx <= r_self; ++dx) {
            const int gx = sx + dx;
            if (gx < 0 || gx >= width_) continue;
            if (std::hypot(dx, dy) * res > 0.40) continue;
            auto &c = cells_[CellIdx(gx, gy)];
            if (c.prior_occupied || c.online_static_occupied) continue;
            c.observed = true;
            if (!c.has_ground) {
              c.has_ground = true;
              c.ground_z = local_floor_z;
              c.ground_samples = std::max<std::uint16_t>(c.ground_samples, 1u);
            }
            if (!c.transient_dynamic) {
              c.log_odds = std::min(c.log_odds, -1.5f);
              c.ever_observed_free = true;
            }
          }
        }
      }
    }
  }

  void BuildOccupancyGrid(std::vector<std::int8_t> &out_grid,
                          TraversabilityStats *stats = nullptr) const {
    const std::size_t n = cells_.size();
    out_grid.assign(n, -1);
    TraversabilityStats local_stats;
    local_stats.overhang_cleared_points = last_overhang_cleared_;
    local_stats.clipped_out_of_bounds_points = last_clipped_points_;
    local_stats.frame_z_offset_m = last_frame_z_offset_;

    const double max_slope_tan = std::tan(config_.max_slope_deg * M_PI / 180.0);

    for (int gy = 0; gy < height_; ++gy) {
      for (int gx = 0; gx < width_; ++gx) {
        const std::size_t idx = CellIdx(gx, gy);
        const auto &cell = cells_[idx];

        if (!cell.observed) {
          out_grid[idx] = -1;
          ++local_stats.unknown_cells;
          continue;
        }

        if (cell.prior_occupied || cell.online_static_occupied) {
          out_grid[idx] = 100;
          ++local_stats.occupied_cells;
          continue;
        }

        if (cell.transient_dynamic) {
          ++local_stats.dynamic_suppressed_cells;
          // Fixes C2 & M10: require BOTH confirmed ground support AND prior free observation!
          if (cell.ever_observed_free && cell.has_ground) {
            out_grid[idx] = 0;
            ++local_stats.free_cells;
          } else {
            out_grid[idx] = -1;
            ++local_stats.unknown_cells;
          }
          continue;
        }

        // Fixes C2: NEVER mark a cell FREE without validated ground support (keep pits/gaps UNKNOWN!).
        if (!cell.has_ground) {
          out_grid[idx] = -1;
          ++local_stats.unknown_cells;
          continue;
        }

        {
          double max_step = 0.0;
          double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
          double sum_xx = 0.0, sum_xy = 0.0, sum_yy = 0.0;
          double sum_xz = 0.0, sum_yz = 0.0;
          int ground_nb = 0;

          for (int dy = -1; dy <= 1; ++dy) {
            const int ny = gy + dy;
            if (ny < 0 || ny >= height_) continue;
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = gx + dx;
              if (nx < 0 || nx >= width_) continue;
              const auto &nb = cells_[CellIdx(nx, ny)];
              if (!nb.has_ground) continue;
              const double px = static_cast<double>(dx) * config_.resolution;
              const double py = static_cast<double>(dy) * config_.resolution;
              const double pz = nb.ground_z;
              sum_x += px; sum_y += py; sum_z += pz;
              sum_xx += px * px; sum_xy += px * py; sum_yy += py * py;
              sum_xz += px * pz; sum_yz += py * pz;
              ++ground_nb;
              if (std::abs(dx) + std::abs(dy) == 1) {
                max_step = std::max(max_step, std::abs(nb.ground_z - cell.ground_z));
              }
            }
          }

          const double ramp_step_allow = std::max(config_.max_step_m, config_.resolution * max_slope_tan * 1.25);
          if (max_step > ramp_step_allow) {
            out_grid[idx] = 100;
            ++local_stats.step_rejected_cells;
            ++local_stats.occupied_cells;
            continue;
          }

          if (ground_nb >= 4) {
            const double dn = static_cast<double>(ground_nb);
            const double mx = sum_x / dn, my = sum_y / dn, mz = sum_z / dn;
            const double sxx = sum_xx - dn * mx * mx;
            const double sxy = sum_xy - dn * mx * my;
            const double syy = sum_yy - dn * my * my;
            const double sxz = sum_xz - dn * mx * mz;
            const double syz = sum_yz - dn * my * mz;
            const double det = sxx * syy - sxy * sxy;
            if (det > 1e-8) {
              const double a = (syy * sxz - sxy * syz) / det;
              const double b = (-sxy * sxz + sxx * syz) / det;
              if (std::hypot(a, b) > max_slope_tan) {
                out_grid[idx] = 100;
                ++local_stats.slope_rejected_cells;
                ++local_stats.occupied_cells;
                continue;
              }
            }
          }
        }

        out_grid[idx] = 0;
        ++local_stats.free_cells;
      }
    }

    if (stats != nullptr) {
      *stats = local_stats;
    }
  }

  void ComputeEsdf(const std::vector<std::int8_t> &occ_grid,
                   std::vector<float> &out_esdf_m) const {
    const std::size_t n = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
    out_esdf_m.assign(n, static_cast<float>(config_.esdf_max_dist));
    if (occ_grid.size() != n) return;

    constexpr double kInf = 1e18;
    std::vector<double> d_col(n, kInf);
    std::vector<double> d_full(n, kInf);

    const std::size_t max_dim = static_cast<std::size_t>(std::max(width_, height_));
    std::vector<double> f(max_dim);
    std::vector<double> d(max_dim);
    std::vector<int> v(max_dim);
    std::vector<double> z(max_dim + 1);

    for (int x = 0; x < width_; ++x) {
      for (int y = 0; y < height_; ++y) {
        f[y] = (occ_grid[CellIdx(x, y)] >= 50) ? 0.0 : kInf;
      }
      DistanceTransform1D(f.data(), height_, d.data(), v.data(), z.data());
      for (int y = 0; y < height_; ++y) d_col[CellIdx(x, y)] = d[y];
    }

    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) f[x] = d_col[CellIdx(x, y)];
      DistanceTransform1D(f.data(), width_, d.data(), v.data(), z.data());
      for (int x = 0; x < width_; ++x) d_full[CellIdx(x, y)] = d[x];
    }

    for (std::size_t i = 0; i < n; ++i) {
      if (d_full[i] >= kInf * 0.5) {
        out_esdf_m[i] = static_cast<float>(config_.esdf_max_dist);
      } else {
        const double dist_m = std::sqrt(std::max(0.0, d_full[i])) * config_.resolution;
        out_esdf_m[i] = static_cast<float>(std::min(dist_m, config_.esdf_max_dist));
      }
    }
  }

 private:
  struct Cell {
    double ground_z = 0.0;
    double frame_min_z = 0.0;
    double obstacle_top_z = 0.0;
    float log_odds = 0.0f;
    std::uint32_t ground_samples = 0;
    std::uint32_t last_ground_pass_frame = 0;
    std::uint32_t last_obs_touch_frame = 0;
    std::uint32_t last_obs_commit_frame = 0;
    std::uint32_t last_free_frame = 0;
    std::uint32_t last_lower_frame = 0;
    std::uint32_t last_upper_frame = 0;
    int lower_reanchor_streak = 0;
    int upper_reanchor_streak = 0;
    int sustained_obs_score = 0;
    bool observed = false;
    bool has_ground = false;
    bool ever_observed_free = false;
    bool prior_occupied = false;
    bool online_static_occupied = false;
    bool transient_dynamic = false;
  };

  std::size_t CellIdx(int gx, int gy) const noexcept {
    return static_cast<std::size_t>(gy) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(gx);
  }

  bool EstimateNeighborGround(int gx, int gy, double &out_z) const {
    double sum = 0.0;
    int cnt = 0;
    for (int dy = -2; dy <= 2; ++dy) {
      const int ny = gy + dy;
      if (ny < 0 || ny >= height_) continue;
      for (int dx = -2; dx <= 2; ++dx) {
        if (dx == 0 && dy == 0) continue;
        const int nx = gx + dx;
        if (nx < 0 || nx >= width_) continue;
        const auto &nb = cells_[CellIdx(nx, ny)];
        if (nb.has_ground) {
          sum += nb.ground_z;
          ++cnt;
        }
      }
    }
    if (cnt > 0) {
      out_z = sum / static_cast<double>(cnt);
      return true;
    }
    return false;
  }

  /**
   * @brief 3D height-aware Bresenham raycasting (fixes C5!).
   * Only carves a cell free if the interpolated ray elevation actually passes through the
   * occupied height band [ground_z + obstacle_min_h, obstacle_top_z]; rays passing OVER a wall
   * or curb leave the wall untouched!
   */
  void CastFreeRay3D(int x0, int y0, double z0,
                     int x1, int y1, double z1,
                     bool include_end,
                     std::vector<std::size_t> &touched_free) {
    const int dx = std::abs(x1 - x0);
    const int dy = std::abs(y1 - y0);
    const int total_steps = std::max(1, std::max(dx, dy));
    const int sx = (x0 < x1) ? 1 : -1;
    const int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    int cx = x0, cy = y0;
    int step = 0;
    while (true) {
      const bool at_end = (cx == x1 && cy == y1);
      if (at_end && !include_end) break;

      if (cx >= 0 && cx < width_ && cy >= 0 && cy < height_) {
        const std::size_t idx = CellIdx(cx, cy);
        auto &cell = cells_[idx];
        const double frac = static_cast<double>(step) / static_cast<double>(total_steps);
        const double z_ray = z0 + frac * (z1 - z0);

        bool passes_through_obstacle_band = true;
        if (cell.online_static_occupied || cell.transient_dynamic) {
          const double low_z = cell.has_ground ? (cell.ground_z + config_.obstacle_min_h) : -1e6;
          const double high_z = std::max(cell.obstacle_top_z, low_z + 0.15);
          // Only clear an occupied cell if the ray actually intersects its vertical extent!
          passes_through_obstacle_band = (z_ray >= low_z - 0.05 && z_ray <= high_z + 0.05);
        }

        if (passes_through_obstacle_band && cell.last_free_frame != frame_counter_) {
          cell.last_free_frame = frame_counter_;
          touched_free.push_back(idx);
        }
      }

      if (at_end) break;
      const int e2 = 2 * err;
      if (e2 > -dy) { err -= dy; cx += sx; }
      if (e2 < dx) { err += dx; cy += sy; }
      ++step;
    }
  }

  static void DistanceTransform1D(const double *f, int n, double *d, int *v, double *z) {
    constexpr double kInf = 1e18;
    int k = 0;
    v[0] = 0;
    z[0] = -kInf;
    z[1] = kInf;
    for (int q = 1; q < n; ++q) {
      if (f[q] >= kInf * 0.5) continue;
      double s = 0.0;
      while (true) {
        const int r = v[k];
        if (f[r] >= kInf * 0.5) { v[k] = q; break; }
        s = ((f[q] + static_cast<double>(q * q)) - (f[r] + static_cast<double>(r * r))) /
            (2.0 * static_cast<double>(q - r));
        if (s <= z[k]) {
          --k;
          if (k < 0) { k = 0; v[0] = q; z[0] = -kInf; z[1] = kInf; break; }
        } else {
          ++k; v[k] = q; z[k] = s; z[k + 1] = kInf; break;
        }
      }
    }
    if (k == 0 && f[v[0]] >= kInf * 0.5) {
      for (int q = 0; q < n; ++q) d[q] = kInf;
      return;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
      while (z[k + 1] < static_cast<double>(q)) ++k;
      const double diff = static_cast<double>(q - v[k]);
      d[q] = diff * diff + f[v[k]];
    }
  }

  OnlineMapperConfig config_;
  int width_ = 0;
  int height_ = 0;
  std::uint32_t frame_counter_ = 0;
  std::size_t last_overhang_cleared_ = 0;
  std::size_t last_clipped_points_ = 0;
  double last_frame_z_offset_ = 0.0;
  std::vector<Cell> cells_;
};

}  // namespace sentry_sota_slam
