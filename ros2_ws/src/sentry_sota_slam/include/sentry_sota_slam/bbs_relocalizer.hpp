#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace sentry_sota_slam {

struct BbsConfig {
  double base_resolution = 0.10;   // Level 0 resolution [m]
  int num_levels = 5;              // 0.10 -> 0.20 -> 0.40 -> 0.80 -> 1.60 m
  double yaw_step_deg = 2.0;       // Fine 2 deg yaw step (fixes H3 for 28x15 m arenas!)
  double max_scan_range_m = 10.0;  // Cap range so worst-case 1 deg shift <= 0.17 m (fixes H3!)
  double scan_voxel_leaf = 0.16;   // 2D spatial voxel leaf so dense near clutter never starves walls
  double hit_sigma_m = 0.12;       // Sharp Gaussian likelihood field sigma
  double min_score_ratio = 0.35;   // Prune hypotheses below this fraction of max possible score
  double dedup_xy_m = 0.65;
  double dedup_yaw_deg = 22.0;
  std::size_t max_scan_points = 360;
  std::size_t top_k = 8;
  std::size_t max_expansions = 250000;
  double time_budget_ms = 1200.0;  // Bounded latency so BBS never starves FAST-LIO (fixes M7!)
  int num_threads = 4;             // Bounded OpenMP threads (fixes M7!)
};

struct BbsHypothesis {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double normalized_score = 0.0;  // [0..1]
};

struct BbsSearchResult {
  std::vector<BbsHypothesis> hypotheses;
  std::size_t nodes_expanded = 0;
  double elapsed_ms = 0.0;
  bool complete = true;            // False if expansion or time budget truncated search (fixes M7!)
};

/**
 * @brief Multi-resolution Branch-and-Bound (BBS) SE(2) global relocalizer.
 *
 * Uses exact 2x2 max-pooled occupancy likelihood pyramids with proven admissible upper bounds,
 * bounded OpenMP threads + wall-clock budget, optional XY ROI and yaw-window constraints.
 */
class BbsRelocalizer {
 public:
  explicit BbsRelocalizer(const BbsConfig &config = BbsConfig()) : config_(config) {}

  void SetConfig(const BbsConfig &config) { config_ = config; }
  const BbsConfig &config() const { return config_; }
  bool IsInitialized() const { return !pyramid_.empty(); }

  void BuildMapPyramid(const std::vector<Eigen::Vector3d> &map_wall_points,
                       double min_z = -std::numeric_limits<double>::infinity(),
                       double max_z = std::numeric_limits<double>::infinity()) {
    pyramid_.clear();
    if (map_wall_points.empty() || config_.base_resolution <= 1e-4) {
      return;
    }

    std::vector<Eigen::Vector2d> pts2d;
    pts2d.reserve(map_wall_points.size());
    for (const auto &p : map_wall_points) {
      if (!p.allFinite() || p.z() < min_z || p.z() > max_z) {
        continue;
      }
      pts2d.emplace_back(p.x(), p.y());
    }
    if (pts2d.empty()) {
      return;
    }

    // Prune isolated stray reflections (e.g. glass/window returns 10 m outside an indoor room)
    // using a 0.5 m coarse density filter whenever >=98% of real wall points are retained.
    if (pts2d.size() >= 2000) {
      constexpr double kCoarseCell = 0.50;
      constexpr double kInvCoarse = 1.0 / kCoarseCell;
      std::unordered_map<std::uint64_t, std::uint32_t> cell_counts;
      cell_counts.reserve(pts2d.size() / 8 + 64);
      auto pack_key = [](int cx, int cy) noexcept -> std::uint64_t {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32) |
               static_cast<std::uint64_t>(static_cast<std::uint32_t>(cy));
      };
      for (const auto &p : pts2d) {
        const int cx = static_cast<int>(std::floor(p.x() * kInvCoarse));
        const int cy = static_cast<int>(std::floor(p.y() * kInvCoarse));
        ++cell_counts[pack_key(cx, cy)];
      }
      std::vector<Eigen::Vector2d> filtered;
      filtered.reserve(pts2d.size());
      for (const auto &p : pts2d) {
        const int cx = static_cast<int>(std::floor(p.x() * kInvCoarse));
        const int cy = static_cast<int>(std::floor(p.y() * kInvCoarse));
        std::uint32_t block_sum = 0;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            auto it = cell_counts.find(pack_key(cx + dx, cy + dy));
            if (it != cell_counts.end()) {
              block_sum += it->second;
            }
          }
        }
        if (block_sum >= 15u) {
          filtered.push_back(p);
        }
      }
      if (filtered.size() * 100u >= pts2d.size() * 98u) {
        pts2d = std::move(filtered);
      }
    }

    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto &p : pts2d) {
      min_x = std::min(min_x, p.x());
      min_y = std::min(min_y, p.y());
      max_x = std::max(max_x, p.x());
      max_y = std::max(max_y, p.y());
    }

    const int levels = std::clamp(config_.num_levels, 1, 6);
    const int top_step = 1 << (levels - 1);
    const double pad = 1.0;
    origin_x_ = std::floor((min_x - pad) / config_.base_resolution) * config_.base_resolution;
    origin_y_ = std::floor((min_y - pad) / config_.base_resolution) * config_.base_resolution;

    int base_w = static_cast<int>(std::ceil((max_x + pad - origin_x_) / config_.base_resolution)) + 1;
    int base_h = static_cast<int>(std::ceil((max_y + pad - origin_y_) / config_.base_resolution)) + 1;
    base_w = ((base_w + top_step - 1) / top_step) * top_step;
    base_h = ((base_h + top_step - 1) / top_step) * top_step;

    GridLevel level0;
    level0.width = base_w;
    level0.height = base_h;
    level0.resolution = config_.base_resolution;
    level0.cells.assign(static_cast<std::size_t>(base_w) * static_cast<std::size_t>(base_h), 0);

    const int blur_rad = std::max(1, static_cast<int>(std::ceil(2.5 * config_.hit_sigma_m / config_.base_resolution)));
    const double inv_2sig2 = 1.0 / (2.0 * config_.hit_sigma_m * config_.hit_sigma_m);
    std::vector<std::uint8_t> kernel(static_cast<std::size_t>((2 * blur_rad + 1) * (2 * blur_rad + 1)));
    for (int dy = -blur_rad; dy <= blur_rad; ++dy) {
      for (int dx = -blur_rad; dx <= blur_rad; ++dx) {
        const double d2 = (dx * dx + dy * dy) * config_.base_resolution * config_.base_resolution;
        const double val = std::exp(-d2 * inv_2sig2);
        kernel[static_cast<std::size_t>((dy + blur_rad) * (2 * blur_rad + 1) + (dx + blur_rad))] =
            static_cast<std::uint8_t>(std::lround(std::clamp(val, 0.0, 1.0) * 255.0));
      }
    }

    const double inv_res = 1.0 / config_.base_resolution;
    for (const auto &p : pts2d) {
      const int cx = static_cast<int>(std::floor((p.x() - origin_x_) * inv_res));
      const int cy = static_cast<int>(std::floor((p.y() - origin_y_) * inv_res));
      for (int dy = -blur_rad; dy <= blur_rad; ++dy) {
        const int ny = cy + dy;
        if (ny < 0 || ny >= base_h) continue;
        const std::size_t row_off = static_cast<std::size_t>(ny) * static_cast<std::size_t>(base_w);
        const std::size_t k_off = static_cast<std::size_t>(dy + blur_rad) * static_cast<std::size_t>(2 * blur_rad + 1);
        for (int dx = -blur_rad; dx <= blur_rad; ++dx) {
          const int nx = cx + dx;
          if (nx < 0 || nx >= base_w) continue;
          const std::uint8_t kv = kernel[k_off + static_cast<std::size_t>(dx + blur_rad)];
          auto &dst = level0.cells[row_off + static_cast<std::size_t>(nx)];
          if (kv > dst) dst = kv;
        }
      }
    }

    pyramid_.push_back(std::move(level0));
    for (int lv = 1; lv < levels; ++lv) {
      const auto &prev = pyramid_[lv - 1];
      GridLevel cur;
      cur.width = prev.width / 2;
      cur.height = prev.height / 2;
      cur.resolution = prev.resolution * 2.0;
      cur.cells.assign(static_cast<std::size_t>(cur.width) * static_cast<std::size_t>(cur.height), 0);

      for (int y = 0; y < cur.height; ++y) {
        for (int x = 0; x < cur.width; ++x) {
          const int px = 2 * x;
          const int py = 2 * y;
          const std::uint8_t v00 = prev.At(px, py);
          const std::uint8_t v10 = prev.At(px + 1, py);
          const std::uint8_t v01 = prev.At(px, py + 1);
          const std::uint8_t v11 = prev.At(px + 1, py + 1);
          cur.cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(cur.width) +
                    static_cast<std::size_t>(x)] =
              std::max(std::max(v00, v10), std::max(v01, v11));
        }
      }
      // Precompute exact padded 2x2 max lookup table for O(1) admissible upper-bound queries.
      cur.pad_w = cur.width + 1;
      cur.pad_h = cur.height + 1;
      cur.max2x2.assign(static_cast<std::size_t>(cur.pad_w) * static_cast<std::size_t>(cur.pad_h), 0);
      for (int gy = -1; gy < cur.height; ++gy) {
        for (int gx = -1; gx < cur.width; ++gx) {
          std::uint8_t best_v = 0;
          for (int oy = 0; oy <= 1; ++oy) {
            const int cy = gy + oy;
            if (cy < 0 || cy >= cur.height) continue;
            for (int ox = 0; ox <= 1; ++ox) {
              const int cx = gx + ox;
              if (cx < 0 || cx >= cur.width) continue;
              best_v = std::max(best_v, cur.At(cx, cy));
            }
          }
          cur.max2x2[static_cast<std::size_t>(gy + 1) * static_cast<std::size_t>(cur.pad_w) +
                     static_cast<std::size_t>(gx + 1)] = best_v;
        }
      }
      pyramid_.push_back(std::move(cur));
    }
  }

  /**
   * @brief Search globally (or within an optional XY ROI and optional yaw window) for top-K SE(2) poses.
   */
  BbsSearchResult SearchGlobal(
      const std::vector<Eigen::Vector3d> &scan_points_leveled,
      double roi_min_x = -std::numeric_limits<double>::infinity(),
      double roi_max_x = std::numeric_limits<double>::infinity(),
      double roi_min_y = -std::numeric_limits<double>::infinity(),
      double roi_max_y = std::numeric_limits<double>::infinity(),
      double yaw_center = 0.0,
      double yaw_half_window = M_PI) const {
    const auto t0 = std::chrono::steady_clock::now();
    BbsSearchResult result;
    if (pyramid_.empty() || scan_points_leveled.size() < 12) {
      return result;
    }

    std::vector<Eigen::Vector2d> scan2d = Downsample2D(
        scan_points_leveled, config_.max_scan_points, config_.max_scan_range_m,
        config_.scan_voxel_leaf);
    if (scan2d.size() < 12) {
      return result;
    }

    const int top_level = static_cast<int>(pyramid_.size()) - 1;
    const auto &top_grid = pyramid_[top_level];
    const double map_min_x = origin_x_;
    const double map_max_x = origin_x_ + top_grid.width * top_grid.resolution;
    const double map_min_y = origin_y_;
    const double map_max_y = origin_y_ + top_grid.height * top_grid.resolution;

    // Fixes L2: if an explicit ROI lies completely outside map bounds, return empty cleanly!
    if ((std::isfinite(roi_min_x) && roi_min_x > map_max_x) ||
        (std::isfinite(roi_max_x) && roi_max_x < map_min_x) ||
        (std::isfinite(roi_min_y) && roi_min_y > map_max_y) ||
        (std::isfinite(roi_max_y) && roi_max_y < map_min_y) ||
        roi_min_x > roi_max_x || roi_min_y > roi_max_y) {
      return result;
    }

    const int min_tx = std::isfinite(roi_min_x)
                           ? std::clamp(static_cast<int>(std::floor((roi_min_x - origin_x_) / top_grid.resolution)),
                                        0, top_grid.width - 1)
                           : 0;
    const int max_tx = std::isfinite(roi_max_x)
                           ? std::clamp(static_cast<int>(std::floor((roi_max_x - origin_x_) / top_grid.resolution)),
                                        0, top_grid.width - 1)
                           : (top_grid.width - 1);
    const int min_ty = std::isfinite(roi_min_y)
                           ? std::clamp(static_cast<int>(std::floor((roi_min_y - origin_y_) / top_grid.resolution)),
                                        0, top_grid.height - 1)
                           : 0;
    const int max_ty = std::isfinite(roi_max_y)
                           ? std::clamp(static_cast<int>(std::floor((roi_max_y - origin_y_) / top_grid.resolution)),
                                        0, top_grid.height - 1)
                           : (top_grid.height - 1);

    const double yaw_step_rad = std::max(0.5, config_.yaw_step_deg) * M_PI / 180.0;
    const double half_win = std::clamp(yaw_half_window, 0.0, M_PI);
    std::vector<double> yaw_angles;
    if (half_win >= M_PI - 1e-4) {
      const int n_yaw = std::max(8, static_cast<int>(std::lround(2.0 * M_PI / yaw_step_rad)));
      yaw_angles.reserve(static_cast<std::size_t>(n_yaw));
      const double step = (2.0 * M_PI) / static_cast<double>(n_yaw);
      for (int yi = 0; yi < n_yaw; ++yi) {
        yaw_angles.push_back(-M_PI + static_cast<double>(yi) * step);
      }
    } else {
      const int steps = std::max(1, static_cast<int>(std::ceil(half_win / yaw_step_rad)));
      yaw_angles.reserve(static_cast<std::size_t>(2 * steps + 1));
      for (int k = -steps; k <= steps; ++k) {
        const double a = yaw_center + static_cast<double>(k) * yaw_step_rad;
        yaw_angles.push_back(std::atan2(std::sin(a), std::cos(a)));
      }
    }

    const int n_yaw = static_cast<int>(yaw_angles.size());
    const double inv_base_res = 1.0 / config_.base_resolution;

    const int num_pyr_levels = static_cast<int>(pyramid_.size());
    struct PreRotatedScan {
      double yaw = 0.0;
      std::vector<std::vector<std::pair<int, int>>> level_offsets;
    };
    std::vector<PreRotatedScan> rotated(static_cast<std::size_t>(n_yaw));
    for (int yi = 0; yi < n_yaw; ++yi) {
      const double yaw = yaw_angles[static_cast<std::size_t>(yi)];
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      rotated[yi].yaw = yaw;
      rotated[yi].level_offsets.resize(static_cast<std::size_t>(num_pyr_levels));
      for (int lv = 0; lv < num_pyr_levels; ++lv) {
        rotated[yi].level_offsets[static_cast<std::size_t>(lv)].reserve(scan2d.size());
      }
      for (const auto &p : scan2d) {
        const double rx = c * p.x() - s * p.y();
        const double ry = s * p.x() + c * p.y();
        const int ox0 = static_cast<int>(std::lround(rx * inv_base_res));
        const int oy0 = static_cast<int>(std::lround(ry * inv_base_res));
        rotated[yi].level_offsets[0].emplace_back(ox0, oy0);
        for (int lv = 1; lv < num_pyr_levels; ++lv) {
          rotated[yi].level_offsets[static_cast<std::size_t>(lv)].emplace_back(
              FloorDivPow2(ox0, lv), FloorDivPow2(oy0, lv));
        }
      }
    }

    const std::uint32_t max_possible = static_cast<std::uint32_t>(scan2d.size()) * 255u;
    const std::uint32_t score_floor = static_cast<std::uint32_t>(
        std::floor(config_.min_score_ratio * static_cast<double>(max_possible)));

    struct BbsNode {
      std::uint32_t score = 0;
      std::int16_t level = 0;
      std::int16_t ix = 0;
      std::int16_t iy = 0;
      std::int16_t yaw_idx = 0;

      bool operator<(const BbsNode &other) const noexcept {
        if (score != other.score) return score < other.score;
        return level > other.level;
      }
    };

    auto eval_node = [&](int level, int ix, int iy, int yaw_idx) -> std::uint32_t {
      const auto &grid = pyramid_[static_cast<std::size_t>(level)];
      const auto &offs = rotated[static_cast<std::size_t>(yaw_idx)]
                             .level_offsets[static_cast<std::size_t>(level)];
      std::uint32_t total = 0;
      if (level == 0) {
        const std::uint8_t *cells = grid.cells.data();
        const int w = grid.width;
        const unsigned uw = static_cast<unsigned>(w);
        const unsigned uh = static_cast<unsigned>(grid.height);
        for (const auto &off : offs) {
          const int gx = ix + off.first;
          const int gy = iy + off.second;
          if (static_cast<unsigned>(gx) < uw && static_cast<unsigned>(gy) < uh) {
            total += cells[static_cast<std::size_t>(gy) * static_cast<std::size_t>(w) +
                           static_cast<std::size_t>(gx)];
          }
        }
      } else {
        const std::uint8_t *m2 = grid.max2x2.data();
        const int pw = grid.pad_w;
        const unsigned upw = static_cast<unsigned>(pw);
        const unsigned uph = static_cast<unsigned>(grid.pad_h);
        const int bx = ix + 1;
        const int by = iy + 1;
        for (const auto &off : offs) {
          const int px = bx + off.first;
          const int py = by + off.second;
          if (static_cast<unsigned>(px) < upw && static_cast<unsigned>(py) < uph) {
            total += m2[static_cast<std::size_t>(py) * static_cast<std::size_t>(pw) +
                        static_cast<std::size_t>(px)];
          }
        }
      }
      return total;
    };

    std::vector<BbsNode> root_nodes;
    root_nodes.reserve(static_cast<std::size_t>(n_yaw) *
                       static_cast<std::size_t>(max_ty - min_ty + 1) *
                       static_cast<std::size_t>(max_tx - min_tx + 1) / 4 + 64);

    const int threads = std::max(1, config_.num_threads);
    std::atomic<bool> root_timed_out{false};
    const bool enforce_budget = (config_.time_budget_ms > 0.0);
#ifdef _OPENMP
#pragma omp parallel num_threads(threads)
    {
      std::vector<BbsNode> local_roots;
#pragma omp for schedule(dynamic, 4) nowait
      for (int yi = 0; yi < n_yaw; ++yi) {
        if (root_timed_out.load(std::memory_order_relaxed)) continue;
        if (enforce_budget) {
          const double ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t0)
                                .count();
          if (ms >= config_.time_budget_ms) {
            root_timed_out.store(true, std::memory_order_relaxed);
            continue;
          }
        }
        for (int ty = min_ty; ty <= max_ty; ++ty) {
          for (int tx = min_tx; tx <= max_tx; ++tx) {
            const std::uint32_t sc = eval_node(top_level, tx, ty, yi);
            if (sc >= score_floor) {
              local_roots.push_back(BbsNode{sc, static_cast<std::int16_t>(top_level),
                                            static_cast<std::int16_t>(tx),
                                            static_cast<std::int16_t>(ty),
                                            static_cast<std::int16_t>(yi)});
            }
          }
        }
      }
#pragma omp critical
      {
        root_nodes.insert(root_nodes.end(), local_roots.begin(), local_roots.end());
      }
    }
#else
    for (int yi = 0; yi < n_yaw; ++yi) {
      if (enforce_budget) {
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
        if (ms >= config_.time_budget_ms) {
          root_timed_out.store(true, std::memory_order_relaxed);
          break;
        }
      }
      for (int ty = min_ty; ty <= max_ty; ++ty) {
        for (int tx = min_tx; tx <= max_tx; ++tx) {
          const std::uint32_t sc = eval_node(top_level, tx, ty, yi);
          if (sc >= score_floor) {
            root_nodes.push_back(BbsNode{sc, static_cast<std::int16_t>(top_level),
                                         static_cast<std::int16_t>(tx),
                                         static_cast<std::int16_t>(ty),
                                         static_cast<std::int16_t>(yi)});
          }
        }
      }
    }
#endif
    if (root_timed_out.load(std::memory_order_relaxed)) {
      result.complete = false;
    }

    std::priority_queue<BbsNode> pq(std::less<BbsNode>(), std::move(root_nodes));
    const double dedup_xy_sq = config_.dedup_xy_m * config_.dedup_xy_m;
    const double dedup_yaw_rad = config_.dedup_yaw_deg * M_PI / 180.0;

    while (!pq.empty()) {
      if (result.nodes_expanded >= config_.max_expansions) {
        result.complete = false;
        break;
      }
      if ((result.nodes_expanded & 1023u) == 0u && config_.time_budget_ms > 0.0) {
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
        if (ms >= config_.time_budget_ms) {
          result.complete = false;
          break;
        }
      }

      const BbsNode node = pq.top();
      pq.pop();
      if (node.score < score_floor) {
        break;
      }
      ++result.nodes_expanded;

      if (node.level == 0) {
        BbsHypothesis hyp;
        hyp.x = origin_x_ + (static_cast<double>(node.ix) + 0.5) * config_.base_resolution;
        hyp.y = origin_y_ + (static_cast<double>(node.iy) + 0.5) * config_.base_resolution;
        hyp.yaw = rotated[node.yaw_idx].yaw;
        hyp.normalized_score = static_cast<double>(node.score) / static_cast<double>(max_possible);

        // Exact leaf-level ROI and yaw window enforcement (fixes Low BBS ROI leakage!).
        if ((std::isfinite(roi_min_x) && hyp.x < roi_min_x) ||
            (std::isfinite(roi_max_x) && hyp.x > roi_max_x) ||
            (std::isfinite(roi_min_y) && hyp.y < roi_min_y) ||
            (std::isfinite(roi_max_y) && hyp.y > roi_max_y)) {
          continue;
        }
        if (half_win < M_PI - 1e-4) {
          double dy = std::atan2(std::sin(hyp.yaw - yaw_center), std::cos(hyp.yaw - yaw_center));
          if (std::abs(dy) > half_win + 1e-6) {
            continue;
          }
        }

        bool duplicate = false;
        for (const auto &existing : result.hypotheses) {
          const double dxy2 = (hyp.x - existing.x) * (hyp.x - existing.x) +
                              (hyp.y - existing.y) * (hyp.y - existing.y);
          double dyaw = std::fmod(std::abs(hyp.yaw - existing.yaw), 2.0 * M_PI);
          if (dyaw > M_PI) dyaw = 2.0 * M_PI - dyaw;
          if (dxy2 < dedup_xy_sq && dyaw < dedup_yaw_rad) {
            duplicate = true;
            break;
          }
        }
        if (!duplicate) {
          result.hypotheses.push_back(hyp);
          if (result.hypotheses.size() >= config_.top_k) {
            break;  // Best-first order guarantees exact greedy deduplicated top-K (fixes L1!)
          }
        }
        continue;
      }

      const int child_level = node.level - 1;
      for (int dy = 0; dy <= 1; ++dy) {
        for (int dx = 0; dx <= 1; ++dx) {
          const int cx = 2 * node.ix + dx;
          const int cy = 2 * node.iy + dy;
          const std::uint32_t sc = eval_node(child_level, cx, cy, node.yaw_idx);
          if (sc >= score_floor) {
            pq.push(BbsNode{sc, static_cast<std::int16_t>(child_level),
                            static_cast<std::int16_t>(cx),
                            static_cast<std::int16_t>(cy),
                            node.yaw_idx});
          }
        }
      }
    }

    result.elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return result;
  }

 private:
  struct GridLevel {
    int width = 0;
    int height = 0;
    int pad_w = 0;
    int pad_h = 0;
    double resolution = 0.10;
    std::vector<std::uint8_t> cells;
    std::vector<std::uint8_t> max2x2;

    std::uint8_t At(int x, int y) const noexcept {
      return cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                   static_cast<std::size_t>(x)];
    }
  };

  static int FloorDivPow2(int value, int shift) noexcept {
    const int div = 1 << shift;
    if (value >= 0) return value / div;
    return -((-value + div - 1) / div);
  }

  /**
   * @brief Spatially-uniform 2D voxel downsampling with deterministic polar ordering.
   * Prevents dense near-field clutter (1/r^2 LiDAR density + vertical stacking) from starving
   * distant room/arena walls that uniquely disambiguate global pose.
   */
  static std::vector<Eigen::Vector2d> Downsample2D(
      const std::vector<Eigen::Vector3d> &points,
      std::size_t max_count,
      double max_range_m,
      double voxel_leaf_m) {
    const double max_r2 = max_range_m * max_range_m;
    const double leaf = std::max(0.08, voxel_leaf_m);
    const double inv_leaf = 1.0 / leaf;

    struct CellAccum {
      double sx = 0.0;
      double sy = 0.0;
      std::uint32_t count = 0;
    };
    std::unordered_map<std::uint64_t, CellAccum> cells;
    cells.reserve(std::min<std::size_t>(points.size(), 2048u));

    for (const auto &p : points) {
      if (!p.allFinite()) continue;
      const double r2 = p.x() * p.x() + p.y() * p.y();
      if (r2 < 0.16 || r2 > max_r2) continue;
      const int cx = static_cast<int>(std::floor(p.x() * inv_leaf));
      const int cy = static_cast<int>(std::floor(p.y() * inv_leaf));
      const std::uint64_t key =
          (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32) |
          static_cast<std::uint64_t>(static_cast<std::uint32_t>(cy));
      auto &acc = cells[key];
      acc.sx += p.x();
      acc.sy += p.y();
      ++acc.count;
    }

    struct PolarPt {
      double angle = 0.0;
      double r2 = 0.0;
      Eigen::Vector2d pt = Eigen::Vector2d::Zero();
    };
    std::vector<PolarPt> unique_pts;
    unique_pts.reserve(cells.size());
    for (const auto &kv : cells) {
      const double inv_n = 1.0 / static_cast<double>(kv.second.count);
      const double x = kv.second.sx * inv_n;
      const double y = kv.second.sy * inv_n;
      unique_pts.push_back(PolarPt{std::atan2(y, x), x * x + y * y, Eigen::Vector2d(x, y)});
    }
    std::sort(unique_pts.begin(), unique_pts.end(), [](const PolarPt &a, const PolarPt &b) {
      if (a.angle != b.angle) return a.angle < b.angle;
      return a.r2 < b.r2;
    });

    std::vector<Eigen::Vector2d> out;
    if (unique_pts.size() <= max_count) {
      out.reserve(unique_pts.size());
      for (const auto &up : unique_pts) out.push_back(up.pt);
      return out;
    }
    out.reserve(max_count);
    const double step = static_cast<double>(unique_pts.size()) / static_cast<double>(max_count);
    for (std::size_t i = 0; i < max_count; ++i) {
      out.push_back(unique_pts[static_cast<std::size_t>(i * step)].pt);
    }
    return out;
  }

  BbsConfig config_;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  std::vector<GridLevel> pyramid_;
};

}  // namespace sentry_sota_slam
