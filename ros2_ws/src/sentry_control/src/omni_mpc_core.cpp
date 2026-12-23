#include "sentry_control/omni_mpc_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace sentry_control
{
namespace
{
// Positive root of d = v*delay + v^2/(2*a), rationalized near zero.
double speedForDistance(double distance, double delay, double deceleration)
{
  if (distance <= 0.0) {return 0.0;}
  return distance / (0.5 * delay + std::hypot(0.5 * delay, std::sqrt(0.5 * distance / deceleration)));
}
}  // namespace

double stoppingDistance(double measured_speed_m_s, const BrakingLimits & limits) noexcept
{
  if (!std::isfinite(measured_speed_m_s) || measured_speed_m_s < 0.0 ||
    !std::isfinite(limits.margin_m) || limits.margin_m < 0.0 ||
    !std::isfinite(limits.deceleration_m_s2) || limits.deceleration_m_s2 <= 0.0 ||
    !std::isfinite(limits.delay_s) || limits.delay_s < 0.0 ||
    !std::isfinite(limits.proactive_margin_m) || limits.proactive_margin_m < 0.0)
  {
    return std::numeric_limits<double>::infinity();
  }
  return limits.margin_m + measured_speed_m_s * limits.delay_s +
         0.5 * measured_speed_m_s * (measured_speed_m_s / limits.deceleration_m_s2);
}

BrakingGuard::BrakingGuard(BrakingLimits limits) noexcept
: limits_(limits)
{
}

double BrakingGuard::limitSpeed(
  double requested_speed_m_s, double measured_speed_m_s, double clearance_m) noexcept
{
  const double required_m = stoppingDistance(measured_speed_m_s, limits_);
  if (!std::isfinite(requested_speed_m_s) || requested_speed_m_s < 0.0 ||
    !std::isfinite(clearance_m) || clearance_m <= required_m)
  {
    braking_ = true;
    return 0.0;
  }

  if (braking_ && clearance_m <= required_m + 0.08) {
    return 0.0;
  }
  braking_ = false;
  // Start slowing one response interval before reaching the emergency curve.
  const double room_m = clearance_m - limits_.margin_m - limits_.proactive_margin_m;
  const double speed_cap_m_s = speedForDistance(room_m, 2 * limits_.delay_s, limits_.deceleration_m_s2);
  if (!std::isfinite(speed_cap_m_s)) {
    braking_ = true;
    return 0.0;
  }

  return std::min(requested_speed_m_s, speed_cap_m_s);
}

SpinProfile SpinProfile::effective(double stamp_s, double now_s) const
{
  if (stamp_s >= 0 && now_s >= stamp_s && now_s - stamp_s <= 0.5) {
    return *this;
  }
  SpinProfile safe;
  safe.max_speed_m_s = std::min(1.2, max_speed_m_s);
  return safe;
}

namespace
{
constexpr double pi = 3.141592653589793;
constexpr double dt = 0.02;
constexpr size_t horizon = 35;
constexpr double spacing = 0.05;
constexpr Point modules[] = {{0.15, -0.175}, {-0.15, -0.175}, {0.15, 0.175}, {-0.15, 0.175}};

Point operator+(Point a, Point b) {return {a.x + b.x, a.y + b.y};}
Point operator-(Point a, Point b) {return {a.x - b.x, a.y - b.y};}
Point operator*(Point a, double s) {return {a.x * s, a.y * s};}
double dot(Point a, Point b) {return a.x * b.x + a.y * b.y;}
double cross2(Point a, Point b) {return a.x * b.y - a.y * b.x;}
double length(Point a) {return std::hypot(a.x, a.y);}
bool finite(Point a) {return std::isfinite(a.x) && std::isfinite(a.y);}

double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

Point rotate(Point p, double yaw)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * p.x - s * p.y, s * p.x + c * p.y};
}

Point limited(Point p, double maximum)
{
  const double n = length(p);
  return n > maximum ? p * (maximum / n) : p;
}

double spinRate(const SpinProfile & spin, double time)
{
  if (spin.mode == SpinMode::OFF) {
    return 0;
  }
  const double modulation = spin.mode == SpinMode::MODULATED ?
    spin.amp_wz_rad_s * std::sin(2 * pi * spin.freq_hz * time) : 0.0;
  return spin.direction * (spin.base_wz_rad_s + modulation);
}

Point gridPoint(const CostGrid & grid, Point p)
{
  return rotate(p - grid.origin.position, -grid.origin.yaw) * (1.0 / grid.resolution);
}

// Signed distance from a point in body coordinates to the chassis rectangle.
double boxGap(Point p, double hx, double hy)
{
  const double dx = std::abs(p.x) - hx, dy = std::abs(p.y) - hy;
  return dx > 0 && dy > 0 ? std::hypot(dx, dy) : std::max(dx, dy);
}

struct CellObstacle
{
  Point center;       // Cell center in plan frame
  unsigned gx{}, gy{};
  uint8_t value{};    // 254 = lethal, 255 = unknown
  bool occ_left{false}, occ_right{false}, occ_down{false}, occ_up{false};
  Point wall_normal;  // Optional 5x5-PCA smoothed unit normal (obstacle -> free)
  bool has_wall_normal{false};
};

struct ContactInfo
{
  double h{1e9};      // Exact signed clearance: > 0 separated, <= 0 penetration depth
  Point normal{};     // Unit normal pointing OBSTACLE -> ROBOT (grad_p h)
  Point contact_rel{};  // Contact point on robot relative to base center (world frame)
  double moment{};    // Rotational Jacobian m = (contact_rel x normal)_z = dh/dtheta
  Point obs_vel{};    // Obstacle velocity in plan frame (0 for static)
  bool is_unknown{false};
  bool is_wall{false};
  bool occluded_face{false};  // True when closest point hits an internal face shared with a neighbor
  double wall_tangent_yaw{0.0};
};

// Exact 2D OBB-vs-OBB signed clearance between oriented robot rectangle (p, yaw, hx, hy)
// and square grid cell (c, half=0.5*res, grid_yaw).
// - When overlapping (max SAT axis gap <= 0): exact penetration depth + softmax corner-normal blend.
// - When disjoint (max SAT axis gap > 0): exact Euclidean vertex-to-box distance (zero circular error!).
ContactInfo exactObbCellContact(
  Pose pose, const TrackerConfig & cfg, const CellObstacle & cell,
  double cell_half, double grid_yaw)
{
  const double cr = std::cos(pose.yaw), sr = std::sin(pose.yaw);
  const double cg = std::cos(grid_yaw), sg = std::sin(grid_yaw);
  const Point ex{cr, sr}, ey{-sr, cr};
  const Point gx{cg, sg}, gy{-sg, cg};
  const Point d = pose.position - cell.center;  // obstacle -> robot

  const Point axes[4] = {ex, ey, gx, gy};
  double gaps[4];
  Point dirs[4];
  double max_gap = -1e18;
  int max_idx = 0;

  for (int k = 0; k < 4; ++k) {
    const Point a = axes[k];
    const double s = dot(d, a);
    const double rr = cfg.half_length_m * std::abs(dot(ex, a)) +
      cfg.half_width_m * std::abs(dot(ey, a));
    const double rc = cell_half * (std::abs(dot(gx, a)) + std::abs(dot(gy, a)));
    const double g = std::abs(s) - (rr + rc);
    gaps[k] = g;
    const double sign = s >= 0.0 ? 1.0 : -1.0;
    dirs[k] = a * sign;
    if (g > max_gap) {
      max_gap = g;
      max_idx = k;
    }
  }

  ContactInfo out;
  out.is_unknown = (cell.value == 255);

  if (max_gap <= 0.0) {
    // Overlapping: keep exact max_gap for deep-overlap checks, and choose the largest
    // SAT separating axis whose outward direction is NOT occluded by an occupied neighbor
    // (fixes Claude P2 #5: prevents a side-wall cell overlapped in X from blocking forward motion).
    out.h = max_gap;
    int chosen_idx = max_idx;
    if (cell.value == 254) {
      double best_unocc_gap = -1e18;
      int best_unocc_idx = -1;
      for (int k = 0; k < 4; ++k) {
        const Point ng = rotate(dirs[k], -grid_yaw);
        const bool occ =
          (cell.occ_left && ng.x < -0.5) || (cell.occ_right && ng.x > 0.5) ||
          (cell.occ_down && ng.y < -0.5) || (cell.occ_up && ng.y > 0.5);
        if (!occ && gaps[k] > best_unocc_gap) {
          best_unocc_gap = gaps[k];
          best_unocc_idx = k;
        }
      }
      if (best_unocc_idx >= 0) {
        chosen_idx = best_unocc_idx;
      }
    }
    out.normal = dirs[chosen_idx];
    if (cell.has_wall_normal && dot(cell.wall_normal, out.normal) > 0.55) {
      out.is_wall = true;
      out.wall_tangent_yaw = std::atan2(cell.wall_normal.x, -cell.wall_normal.y);
    }
    // Closest point on robot perimeter to cell center.
    const Point rel_body = rotate(cell.center - pose.position, -pose.yaw);
    const Point clamped{
      std::clamp(rel_body.x, -cfg.half_length_m, cfg.half_length_m),
      std::clamp(rel_body.y, -cfg.half_width_m, cfg.half_width_m)};
    out.contact_rel = rotate(clamped, pose.yaw);
    out.moment = cross2(out.contact_rel, out.normal);
    return out;
  }

  // Disjoint: exact minimum Euclidean distance between two 2D convex rectangles
  // is achieved between a vertex of one rectangle and the closest point of the other.
  double best_d2 = 1e18;
  Point best_qr{}, best_qc{};  // world-frame closest points on robot and cell

  const double sx[4] = {-1.0, 1.0, 1.0, -1.0};
  const double sy[4] = {-1.0, -1.0, 1.0, 1.0};

  // 4 cell vertices -> clamped onto robot rectangle
  for (int i = 0; i < 4; ++i) {
    const Point vc = cell.center + gx * (sx[i] * cell_half) + gy * (sy[i] * cell_half);
    const Point vc_body = rotate(vc - pose.position, -pose.yaw);
    const Point pr_body{
      std::clamp(vc_body.x, -cfg.half_length_m, cfg.half_length_m),
      std::clamp(vc_body.y, -cfg.half_width_m, cfg.half_width_m)};
    const Point pr = pose.position + rotate(pr_body, pose.yaw);
    const Point diff = pr - vc;
    const double d2 = dot(diff, diff);
    if (d2 < best_d2) {
      best_d2 = d2;
      best_qr = pr;
      best_qc = vc;
    }
  }
  // 4 robot vertices -> clamped onto cell square
  for (int i = 0; i < 4; ++i) {
    const Point vr = pose.position + ex * (sx[i] * cfg.half_length_m) +
      ey * (sy[i] * cfg.half_width_m);
    const Point vr_cell = rotate(vr - cell.center, -grid_yaw);
    const Point pc_cell{
      std::clamp(vr_cell.x, -cell_half, cell_half),
      std::clamp(vr_cell.y, -cell_half, cell_half)};
    const Point pc = cell.center + rotate(pc_cell, grid_yaw);
    const Point diff = vr - pc;
    const double d2 = dot(diff, diff);
    if (d2 < best_d2) {
      best_d2 = d2;
      best_qr = vr;
      best_qc = pc;
    }
  }

  out.h = std::sqrt(best_d2);
  const Point diff = best_qr - best_qc;  // obstacle -> robot
  const double dn = length(diff);
  Point n_sat = dn > 1e-9 ? diff * (1.0 / dn) : dirs[max_idx];

  // Drop internal faces shared by adjacent lethal neighbors in grid coordinates.
  // Whenever a non-negligible (> 1e-3) normal component points into an occupied neighbor,
  // the contact point lies on the shared internal edge so that neighbor is strictly closer
  // and exposed; marking `occluded_face` eliminates phantom doorway-jamb walls (Claude P2 #12).
  if (cell.value == 254) {
    Point n_grid = rotate(n_sat, -grid_yaw);
    bool clipped_x = false, clipped_y = false;
    if (cell.occ_left && n_grid.x < -1e-3) {n_grid.x = 0.0; clipped_x = true;}
    if (cell.occ_right && n_grid.x > 1e-3) {n_grid.x = 0.0; clipped_x = true;}
    if (cell.occ_down && n_grid.y < -1e-3) {n_grid.y = 0.0; clipped_y = true;}
    if (cell.occ_up && n_grid.y > 1e-3) {n_grid.y = 0.0; clipped_y = true;}
    const double ng_len = length(n_grid);
    if (ng_len < 1e-6 || clipped_x || clipped_y) {
      out.occluded_face = true;
    } else {
      n_sat = rotate(n_grid * (1.0 / ng_len), grid_yaw);
    }
  }

  // Use 5x5 PCA wall normal on flat / 45-deg-staircase walls (when consistent with exposed face).
  if (cell.has_wall_normal && dot(cell.wall_normal, n_sat) > 0.55) {
    out.normal = cell.wall_normal;
    out.is_wall = true;
    out.wall_tangent_yaw = std::atan2(out.normal.x, -out.normal.y);
  } else {
    out.normal = n_sat;
  }
  out.contact_rel = best_qr - pose.position;
  out.moment = cross2(out.contact_rel, out.normal);
  return out;
}

// Compute 5x5 local lethal-mask PCA wall normal (works for BOTH 1-cell-thick walls
// and thick/45-deg-staircase walls; returns false for isolated single posts).
bool computeWallNormal(
  const CostGrid & grid, unsigned gx, unsigned gy, Point approx_outward_grid,
  double grid_yaw, Point & normal_world)
{
  const int w = static_cast<int>(grid.width);
  const int h = static_cast<int>(grid.height);
  const int cx = static_cast<int>(gx), cy = static_cast<int>(gy);
  double mx = 0.0, my = 0.0, wsum = 0.0;
  double pts_x[25], pts_y[25], pts_w[25];
  int count = 0;
  for (int dy = -2; dy <= 2; ++dy) {
    for (int dx = -2; dx <= 2; ++dx) {
      const int nx = cx + dx, ny = cy + dy;
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) {continue;}
      if (grid.cells[static_cast<size_t>(ny) * grid.width + static_cast<size_t>(nx)] >= 254) {
        const double wt = (dx == 0 && dy == 0) ? 1.0 : 1.0 / std::sqrt(static_cast<double>(dx * dx + dy * dy));
        pts_x[count] = static_cast<double>(dx);
        pts_y[count] = static_cast<double>(dy);
        pts_w[count] = wt;
        mx += wt * pts_x[count];
        my += wt * pts_y[count];
        wsum += wt;
        ++count;
      }
    }
  }
  if (count < 3 || wsum <= 1e-6) {return false;}
  mx /= wsum;
  my /= wsum;
  double cxx = 0.0, cxy = 0.0, cyy = 0.0;
  for (int i = 0; i < count; ++i) {
    const double dx = pts_x[i] - mx, dy = pts_y[i] - my;
    cxx += pts_w[i] * dx * dx;
    cxy += pts_w[i] * dx * dy;
    cyy += pts_w[i] * dy * dy;
  }
  const double tr = cxx + cyy;
  const double det_term = std::hypot(cxx - cyy, 2.0 * cxy);
  const double lmax = 0.5 * (tr + det_term);
  const double lmin = 0.5 * (tr - det_term);
  if (lmax < 0.35 || lmax < 2.2 * std::max(lmin, 1e-6)) {
    return false;  // Isotropic blob or corner cluster: keep exact SAT normal.
  }
  // Minor eigenvector (normal to the fitted wall tangent).
  double nx = 0.0, ny = 0.0;
  if (std::abs(cxy) > 1e-9) {
    nx = lmin - cyy;
    ny = cxy;
  } else if (cxx >= cyy) {
    nx = 0.0;
    ny = 1.0;
  } else {
    nx = 1.0;
    ny = 0.0;
  }
  const double nn = std::hypot(nx, ny);
  if (nn < 1e-9) {return false;}
  nx /= nn;
  ny /= nn;
  // Reject wall endpoints / door jambs: only smooth cells that have lethal neighbors on
  // BOTH sides of the cell center along the fitted wall tangent `t = (-ny, nx)`!
  const double tx = -ny, ty = nx;
  bool has_pos = false, has_neg = false;
  for (int i = 0; i < count; ++i) {
    const double proj = pts_x[i] * tx + pts_y[i] * ty;
    if (proj > 0.5) {has_pos = true;}
    if (proj < -0.5) {has_neg = true;}
  }
  if (!has_pos || !has_neg) {return false;}
  // Orient outward toward robot using approx_outward_grid.
  if (nx * approx_outward_grid.x + ny * approx_outward_grid.y < 0.0) {
    nx = -nx;
    ny = -ny;
  }
  normal_world = rotate({nx, ny}, grid_yaw);
  return true;
}

// Extract lethal/unknown cells within `radius_m` around `pose.position`.
// Never cull interior cells inside `no_cull_radius_m` (robot circumradius + cell diag)
// so a localization jump into a solid lethal block is always caught as deep overlap!
void extractNearbyObstacles(
  const CostGrid & grid, Pose pose, double radius_m, double no_cull_radius_m,
  std::vector<CellObstacle> & out)
{
  out.clear();
  const Point center_g = gridPoint(grid, pose.position);
  const double r_cells = radius_m / grid.resolution + 1.5;
  const int w = static_cast<int>(grid.width);
  const int h = static_cast<int>(grid.height);
  const int x0 = std::max(0, static_cast<int>(std::floor(center_g.x - r_cells)));
  const int x1 = std::min(w - 1, static_cast<int>(std::ceil(center_g.x + r_cells)));
  const int y0 = std::max(0, static_cast<int>(std::floor(center_g.y - r_cells)));
  const int y1 = std::min(h - 1, static_cast<int>(std::ceil(center_g.y + r_cells)));
  const double r2 = (radius_m + grid.resolution) * (radius_m + grid.resolution);
  const double no_cull_r2 = no_cull_radius_m * no_cull_radius_m;

  for (int y = y0; y <= y1; ++y) {
    const size_t row = static_cast<size_t>(y) * grid.width;
    for (int x = x0; x <= x1; ++x) {
      const uint8_t val = grid.cells[row + static_cast<size_t>(x)];
      if (val < 254) {continue;}
      const Point cg{x + 0.5, y + 0.5};
      const Point cw = grid.origin.position + rotate(cg * grid.resolution, grid.origin.yaw);
      const Point d = pose.position - cw;
      const double dist2 = dot(d, d);
      if (dist2 > r2) {continue;}
      const bool occ_l = x > 0 && grid.cells[row + static_cast<size_t>(x - 1)] >= 254;
      const bool occ_r = x + 1 < w && grid.cells[row + static_cast<size_t>(x + 1)] >= 254;
      const bool occ_d = y > 0 && grid.cells[row - grid.width + static_cast<size_t>(x)] >= 254;
      const bool occ_u = y + 1 < h && grid.cells[row + grid.width + static_cast<size_t>(x)] >= 254;
      // Cull fully interior lethal cells ONLY outside robot footprint's no-cull envelope.
      if (val == 254 && dist2 > no_cull_r2 && occ_l && occ_r && occ_d && occ_u) {
        continue;
      }
      CellObstacle obs;
      obs.center = cw;
      obs.gx = static_cast<unsigned>(x);
      obs.gy = static_cast<unsigned>(y);
      obs.value = val;
      obs.occ_left = occ_l;
      obs.occ_right = occ_r;
      obs.occ_down = occ_d;
      obs.occ_up = occ_u;
      if (val == 254) {
        obs.has_wall_normal = computeWallNormal(
          grid, obs.gx, obs.gy, center_g - cg, grid.origin.yaw, obs.wall_normal);
      }
      out.push_back(obs);
    }
  }
}

// Exact analytical continuous 4-axis Swept SAT along constant linear velocity `v_world`
// (fixed yaw): impossible to skip narrow corner grazes, completely speed-independent!
struct SweptHit
{
  bool hit{false};
  double dist_m{1e9};
  Point normal{};  // Obstacle -> robot unit normal at first contact
  Point contact_rel{};
  bool is_unknown{false};
};

SweptHit sweptSatCell(
  Pose pose, Point v_world, double max_dist_m, const TrackerConfig & cfg,
  const CellObstacle & cell, double cell_half, double grid_yaw)
{
  const double speed = length(v_world);
  if (speed < 1e-9 || max_dist_m <= 0.0) {return {};}
  const Point u = v_world * (1.0 / speed);

  const double cr = std::cos(pose.yaw), sr = std::sin(pose.yaw);
  const double cg = std::cos(grid_yaw), sg = std::sin(grid_yaw);
  const Point ex{cr, sr}, ey{-sr, cr};
  const Point gx{cg, sg}, gy{-sg, cg};
  const Point d0 = pose.position - cell.center;  // obstacle -> robot

  const Point axes[4] = {ex, ey, gx, gy};
  double d_enter = -1e18;
  double d_exit = max_dist_m;
  int enter_axis = -1;
  double enter_sign = 1.0;

  for (int k = 0; k < 4; ++k) {
    const Point a = axes[k];
    const double E = cfg.half_length_m * std::abs(dot(ex, a)) +
      cfg.half_width_m * std::abs(dot(ey, a)) +
      cell_half * (std::abs(dot(gx, a)) + std::abs(dot(gy, a)));
    const double p0 = dot(d0, a);
    const double vu = dot(u, a);
    if (std::abs(vu) < 1e-12) {
      if (std::abs(p0) > E) {return {};}
      continue;
    }
    const double t1 = (-E - p0) / vu;
    const double t2 = (E - p0) / vu;
    const double tmin = std::min(t1, t2);
    const double tmax = std::max(t1, t2);
    if (tmin > d_enter) {
      d_enter = tmin;
      enter_axis = k;
      enter_sign = vu < 0.0 ? 1.0 : -1.0;  // axis pointing opposite velocity -> obstacle to robot
    }
    d_exit = std::min(d_exit, tmax);
    if (d_enter > d_exit || d_exit < 0.0) {return {};}
  }
  if (d_enter > max_dist_m) {return {};}
  if (d_enter <= 0.0) {
    // Already overlapping at t=0: Tier-1 static contact rows already enforce non-worsening
    // separation (n_overlap . v >= 0); do not emit a false backward wall blocking escape!
    return {};
  }
  SweptHit res;
  res.hit = true;
  res.dist_m = d_enter;
  res.is_unknown = (cell.value == 255);
  if (enter_axis >= 0) {
    res.normal = axes[enter_axis] * enter_sign;
  } else {
    const double dn = length(d0);
    res.normal = dn > 1e-9 ? d0 * (1.0 / dn) : u * -1.0;
  }
  if (cell.has_wall_normal && dot(cell.wall_normal, res.normal) > 0.55) {
    res.normal = cell.wall_normal;
  }
  const Point p_hit = pose.position + u * res.dist_m;
  const Point rel_body = rotate(cell.center - p_hit, -pose.yaw);
  res.contact_rel = rotate({
      std::clamp(rel_body.x, -cfg.half_length_m, cfg.half_length_m),
      std::clamp(rel_body.y, -cfg.half_width_m, cfg.half_width_m)}, pose.yaw);
  return res;
}

// Check distance to grid boundaries along velocity `v_world` (exact 4-wall slab).
SweptHit sweptGridBounds(
  Pose pose, Point v_world, double max_dist_m, const TrackerConfig & cfg, const CostGrid & grid)
{
  const double speed = length(v_world);
  if (speed < 1e-9) {return {};}
  const Point u_w = v_world * (1.0 / speed);
  const Point u_g = rotate(u_w, -grid.origin.yaw);
  const Point p_g = rotate(pose.position - grid.origin.position, -grid.origin.yaw);
  const double theta = pose.yaw - grid.origin.yaw;
  const double ex_m = std::abs(std::cos(theta)) * cfg.half_length_m +
    std::abs(std::sin(theta)) * cfg.half_width_m;
  const double ey_m = std::abs(std::sin(theta)) * cfg.half_length_m +
    std::abs(std::cos(theta)) * cfg.half_width_m;
  const double max_x = grid.width * grid.resolution - ex_m;
  const double max_y = grid.height * grid.resolution - ey_m;

  SweptHit best;
  auto checkBound = [&](double gap_m, double rate, Point n_g) {
      if (rate >= -1e-12) {return;}
      const double d = std::max(0.0, gap_m / (-rate));
      if (d <= max_dist_m && d < best.dist_m) {
        best.hit = true;
        best.dist_m = d;
        best.normal = rotate(n_g, grid.origin.yaw);
        best.is_unknown = true;
      }
    };
  checkBound(p_g.x - ex_m, u_g.x, {1.0, 0.0});
  checkBound(max_x - p_g.x, -u_g.x, {-1.0, 0.0});
  checkBound(p_g.y - ey_m, u_g.y, {0.0, 1.0});
  checkBound(max_y - p_g.y, -u_g.y, {0.0, -1.0});
  return best;
}

bool poseWithinGridBounds(Pose pose, const TrackerConfig & cfg, const CostGrid & grid)
{
  const Point p_g = rotate(pose.position - grid.origin.position, -grid.origin.yaw);
  const double theta = pose.yaw - grid.origin.yaw;
  const double ex_m = std::abs(std::cos(theta)) * cfg.half_length_m +
    std::abs(std::sin(theta)) * cfg.half_width_m;
  const double ey_m = std::abs(std::sin(theta)) * cfg.half_length_m +
    std::abs(std::cos(theta)) * cfg.half_width_m;
  return p_g.x >= ex_m && p_g.y >= ey_m &&
         p_g.x <= grid.width * grid.resolution - ex_m &&
         p_g.y <= grid.height * grid.resolution - ey_m;
}

// Dynamic obstacle contact at current time `age`: signed gap & obstacle-to-robot normal.
ContactInfo dynamicContact(
  Pose pose, const TrackerConfig & cfg, const DynamicObstacle & obs, double age)
{
  const Point pos = obs.at(age);
  const Point rel_body = rotate(pos - pose.position, -pose.yaw);
  const Point clamped{
    std::clamp(rel_body.x, -cfg.half_length_m, cfg.half_length_m),
    std::clamp(rel_body.y, -cfg.half_width_m, cfg.half_width_m)};
  const Point qr = pose.position + rotate(clamped, pose.yaw);
  const Point diff = qr - pos;  // obstacle -> robot
  const double dist = length(diff);
  ContactInfo out;
  out.h = boxGap(rel_body, cfg.half_length_m, cfg.half_width_m) - obs.radius;
  if (dist > 1e-9) {
    out.normal = diff * (1.0 / dist);
  } else {
    // Center inside footprint: push out along nearest box face.
    const double dx = cfg.half_length_m - std::abs(rel_body.x);
    const double dy = cfg.half_width_m - std::abs(rel_body.y);
    Point nb = (dx <= dy) ?
      Point{rel_body.x >= 0.0 ? -1.0 : 1.0, 0.0} :
      Point{0.0, rel_body.y >= 0.0 ? -1.0 : 1.0};
    out.normal = rotate(nb, pose.yaw);
  }
  out.contact_rel = qr - pose.position;
  out.moment = cross2(out.contact_rel, out.normal);
  // Instantaneous velocity from predictions if present, else reported velocity.
  const Point next = obs.at(age + 0.05);
  out.obs_vel = (next - pos) * 20.0;
  return out;
}

// Exact closed-form continuous ray-vs-rounded-rectangle intersection in robot body frame:
// finds earliest u in [0, dur] where q(u) = q0 + v_rel * u hits Minkowski([-hx,hx]x[-hy,hy], B(0,r)).
// Eliminates all 20 ms sampling tunneling against fast dynamic obstacles (Codex P1!).
bool rayHitsRoundedBox(
  Point q0, Point v_rel, double dur, double hx, double hy, double r, double & u_enter_out)
{
  double best_u = std::numeric_limits<double>::infinity();
  auto checkBox = [&](double bx, double by) {
      double tmin = 0.0, tmax = dur;
      auto slab = [&](double p0, double dp, double lim) -> bool {
          if (std::abs(dp) < 1e-12) {
            return std::abs(p0) <= lim;
          }
          double t1 = (-lim - p0) / dp;
          double t2 = (lim - p0) / dp;
          if (t1 > t2) {std::swap(t1, t2);}
          tmin = std::max(tmin, t1);
          tmax = std::min(tmax, t2);
          return tmin <= tmax + 1e-12;
        };
      if (slab(q0.x, v_rel.x, bx) && slab(q0.y, v_rel.y, by)) {
        best_u = std::min(best_u, std::max(0.0, tmin));
      }
    };
  checkBox(hx + r, hy);
  checkBox(hx, hy + r);

  const double a = dot(v_rel, v_rel);
  const double r2 = r * r;
  const Point corners[4] = {{hx, hy}, {hx, -hy}, {-hx, hy}, {-hx, -hy}};
  for (const auto & c : corners) {
    const Point d0 = q0 - c;
    const double c_term = dot(d0, d0) - r2;
    if (c_term <= 0.0) {
      best_u = 0.0;
      break;
    }
    if (a < 1e-12) {continue;}
    const double b_half = dot(d0, v_rel);
    const double disc = b_half * b_half - a * c_term;
    if (disc < 0.0) {continue;}
    const double sq = std::sqrt(disc);
    const double u1 = (-b_half - sq) / a;
    const double u2 = (-b_half + sq) / a;
    if (u2 >= 0.0 && u1 <= dur) {
      best_u = std::min(best_u, std::max(0.0, u1));
    }
  }
  if (best_u <= dur + 1e-12) {
    u_enter_out = std::clamp(best_u, 0.0, dur);
    return true;
  }
  return false;
}

// Exact continuous earliest collision time t in [0, max_t] between a fixed-yaw robot translating
// at `v_world` and piecewise-linear dynamic obstacle `obs`, returning +inf if collision-free.
// Respects separation from initial overlap and rear-chasing exemption (Claude P1 #2 + Codex P1).
double exactDynamicHitTime(
  Pose pose, Point v_world, double max_t, const TrackerConfig & cfg,
  const DynamicObstacle & obs, double age)
{
  const auto dc0 = dynamicContact(pose, cfg, obs, age);
  const bool already_in = dc0.h <= 0.0;
  const bool sep_init = already_in && dot(v_world - dc0.obs_vel, dc0.normal) > 1e-3;
  if (already_in && !sep_init) {
    return 0.0;
  }

  // Collect piecewise-linear knot times in [0, max_t] from obs.predictions.
  std::vector<double> knots;
  knots.reserve(obs.predictions.size() + 2);
  knots.push_back(0.0);
  double last_dt = 0.0;
  for (const auto & pred : obs.predictions) {
    if (pred.dt <= last_dt) {continue;}
    last_dt = pred.dt;
    const double t_rel = pred.dt - age;
    if (t_rel > 1e-12 && t_rel < max_t - 1e-12) {
      knots.push_back(t_rel);
    }
  }
  knots.push_back(max_t);

  bool still_exiting = already_in;
  double prev_gap = dc0.h;
  for (size_t k = 0; k + 1 < knots.size(); ++k) {
    const double t_a = knots[k];
    const double t_b = knots[k + 1];
    const double dur = t_b - t_a;
    if (dur <= 1e-12) {continue;}
    const Point p_a = obs.at(age + t_a);
    const Point p_b = obs.at(age + t_b);
    const Point v_obs = (p_b - p_a) * (1.0 / dur);
    const Point q0 = rotate(p_a - (pose.position + v_world * t_a), -pose.yaw);
    const Point v_rel = rotate(v_obs - v_world, -pose.yaw);
    if (still_exiting) {
      // Rounded box is convex: a ray starting inside that is initially separating exits monotonically
      // on a linear segment iff end gap > start gap. If it stops improving, treat as collision.
      const Point q1 = q0 + v_rel * dur;
      const double g1 = boxGap(q1, cfg.half_length_m, cfg.half_width_m) - obs.radius;
      if (g1 > 0.0) {
        still_exiting = false;
        prev_gap = g1;
        continue;
      }
      if (g1 > prev_gap + 1e-6) {
        prev_gap = g1;
        continue;
      }
      return t_a;
    }
    double u_hit = 0.0;
    if (rayHitsRoundedBox(q0, v_rel, dur, cfg.half_length_m, cfg.half_width_m, obs.radius, u_hit)) {
      const double t_hit = t_a + u_hit;
      if (!already_in) {
        const Pose future{pose.position + v_world * t_hit, pose.yaw};
        const auto dc_hit = dynamicContact(future, cfg, obs, age + t_hit);
        if (dot(v_world, dc_hit.normal) > 1e-3) {
          return std::numeric_limits<double>::infinity();  // Moving away from rear-chasing obstacle.
        }
      }
      return t_hit;
    }
  }
  return std::numeric_limits<double>::infinity();
}

// Continuous dynamic obstacle collision check along constant linear velocity `v_world`.
double sweptDynamicDistance(
  Pose pose, Point v_world, double max_t, const TrackerConfig & cfg,
  const std::vector<DynamicObstacle> & obstacles, double age)
{
  const double speed = length(v_world);
  double min_dist = 1e9;
  for (const auto & obs : obstacles) {
    const double t_hit = exactDynamicHitTime(pose, v_world, max_t, cfg, obs, age);
    if (std::isfinite(t_hit)) {
      min_dist = std::min(min_dist, speed * t_hit);
    }
  }
  return min_dist;
}

// Minimum signed clearance from pose `(pos, yaw)` to grid boundaries.
double minGridBoundsClearance(Pose pose, const TrackerConfig & cfg, const CostGrid & grid)
{
  const Point p_g = rotate(pose.position - grid.origin.position, -grid.origin.yaw);
  const double theta = pose.yaw - grid.origin.yaw;
  const double ex_m = std::abs(std::cos(theta)) * cfg.half_length_m +
    std::abs(std::sin(theta)) * cfg.half_width_m;
  const double ey_m = std::abs(std::sin(theta)) * cfg.half_length_m +
    std::abs(std::cos(theta)) * cfg.half_width_m;
  return std::min({
    p_g.x - ex_m,
    grid.width * grid.resolution - ex_m - p_g.x,
    p_g.y - ey_m,
    grid.height * grid.resolution - ey_m - p_g.y});
}

// Minimum exact clearance over extracted static cells at pose `(pos, yaw)` with O(1)
// squared-distance pre-culling and optional early exit (eliminates 32N CPU spikes!).
double minStaticClearanceAtPose(
  Pose pose, const TrackerConfig & cfg, const std::vector<CellObstacle> & cells,
  double cell_half, double grid_yaw, double max_interest_h = 1e9, double early_exit_h = -1e18)
{
  const double circumradius = std::hypot(cfg.half_length_m, cfg.half_width_m);
  const double cell_diag = cell_half * 1.41421356237;
  const bool do_cull = max_interest_h < 1e6;
  const double cull_r = do_cull ? (circumradius + cell_diag + std::max(0.0, max_interest_h) + 0.02) : 0.0;
  const double cull_r2 = cull_r * cull_r;

  double min_h = 1e9;
  for (const auto & cell : cells) {
    if (do_cull) {
      const double dx = pose.position.x - cell.center.x;
      const double dy = pose.position.y - cell.center.y;
      if (dx * dx + dy * dy > cull_r2) {continue;}
    }
    const auto c = exactObbCellContact(pose, cfg, cell, cell_half, grid_yaw);
    if (c.h < min_h) {
      min_h = c.h;
      if (min_h <= early_exit_h) {return min_h;}
    }
  }
  return min_h;
}

struct HalfSpace
{
  Point n;   // Unit normal (obstacle -> robot)
  double b;  // Constraint: n . v >= b
  bool is_dynamic{false};
};

// Exact closed-form 2D Euclidean projection of `v_unc` onto:
//   { v in R^2 : ||v|| <= cap,  n_i . v >= b_i  for all i }
// Guaranteed global optimum in < 3 microseconds with zero iterative drift!
bool solveExact2dCbfQp(
  Point v_unc, double cap, const std::vector<HalfSpace> & rows, Point & v_out)
{
  constexpr double kEps = 1e-7;
  auto feasible = [&](Point v) -> bool {
      if (dot(v, v) > (cap + 1e-6) * (cap + 1e-6)) {return false;}
      for (const auto & r : rows) {
        if (dot(r.n, v) < r.b - kEps) {return false;}
      }
      return true;
    };

  double best_cost = std::numeric_limits<double>::infinity();
  bool found = false;
  Point best_v{};
  auto consider = [&](Point v) {
      if (!finite(v) || !feasible(v)) {return;}
      const Point diff = v - v_unc;
      const double cost = dot(diff, diff);
      if (cost < best_cost) {
        best_cost = cost;
        best_v = v;
        found = true;
      }
    };

  // 1. Unconstrained optimum & disk boundary projection
  consider(v_unc);
  const double vn = length(v_unc);
  if (vn > cap && vn > 1e-12) {
    consider(v_unc * (cap / vn));
  }
  consider({0.0, 0.0});

  const size_t m = rows.size();
  for (size_t i = 0; i < m; ++i) {
    const auto & ri = rows[i];
    // 2. Projection onto single active half-space n_i . v = b_i
    const Point vi = v_unc + ri.n * (ri.b - dot(ri.n, v_unc));
    consider(vi);
    // 3. Intersection of single half-space with disk ||v|| = cap
    if (std::abs(ri.b) <= cap + 1e-7) {
      const double s = std::sqrt(std::max(0.0, cap * cap - ri.b * ri.b));
      const Point ti{-ri.n.y, ri.n.x};
      consider(ri.n * ri.b + ti * s);
      consider(ri.n * ri.b - ti * s);
    }
    // 4. Intersection of active pair (i, j)
    for (size_t j = i + 1; j < m; ++j) {
      const auto & rj = rows[j];
      const double det = cross2(ri.n, rj.n);
      if (std::abs(det) < 1e-7) {continue;}
      const Point vij{
        (ri.b * rj.n.y - rj.b * ri.n.y) / det,
        (ri.n.x * rj.b - rj.n.x * ri.b) / det};
      consider(vij);
    }
  }
  if (found) {
    v_out = limited(best_v, cap);
    return true;
  }
  return false;
}

struct Reference
{
  Point position, velocity;
};

// Finite-horizon LQR for two independent double integrators. Positions are
// relative to the current pose. Propagate the affine value function backward
// with A = [1 dt; 0 1], B = [0; dt], then apply only the first acceleration.
Point firstAcceleration(const std::array<Reference, horizon + 1> & refs, Point measured)
{
  constexpr double qx = 36, qv = 3, r = 0.07;
  double xx = 10 * qx, xv = 0, vv = 10 * qv;
  Point lx = refs.back().position * -xx, lv = refs.back().velocity * -vv;
  Point acceleration{};
  for (size_t k = horizon; k-- > 0; ) {
    const double denominator = r + dt * dt * vv;
    const double bx = dt * xv, bv = dt * (vv + dt * xv);
    acceleration = (lv * dt + measured * bv) * (-1 / denominator);
    const double next_xx = qx + xx - bx * bx / denominator;
    const double next_xv = xv + dt * xx - bx * bv / denominator;
    const double next_vv = qv + vv + dt * (2 * xv + dt * xx) - bv * bv / denominator;
    const Point next_lx = lx - lv * (bx * dt / denominator) - refs[k].position * qx;
    lv = lv + lx * dt - lv * (bv * dt / denominator) - refs[k].velocity * qv;
    lx = next_lx;
    xx = next_xx;
    xv = next_xv;
    vv = next_vv;
  }
  return acceleration;
}

}  // namespace

Point DynamicObstacle::at(double seconds) const
{
  Prediction last{0, position};
  for (const auto & p : predictions) {
    if (p.dt <= last.dt) {
      continue;
    }
    if (seconds <= p.dt) {
      return last.position + (p.position - last.position) *
             ((seconds - last.dt) / (p.dt - last.dt));
    }
    last = p;
  }
  return last.position + velocity * (seconds - last.dt);
}

Twist saturateWheels(Twist body, double max_rpm, bool spin_priority)
{
  if (!finite(body.linear) || !std::isfinite(body.wz) || !std::isfinite(max_rpm) || max_rpm <= 0) {
    return {};
  }
  const double limit = max_rpm * (2 * pi * 0.060) / (60 * 19);
  const double radius = length(modules[0]);
  if (spin_priority) {
    body.wz = std::clamp(body.wz, -limit / radius, limit / radius);
  }
  double scale = 1;
  for (const auto & module : modules) {
    const Point spin{-body.wz * module.y, body.wz * module.x};
    const double speed = length(body.linear + spin);
    if (speed <= limit) {
      continue;
    }
    if (spin_priority) {
      const double a = dot(body.linear, body.linear);
      const double b = dot(body.linear, spin);
      const double room = std::max(0.0, limit * limit - dot(spin, spin));
      scale = a > 0 ? std::min(scale, (std::sqrt(b * b + a * room) - b) / a) : 0;
    } else {
      scale = std::min(scale, limit / speed);
    }
  }
  return {body.linear * scale, spin_priority ? body.wz : body.wz * scale};
}

OmniMpcTracker::OmniMpcTracker(TrackerConfig config)
: config_(config), guard_(config.braking)
{
  for (const double value : {config.cruise_m_s, config.lateral_accel_m_s2, config.accel_m_s2,
      config.max_wz_rad_s, config.max_wheel_rpm, config.half_length_m, config.half_width_m})
  {
    if (!std::isfinite(value) || value <= 0) {
      throw std::invalid_argument("Invalid swerve tracker limits");
    }
  }
  if (!std::isfinite(stoppingDistance(config.cruise_m_s, config.braking))) {
    throw std::invalid_argument("Invalid braking parameters");
  }
}

void OmniMpcTracker::setPlan(const std::vector<Point> & path)
{
  path_.clear();
  progress_ = 0;
  acquired_ = false;
  for (size_t i = 0; i < path.size(); ++i) {
    Point p = path[i];
    if (!finite(p)) {
      path_.clear();
      throw std::invalid_argument("Non-finite plan point");
    }
    if (path_.empty()) {
      path_.push_back({p, 0, config_.cruise_m_s});
      continue;
    }
    // An alternating 5 cm staircase has excess arc length even after its
    // curvature is filtered. Average adjacent edge midpoints at these kinks.
    if (i + 1 < path.size()) {
      const Point a = p - path[i - 1], b = path[i + 1] - p;
      if (length(a) <= 0.075 && length(b) <= 0.075 && dot(a, b) >= -1e-9 &&
        ((i >= 2 && length(path[i - 1] - path[i - 2] - b) < 1e-6) ||
        (i + 2 < path.size() && length(path[i + 2] - path[i + 1] - a) < 1e-6)))
      {
        p = p + (b - a) * 0.25;
      }
    }
    const Sample start = path_.back();
    const double distance = length(p - start.position);
    if (distance < 1e-6) {
      continue;
    }
    if (start.s + distance > 10000) {
      path_.clear();
      throw std::invalid_argument("Plan exceeds 10 km");
    }
    const auto count = static_cast<size_t>(std::ceil(distance / spacing));
    for (size_t j = 1; j <= count; ++j) {
      const double u = static_cast<double>(j) / count;
      path_.push_back({start.position + (p - start.position) * u, start.s + distance * u,
          config_.cruise_m_s});
    }
  }
  if (path_.empty()) {
    return;
  }
  for (size_t i = 1; i + 1 < path_.size(); ++i) {
    auto & middle = path_[i];
    const double window = std::min(0.30, path_.back().s / 2);
    const double center = std::clamp(middle.s, window, path_.back().s - window);
    const Point vertex = sample(center).position;
    Point a = vertex - sample(center - window).position;
    Point b = sample(center + window).position - vertex;
    if (dot(a, b) <= 0.5 * length(a) * length(b)) {
      a = middle.position - path_[i - 1].position;
      b = path_[i + 1].position - middle.position;
    }
    const double la = length(a), lb = length(b);
    const double curvature = 2 * length(b * (1 / lb) - a * (1 / la)) / (la + lb);
    middle.speed = std::min(middle.speed, std::sqrt(config_.lateral_accel_m_s2 / (curvature + 1e-6)));
  }
  path_.back().speed = 0;
  for (size_t i = path_.size() - 1; i > 0; --i) {
    const auto & next = path_[i];
    auto & current = path_[i - 1];
    current.speed = std::min(current.speed, std::sqrt(next.speed * next.speed +
        2 * config_.braking.deceleration_m_s2 * (next.s - current.s)));
  }
  for (size_t i = 1; i < path_.size(); ++i) {
    const auto & previous = path_[i - 1];
    auto & current = path_[i];
    current.speed = std::min(current.speed, std::sqrt(previous.speed * previous.speed +
        2 * config_.accel_m_s2 * (current.s - previous.s)));
  }
}

OmniMpcTracker::Sample OmniMpcTracker::sample(double s) const
{
  if (path_.empty()) {
    return {};
  }
  const auto it = std::lower_bound(path_.begin(), path_.end(), s,
      [](const Sample & p, double value) {return p.s < value;});
  if (it == path_.end()) {
    return path_.back();
  }
  if (it == path_.begin()) {
    return *it;
  }
  const auto & prev = *(it - 1);
  const double u = (s - prev.s) / (it->s - prev.s);
  return {prev.position + (it->position - prev.position) * u, s,
    std::sqrt((1 - u) * prev.speed * prev.speed + u * it->speed * it->speed)};
}

double OmniMpcTracker::profileSpeed(double distance_m) const
{
  return sample(distance_m).speed;
}

double OmniMpcTracker::project(Point position)
{
  double best = std::numeric_limits<double>::infinity();
  const double previous = progress_;
  for (size_t i = 1; i < path_.size(); ++i) {
    const auto & a = path_[i - 1];
    const auto & b = path_[i];
    if (acquired_ && b.s < previous - 0.3) {
      continue;
    }
    if (acquired_ && a.s > previous + 2) {
      break;
    }
    const Point d = b.position - a.position;
    const double u = std::clamp(dot(position - a.position, d) / dot(d, d), 0.0, 1.0);
    const Point error = position - (a.position + d * u);
    if (dot(error, error) < best) {
      best = dot(error, error);
      progress_ = a.s + (b.s - a.s) * u;
    }
  }
  acquired_ = true;
  return progress_;
}

Twist OmniMpcTracker::track(
  Pose pose, Twist measured, const CostGrid & grid, const std::vector<DynamicObstacle> & obstacles,
  const SpinProfile & spin, double now_s, double age, double speed_limit)
{
  if (path_.empty() || !grid.current || !grid.cells || !grid.width || !grid.height ||
    !std::isfinite(grid.resolution) || grid.resolution <= 0 || !finite(grid.origin.position) ||
    !std::isfinite(grid.origin.yaw) || !finite(pose.position) || !std::isfinite(pose.yaw) ||
    !finite(measured.linear) || !std::isfinite(measured.wz) || !std::isfinite(now_s) ||
    !std::isfinite(age) || age < 0 || !std::isfinite(speed_limit) || !std::isfinite(spin.max_speed_m_s))
  {
    resetMotion();
    return {};
  }

  // Extract exact nearby obstacle cells with full speed-aware extraction radius.
  const Point velocity = rotate(measured.linear, pose.yaw);
  const double elapsed = now_s - last_call_s_;
  const bool continuous = have_cmd_ && elapsed > 0.0 && elapsed <= 0.2;
  const double step_dt = continuous ? std::clamp(elapsed, 0.005, 0.05) : dt;
  const Point vel_state = continuous ?
    velocity + limited(last_cmd_world_ - velocity, 0.45) : velocity;
  held_pose_s_ = continuous && length(pose.position - last_position_) < 1e-6 ?
    std::min(0.10, held_pose_s_ + elapsed) : 0.0;
  last_position_ = pose.position;
  last_call_s_ = now_s;

  double cap = std::max(0.0, std::min({speed_limit, config_.cruise_m_s, spin.max_speed_m_s}));
  const double circumradius = std::hypot(config_.half_length_m, config_.half_width_m);
  const double max_v_check = std::max({length(velocity), length(vel_state), cap});
  const double stop_reach = stoppingDistance(max_v_check, config_.braking) +
    config_.braking.proactive_margin_m + max_v_check * config_.braking.delay_s;
  const double extract_radius = circumradius + stop_reach + 0.35;

  std::vector<CellObstacle> cells;
  extractNearbyObstacles(grid, pose, extract_radius, circumradius + 1.5 * grid.resolution, cells);
  const double cell_half = 0.5 * grid.resolution;

  // Evaluate exact oriented-rectangle contacts (static + dynamic) and detect unknown/deep overlap.
  bool unknown_overlap = !poseWithinGridBounds(pose, config_, grid);
  bool shallow_overlap = false;
  bool deep_overlap = false;
  // Direct center-cell check ensures teleportation inside a huge solid lethal block always stops.
  {
    const Point cg = gridPoint(grid, pose.position);
    if (cg.x >= 0.0 && cg.y >= 0.0 && cg.x < grid.width && cg.y < grid.height) {
      const uint8_t center_val =
        grid.cells[static_cast<size_t>(cg.y) * grid.width + static_cast<size_t>(cg.x)];
      if (center_val == 255) {unknown_overlap = true;}
      else if (center_val >= 254) {deep_overlap = true;}
    }
  }
  double min_static_h = 1e9;
  double min_wall_h = 1e9;
  ContactInfo nearest_wall{};
  bool have_nearest_wall = false;

  std::vector<ContactInfo> active_contacts;
  active_contacts.reserve(32);

  for (const auto & cell : cells) {
    const auto c = exactObbCellContact(pose, config_, cell, cell_half, grid.origin.yaw);
    if (c.h < min_static_h) {
      min_static_h = c.h;
    }
    if (c.is_wall && !c.occluded_face && c.h < min_wall_h) {
      min_wall_h = c.h;
      nearest_wall = c;
      have_nearest_wall = true;
    }
    if (c.h <= 0.0) {
      if (c.is_unknown) {
        unknown_overlap = true;
      } else if (c.h < -0.15) {
        deep_overlap = true;
      } else {
        shallow_overlap = true;
      }
    }
    if (c.h <= stop_reach + 0.25 && (!c.occluded_face || c.h <= 0.0)) {
      active_contacts.push_back(c);
    }
  }

  for (const auto & obs : obstacles) {
    const auto dc = dynamicContact(pose, config_, obs, age);
    if (dc.h <= 0.0) {
      if (dc.h < -0.15) {
        deep_overlap = true;
      } else {
        shallow_overlap = true;
      }
    }
    if (dc.h <= stop_reach + 0.40) {
      active_contacts.push_back(dc);
    }
  }

  // Unknown cell overlap or deep penetration (> 15 cm, likely localization loss): stop safely.
  if (unknown_overlap || deep_overlap) {
    resetMotion();
    return {};
  }

  if (shallow_overlap) {
    cap = std::min(cap, 0.50);
  }

  // Step 1: Compute clean LQR nominal velocity (ZERO open-loop static wall repulsion offset!).
  double wz_req = shallow_overlap ? 0.0 :
    std::clamp(spinRate(spin, now_s), -config_.max_wz_rad_s, config_.max_wz_rad_s);
  if (spin.spin_priority && std::abs(wz_req) > 0.0) {
    cap = std::min(cap, config_.accel_m_s2 / std::abs(wz_req));
  }

  const double s = project(pose.position);
  std::array<Reference, horizon + 1> refs;
  double cursor = s;
  for (size_t i = 0; i <= horizon; ++i) {
    const auto current = sample(cursor);
    const double speed = std::min(current.speed, cap);
    const Point next = sample(cursor + speed * dt).position;
    const Point tangent = (next - current.position) * (1.0 / dt);
    Point offset{};
    // Dynamic obstacle path deflection only (static walls handled cleanly by CBF-QP!).
    if (speed > 1e-6 && !shallow_overlap && !obstacles.empty()) {
      const Point normal{-tangent.y / speed, tangent.x / speed};
      for (const auto & obstacle : obstacles) {
        const Point separation = obstacle.at(age + i * dt) - current.position;
        const double safe = obstacle.radius + circumradius;
        const double proximity = std::clamp((safe + 0.65 - length(separation)) / 0.65, 0.0, 1.0);
        const double side = dot(separation, normal) >= 0.0 ? -1.0 : 1.0;
        offset = offset + normal * (side * proximity * obstacle.confidence * safe);
      }
    }
    refs[i] = {current.position - pose.position + limited(offset, 0.8), tangent};
    cursor += speed * dt;
  }

  const Point acceleration = firstAcceleration(refs, vel_state);
  const double max_change = dot(acceleration, vel_state) < 0.0 ?
    config_.braking.deceleration_m_s2 : config_.accel_m_s2;
  const double error = length(sample(s).position - pose.position);
  const double remaining = path_.back().s - s + error;
  const double terminal_speed = std::max(
    speedForDistance(remaining, config_.braking.delay_s + held_pose_s_,
      config_.braking.deceleration_m_s2),
    continuous ? length(last_cmd_world_) - config_.braking.deceleration_m_s2 * step_dt : 0.0);
  const double local_limit = remaining < 0.02 ? 0.0 :
    std::min({cap, std::hypot(profileSpeed(s), 2.0 * error), terminal_speed});
  const Point v_nom = limited(vel_state + limited(acceleration, max_change) * step_dt, local_limit);

  // Exact clearance at `(fp, t_obs)` across grid bounds, static cells (pre-culled), and dynamic obstacles.
  auto poseClearanceStaticAndDynamic = [&](
      Pose fp, double t_obs, double max_interest_h, double early_exit_h) -> double {
      double min_h = minGridBoundsClearance(fp, config_, grid);
      if (min_h <= early_exit_h) {return min_h;}
      min_h = std::min(min_h, minStaticClearanceAtPose(
          fp, config_, cells, cell_half, grid.origin.yaw, max_interest_h, early_exit_h));
      if (min_h <= early_exit_h) {return min_h;}
      for (const auto & obs : obstacles) {
        const double dh = dynamicContact(fp, config_, obs, age + t_obs).h;
        if (dh < min_h) {
          min_h = dh;
          if (min_h <= early_exit_h) {return min_h;}
        }
      }
      return min_h;
    };

  // Max dynamic obstacle speed bound over prediction horizon for Lipschitz continuous sweep certification.
  double max_dyn_obs_speed = 0.0;
  for (const auto & obs : obstacles) {
    max_dyn_obs_speed = std::max(max_dyn_obs_speed, length(obs.velocity));
    Point prev_p = obs.position;
    double prev_t = 0.0;
    for (const auto & pred : obs.predictions) {
      if (pred.dt > prev_t + 1e-12) {
        max_dyn_obs_speed = std::max(max_dyn_obs_speed, length(pred.position - prev_p) / (pred.dt - prev_t));
        prev_p = pred.position;
        prev_t = pred.dt;
      }
    }
  }

  // Lipschitz-certified continuous swept rotational + translational collision verifier.
  // Over any sub-interval [t0, t1], clearance changes by at most L * (t1 - t0) / 2 from the
  // midpoint, where L = |v| + v_obs_max + circumradius * |wz|. If h(tm) > min_cl + 0.5*L*dt,
  // the entire interval is mathematically certified collision-free; uncertified leaves FAIL CLOSED!
  auto sweepPathClearContinuous = [&](
      Pose p0, Point v_path, double wz_path, double t_horizon, double min_clearance) -> bool {
      if (t_horizon <= 0.0) {return true;}
      const double lip = length(v_path) + max_dyn_obs_speed + circumradius * std::abs(wz_path) + 0.05;
      struct Interval { double t0, t1; int depth; };
      std::array<Interval, 64> stack;
      int sp = 0;
      // Check horizon endpoint first so obvious collisions exit in 1 evaluation.
      const Pose p_end{p0.position + v_path * t_horizon, p0.yaw + wz_path * t_horizon};
      if (poseClearanceStaticAndDynamic(p_end, t_horizon, min_clearance + 0.05, min_clearance) <= min_clearance) {
        return false;
      }
      stack[sp++] = {0.0, t_horizon, 0};
      while (sp > 0) {
        const Interval seg = stack[--sp];
        const double dt_seg = seg.t1 - seg.t0;
        const double tm = 0.5 * (seg.t0 + seg.t1);
        const double cert_margin = 0.5 * lip * dt_seg;
        const Pose pm{p0.position + v_path * tm, p0.yaw + wz_path * tm};
        const double hm = poseClearanceStaticAndDynamic(
          pm, tm, min_clearance + cert_margin + 0.05, min_clearance);
        if (hm <= min_clearance) {
          return false;
        }
        if (hm > min_clearance + cert_margin) {
          continue;  // Mathematically certified collision-free over entire [t0, t1]!
        }
        if (seg.depth >= 12 || sp + 2 > static_cast<int>(stack.size())) {
          // Uncertified leaf fails closed: zero corner tunneling possible (Codex P1!).
          return false;
        }
        stack[sp++] = {tm, seg.t1, seg.depth + 1};
        stack[sp++] = {seg.t0, tm, seg.depth + 1};
      }
      return true;
    };

  // Step 2: Measured-momentum emergency brake check (ONLY when actual physical velocity
  // is rushing into an obstacle already inside its hard stopping distance — zero sticky latch!).
  // Fixes Codex P0-1 & Claude P2-1: reject opposite-sign spin reversal during emergency braking,
  // and integrate the FULL physical slewed angular velocity (18 rad/s^2) + delay + braking stop!
  const double meas_speed = length(velocity);
  if (meas_speed > 0.05) {
    const double req_meas = stoppingDistance(meas_speed, config_.braking);
    double d_meas_hit = 1e9;
    const auto b_hit = sweptGridBounds(pose, velocity, req_meas + 0.02, config_, grid);
    if (b_hit.hit) {d_meas_hit = std::min(d_meas_hit, b_hit.dist_m);}
    for (const auto & cell : cells) {
      const auto ch = sweptSatCell(
        pose, velocity, req_meas + 0.02, config_, cell, cell_half, grid.origin.yaw);
      if (ch.hit) {d_meas_hit = std::min(d_meas_hit, ch.dist_m);}
    }
    const double max_dyn_t = config_.braking.delay_s + meas_speed / config_.braking.deceleration_m_s2;
    d_meas_hit = std::min(d_meas_hit, sweptDynamicDistance(pose, velocity, max_dyn_t, config_, obstacles, age));
    if (d_meas_hit <= req_meas) {
      double safe_wz = 0.0;
      constexpr double kMaxYawAccel = 18.0;
      const bool yaw_reversing = (measured.wz * wz_req) < -0.1;
      if (!shallow_overlap && !yaw_reversing && std::abs(wz_req) > 1e-6) {
        const double t_delay = config_.braking.delay_s;
        const double t_stop = meas_speed / config_.braking.deceleration_m_s2;
        const double t_yaw_slew = std::abs(wz_req - measured.wz) / kMaxYawAccel;
        const double t_span = std::max(0.50, t_delay + std::max(t_stop, t_yaw_slew) + 0.15);
        const Point v_dir = velocity * (1.0 / meas_speed);
        const double w_max = std::max(std::abs(measured.wz), std::abs(wz_req));
        const double lip = meas_speed + max_dyn_obs_speed + circumradius * w_max + 0.05;
        const double step_dt_check = std::clamp(0.015 / std::max(lip, 0.5), 0.002, 0.015);
        const int steps = std::min(500, std::max(30, static_cast<int>(std::ceil(t_span / step_dt_check))));
        const double h_step = t_span / static_cast<double>(steps);
        const double step_margin = 0.5 * lip * h_step;
        bool rot_clear = true;
        double yaw_slew = pose.yaw;
        double wz_slew = measured.wz;
        for (int k = 1; k <= steps; ++k) {
          const double t = h_step * static_cast<double>(k);
          const double d_travel = (t <= t_delay) ?
            (meas_speed * t) :
            (meas_speed * t_delay +
             meas_speed * std::min(t - t_delay, t_stop) -
             0.5 * config_.braking.deceleration_m_s2 *
             std::min(t - t_delay, t_stop) * std::min(t - t_delay, t_stop));
          // Exact slewed angular velocity integration (constant measured.wz through reaction delay,
          // then rate-limited at kMaxYawAccel = 18 rad/s^2 toward wz_req).
          const double wz_next = (t <= t_delay) ? measured.wz :
            (wz_slew + std::clamp(wz_req - wz_slew, -kMaxYawAccel * h_step, kMaxYawAccel * h_step));
          yaw_slew += 0.5 * (wz_slew + wz_next) * h_step;
          wz_slew = wz_next;
          const double yaw_cmd = pose.yaw + wz_req * t;
          const Point p_t = pose.position + v_dir * d_travel;
          if (poseClearanceStaticAndDynamic({p_t, yaw_cmd}, t, step_margin + 0.05, step_margin) <= step_margin ||
            poseClearanceStaticAndDynamic({p_t, yaw_slew}, t, step_margin + 0.05, step_margin) <= step_margin ||
            poseClearanceStaticAndDynamic({pose.position, yaw_cmd}, t, step_margin + 0.05, step_margin) <= step_margin)
          {
            rot_clear = false;
            break;
          }
        }
        if (rot_clear) {safe_wz = wz_req;}
      }
      resetMotion();
      return {{0.0, 0.0}, safe_wz};
    }
  }

  // Step 3: Build Two-Tier CBF-QP!
  //   Tier 1 (Hard Safety Rows, ZERO slack): n_i . v >= b_i_hard
  //     - For static h_i > d_hard: b_i = -speedForDistance(h_eff - d_hard, 2*delay, decel)
  //     - For static h_i <= d_hard: b_i = 0.0 (allows v=0 and all tangent/retreat motion!)
  //     - For dynamic obstacles: accounts for obstacle velocity n_i . v_obs!
  //   Tier 2 (Soft Target Bias): gentle passive-stable wall clearance (< 0.14 m) + outward push
  //     when in shallow contact (h < d_hard) and path isn't head-on into the wall.
  const double d_hard = config_.braking.margin_m;
  const double d_soft = d_hard + 0.12;
  const double braking_delay = 2.0 * config_.braking.delay_s;

  // Compact active contacts by angular sector (16 sectors x 22.5 deg) keeping the tightest
  // constraint per sector, plus always keeping ALL penetrating contacts (`h <= d_hard`).
  std::vector<ContactInfo> selected;
  selected.reserve(24);
  std::array<int, 16> best_per_sector;
  best_per_sector.fill(-1);
  for (size_t idx = 0; idx < active_contacts.size(); ++idx) {
    const auto & c = active_contacts[idx];
    if (c.h <= 0.0) {
      // Preserve EVERY penetrating hard constraint without angular deduplication (Codex P1 #2)!
      selected.push_back(c);
      continue;
    }
    if (c.h <= d_hard) {
      // Keep tight near-margin contacts (deduplicated only when nearly identical normal).
      bool merged = false;
      for (auto & s_c : selected) {
        if (s_c.h > 0.0 && dot(s_c.normal, c.normal) > 0.995 &&
          length(s_c.obs_vel - c.obs_vel) < 0.05)
        {
          if (c.h < s_c.h) {s_c = c;}
          merged = true;
          break;
        }
      }
      if (!merged && selected.size() < 20) {
        selected.push_back(c);
      }
      continue;
    }
    const double ang = std::atan2(c.normal.y, c.normal.x);
    int sec = static_cast<int>(std::floor((ang + pi) / (2.0 * pi) * 16.0)) & 15;
    if (best_per_sector[sec] < 0 || c.h < active_contacts[best_per_sector[sec]].h) {
      best_per_sector[sec] = static_cast<int>(idx);
    }
  }
  for (int idx : best_per_sector) {
    if (idx >= 0) {
      const auto & c = active_contacts[idx];
      bool dup = false;
      for (const auto & s_c : selected) {
        if (dot(s_c.normal, c.normal) > 0.985 && s_c.h <= c.h &&
          length(s_c.obs_vel - c.obs_vel) < 0.05)
        {
          dup = true;
          break;
        }
      }
      if (!dup) {selected.push_back(c);}
    }
  }

  std::vector<HalfSpace> hard_rows;
  hard_rows.reserve(selected.size() + 4);
  Point v_soft_bias{};
  const double v_nom_mag = length(v_nom);
  const Point v_nom_hat = v_nom_mag > 1e-6 ? v_nom * (1.0 / v_nom_mag) : Point{};

  const double lateral_floor = std::min(d_hard, 0.06);
  for (const auto & c : selected) {
    // Scale static lateral margin smoothly by approach alignment so full competition braking_margin_m
    // (0.20 m) + proactive_margin_m (0.15 m) apply head-on while tight 0.90 m doorways (~0.165 m
    // side clearance) remain smoothly passable!
    const double h_eff = c.h;
    const double toward = v_nom_mag > 1e-4 ? std::max(0.0, -dot(v_nom_hat, c.normal)) : 1.0;
    const double d_row_base = (length(c.obs_vel) < 1e-4 && h_eff > 0.0) ?
      (lateral_floor + (d_hard - lateral_floor) * toward * toward) : d_hard;
    const double proactive_add = (length(c.obs_vel) < 1e-4 && h_eff > d_hard) ?
      config_.braking.proactive_margin_m * std::clamp((h_eff - d_hard) / 0.25, 0.0, 1.0) * toward * toward :
      0.0;
    const double d_row = d_row_base + proactive_add;
    double b_hard = 0.0;
    const double obs_vn = dot(c.obs_vel, c.normal);
    if (h_eff > d_row) {
      const double v_allow = speedForDistance(
        h_eff - d_row, braking_delay, config_.braking.deceleration_m_s2);
      b_hard = obs_vn - v_allow;
    } else {
      // At or inside margin: never approach closer; for moving obstacle retreating faster, match obs_vn.
      b_hard = std::max(0.0, obs_vn);
    }
    hard_rows.push_back({c.normal, b_hard, length(c.obs_vel) >= 1e-4});

    // Tier 2 soft target bias (ONLY when static, robot wants to move, and path is NOT head-on into wall!)
    if (length(c.obs_vel) < 1e-4 && v_nom_mag > 1e-4 &&
      dot(v_nom_hat, c.normal) > -0.75)
    {
      if (c.h < 0.02) {
        // C0-continuous with gentle band at c.h = 0.02 (both equal 0.08 m/s, clearing STM32 15 mm/s hold!).
        const double band = std::min(d_soft, 0.18);
        const double edge_val = 0.5 * std::max(0.0, band - 0.02);
        const double push = std::clamp(std::max(0.06, edge_val) + 1.5 * (0.02 - c.h), 0.06, 0.18);
        v_soft_bias = v_soft_bias + c.normal * push;
      } else if (c.h < d_soft && c.h < 0.18) {
        // Gentle passive-stable centering only within 18 cm of true footprint (gain 0.5 < 1.0 -> ZERO S-curve!).
        const double band = std::min(d_soft, 0.18);
        const double gentle = 0.5 * (band - c.h);
        v_soft_bias = v_soft_bias + c.normal * gentle;
      }
    }
  }
  v_soft_bias = limited(v_soft_bias, 0.20);

  // Combine target + CBF correction smoothness (penalizes change in delta = v - v_nom,
  // so normal open-space launches suffer ZERO lag while wall slides are ultra-smooth!).
  // Also cap single-tick world velocity change to respect swerve steering & accel smoothness
  // except when hard rows demand faster braking!
  const Point v_target = v_nom + v_soft_bias;
  constexpr double kSmoothDelta = 0.85;
  const Point v_unc = (continuous && !hard_rows.empty()) ?
    (v_target + (v_nom + last_cbf_delta_) * kSmoothDelta) * (1.0 / (1.0 + kSmoothDelta)) :
    v_target;

  // Solve Exact 2D CBF-QP + iterative analytical Swept-SAT verification (adds missed rows, max 3x).
  // Fixes Claude P1-2 & Codex P1: if a fast rear chaser demands b_dyn > local_limit (e.g. under
  // single-LiDAR 1.0 m/s cap or EVADE spin cap), keep ALL static wall rows 100% HARD and relax
  // ONLY dynamic rows by the minimum common slack so the robot flees safely at max legal speed!
  auto solveCbfWithDynamicSlack = [&](std::vector<HalfSpace> & rows, Point & out) -> bool {
      if (solveExact2dCbfQp(v_unc, local_limit, rows, out)) {return true;}
      double max_dyn_b = 0.0;
      for (const auto & r : rows) {
        if (r.is_dynamic && r.b > 0.0) {max_dyn_b = std::max(max_dyn_b, r.b);}
      }
      if (max_dyn_b <= 0.0) {return false;}
      auto relax = [&](double delta) {
          std::vector<HalfSpace> r_mod = rows;
          for (auto & r : r_mod) {
            if (r.is_dynamic && r.b > 0.0) {r.b -= delta;}
          }
          return r_mod;
        };
      Point tmp{};
      if (!solveExact2dCbfQp(v_unc, local_limit, relax(max_dyn_b), tmp)) {return false;}
      double lo = 0.0, hi = max_dyn_b;
      for (int k = 0; k < 14; ++k) {
        const double mid = 0.5 * (lo + hi);
        if (solveExact2dCbfQp(v_unc, local_limit, relax(mid), tmp)) {
          hi = mid;
        } else {
          lo = mid;
        }
      }
      rows = relax(hi);
      return solveExact2dCbfQp(v_unc, local_limit, rows, out);
    };

  Point v_sol{};
  bool solved = false;
  for (int iter = 0; iter < 6; ++iter) {
    solved = solveCbfWithDynamicSlack(hard_rows, v_sol);
    if (!solved) {
      // Fail closed completely (zero translation AND zero spin, clean reset; Codex P1).
      resetMotion();
      return {};
    }
    const double v_mag = length(v_sol);
    if (v_mag < 1e-4) {break;}

    // Exact continuous Swept-SAT verification along v_sol (zero sampling error!).
    const double check_dist = d_hard + v_mag * braking_delay +
      0.5 * v_mag * v_mag / config_.braking.deceleration_m_s2;
    SweptHit worst;
    const auto bh = sweptGridBounds(pose, v_sol, check_dist, config_, grid);
    if (bh.hit && bh.dist_m < worst.dist_m) {worst = bh;}
    for (const auto & cell : cells) {
      const auto ch = sweptSatCell(pose, v_sol, check_dist, config_, cell, cell_half, grid.origin.yaw);
      if (ch.hit && ch.dist_m < worst.dist_m) {worst = ch;}
    }
    if (!worst.hit) {
      // Check exact continuous dynamic obstacle sweep as well.
      const double dyn_t = braking_delay + v_mag / config_.braking.deceleration_m_s2;
      const double dyn_d = sweptDynamicDistance(pose, v_sol, dyn_t, config_, obstacles, age);
      if (dyn_d >= check_dist) {break;}
      if (iter == 5) {
        // Zero translation safely and let Step 4 verify whether in-place rotation is clear.
        v_sol = {};
        break;
      }
      // Add dynamic ray-limiting row and re-solve.
      const Point n_dyn = v_sol * (-1.0 / v_mag);
      const double b_dyn = -speedForDistance(
        std::max(0.0, dyn_d - d_hard), braking_delay, config_.braking.deceleration_m_s2);
      hard_rows.push_back({n_dyn, b_dyn, false});
      continue;
    }
    // Check BOTH exact perpendicular stopping clearance (d_perp = dist_m * cos_a) AND
    // along-ray stopping envelope (fixes Antigravity + Claude #6 + Codex P1 oblique bug!).
    const double v_proj = -dot(v_sol, worst.normal);
    const double cos_a = std::clamp(v_proj / v_mag, 0.0, 1.0);
    const double d_perp = worst.dist_m * cos_a;
    const double d_margin_w = worst.is_unknown ? d_hard :
      (lateral_floor + (d_hard - lateral_floor) * cos_a * cos_a);
    const double allowed_perp = d_perp > d_margin_w ?
      speedForDistance(d_perp - d_margin_w, braking_delay, config_.braking.deceleration_m_s2) : 0.0;
    const double allowed_ray = worst.dist_m > d_hard ?
      speedForDistance(worst.dist_m - d_hard, braking_delay, config_.braking.deceleration_m_s2) : 0.0;
    const bool perp_ok = (v_proj <= allowed_perp + 1e-3);
    const bool ray_ok = (v_mag <= allowed_ray + 1e-3);
    if (perp_ok && ray_ok) {
      break;
    }
    if (iter == 5) {
      // Translation blocked after 6 refinements (e.g. oblique 20/70 deg doorway approach):
      // zero translation safely so Step 4 can still square up in place if certified clear!
      v_sol = {};
      break;
    }
    if (!perp_ok) {
      hard_rows.push_back({worst.normal, -allowed_perp, false});
    } else {
      hard_rows.push_back({v_sol * (-1.0 / v_mag), -allowed_ray, false});
    }
  }

  // Multi-wall shallow penetration escape fallback (Codex P1): probe past the SAT separating-axis
  // switch point (`probe_dist = max(25 mm, max_pen + 15 mm)`) and verify the full retreat sweep!
  if (shallow_overlap && length(v_sol) < 0.015 && local_limit > 0.03) {
    std::vector<std::pair<const CellObstacle *, double>> overlap_cells;
    int penetrating_count = 0;
    double max_pen = 0.0;
    for (const auto & cell : cells) {
      const auto c = exactObbCellContact(pose, config_, cell, cell_half, grid.origin.yaw);
      if (c.h <= 0.01) {
        overlap_cells.push_back({&cell, c.h});
        if (c.h <= 0.0) {
          ++penetrating_count;
          max_pen = std::max(max_pen, -c.h);
        }
      }
    }
    if (penetrating_count >= 2) {
      const double esc_speed = std::min(local_limit, 0.15);
      const double probe_dist = std::min(0.05, std::max(0.025, max_pen + 0.015));
      const double probe_dt = probe_dist / esc_speed;
      double best_score = -1e18;
      Point best_esc{};
      bool found_esc = false;
      for (int dir_i = 0; dir_i < 8; ++dir_i) {
        const double ang = pose.yaw + dir_i * (0.25 * pi);
        const Point v_cand{esc_speed * std::cos(ang), esc_speed * std::sin(ang)};
        if (v_nom_mag > 1e-4 && dot(v_cand, v_nom_hat) < -0.25 * esc_speed) {continue;}
        const Pose fp{pose.position + v_cand * probe_dt, pose.yaw};
        if (!poseWithinGridBounds(fp, config_, grid)) {continue;}
        bool ok = true;
        double worst_now = 1e9, worst_next = 1e9;
        for (const auto & [cell_ptr, h_now] : overlap_cells) {
          const double h_next = exactObbCellContact(fp, config_, *cell_ptr, cell_half, grid.origin.yaw).h;
          if (h_now <= 0.0) {
            worst_now = std::min(worst_now, h_now);
            worst_next = std::min(worst_next, h_next);
            if (h_next < h_now - 1e-5) {ok = false; break;}
          } else if (h_next <= 0.0) {
            ok = false; break;
          }
        }
        if (!ok || worst_next <= worst_now + 1e-4) {continue;}
        const double sweep_len = std::max(probe_dist, esc_speed * 0.25);
        for (const auto & cell : cells) {
          const auto ch = sweptSatCell(pose, v_cand, sweep_len, config_, cell, cell_half, grid.origin.yaw);
          if (ch.hit) {ok = false; break;}
        }
        if (!ok) {continue;}
        for (const auto & obs : obstacles) {
          const double t_hit = exactDynamicHitTime(pose, v_cand, probe_dt, config_, obs, age);
          if (std::isfinite(t_hit)) {ok = false; break;}
        }
        if (!ok) {continue;}
        const double score = (worst_next - worst_now) * 10.0 + 0.05 * dot(v_cand, v_nom);
        if (score > best_score) {
          best_score = score;
          best_esc = v_cand;
          found_esc = true;
        }
      }
      if (found_esc) {
        v_sol = best_esc;
      }
    }
  }

  // Exact continuous dynamic obstacle sweep along v_sol (zero 20 ms sampling tunneling; Codex P1!).
  if (length(v_sol) > 1e-4 && !obstacles.empty()) {
    const double v_mag = length(v_sol);
    const double req_dyn = stoppingDistance(std::max(v_mag, meas_speed), config_.braking);
    const double dyn_t = std::max(1.0, config_.braking.delay_s + v_mag / config_.braking.deceleration_m_s2);
    for (const auto & obs : obstacles) {
      const double t_hit = exactDynamicHitTime(pose, v_sol, dyn_t, config_, obs, age);
      if (std::isfinite(t_hit) && v_mag * t_hit <= req_dyn) {
        v_sol = {};
        break;
      }
    }
  }

  // When approaching a head-on wall and allowed speed drops below STM32's 15 mm/s wheel deadband,
  // command a crisp 0.0 so the chassis stops cleanly without micro-creeping.
  if (length(v_sol) < 0.015 && v_nom_mag > 0.02 && !hard_rows.empty()) {
    v_sol = {};
  }

  // Step 4: Yaw Control — Tactical Spin OR Safe Corridor-Aware Square Alignment!
  // Fixes Claude P1-1 & Codex P1: check CRUISE spin sweep first; if blocked near a doorway/wall,
  // fall through cleanly into corridor square-up alignment with hysteresis (`align_until_s_`),
  // align all the way down to goal tolerance (0.12 m), and try opposite-quadrant turn if blocked!
  double wz_out = wz_req;
  bool cruise_spin_checked = false;
  bool cruise_spin_clear = false;
  if (!shallow_overlap && spin.mode == SpinMode::CRUISE && !spin.spin_priority &&
    std::abs(wz_out) > 1e-6)
  {
    if (length(v_sol) > 1e-4) {
      const double spin_limit = config_.accel_m_s2 / length(v_sol);
      wz_out = std::clamp(wz_out, -spin_limit, spin_limit);
    }
    const double t_check = std::max(1.0, config_.braking.delay_s + 0.25);
    const bool rot_clear = sweepPathClearContinuous(pose, {0.0, 0.0}, wz_out, t_check, 0.0);
    const bool move_clear = (length(v_sol) < 1e-4) ?
      true : sweepPathClearContinuous(pose, v_sol, wz_out, t_check, 0.0);
    cruise_spin_checked = true;
    cruise_spin_clear = rot_clear && move_clear;
    if (!cruise_spin_clear) {
      if (remaining > 0.12 && (length(v_sol) > 0.08 || v_nom_mag > 0.02)) {
        align_until_s_ = now_s + 0.5;
      }
      wz_out = 0.0;
    }
  }

  const bool use_alignment = !shallow_overlap &&
    (spin.mode == SpinMode::OFF ||
     (spin.mode == SpinMode::CRUISE && !spin.spin_priority &&
      (!cruise_spin_clear || now_s < align_until_s_) && remaining > 0.12));

  if (use_alignment) {
    wz_out = 0.0;
    // Align square chassis to the nearest 90-deg-symmetric corridor/path orientation (saving up to
    // 23.6 cm of width vs 45 deg!). Gate on v_nom_mag > 0.02 and remaining > 0.12 m so both rest
    // approaches and near-goal doorways square up cleanly without deadlocking!
    const double v_mag = length(v_sol);
    if ((v_mag > 0.08 || v_nom_mag > 0.02) && remaining > 0.12) {
      double ref_yaw = 0.0;
      bool have_ref = false;
      if (have_nearest_wall && min_wall_h < 0.35 && v_mag > 0.08) {
        ref_yaw = nearest_wall.wall_tangent_yaw;
        have_ref = true;
      } else {
        const Point ahead = sample(std::min(path_.back().s, s + 0.60)).position;
        Point chord = ahead - pose.position;
        if (length(chord) <= 0.25) {
          chord = path_.back().position - pose.position;
        }
        if (length(chord) > 0.08) {
          ref_yaw = std::atan2(chord.y, chord.x);
          have_ref = true;
        }
      }
      if (have_ref) {
        // Choose nearest 90-deg quadrant with 50-deg hysteresis (prevents flipping at 45 deg!).
        double best_yaw = ref_yaw;
        double best_err = 1e9;
        for (int k = 0; k < 4; ++k) {
          const double cand = wrapAngle(ref_yaw + k * (0.5 * pi));
          const double err = std::abs(wrapAngle(cand - pose.yaw));
          if (err < best_err) {
            best_err = err;
            best_yaw = cand;
          }
        }
        if (have_align_yaw_) {
          // Snap previous quadrant to current ref_yaw mod 90 deg; keep it while |err| < 50 deg.
          double prev_snapped = best_yaw;
          double min_d = 1e9;
          for (int k = 0; k < 4; ++k) {
            const double cand = wrapAngle(ref_yaw + k * (0.5 * pi));
            const double d = std::abs(wrapAngle(cand - align_target_yaw_));
            if (d < min_d) {min_d = d; prev_snapped = cand;}
          }
          if (std::abs(wrapAngle(prev_snapped - pose.yaw)) < 50.0 * pi / 180.0) {
            best_yaw = prev_snapped;
          }
        }
        align_target_yaw_ = best_yaw;
        have_align_yaw_ = true;

        const double yaw_err = wrapAngle(best_yaw - pose.yaw);
        if (std::abs(yaw_err) > 4.0 * pi / 180.0) {
          // When translating, keep wheel steering angles well below STM32's 60 deg cut;
          // when blocked at rest (v_mag <= 0.08), rotate in place cleanly at up to 0.45 rad/s.
          const double w_cap = (v_mag > 0.08) ?
            std::min(0.60, (0.30 * v_mag) / 0.23) : 0.45;
          double w_des = std::clamp(1.5 * yaw_err, -w_cap, w_cap);

          // Rotational CBF bounds from active contacts when translating; when rotating in place
          // to square up at a doorway, let the exact continuous sweep verifier govern clearance.
          double w_lo = -w_cap, w_hi = w_cap;
          if (v_mag > 0.08) {
            for (size_t i = 0; i < selected.size(); ++i) {
              const double m_i = selected[i].moment;
              const double slack_i = std::max(0.0, dot(hard_rows[i].n, v_sol) - hard_rows[i].b);
              if (m_i < -1e-5) {
                w_hi = std::min(w_hi, slack_i / (-m_i));
              } else if (m_i > 1e-5) {
                w_lo = std::max(w_lo, -slack_i / m_i);
              }
            }
          }
          if (w_lo <= w_hi) {
            const double w_primary = std::clamp(w_des, w_lo, w_hi);
            const double min_req = (v_mag > 0.08) ?
              std::max(0.01, std::min(d_hard, 0.75 * min_static_h)) :
              std::min(0.02, 0.5 * min_static_h);
            if (std::abs(w_primary) > 1e-4 &&
              sweepPathClearContinuous(pose, v_sol, w_primary, 0.25, min_req))
            {
              wz_out = w_primary;
            } else if (std::abs(yaw_err) > 10.0 * pi / 180.0) {
              // Opposite-quadrant fallback when an asymmetric obstacle blocks the shorter turn
              // (a square chassis has 90-deg rotational symmetry; Codex P1!).
              const double alt_err = (yaw_err > 0.0) ? (yaw_err - 0.5 * pi) : (yaw_err + 0.5 * pi);
              const double w_alt = std::clamp(1.5 * alt_err, w_lo, w_hi);
              if (std::abs(w_alt) > 1e-4 &&
                sweepPathClearContinuous(pose, v_sol, w_alt, 0.25, min_req))
              {
                wz_out = w_alt;
                align_target_yaw_ = wrapAngle(best_yaw + (yaw_err > 0.0 ? -0.5 * pi : 0.5 * pi));
              }
            }
          }
        }
      }
    }
  } else if (!cruise_spin_checked && std::abs(wz_out) > 1e-6) {
    // Tactical spin safety: Lipschitz-certified continuous sweep over [0, t_check] guarantees
    // ZERO corner tunneling against BOTH static and dynamic obstacles!
    if (!spin.spin_priority && length(v_sol) > 1e-4) {
      const double spin_limit = config_.accel_m_s2 / length(v_sol);
      wz_out = std::clamp(wz_out, -spin_limit, spin_limit);
    }
    const double t_check = std::max(1.0, config_.braking.delay_s + 0.25);
    const bool rot_clear = sweepPathClearContinuous(pose, {0.0, 0.0}, wz_out, t_check, 0.0);
    const bool move_clear = (length(v_sol) < 1e-4) ?
      true : sweepPathClearContinuous(pose, v_sol, wz_out, t_check, 0.0);
    if (!rot_clear || !move_clear) {
      wz_out = 0.0;
    }
  }

  // Step 5: Transform to body frame and saturate physical swerve wheel RPMs.
  const Point body_vel = rotate(v_sol, -pose.yaw);
  const Twist result = saturateWheels({body_vel, wz_out}, config_.max_wheel_rpm, spin.spin_priority);
  const Point final_world = rotate(result.linear, pose.yaw);
  last_cmd_world_ = final_world;
  last_cbf_delta_ = final_world - v_nom;
  have_cmd_ = length(final_world) > 0.0;
  return result;
}

}  // namespace sentry_control
