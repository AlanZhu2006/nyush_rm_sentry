#include "sentry_control/omni_mpc_core.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <cmath>
#include <limits>

namespace sentry_control
{
namespace
{
// Positive root of d = v*delay + v^2/(2*a), rationalized near zero.
double speedForDistance(double distance, double delay, double deceleration)
{
  if (distance <= 0) {return 0;}
  return distance / (0.5 * delay + std::hypot(0.5 * delay, std::sqrt(0.5 * distance / deceleration)));
}

double proactiveDistance(double speed, const BrakingLimits & limits)
{
  return stoppingDistance(speed, limits) + limits.proactive_margin_m + speed * limits.delay_s;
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
  if (!std::isfinite(speed_cap_m_s))
  {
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
double length(Point a) {return std::hypot(a.x, a.y);}
bool finite(Point a) {return std::isfinite(a.x) && std::isfinite(a.y);}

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

// Exact O(N) 1D Felzenszwalb-Huttenlocher squared Euclidean distance transform.
void edt1D(const float * f, float * d, int n, int * v, float * z)
{
  constexpr float kInf = 1e18F;
  int k = 0;
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;
  for (int q = 1; q < n; ++q) {
    float s = 0.0F;
    while (true) {
      const int r = v[k];
      const float fq = f[q];
      const float fr = f[r];
      if (fq >= kInf * 0.5F) {
        s = kInf;
      } else if (fr >= kInf * 0.5F) {
        s = -kInf;
      } else {
        s = ((fq + static_cast<float>(q * q)) - (fr + static_cast<float>(r * r))) /
          static_cast<float>(2 * (q - r));
      }
      if (s <= z[k]) {
        --k;
        if (k < 0) {
          k = 0;
          v[0] = q;
          z[0] = -kInf;
          z[1] = kInf;
          break;
        }
      } else {
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = kInf;
        break;
      }
    }
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < static_cast<float>(q)) {
      ++k;
    }
    const int r = v[k];
    if (f[r] >= kInf * 0.5F) {
      d[q] = kInf;
    } else {
      const float dq = static_cast<float>(q - r);
      d[q] = dq * dq + f[r];
    }
  }
}

void computeLethalEsdf(
  const CostGrid & grid, std::vector<float> & esdf_m, std::vector<float> & tmp,
  std::vector<int> & v, std::vector<float> & z)
{
  constexpr float kInf = 1e18F;
  const int w = static_cast<int>(grid.width);
  const int h = static_cast<int>(grid.height);
  const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
  esdf_m.resize(total);
  tmp.resize(total);
  const int max_dim = std::max(w, h);
  v.resize(static_cast<size_t>(max_dim));
  z.resize(static_cast<size_t>(max_dim + 1));

  std::vector<float> col_in(static_cast<size_t>(h));
  std::vector<float> col_out(static_cast<size_t>(h));
  bool any_lethal = false;
  for (size_t i = 0; i < total; ++i) {
    if (grid.cells[i] >= 254) {
      esdf_m[i] = 0.0F;
      any_lethal = true;
    } else {
      esdf_m[i] = kInf;
    }
  }
  if (!any_lethal) {
    std::fill(esdf_m.begin(), esdf_m.end(), 100.0F);
    return;
  }
  // Pass 1: columns
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      col_in[static_cast<size_t>(y)] = esdf_m[static_cast<size_t>(y) * w + x];
    }
    edt1D(col_in.data(), col_out.data(), h, v.data(), z.data());
    for (int y = 0; y < h; ++y) {
      tmp[static_cast<size_t>(y) * w + x] = col_out[static_cast<size_t>(y)];
    }
  }
  // Pass 2: rows + convert squared cells to continuous meters
  const float res = static_cast<float>(grid.resolution);
  for (int y = 0; y < h; ++y) {
    const size_t row_off = static_cast<size_t>(y) * w;
    edt1D(&tmp[row_off], &esdf_m[row_off], w, v.data(), z.data());
    for (int x = 0; x < w; ++x) {
      const float d2 = esdf_m[row_off + x];
      esdf_m[row_off + x] = (d2 >= kInf * 0.5F) ? 100.0F : (std::sqrt(std::max(0.0F, d2)) * res);
    }
  }
}

double sampleEsdf(const CostGrid & grid, const std::vector<float> & esdf_m, Point p)
{
  const Point cell = gridPoint(grid, p);
  const double fx = cell.x - 0.5;
  const double fy = cell.y - 0.5;
  if (fx < 0.0 || fy < 0.0 || fx >= static_cast<double>(grid.width) - 1.0 ||
    fy >= static_cast<double>(grid.height) - 1.0)
  {
    return 0.0;
  }
  const unsigned x0 = static_cast<unsigned>(fx);
  const unsigned y0 = static_cast<unsigned>(fy);
  const double ux = fx - static_cast<double>(x0);
  const double uy = fy - static_cast<double>(y0);
  const size_t r0 = static_cast<size_t>(y0) * grid.width + x0;
  const size_t r1 = r0 + grid.width;
  const double d0 = (1.0 - ux) * esdf_m[r0] + ux * esdf_m[r0 + 1];
  const double d1 = (1.0 - ux) * esdf_m[r1] + ux * esdf_m[r1 + 1];
  return (1.0 - uy) * d0 + uy * d1;
}

double softCost(const CostGrid & grid, Point p)
{
  const Point cell = gridPoint(grid, p);
  if (cell.x < 0 || cell.y < 0 || cell.x >= grid.width || cell.y >= grid.height) {
    return 1.0;
  }
  return grid.cells[static_cast<unsigned>(cell.y) * grid.width +
         static_cast<unsigned>(cell.x)] / 255.0;
}

// Signed distance from a point in body coordinates to the chassis rectangle.
double boxGap(Point p, double hx, double hy)
{
  const double dx = std::abs(p.x) - hx, dy = std::abs(p.y) - hy;
  return dx > 0 && dy > 0 ? std::hypot(dx, dy) : std::max(dx, dy);
}

// Require positive separation rate at the nearest face (or corner). A centre
// distance test alone would permit sliding along or deeper into a flat wall.
bool separating(Point p, Point velocity, double hx, double hy)
{
  const double dx = std::abs(p.x) - hx, dy = std::abs(p.y) - hy;
  const double vx = std::copysign(1.0, p.x) * velocity.x;
  const double vy = std::copysign(1.0, p.y) * velocity.y;
  if (dx > 0 && dy > 0) {
    return dx * vx + dy * vy < -1e-9;
  }
  return (dx >= dy && p.x != 0 && vx < -1e-9) || (dy >= dx && p.y != 0 && vy < -1e-9);
}

struct Escape
{
  Pose start;
  Point body_velocity;
};

// Test cell centres against the oriented box expanded by half a cell diagonal.
// Include interior cells and map edges, even for pure rotation.
bool occupied(const CostGrid & grid, Pose pose, const TrackerConfig & cfg,
  const Escape * escape = nullptr)
{
  const Point center = gridPoint(grid, pose.position);
  const double theta = pose.yaw - grid.origin.yaw;
  const double c = std::cos(theta), s = std::sin(theta);
  const double hx = cfg.half_length_m / grid.resolution;
  const double hy = cfg.half_width_m / grid.resolution;
  const double ex = std::abs(c) * hx + std::abs(s) * hy;
  const double ey = std::abs(s) * hx + std::abs(c) * hy;
  const Point start = escape ? gridPoint(grid, escape->start.position) : center;
  if (center.x < ex || center.y < ey || center.x + ex >= grid.width ||
    center.y + ey >= grid.height)
  {
    return true;
  }
  for (unsigned y = static_cast<unsigned>(center.y - ey); y <= center.y + ey; ++y) {
    const double dy = y + 0.5 - center.y;
    for (unsigned x = static_cast<unsigned>(center.x - ex); x <= center.x + ex; ++x) {
      const uint8_t value = grid.cells[y * grid.width + x];
      if (value < 254) {
        continue;
      }
      const double dx = x + 0.5 - center.x;
      if (std::abs(dx * c + dy * s) <= hx + 0.708 && std::abs(dy * c - dx * s) <= hy + 0.708) {
        if (escape && value == 254 && x + 1 > start.x - ex && x <= start.x + ex &&
          y + 1 > start.y - ey && y <= start.y + ey)
        {
          const Point initial = rotate({x + 0.5 - start.x, y + 0.5 - start.y}, -theta);
          if (std::abs(initial.x) <= hx + 0.708 && std::abs(initial.y) <= hy + 0.708 &&
            separating(initial, escape->body_velocity, hx, hy))
          {
            continue;
          }
        }
        return true;
      }
    }
  }
  return false;
}

double gap(Pose pose, Point obstacle, const TrackerConfig & cfg)
{
  const Point p = rotate(obstacle - pose.position, -pose.yaw);
  return boxGap(p, cfg.half_length_m, cfg.half_width_m);
}

// First time of contact along a constant plan-frame velocity, converted to
// free travel from the leading footprint. Check both measured and requested motion.
double clearance(
  Pose pose, Twist motion, const CostGrid & grid, const TrackerConfig & cfg,
  const std::vector<DynamicObstacle> & obstacles, double age, bool escaping = false)
{
  const Escape escape{pose, rotate(motion.linear, -pose.yaw)};
  const double speed = length(motion.linear);
  const double corner_speed = speed + std::abs(motion.wz) *
    std::hypot(cfg.half_length_m, cfg.half_width_m);
  const double step = std::min(dt, 0.45 * grid.resolution / std::max(corner_speed, 0.01));
  const double duration = std::max(1.0, cfg.braking.delay_s + speed / cfg.braking.deceleration_m_s2);
  double free_m = 2 * grid.resolution * (grid.width + grid.height);
  for (double t = 0; t <= duration; t += step) {
    const Pose future{pose.position + motion.linear * t, pose.yaw + motion.wz * t};
    bool hit = occupied(grid, future, cfg, escaping ? &escape : nullptr);
    for (const auto & obstacle : obstacles) {
      const double distance = gap(future, obstacle.at(age + t), cfg);
      if (distance <= obstacle.radius) {
        if (escaping) {
          const Point initial = rotate(obstacle.at(age) - pose.position, -pose.yaw);
          const Pose previous{future.position - motion.linear * step, pose.yaw};
          if (boxGap(initial, cfg.half_length_m, cfg.half_width_m) <= obstacle.radius &&
            separating(initial, escape.body_velocity, cfg.half_length_m, cfg.half_width_m) &&
            (t == 0 || distance > gap(previous, obstacle.at(age + t - step), cfg) + 1e-9))
          {
            continue;
          }
        }
        hit = true;
        break;
      }
    }
    if (hit) {
      return std::max(0.0, speed * (t - step));
    }
    if (corner_speed == 0 && obstacles.empty()) {
      break;
    }
  }
  // At low speeds one second of travel can be shorter than the proactive
  // margin. Continue checking static cells so a stopped robot cannot creep.
  if (speed > 0 && motion.wz == 0) {
    const double step_m = 0.45 * grid.resolution;
    const double range = proactiveDistance(speed, cfg.braking);
    // Anchor probes to distance, so a changing command cannot shuffle the
    // last free sample across the stop threshold at a fixed pose.
    const double start_m = std::floor(speed * duration / step_m) * step_m;
    for (double d = start_m; d <= range + step_m; d += step_m) {
      if (occupied(grid, {pose.position + motion.linear * (d / speed), pose.yaw}, cfg,
        escaping ? &escape : nullptr))
      {
        return std::max(0.0, d - step_m);
      }
    }
  }
  return free_m;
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
    // Compare 30 cm chords, independent of the planner's vertex spacing.
    // Retain the local radius at genuine sharp turns and reversals.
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
    guard_.limitSpeed(0, 0, 0);
    resetMotion();
    return {};
  }
  const bool escaping = occupied(grid, pose, config_) ||
    std::any_of(obstacles.begin(), obstacles.end(), [&](const DynamicObstacle & obstacle) {
      return gap(pose, obstacle.at(age), config_) <= obstacle.radius;
    });
  double cap = std::max(0.0, std::min({speed_limit, config_.cruise_m_s, spin.max_speed_m_s}));
  if (escaping) {cap = std::min(cap, 0.5);}
  const Point velocity = rotate(measured.linear, pose.yaw);
  // The 10 Hz odometer anchors the state without restarting the 50 Hz ramp.
  const double elapsed = now_s - last_call_s_;
  const bool continuous = have_cmd_ && elapsed > 0 && elapsed <= 0.2;
  const Point vel_state = continuous ?
    velocity + limited(last_cmd_world_ - velocity, 0.45) : velocity;
  held_pose_s_ = continuous && length(pose.position - last_position_) < 1e-6 ?
    std::min(0.10, held_pose_s_ + elapsed) : 0;
  last_position_ = pose.position;
  last_call_s_ = now_s;
  double wz = escaping ? 0 :
    std::clamp(spinRate(spin, now_s), -config_.max_wz_rad_s, config_.max_wz_rad_s);
  // The downstream smoother consumes body-frame commands. For constant world
  // velocity its axes must slew at up to |v*wz| even at steady cruise.
  if (spin.spin_priority && std::abs(wz) > 0) {
    cap = std::min(cap, config_.accel_m_s2 / std::abs(wz));
  }
  const double s = project(pose.position);
  // Compute exact continuous 2D ESDF from lethal obstacles (value >= 254) in <0.15 ms,
  // giving physical-meter smooth repulsion independent of Nav2 InflationLayer tuning!
  computeLethalEsdf(grid, esdf_m_, edt_tmp_, edt_v_, edt_z_);
  esdf_w_ = grid.width;
  esdf_h_ = grid.height;
  const double r_body = std::max(config_.half_length_m, config_.half_width_m);
  const double d_repel_band = 0.25;
  const double d_repel = r_body + d_repel_band;

  std::array<Reference, horizon + 1> refs;
  double cursor = s;
  for (size_t i = 0; i <= horizon; ++i) {
    const auto current = sample(cursor);
    const double speed = std::min(current.speed, cap);
    const Point next = sample(cursor + speed * dt).position;
    const Point tangent = (next - current.position) * (1 / dt);
    Point offset{};
    if (speed > 1e-6 && !escaping) {
      const Point normal{-tangent.y / speed, tangent.x / speed};
      const double d_here = sampleEsdf(grid, esdf_m_, current.position);
      if (d_here < d_repel) {
        const double step_g = std::max(0.05, grid.resolution);
        const double d_plus = sampleEsdf(grid, esdf_m_, current.position + normal * step_g);
        const double d_minus = sampleEsdf(grid, esdf_m_, current.position - normal * step_g);
        const double grad_n = std::clamp((d_plus - d_minus) / (2.0 * step_g), -1.0, 1.0);
        const double pen = std::clamp((d_repel - d_here) / d_repel_band, 0.0, 1.0);
        offset = normal * (0.45 * pen * grad_n);
      } else {
        const double probe = config_.half_width_m + 0.1;
        const double gradient = softCost(grid, current.position - normal * probe) -
          softCost(grid, current.position + normal * probe);
        offset = normal * (0.45 * gradient);
      }
      for (const auto & obstacle : obstacles) {
        const Point separation = obstacle.at(age + i * dt) - current.position;
        const double safe = obstacle.radius + std::hypot(config_.half_length_m, config_.half_width_m);
        const double proximity = std::clamp((safe + 0.65 - length(separation)) / 0.65, 0.0, 1.0);
        const double side = dot(separation, normal) >= 0 ? -1 : 1;
        offset = offset + normal * (side * proximity * obstacle.confidence * safe);
      }
    }
    refs[i] = {current.position - pose.position + limited(offset, 0.8), tangent};
    cursor += speed * dt;
  }

  const Point acceleration = firstAcceleration(refs, vel_state);
  const double max_change = dot(acceleration, vel_state) < 0 ?
    config_.braking.deceleration_m_s2 : config_.accel_m_s2;
  // At the last projection retain lateral correction for a missed or single-point goal.
  const double error = length(sample(s).position - pose.position);
  const double remaining = path_.back().s - s + error;
  // Advance the goal braking envelope between repeated pose samples. Keep
  // collision tests on the actual pose and leave emergency caps immediate.
  const double terminal_speed = std::max(
    speedForDistance(remaining, config_.braking.delay_s + held_pose_s_,
      config_.braking.deceleration_m_s2),
    continuous ? length(last_cmd_world_) - config_.braking.deceleration_m_s2 * dt : 0.0);
  const double local_limit = remaining < 0.02 ? 0 :
    std::min({cap, std::hypot(profileSpeed(s), 2 * error), terminal_speed});
  const Point next = limited(vel_state + limited(acceleration, max_change) * dt, local_limit);
  if (!spin.spin_priority && length(next) > 0) {
    const double spin_limit = config_.accel_m_s2 / length(next);
    wz = std::clamp(wz, -spin_limit, spin_limit);
  }
  const Point body = rotate(next, -pose.yaw);
  Twist result = saturateWheels({body, wz}, config_.max_wheel_rpm, spin.spin_priority);
  const auto freeTravel = [&](Twist candidate, double measured_spin) {
      const Twist requested{rotate(candidate.linear, pose.yaw), candidate.wz};
      const double proposed = clearance(pose, requested, grid, config_, obstacles, age, escaping);
      if (escaping && length(velocity) == 0) {return proposed;}
      return std::min(proposed, clearance(pose, {velocity, measured_spin}, grid, config_,
                                        obstacles, age, escaping));
    };
  double free_m = freeTravel(result, escaping ? 0 : measured.wz);
  const double speed = std::max(length(velocity), length(vel_state));
  const double required = stoppingDistance(speed, config_.braking);
  if (!escaping && (result.wz != 0 || measured.wz != 0) &&
    free_m <= proactiveDistance(std::max(speed, length(result.linear)), config_.braking))
  {
    const Twist straight = saturateWheels({body, 0}, config_.max_wheel_rpm, false);
    const double straight_m = freeTravel(straight, 0);
    if (straight_m > free_m && straight_m > required) {
      result = straight;
      free_m = straight_m;
    }
  }
  const double allowed = guard_.limitSpeed(length(result.linear), speed, free_m);
  const bool reduced = allowed < length(result.linear);
  result.linear = limited(result.linear, allowed);
  // A slower translation changes swept corners and contact times. Recheck
  // before accepting it, especially when escaping a moving contact.
  if (reduced && allowed > 0 && (result.wz != 0 || !obstacles.empty())) {
    const Point capped = rotate(result.linear, pose.yaw);
    if (clearance(pose, {capped, result.wz}, grid, config_, obstacles, age, escaping) <= required) {
      if (result.wz != 0 && clearance(pose, {capped, 0}, grid, config_, obstacles, age) > required) {
        result.wz = 0;
      } else {
        result.linear = {};
        guard_.limitSpeed(0, speed, 0);
      }
    }
  }
  if (result.wz != 0 && length(result.linear) == 0 &&
    clearance(pose, {{}, result.wz}, grid, config_, obstacles, age) == 0)
  {
    result.wz = 0;
  }
  last_cmd_world_ = rotate(result.linear, pose.yaw);
  have_cmd_ = length(result.linear) > 0;
  return result;
}

}  // namespace sentry_control
