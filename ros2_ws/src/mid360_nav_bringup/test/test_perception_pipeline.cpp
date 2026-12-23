// Perception pipeline tests: Patchwork++-style ground segmentation, dynamic
// obstacle MOT, and pcd_to_pgm --traversability-mode. Metrics are printed with
// a "[METRIC]" prefix so CI logs double as a benchmark report.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "mid360_nav_bringup/dynamic_obstacle_tracker.hpp"
#include "mid360_nav_bringup/patchwork_ground_seg.hpp"
#include "mid360_nav_bringup/spherical_self_mask.hpp"

namespace
{
using mid360_nav_bringup::DynamicObstacleTracker;
using mid360_nav_bringup::DynamicTrackerParams;
using mid360_nav_bringup::PatchworkGroundSegmenter;
using mid360_nav_bringup::PatchworkParams;
using P4 = std::array<float, 4>;
namespace fs = std::filesystem;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

double MedianMs(std::vector<double> samples)
{
  std::sort(samples.begin(), samples.end());
  return samples[samples.size() / 2];
}

// ---------------------------------------------------------------------------
// Synthetic RMUC scene in base_link (floor at z = 0).
// ---------------------------------------------------------------------------
enum class Part { kFloor, kRamp, kPlateau, kWall, kBridge, kRobot };

struct Scene
{
  std::vector<P4> points;
  std::vector<Part> parts;
  void Add(float x, float y, float z, Part part)
  {
    points.push_back({x, y, z, 1.0F});
    parts.push_back(part);
  }
};

constexpr float kRampX0 = 3.0F;
constexpr float kRampX1 = 6.0F;
constexpr float kRampHalfWidth = 1.5F;

Scene MakeRampScene(std::uint32_t seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> u01(0.0F, 1.0F);
  std::normal_distribution<float> noise(0.0F, 0.01F);
  const float tan18 = static_cast<float>(std::tan(18.0 * kDeg));
  Scene scene;
  const auto n = [&]() { return noise(rng); };
  const auto in_ramp_footprint = [&](float x, float y) {
      return x >= kRampX0 && x <= kRampX1 + 1.5F && std::fabs(y) <= kRampHalfWidth;
    };
  // Floor: 15k points, uniform over area for r in [0.4, 12].
  while (std::count(scene.parts.begin(), scene.parts.end(), Part::kFloor) < 15000) {
    const float r = std::sqrt(0.16F + u01(rng) * (144.0F - 0.16F));
    const float a = u01(rng) * 2.0F * static_cast<float>(kPi);
    const float x = r * std::cos(a);
    const float y = r * std::sin(a);
    if (in_ramp_footprint(x, y)) {
      continue;
    }
    scene.Add(x + n(), y + n(), n(), Part::kFloor);
  }
  // 18 deg ramp (rise 0.97 m) and its plateau.
  for (int i = 0; i < 6000; ++i) {
    const float x = kRampX0 + u01(rng) * (kRampX1 - kRampX0);
    const float y = (u01(rng) * 2.0F - 1.0F) * kRampHalfWidth;
    scene.Add(x + n(), y + n(), (x - kRampX0) * tan18 + n(), Part::kRamp);
  }
  const float top = (kRampX1 - kRampX0) * tan18;
  for (int i = 0; i < 1500; ++i) {
    const float x = kRampX1 + u01(rng) * 1.5F;
    const float y = (u01(rng) * 2.0F - 1.0F) * kRampHalfWidth;
    scene.Add(x + n(), y + n(), top + n(), Part::kPlateau);
  }
  // Vertical walls.
  for (int i = 0; i < 3000; ++i) {
    scene.Add(-4.0F + n(), -3.0F + 6.0F * u01(rng), 1.5F * u01(rng), Part::kWall);
  }
  for (int i = 0; i < 2000; ++i) {
    scene.Add(-2.0F + 4.0F * u01(rng), 5.0F + n(), 1.2F * u01(rng), Part::kWall);
  }
  // Overhang bridge deck 1.10 m above the floor (floor continues beneath).
  for (int i = 0; i < 1500; ++i) {
    scene.Add(
      -1.0F + 2.0F * u01(rng), -6.0F + 2.0F * u01(rng), 1.10F + 0.05F * u01(rng),
      Part::kBridge);
  }
  // A 0.5 x 0.5 x 0.4 m robot box (two visible faces).
  for (int i = 0; i < 800; ++i) {
    const float s = u01(rng) * 0.5F;
    const float z = 0.05F + 0.4F * u01(rng);
    if (i % 2 == 0) {
      scene.Add(1.75F + n(), 2.75F + s, z, Part::kRobot);
    } else {
      scene.Add(1.75F + s, 2.75F + n(), z, Part::kRobot);
    }
  }
  return scene;
}

TEST(PatchworkGroundSeg, SyntheticRampWallsBridge)
{
  const Scene scene = MakeRampScene(42);
  PatchworkGroundSegmenter segmenter;  // defaults: slope 26 deg, th_dist 0.08, [0.05, 0.85]
  segmenter.Segment(scene.points);

  std::map<Part, std::array<std::size_t, 3>> counts;  // total, ground, obstacle
  for (std::size_t i = 0; i < scene.points.size(); ++i) {
    auto & c = counts[scene.parts[i]];
    ++c[0];
    c[1] += segmenter.IsGround(i) ? 1 : 0;
    c[2] += segmenter.IsObstacle(i) ? 1 : 0;
  }
  const auto ratio = [&](Part p, int k) {
      return static_cast<double>(counts[p][static_cast<std::size_t>(k)]) /
             static_cast<double>(counts[p][0]);
    };
  const double ramp_ground = ratio(Part::kRamp, 1);
  const double wall_non_ground = 1.0 - ratio(Part::kWall, 1);
  const double floor_ground = ratio(Part::kFloor, 1);
  const double bridge_obstacle = ratio(Part::kBridge, 2);
  const double robot_obstacle = ratio(Part::kRobot, 2);

  std::vector<double> times;
  for (int k = 0; k < 30; ++k) {
    segmenter.Segment(scene.points);
    times.push_back(segmenter.stats().elapsed_ms);
  }
  const double median_ms = MedianMs(times);
  std::printf(
    "[METRIC] synthetic %zu pts: ramp18_ground=%.4f wall_non_ground=%.4f floor_ground=%.4f "
    "plateau_ground=%.4f bridge_in_obstacles=%.4f robot_obstacle=%.4f median=%.3f ms\n",
    scene.points.size(), ramp_ground, wall_non_ground, floor_ground,
    ratio(Part::kPlateau, 1), bridge_obstacle, robot_obstacle, median_ms);
  const auto & st = segmenter.stats();
  std::printf(
    "[METRIC] bins ground=%zu upright=%zu elev=%zu flat=%zu sparse=%zu rescued=%zu "
    "wall_base=%zu\n",
    st.bins_ground, st.bins_rejected_upright, st.bins_rejected_elevation,
    st.bins_rejected_flatness, st.bins_sparse, st.rescued, st.wall_base_suppressed);

  EXPECT_GE(ramp_ground, 0.95);
  EXPECT_GE(wall_non_ground, 0.95);
  EXPECT_GE(floor_ground, 0.95);
  EXPECT_EQ(counts[Part::kBridge][2], 0U) << "bridge above headroom must not block";
  EXPECT_GE(robot_obstacle, 0.90);
  EXPECT_GE(scene.points.size(), 29000U);
  EXPECT_LT(median_ms, 5.0);
  // Ground height under the bridge is the floor, not the deck.
  EXPECT_NEAR(segmenter.GroundZAt(0.0F, -5.0F), 0.0F, 0.05F);
  // Ramp ground height follows the 18 deg surface.
  EXPECT_NEAR(
    segmenter.GroundZAt(4.5F, 0.0F), 1.5F * static_cast<float>(std::tan(18.0 * kDeg)), 0.08F);
}

TEST(PatchworkGroundSeg, RuntimeOn40kDualFrame)
{
  // Two jittered copies of the scene emulate a 40k-point dual MID-360 frame.
  const Scene a = MakeRampScene(7);
  const Scene b = MakeRampScene(8);
  std::vector<P4> cloud = a.points;
  cloud.insert(cloud.end(), b.points.begin(), b.points.begin() + 10500);
  ASSERT_GE(cloud.size(), 40000U);
  PatchworkGroundSegmenter segmenter;
  std::vector<double> times;
  for (int k = 0; k < 50; ++k) {
    segmenter.Segment(cloud);
    times.push_back(segmenter.stats().elapsed_ms);
  }
  const double median_ms = MedianMs(times);
  std::printf("[METRIC] 40k-point frame (%zu pts): median=%.3f ms (target < 2.5 ms)\n",
    cloud.size(), median_ms);
  EXPECT_LT(median_ms, 5.0);
}

TEST(PatchworkGroundSeg, SteepWallRejectedRampAccepted)
{
  // A single 40 deg slab must never be ground; a single 22 deg slab must be.
  for (const double slope : {22.0, 40.0}) {
    std::vector<P4> cloud;
    std::mt19937 rng(3);
    std::uniform_real_distribution<float> u01(0.0F, 1.0F);
    const auto t = static_cast<float>(std::tan(slope * kDeg));
    for (int i = 0; i < 8000; ++i) {
      const float x = 0.5F + 9.0F * u01(rng);
      const float y = -4.0F + 8.0F * u01(rng);
      // Floor up to x = 2, then the slope.
      const float z = x < 2.0F ? 0.0F : (x - 2.0F) * t;
      if (z < 1.7F) {
        cloud.push_back({x, y, z, 1.0F});
      }
    }
    PatchworkGroundSegmenter segmenter;
    segmenter.Segment(cloud);
    std::size_t on_slope = 0;
    std::size_t ground = 0;
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      if (cloud[i][0] > 3.0F) {
        ++on_slope;
        ground += segmenter.IsGround(i) ? 1 : 0;
      }
    }
    const double r = static_cast<double>(ground) / static_cast<double>(on_slope);
    std::printf("[METRIC] slope %.0f deg: ground ratio %.4f\n", slope, r);
    if (slope < 26.0) {
      EXPECT_GE(r, 0.95);
    } else {
      EXPECT_LE(r, 0.05);
    }
  }
}

// ---------------------------------------------------------------------------
// Real robot maps (FAST-LIO camera_init frame: floor ~0.37 m below origin).
// ---------------------------------------------------------------------------
class RealMapTest : public ::testing::TestWithParam<std::string> {};

TEST_P(RealMapTest, FloorWallSeparation)
{
  const fs::path path = fs::path(MID360_SOURCE_DIR) / "maps" / GetParam();
  if (!fs::exists(path)) {
    GTEST_SKIP() << "map not found: " << path;
  }
  pcl::PointCloud<pcl::PointXYZ> cloud;
  ASSERT_EQ(pcl::io::loadPCDFile<pcl::PointXYZ>(path.string(), cloud), 0);
  std::vector<float> zs;
  for (const auto & p : cloud) {
    if (std::isfinite(p.z)) {
      zs.push_back(p.z);
    }
  }
  ASSERT_FALSE(zs.empty());
  // Same robust floor estimate as direct_icp_probe (3rd percentile).
  const std::size_t idx = static_cast<std::size_t>(zs.size() * 0.03);
  std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(idx), zs.end());
  const float floor_z = zs[idx];
  std::vector<P4> points;
  for (const auto & p : cloud) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      points.push_back({p.x, p.y, p.z - floor_z, 1.0F});
    }
  }
  PatchworkGroundSegmenter segmenter;
  std::vector<double> times;
  for (int k = 0; k < 5; ++k) {
    segmenter.Segment(points);
    times.push_back(segmenter.stats().elapsed_ms);
  }
  // Accumulated maps have dense walls: points at the wall/floor seam are
  // legitimately suppressed as wall bases. "Open floor" excludes floor points
  // with raw tall structure (0.3..1.5 m above floor) within 0.15 m in XY,
  // judged from raw Z so the metric does not depend on the segmenter.
  std::unordered_set<std::int64_t> tall_cells;
  const auto cell_key = [](float x, float y) {
      return (static_cast<std::int64_t>(std::floor(x / 0.05F)) << 32) ^
             (static_cast<std::int64_t>(std::floor(y / 0.05F)) & 0xffffffffLL);
    };
  for (const auto & p : points) {
    if (p[2] > 0.3F && p[2] < 1.5F) {
      tall_cells.insert(cell_key(p[0], p[1]));
    }
  }
  const auto near_tall = [&](float x, float y) {
      for (int dx = -3; dx <= 3; ++dx) {
        for (int dy = -3; dy <= 3; ++dy) {
          if (tall_cells.count(cell_key(x + dx * 0.05F, y + dy * 0.05F))) {
            return true;
          }
        }
      }
      return false;
    };
  std::size_t floor_band = 0, floor_ground = 0, open_floor = 0, open_ground = 0;
  std::size_t wall_band = 0, wall_non_ground = 0, wall_obstacle = 0;
  std::size_t high_band = 0, high_obstacle = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (segmenter.labels()[i] == PatchworkGroundSegmenter::kInvalid) {
      continue;
    }
    const float z = points[i][2];
    if (std::fabs(z) < 0.05F) {
      ++floor_band;
      floor_ground += segmenter.IsGround(i) ? 1 : 0;
      if (!near_tall(points[i][0], points[i][1])) {
        ++open_floor;
        open_ground += segmenter.IsGround(i) ? 1 : 0;
      }
    } else if (z > 0.40F && z < 0.80F) {
      ++wall_band;
      wall_non_ground += segmenter.IsGround(i) ? 0 : 1;
      wall_obstacle += segmenter.IsObstacle(i) ? 1 : 0;
    } else if (z > 1.0F && z < 1.7F) {
      ++high_band;
      high_obstacle += segmenter.IsObstacle(i) ? 1 : 0;
    }
  }
  const auto ratio = [](std::size_t num, std::size_t den) {
      return static_cast<double>(num) / static_cast<double>(std::max<std::size_t>(1, den));
    };
  const auto & st = segmenter.stats();
  std::printf(
    "[METRIC] %s: floor_z=%.3f valid=%zu open_floor=%zu ground=%.4f (raw floor band %zu "
    "ground=%.4f) wall_band(0.4-0.8)=%zu non_ground=%.4f obstacle=%.4f "
    "above_headroom(1.0-1.7) obstacle=%.4f median=%.2f ms (bins ok=%zu sec=%zu upright=%zu "
    "elev=%zu flat=%zu)\n",
    GetParam().c_str(), floor_z, st.valid, open_floor, ratio(open_ground, open_floor), floor_band,
    ratio(floor_ground, floor_band), wall_band, ratio(wall_non_ground, wall_band),
    ratio(wall_obstacle, wall_band), ratio(high_obstacle, high_band), MedianMs(times),
    st.bins_ground, st.bins_secondary, st.bins_rejected_upright, st.bins_rejected_elevation,
    st.bins_rejected_flatness);
  EXPECT_GT(open_floor, 1000U);
  EXPECT_GT(wall_band, 1000U);
  EXPECT_GE(ratio(open_ground, open_floor), 0.97);
  EXPECT_GE(ratio(wall_non_ground, wall_band), 0.97);
  EXPECT_GE(ratio(wall_obstacle, wall_band), 0.90);
  // Accumulated lab maps contain sloped clutter that is locally ramp-like; keep
  // the share of above-headroom points reported as obstacles small.
  EXPECT_LE(ratio(high_obstacle, high_band), 0.08);
}

INSTANTIATE_TEST_SUITE_P(Maps, RealMapTest, ::testing::Values("arena.pcd", "te.pcd"));

// ---------------------------------------------------------------------------
// Kalman MOT on a synthetic static arena with two moving enemy robots.
// ---------------------------------------------------------------------------
std::vector<Eigen::Vector3f> ArenaStatic(float spacing)
{
  std::vector<Eigen::Vector3f> pts;
  for (float s = -6.0F; s <= 6.0F; s += spacing) {
    for (float z = 0.05F; z <= 1.2F; z += spacing) {
      pts.emplace_back(s, -6.0F, z);
      pts.emplace_back(s, 6.0F, z);
      pts.emplace_back(-6.0F, s, z);
      pts.emplace_back(6.0F, s, z);
    }
  }
  // Pillars (0.4 m square) are robot-sized: they must be subtracted, not tracked.
  for (const auto & c : {Eigen::Vector2f(-2.5F, -2.5F), Eigen::Vector2f(2.5F, 2.5F),
      Eigen::Vector2f(-2.5F, 3.5F), Eigen::Vector2f(3.5F, -1.0F)})
  {
    for (float s = -0.2F; s <= 0.2F; s += spacing) {
      for (float z = 0.05F; z <= 1.0F; z += spacing) {
        pts.emplace_back(c.x() + s, c.y() - 0.2F, z);
        pts.emplace_back(c.x() + s, c.y() + 0.2F, z);
        pts.emplace_back(c.x() - 0.2F, c.y() + s, z);
        pts.emplace_back(c.x() + 0.2F, c.y() + s, z);
      }
    }
  }
  return pts;
}

// Faces of a 0.5 x 0.5 x 0.4 m robot visible from a sensor at the origin.
void AddRobot(
  const Eigen::Vector2f & c, std::mt19937 & rng, std::vector<Eigen::Vector3f> & out)
{
  std::uniform_real_distribution<float> u(-0.25F, 0.25F);
  std::uniform_real_distribution<float> uz(0.05F, 0.45F);
  std::normal_distribution<float> n(0.0F, 0.01F);
  const std::array<Eigen::Vector2f, 4> normals{{
    Eigen::Vector2f(1, 0), Eigen::Vector2f(-1, 0), Eigen::Vector2f(0, 1), Eigen::Vector2f(0, -1)}};
  for (const auto & normal : normals) {
    const Eigen::Vector2f face = c + 0.25F * normal;
    if (normal.dot(-face) <= 0.0F) {
      continue;
    }
    const Eigen::Vector2f tangent(-normal.y(), normal.x());
    for (int i = 0; i < 60; ++i) {
      const Eigen::Vector2f p = face + u(rng) * tangent;
      out.emplace_back(p.x() + n(rng), p.y() + n(rng), uz(rng));
    }
  }
}

std::vector<Eigen::Vector3f> StaticScan(
  const std::vector<Eigen::Vector3f> & arena, std::mt19937 & rng)
{
  std::normal_distribution<float> n(0.0F, 0.02F);
  std::vector<Eigen::Vector3f> scan;
  for (std::size_t i = 0; i < arena.size(); i += 3) {
    scan.emplace_back(arena[i].x() + n(rng), arena[i].y() + n(rng), arena[i].z() + n(rng));
  }
  return scan;
}

TEST(DynamicObstacleTracker, TwoMovingEnemiesConverge)
{
  const auto arena = ArenaStatic(0.05F);
  DynamicObstacleTracker tracker;
  ASSERT_GT(tracker.SetStaticMap(arena), 1000U);
  std::mt19937 rng(11);
  const std::array<Eigen::Vector2f, 2> start{{Eigen::Vector2f(-4.0F, 3.0F),
    Eigen::Vector2f(3.5F, -4.0F)}};
  const std::array<Eigen::Vector2f, 2> vel{{Eigen::Vector2f(1.8F, -0.6F),
    Eigen::Vector2f(-1.2F, 1.5F)}};
  const double dt = 0.1;
  const int frames = 20;
  std::array<double, 2> vel_sq_err{{0.0, 0.0}};
  std::array<int, 2> vel_samples{{0, 0}};
  std::size_t max_tracks = 0;
  std::vector<double> times;
  for (int k = 0; k < frames; ++k) {
    const double t = k * dt;
    auto scan = StaticScan(arena, rng);
    for (int r = 0; r < 2; ++r) {
      AddRobot(start[r] + vel[r] * static_cast<float>(t), rng, scan);
    }
    const auto t0 = std::chrono::steady_clock::now();
    const auto & out = tracker.Process(scan, t);
    times.push_back(std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count());
    max_tracks = std::max(max_tracks, out.size());
    if (k < frames / 2) {
      continue;
    }
    for (int r = 0; r < 2; ++r) {
      const Eigen::Vector2f truth = start[r] + vel[r] * static_cast<float>(t);
      for (const auto & o : out) {
        if (std::hypot(o.x - truth.x(), o.y - truth.y()) < 0.5) {
          vel_sq_err[r] += std::pow(o.vx - vel[r].x(), 2) + std::pow(o.vy - vel[r].y(), 2);
          ++vel_samples[r];
        }
      }
    }
  }
  const auto & out = tracker.outputs();
  ASSERT_EQ(out.size(), 2U) << "exactly the two robots must be tracked";
  EXPECT_LE(max_tracks, 2U) << "static walls/pillars must not create tracks";
  const double t_end = (frames - 1) * dt;
  for (int r = 0; r < 2; ++r) {
    ASSERT_EQ(vel_samples[r], frames / 2) << "robot " << r << " lost during evaluation";
    const double vel_rmse = std::sqrt(vel_sq_err[r] / vel_samples[r]);
    const Eigen::Vector2f truth_end = start[r] + vel[r] * static_cast<float>(t_end);
    const Eigen::Vector2f truth_future = start[r] + vel[r] * static_cast<float>(t_end + 1.0);
    const mid360_nav_bringup::TrackOutput * match = nullptr;
    for (const auto & o : out) {
      if (std::hypot(o.x - truth_end.x(), o.y - truth_end.y()) < 0.5) {
        match = &o;
      }
    }
    ASSERT_NE(match, nullptr);
    ASSERT_EQ(match->predictions.size(), 3U);
    EXPECT_DOUBLE_EQ(match->predictions[1].dt, 1.0);
    const double pred_err = std::hypot(
      match->predictions[1].x - truth_future.x(), match->predictions[1].y - truth_future.y());
    std::printf(
      "[METRIC] robot %d v=(%.1f,%.1f): vel_rmse(last 1 s)=%.4f m/s pred_err@1.0s=%.4f m "
      "est_v=(%.3f,%.3f) confidence=%.2f\n",
      r, vel[r].x(), vel[r].y(), vel_rmse, pred_err, match->vx, match->vy, match->confidence);
    EXPECT_LT(vel_rmse, 0.15);
    EXPECT_LT(pred_err, 0.25);
    EXPECT_GT(match->confidence, 0.5);
    EXPECT_LE(match->confidence, 1.0);
  }
  std::printf("[METRIC] tracker frame median=%.3f ms (%zu static map voxels)\n",
    MedianMs(times), arena.size());

  // Contract section 2.2 JSON schema.
  const auto json = mid360_nav_bringup::TracksToJson(out, 12.5, "map");
  EXPECT_EQ(json["frame_id"], "map");
  EXPECT_DOUBLE_EQ(json["stamp_s"].get<double>(), 12.5);
  ASSERT_EQ(json["obstacles"].size(), 2U);
  for (const auto & o : json["obstacles"]) {
    for (const char * key : {"id", "x", "y", "z", "vx", "vy", "radius", "confidence"}) {
      EXPECT_TRUE(o.contains(key)) << key;
    }
    ASSERT_EQ(o["predictions"].size(), 3U);
    EXPECT_DOUBLE_EQ(o["predictions"][0]["dt"].get<double>(), 0.5);
    EXPECT_DOUBLE_EQ(o["predictions"][2]["dt"].get<double>(), 1.5);
    EXPECT_TRUE(o["predictions"][0].contains("x"));
    EXPECT_TRUE(o["predictions"][0].contains("y"));
  }
}

TEST(DynamicObstacleTracker, StaticArenaProducesNoTracks)
{
  const auto arena = ArenaStatic(0.05F);
  DynamicObstacleTracker tracker;
  tracker.SetStaticMap(arena);
  std::mt19937 rng(5);
  std::size_t total_tracks = 0;
  for (int k = 0; k < 20; ++k) {
    total_tracks += tracker.Process(StaticScan(arena, rng), k * 0.1).size();
  }
  std::printf("[METRIC] static arena: %zu confirmed track-frames over 20 frames\n", total_tracks);
  EXPECT_EQ(total_tracks, 0U);
}

TEST(DynamicObstacleTracker, CoastsThenDropsLostTrack)
{
  DynamicTrackerParams params;
  DynamicObstacleTracker tracker(params);
  tracker.SetStaticMap({Eigen::Vector3f(100.0F, 100.0F, 0.0F)});
  std::mt19937 rng(9);
  for (int k = 0; k < 5; ++k) {
    std::vector<Eigen::Vector3f> scan;
    AddRobot(Eigen::Vector2f(2.0F + 0.1F * k, 1.0F), rng, scan);
    tracker.Process(scan, k * 0.1);
  }
  ASSERT_EQ(tracker.outputs().size(), 1U);
  int frames_alive = 0;
  for (int k = 5; k < 15; ++k) {
    if (!tracker.Process({}, k * 0.1).empty()) {
      ++frames_alive;
    }
  }
  EXPECT_EQ(frames_alive, params.max_misses);
}

// ---------------------------------------------------------------------------
// pcd_to_pgm --traversability-mode
// ---------------------------------------------------------------------------
std::string PcdToPgmBinary()
{
  if (const char * env = std::getenv("PCD_TO_PGM_BINARY")) {
    return env;
  }
  return PCD_TO_PGM_DEFAULT_BINARY;
}

struct Pgm
{
  int width = 0;
  int height = 0;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<std::uint8_t> data;

  // Pixel at world (x, y); 1 = unknown sentinel when outside.
  int At(double x, double y) const
  {
    const int col = static_cast<int>(std::floor((x - origin_x) / resolution));
    const int row = static_cast<int>(std::floor((y - origin_y) / resolution));
    if (col < 0 || row < 0 || col >= width || row >= height) {
      return -1;
    }
    return data[static_cast<std::size_t>(height - 1 - row) * static_cast<std::size_t>(width) +
             static_cast<std::size_t>(col)];
  }
};

Pgm LoadMap(const fs::path & base)
{
  Pgm map;
  std::ifstream pgm(base.string() + ".pgm", std::ios::binary);
  std::string magic;
  int maxval = 0;
  pgm >> magic >> map.width >> map.height >> maxval;
  pgm.get();
  map.data.resize(static_cast<std::size_t>(map.width) * static_cast<std::size_t>(map.height));
  pgm.read(reinterpret_cast<char *>(map.data.data()), static_cast<std::streamsize>(map.data.size()));
  std::ifstream yaml(base.string() + ".yaml");
  std::string line;
  while (std::getline(yaml, line)) {
    if (line.rfind("resolution:", 0) == 0) {
      map.resolution = std::stod(line.substr(11));
    } else if (line.rfind("origin:", 0) == 0) {
      std::sscanf(line.c_str(), "origin: [%lf, %lf", &map.origin_x, &map.origin_y);
    }
  }
  return map;
}

// Synthetic map frame scene: floor, 17 deg ramp, 45 deg wall, 0.20 m curb, 1.0 m bridge.
void WriteTraversabilityPcd(const fs::path & path)
{
  std::vector<std::array<float, 3>> pts;
  std::mt19937 rng(21);
  std::normal_distribution<float> n(0.0F, 0.004F);
  const float step = 0.025F;
  const float tan17 = static_cast<float>(std::tan(17.0 * kDeg));
  const auto ramp_fp = [](float x, float y) {return x >= 1.0F && x <= 4.0F && y >= -2.5F && y <= -1.5F;};
  const auto wall_fp = [](float x, float y) {return x >= 5.0F && x <= 5.6F && y >= -2.5F && y <= -1.5F;};
  const auto curb_fp = [](float x, float y) {return x >= 1.0F && x <= 4.0F && y >= 1.0F && y <= 1.3F;};
  for (float x = -1.0F; x <= 9.0F; x += step) {
    for (float y = -3.0F; y <= 3.0F; y += step) {
      if (ramp_fp(x, y) || wall_fp(x, y) || curb_fp(x, y)) {
        continue;
      }
      pts.push_back({x + n(rng), y + n(rng), n(rng)});
    }
  }
  for (float x = 1.0F; x <= 4.0F; x += step) {
    const float z = x <= 3.0F ? (x - 1.0F) * tan17 : 2.0F * tan17;
    for (float y = -2.5F; y <= -1.5F; y += step) {
      pts.push_back({x + n(rng), y + n(rng), z + n(rng)});
    }
    for (float zz = 0.0F; zz < z; zz += step) {    // side faces
      pts.push_back({x, -2.5F, zz});
      pts.push_back({x, -1.5F, zz});
    }
  }
  for (float x = 5.0F; x <= 5.6F; x += step / 2.0F) {   // 45 deg surface
    for (float y = -2.5F; y <= -1.5F; y += step) {
      pts.push_back({x + n(rng), y + n(rng), (x - 5.0F) + n(rng)});
    }
  }
  for (float x = 1.0F; x <= 4.0F; x += step) {   // curb: top + faces
    for (float y = 1.0F; y <= 1.3F; y += step) {
      pts.push_back({x + n(rng), y + n(rng), 0.20F + n(rng)});
    }
    for (float z = 0.0F; z <= 0.20F; z += step) {
      pts.push_back({x, 1.0F, z});
      pts.push_back({x, 1.3F, z});
    }
  }
  for (float x = 6.0F; x <= 8.0F; x += step) {   // bridge deck, floor beneath
    for (float y = 0.5F; y <= 2.5F; y += step) {
      pts.push_back({x + n(rng), y + n(rng), 1.0F + n(rng)});
      pts.push_back({x + n(rng), y + n(rng), 1.05F + n(rng)});
    }
  }
  std::ofstream out(path);
  out << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
      << "COUNT 1 1 1 1\nWIDTH " << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
      << pts.size() << "\nDATA ascii\n";
  for (const auto & p : pts) {
    out << p[0] << " " << p[1] << " " << p[2] << " 1\n";
  }
}

struct RegionStats
{
  std::size_t total = 0, free = 0, occupied = 0;
  double FreeRatio() const { return total ? static_cast<double>(free) / total : 0.0; }
  double OccRatio() const { return total ? static_cast<double>(occupied) / total : 0.0; }
};

RegionStats Region(const Pgm & map, double x0, double x1, double y0, double y1)
{
  RegionStats s;
  for (double x = x0; x <= x1; x += map.resolution) {
    for (double y = y0; y <= y1; y += map.resolution) {
      const int v = map.At(x + 1e-4, y + 1e-4);
      if (v < 0) {
        continue;
      }
      ++s.total;
      s.free += v == 254 ? 1 : 0;
      s.occupied += v == 0 ? 1 : 0;
    }
  }
  return s;
}

int RunConverter(const std::string & args, const fs::path & log)
{
  const std::string cmd = "\"" + PcdToPgmBinary() + "\" " + args + " > \"" + log.string() +
    "\" 2>&1";
  return std::system(cmd.c_str());
}

std::string ReadFile(const fs::path & path)
{
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

class TraversabilityTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (PcdToPgmBinary().empty() || !fs::exists(PcdToPgmBinary())) {
      GTEST_SKIP() << "pcd_to_pgm binary not found (set PCD_TO_PGM_BINARY)";
    }
    dir_ = fs::temp_directory_path() /
      ("trav_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir_);
  }
  void TearDown() override
  {
    if (!dir_.empty() && std::getenv("TRAV_TEST_KEEP") != nullptr) {
      std::printf("[INFO] kept %s\n", dir_.c_str());
    } else if (!dir_.empty()) {
      std::error_code ec;
      fs::remove_all(dir_, ec);
    }
  }
  fs::path dir_;
};

TEST_F(TraversabilityTest, SyntheticRampWallCurbBridge)
{
  const fs::path pcd = dir_ / "synthetic.pcd";
  WriteTraversabilityPcd(pcd);
  const fs::path log = dir_ / "trav.log";
  ASSERT_EQ(RunConverter(
      "--input " + pcd.string() + " --output " + (dir_ / "trav").string() +
      " --traversability-mode --dilation-cells 0", log), 0) << ReadFile(log);
  std::cout << ReadFile(log);
  const Pgm map = LoadMap(dir_ / "trav");
  ASSERT_GT(map.width, 0);

  const auto ramp = Region(map, 1.25, 2.75, -2.3, -1.7);
  const auto under_bridge = Region(map, 6.2, 7.8, 0.7, 2.3);
  const auto steep = Region(map, 5.15, 5.45, -2.3, -1.7);
  const auto floor = Region(map, -0.5, 0.5, -2.0, 2.0);
  // Curb crossing: every column across y in [0.9, 1.4] must contain an obstacle.
  std::size_t columns = 0, blocked = 0;
  for (double x = 1.2; x <= 3.8; x += map.resolution) {
    ++columns;
    if (Region(map, x, x, 0.9, 1.4).occupied > 0) {
      ++blocked;
    }
  }
  // Near-side curb face: the floor cell touching the face (headroom) and the
  // face cell itself (step). Row 1.05 is already the flat curb top.
  const auto curb_edges = Region(map, 1.2, 3.8, 0.95, 1.01);
  std::printf(
    "[METRIC] traversability synthetic: ramp17_free=%.4f under_bridge_free=%.4f "
    "wall45_occupied=%.4f curb_columns_blocked=%zu/%zu curb_face_occupied=%.4f floor_free=%.4f\n",
    ramp.FreeRatio(), under_bridge.FreeRatio(), steep.OccRatio(), blocked, columns,
    curb_edges.OccRatio(), floor.FreeRatio());
  EXPECT_GE(ramp.FreeRatio(), 0.95);
  EXPECT_GE(under_bridge.FreeRatio(), 0.95);
  EXPECT_GE(steep.OccRatio(), 0.95);
  EXPECT_EQ(blocked, columns);
  EXPECT_GE(curb_edges.OccRatio(), 0.95);
  EXPECT_GE(floor.FreeRatio(), 0.98);

  // The legacy flat-floor projection marks the 17 deg ramp and the bridge as walls.
  ASSERT_EQ(RunConverter(
      "--input " + pcd.string() + " --output " + (dir_ / "legacy").string() +
      " --dilation-cells 0", dir_ / "legacy.log"), 0);
  const Pgm legacy = LoadMap(dir_ / "legacy");
  const auto legacy_ramp = Region(legacy, 1.25, 2.75, -2.3, -1.7);
  const auto legacy_bridge = Region(legacy, 6.2, 7.8, 0.7, 2.3);
  std::printf("[METRIC] legacy mode: ramp17_free=%.4f under_bridge_free=%.4f\n",
    legacy_ramp.FreeRatio(), legacy_bridge.FreeRatio());
  EXPECT_LT(legacy_ramp.FreeRatio(), ramp.FreeRatio());
}

TEST_F(TraversabilityTest, RealArenaMap)
{
  const fs::path pcd = fs::path(MID360_SOURCE_DIR) / "maps" / "arena.pcd";
  if (!fs::exists(pcd)) {
    GTEST_SKIP() << "arena.pcd not found";
  }
  const fs::path log = dir_ / "arena.log";
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_EQ(RunConverter(
      "--input " + pcd.string() + " --output " + (dir_ / "arena_trav").string() +
      " --traversability-mode --mark-unreachable-unknown", log), 0) << ReadFile(log);
  const double seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::cout << ReadFile(log);
  ASSERT_EQ(RunConverter(
      "--input " + pcd.string() + " --output " + (dir_ / "arena_default").string() +
      " --mark-unreachable-unknown", dir_ / "default.log"), 0);
  const Pgm trav = LoadMap(dir_ / "arena_trav");
  const Pgm legacy = LoadMap(dir_ / "arena_default");
  ASSERT_EQ(trav.resolution, legacy.resolution);
  std::size_t trav_free = 0, legacy_free = 0, legacy_occ = 0, both_occ = 0, freed_walls = 0;
  for (int row = 0; row < legacy.height; ++row) {
    for (int col = 0; col < legacy.width; ++col) {
      const double x = legacy.origin_x + (col + 0.5) * legacy.resolution;
      const double y = legacy.origin_y + (legacy.height - 1 - row + 0.5) * legacy.resolution;
      const int lv = legacy.data[static_cast<std::size_t>(row) * legacy.width + col];
      const int tv = trav.At(x, y);
      legacy_free += lv == 254 ? 1 : 0;
      if (lv == 0) {
        ++legacy_occ;
        both_occ += tv == 0 ? 1 : 0;
        freed_walls += tv == 254 ? 1 : 0;
      }
    }
  }
  for (const auto v : trav.data) {
    trav_free += v == 254 ? 1 : 0;
  }
  const double wall_agreement = static_cast<double>(both_occ) / std::max<std::size_t>(1, legacy_occ);
  const double freed_wall_ratio =
    static_cast<double>(freed_walls) / std::max<std::size_t>(1, legacy_occ);
  const int start_cell = trav.At(0.0, 0.0);   // the mapping run started here
  std::printf(
    "[METRIC] arena.pcd traversability: %dx%d (legacy %dx%d) free=%zu (legacy free=%zu, "
    "legacy marks unobserved space free) legacy-occupied cells also occupied=%.4f "
    "freed=%.4f start_cell=%d runtime=%.2f s\n",
    trav.width, trav.height, legacy.width, legacy.height, trav_free, legacy_free,
    wall_agreement, freed_wall_ratio, start_cell, seconds);
  // Far-away ceiling returns must not inflate the map beyond the legacy extent.
  EXPECT_LE(
    static_cast<double>(trav.width) * trav.height,
    1.5 * static_cast<double>(legacy.width) * legacy.height);
  // Traversability only frees cells with ground evidence; the observed arena
  // corridor yields ~7.4k reachable free cells (~18 m^2) after inflation.
  EXPECT_GT(trav_free, 5000U);
  EXPECT_EQ(start_cell, 254);
  EXPECT_GE(wall_agreement, 0.80);
  EXPECT_LE(freed_wall_ratio, 0.05);
}

TEST(PatchworkGroundSeg, H3GravityLeveledOpposingTiltAccepts22DegRamp) {
  // Chassis tilted -15 deg pitch facing a +22 deg ramp (37 deg relative to base_link!).
  const float ramp_rad = 22.0F * static_cast<float>(M_PI) / 180.0F;
  const float pitch_rad = -15.0F * static_cast<float>(M_PI) / 180.0F;
  const Eigen::Matrix3f world_from_base =
    Eigen::AngleAxisf(pitch_rad, Eigen::Vector3f::UnitY()).toRotationMatrix();
  const Eigen::Matrix3f base_from_world = world_from_base.transpose();

  std::vector<std::array<float, 3>> pts_base;
  std::vector<std::size_t> ramp_idx;
  for (float x = 0.4F; x <= 6.0F; x += 0.08F) {
    for (float y = -2.0F; y <= 2.0F; y += 0.08F) {
      const float z = (x <= 2.0F) ? 0.0F : (x - 2.0F) * std::tan(ramp_rad);
      if (x >= 2.5F && x <= 5.5F && std::abs(y) <= 1.2F) {
        ramp_idx.push_back(pts_base.size());
      }
      const Eigen::Vector3f pb = base_from_world * Eigen::Vector3f(x, y, z);
      pts_base.push_back({pb.x(), pb.y(), pb.z()});
    }
  }
  PatchworkGroundSegmenter seg;
  seg.Segment(pts_base, world_from_base);
  std::size_t ground_hits = 0;
  for (const auto i : ramp_idx) {
    ground_hits += seg.IsGround(i) ? 1U : 0U;
  }
  const double ramp_ratio =
    static_cast<double>(ground_hits) / std::max<std::size_t>(1U, ramp_idx.size());
  EXPECT_GT(ramp_ratio, 0.90)
    << "H3 regression: 22 deg ramp seen from -15 deg tilted chassis must stay ground when gravity-leveled!";
}

TEST(DynamicObstacleTracker, H4LowProfileEnemyOnStaticFloorAndM3HungarianOptimal) {
  // H4: Static floor + 0.40 m tall moving enemy robot must NOT be erased by floor subtraction.
  std::vector<Eigen::Vector3f> static_floor;
  for (float x = -4.0F; x <= 6.0F; x += 0.08F) {
    for (float y = -4.0F; y <= 4.0F; y += 0.08F) {
      static_floor.emplace_back(x, y, 0.0F);
    }
  }
  DynamicTrackerParams cfg;
  cfg.floor_clearance = 0.08;
  DynamicObstacleTracker tracker(cfg);
  tracker.SetStaticMap(static_floor);

  for (int f = 0; f < 6; ++f) {
    const double t = 10.0 + f * 0.1;
    const float rx = 1.0F + static_cast<float>(f) * 0.15F;
    std::vector<Eigen::Vector3f> scan = static_floor;
    // 0.40 m tall low-profile robot (z in [0.08, 0.40])
    for (float dx = -0.20F; dx <= 0.20F; dx += 0.05F) {
      for (float dy = -0.20F; dy <= 0.20F; dy += 0.05F) {
        for (float z = 0.08F; z <= 0.40F; z += 0.06F) {
          scan.emplace_back(rx + dx, 0.5F + dy, z);
        }
      }
    }
    tracker.Process(scan, t);
  }
  ASSERT_GE(tracker.outputs().size(), 1U)
    << "H4 regression: 0.40 m tall moving enemy robot over static floor must be tracked!";

  // M3: Hungarian assignment picks globally optimal pairing (cost 2+2=4) over greedy trap (1+10=11).
  const std::vector<double> cost = {
    1.0, 2.0,
    2.0, 10.0
  };
  const auto assign = mid360_nav_bringup::detail::SolveAssignment(cost, 2, 2);
  ASSERT_EQ(assign.size(), 2U);
  EXPECT_EQ(assign[0], 1U);
  EXPECT_EQ(assign[1], 0U);
}

TEST_F(TraversabilityTest, H5UnsupportedPitNeverMarkedFree) {
  const fs::path pcd = dir_ / "pit.pcd";
  const fs::path out = dir_ / "pit";

  std::vector<std::array<float, 3>> pts;
  for (float x = -3.0F; x <= 3.0F; x += 0.05F) {
    for (float y = -3.0F; y <= 3.0F; y += 0.05F) {
      if (x >= 0.0F && x <= 0.80F && y >= -0.40F && y <= 0.40F) {
        continue;
      }
      pts.push_back({x, y, 0.0F});
    }
  }
  std::ofstream pf(pcd);
  pf << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
     << "COUNT 1 1 1 1\nWIDTH " << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
     << pts.size() << "\nDATA ascii\n";
  for (const auto & p : pts) {
    pf << p[0] << " " << p[1] << " " << p[2] << " 1\n";
  }
  pf.close();

  const fs::path log = dir_ / "pit.log";
  ASSERT_EQ(RunConverter(
      "--input " + pcd.string() + " --output " + out.string() +
      " --resolution 0.05 --traversability-mode --dilation-cells 0", log), 0) << ReadFile(log);

  const Pgm pgm = LoadMap(out);
  EXPECT_NE(pgm.At(0.40, 0.0), 254)
    << "H5 regression: center of 0.80 m unsupported pit MUST NOT be marked FREE (254)!";
  EXPECT_EQ(pgm.At(-1.5, 0.0), 254) << "Supported flat floor must remain FREE (254)!";
}

TEST(SphericalSelfMaskTest, LoadsYamlAndMasksOnlyOccludedRays) {
  const fs::path yaml = fs::path(MID360_SOURCE_DIR) / "config" / "lidar_self_mask.yaml";
  mid360_nav_bringup::SphericalSelfMask mask;
  // Synthetic bin check
  mask.SetBinRange(0, -5, 0.40F);
  EXPECT_TRUE(mask.Enabled());
  EXPECT_TRUE(mask.IsSelfHit(0.35F, 0.002F, -0.028F));   // az~0.3 deg, el~-4.6 deg, r=0.35 <= 0.40
  EXPECT_FALSE(mask.IsSelfHit(0.55F, 0.002F, -0.044F));  // same ray, beyond self range (external wall!)
  EXPECT_FALSE(mask.IsSelfHit(-0.35F, 0.0F, 0.0F));      // opposite ray (unmasked!)
  // Real calibrated YAML check if present
  if (fs::exists(yaml)) {
    mid360_nav_bringup::SphericalSelfMask primary_mask;
    EXPECT_TRUE(primary_mask.LoadSectionFromYaml(yaml.string(), "primary"));
    EXPECT_GT(primary_mask.ActiveBins(), 20u);
    EXPECT_LT(primary_mask.MaxMaskRangeM(), 0.90F);
  }
}

}  // namespace
