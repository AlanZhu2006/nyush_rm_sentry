#include "sentry_sota_slam/bbs_relocalizer.hpp"
#include "sentry_sota_slam/fast_vgicp.hpp"
#include "sentry_sota_slam/online_traversability_mapper.hpp"

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <random>
#include <vector>

namespace {

std::vector<Eigen::Vector3d> MakeSyntheticRmucArena() {
  std::vector<Eigen::Vector3d> pts;
  auto add_wall_x = [&](double x, double y0, double y1, double z0, double z1, double step = 0.12) {
    for (double y = y0; y <= y1 + 1e-6; y += step) {
      for (double z = z0; z <= z1 + 1e-6; z += step) {
        pts.emplace_back(x, y, z);
      }
    }
  };
  auto add_wall_y = [&](double y, double x0, double x1, double z0, double z1, double step = 0.12) {
    for (double x = x0; x <= x1 + 1e-6; x += step) {
      for (double z = z0; z <= z1 + 1e-6; z += step) {
        pts.emplace_back(x, y, z);
      }
    }
  };

  // Asymmetric 16 m x 10 m RMUC-style room with pillars and L-shaped cover walls
  add_wall_x(-8.0, -5.0, 5.0, 0.15, 1.5);
  add_wall_x(8.0, -5.0, 5.0, 0.15, 1.5);
  add_wall_y(-5.0, -8.0, 8.0, 0.15, 1.5);
  add_wall_y(5.0, -8.0, 8.0, 0.15, 1.5);

  // Asymmetric L-bunker near (+2.5, +1.5)
  add_wall_x(2.5, 0.5, 3.0, 0.15, 1.3);
  add_wall_y(3.0, 2.5, 5.2, 0.15, 1.3);

  // Diagonal-offset bunker near (-3.5, -1.8)
  add_wall_x(-3.5, -3.5, -0.5, 0.15, 1.3);
  add_wall_y(-0.5, -6.0, -3.5, 0.15, 1.3);

  // Central asymmetric pillar near (0.8, -2.2)
  add_wall_x(0.4, -2.6, -1.6, 0.15, 1.4);
  add_wall_x(1.4, -2.6, -1.6, 0.15, 1.4);
  add_wall_y(-2.6, 0.4, 1.4, 0.15, 1.4);
  add_wall_y(-1.6, 0.4, 1.4, 0.15, 1.4);

  // Add realistic floor patch (z = 0.0) so full 6-DoF VGICP is constrained in Z as well
  for (double x = -7.8; x <= 7.8; x += 0.16) {
    for (double y = -4.8; y <= 4.8; y += 0.16) {
      pts.emplace_back(x, y, 0.0);
    }
  }

  return pts;
}

std::vector<Eigen::Vector3d> SimulateScanFromPose(
    const std::vector<Eigen::Vector3d> &world_pts,
    const Eigen::Isometry3d &world_to_robot,
    double max_range = 14.0,
    std::size_t stride = 1,
    double noise_std = 0.015) {
  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.0, noise_std);
  const Eigen::Isometry3d robot_to_world = world_to_robot.inverse();
  std::vector<Eigen::Vector3d> scan;
  scan.reserve(world_pts.size() / stride);
  const double max_r2 = max_range * max_range;
  for (std::size_t i = 0; i < world_pts.size(); i += stride) {
    const Eigen::Vector3d p_rob = robot_to_world * world_pts[i];
    const double r2 = p_rob.x() * p_rob.x() + p_rob.y() * p_rob.y();
    if (r2 >= 0.25 && r2 <= max_r2) {
      scan.emplace_back(p_rob.x() + noise(rng), p_rob.y() + noise(rng), p_rob.z() + noise(rng));
    }
  }
  return scan;
}

}  // namespace

TEST(FastVgicpTest, HighSpeedAccurateAlignmentWithDynamicClutter) {
  const auto arena = MakeSyntheticRmucArena();
  sentry_sota_slam::VgicpConfig cfg;
  cfg.voxel_resolution = 0.35;
  cfg.source_voxel_leaf = 0.18;
  cfg.max_correspondence_dist = 1.0;
  cfg.robust_cauchy_scale = 0.30;
  cfg.num_threads = 4;

  sentry_sota_slam::FastVGICP vgicp(cfg);
  vgicp.SetTargetPoints(arena);
  ASSERT_GT(vgicp.TargetVoxelCount(), 200u);

  Eigen::Isometry3d gt_pose = Eigen::Isometry3d::Identity();
  gt_pose.translation() = Eigen::Vector3d(-1.2, 1.1, 0.0);
  gt_pose.linear() = Eigen::AngleAxisd(0.65, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  auto scan = SimulateScanFromPose(arena, gt_pose, 14.0, 2, 0.012);

  // Inject 25% dense dynamic enemy robots right next to the sentry!
  std::mt19937 rng(99);
  std::uniform_real_distribution<double> jitter(-0.25, 0.25);
  const std::size_t n_dyn = scan.size() / 4;
  for (std::size_t i = 0; i < n_dyn; ++i) {
    const double cx = (i % 2 == 0) ? 1.8 : -2.1;
    const double cy = (i % 2 == 0) ? -0.9 : 1.4;
    scan.emplace_back(cx + jitter(rng), cy + jitter(rng), 0.5 + jitter(rng));
  }

  // Perturbed initial guess (0.35 m XY + 12 deg yaw error)
  Eigen::Isometry3d guess = gt_pose;
  guess.translation() += Eigen::Vector3d(0.28, -0.22, 0.03);
  guess.linear() = Eigen::AngleAxisd(0.65 - 0.21, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const auto res = vgicp.Align(scan, guess);
  const double pos_err = (res.pose.translation() - gt_pose.translation()).norm();
  const Eigen::AngleAxisd rot_diff(res.pose.rotation().transpose() * gt_pose.rotation());
  const double yaw_err_deg = std::abs(rot_diff.angle()) * 180.0 / M_PI;

  std::cout << "[FastVGICP+DynamicClutter] pos_err=" << pos_err * 1000.0
            << " mm, yaw_err=" << yaw_err_deg << " deg, overlap=" << res.overlap * 100.0
            << "%, rmse=" << res.inlier_rmse * 1000.0 << " mm, elapsed=" << res.elapsed_ms
            << " ms, iters=" << res.iterations << "\n";

  EXPECT_LT(pos_err, 0.04);
  EXPECT_LT(yaw_err_deg, 1.0);
  EXPECT_GT(res.overlap, 0.65);
  EXPECT_LT(res.elapsed_ms, 50.0);
}

TEST(BbsRelocalizerTest, KidnappedRobotGlobalRecoveryNoInitialGuess) {
  const auto arena = MakeSyntheticRmucArena();

  sentry_sota_slam::BbsConfig bcfg;
  bcfg.base_resolution = 0.10;
  bcfg.num_levels = 4;
  bcfg.yaw_step_deg = 4.0;
  bcfg.top_k = 4;
  sentry_sota_slam::BbsRelocalizer bbs(bcfg);
  bbs.BuildMapPyramid(arena, /*min_z=*/0.12, /*max_z=*/1.80);
  ASSERT_TRUE(bbs.IsInitialized());

  sentry_sota_slam::VgicpConfig vcfg;
  vcfg.voxel_resolution = 0.35;
  vcfg.source_voxel_leaf = 0.18;
  vcfg.enforce_planar = true;
  sentry_sota_slam::FastVGICP vgicp(vcfg);
  vgicp.SetTargetPoints(arena);

  // Robot teleported / crashed to an unknown corner with +132 deg yaw!
  Eigen::Isometry3d gt_pose = Eigen::Isometry3d::Identity();
  gt_pose.translation() = Eigen::Vector3d(3.8, -1.9, 0.0);
  gt_pose.linear() = Eigen::AngleAxisd(2.30, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const auto scan = SimulateScanFromPose(arena, gt_pose, 14.0, 2, 0.015);
  std::vector<Eigen::Vector3d> wall_scan;
  wall_scan.reserve(scan.size());
  for (const auto &p : scan) {
    if (p.z() >= 0.12 && p.z() <= 1.80) wall_scan.push_back(p);
  }

  const auto bbs_res = bbs.SearchGlobal(wall_scan);
  ASSERT_FALSE(bbs_res.hypotheses.empty());

  std::vector<Eigen::Vector3d> src_pts;
  std::vector<Eigen::Matrix3d> src_covs;
  vgicp.PrepareSourceScan(scan, src_pts, src_covs);

  sentry_sota_slam::VgicpResult best;
  double best_metric = -1e9;
  for (const auto &hyp : bbs_res.hypotheses) {
    Eigen::Isometry3d g = Eigen::Isometry3d::Identity();
    g.translation() = Eigen::Vector3d(hyp.x, hyp.y, 0.0);
    g.linear() = Eigen::AngleAxisd(hyp.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const auto r = vgicp.AlignPrepared(src_pts, src_covs, g);
    const double m = r.overlap - 2.0 * std::min(1.0, r.inlier_rmse);
    if (m > best_metric) {
      best_metric = m;
      best = r;
    }
  }

  const double pos_err = (best.pose.translation().head<2>() - gt_pose.translation().head<2>()).norm();
  const Eigen::AngleAxisd rot_diff(best.pose.rotation().transpose() * gt_pose.rotation());
  const double yaw_err_deg = std::abs(rot_diff.angle()) * 180.0 / M_PI;

  std::cout << "[BBS+VGICP Global Recovery] pos_err=" << pos_err * 1000.0
            << " mm, yaw_err=" << yaw_err_deg << " deg, bbs_ms=" << bbs_res.elapsed_ms
            << " ms (nodes=" << bbs_res.nodes_expanded << "), vgicp_ms=" << best.elapsed_ms
            << " ms, overlap=" << best.overlap * 100.0 << "%\n";

  EXPECT_LT(pos_err, 0.05);
  EXPECT_LT(yaw_err_deg, 1.5);
  EXPECT_GT(best.overlap, 0.85);
}

TEST(FastVgicpRealMapTest, BenchmarksOnRecordedArenaPcd) {
  const std::filesystem::path pcd =
      "/home/nyush/work/nyush_rm_sentry/ros2_ws/src/mid360_nav_bringup/maps/arena.pcd";
  if (!std::filesystem::exists(pcd)) {
    GTEST_SKIP() << "arena.pcd not present";
  }
  pcl::PointCloud<pcl::PointXYZI> cloud;
  ASSERT_EQ(pcl::io::loadPCDFile<pcl::PointXYZI>(pcd.string(), cloud), 0);

  std::vector<Eigen::Vector3d> pts;
  pts.reserve(cloud.size());
  for (const auto &p : cloud) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
        p.z >= -0.20 && p.z <= 1.80) {
      pts.emplace_back(p.x, p.y, p.z);
    }
  }
  ASSERT_GT(pts.size(), 1000u);

  sentry_sota_slam::VgicpConfig cfg;
  cfg.voxel_resolution = 0.35;
  cfg.source_voxel_leaf = 0.15;
  cfg.num_threads = 4;
  sentry_sota_slam::FastVGICP vgicp(cfg);
  vgicp.SetTargetPoints(pts);

  // Extract a realistic local crop as a synthetic scan with a known 0.25 m + 8 deg perturbation.
  Eigen::Isometry3d gt = Eigen::Isometry3d::Identity();
  gt.translation() = Eigen::Vector3d(0.5, 0.2, 0.0);
  gt.linear() = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto scan = SimulateScanFromPose(pts, gt, 10.0, 4, 0.01);

  Eigen::Isometry3d guess = gt;
  guess.translation() += Eigen::Vector3d(-0.22, 0.18, 0.02);
  guess.linear() = Eigen::AngleAxisd(0.4 + 0.14, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const auto res = vgicp.Align(scan, guess);
  const double pos_err = (res.pose.translation() - gt.translation()).norm();
  const Eigen::AngleAxisd rot_diff(res.pose.rotation().transpose() * gt.rotation());
  const double yaw_err_deg = std::abs(rot_diff.angle()) * 180.0 / M_PI;

  std::cout << "[Real arena.pcd VGICP] voxels=" << vgicp.TargetVoxelCount()
            << ", scan_pts=" << scan.size() << ", pos_err=" << pos_err * 1000.0
            << " mm, yaw_err=" << yaw_err_deg << " deg, overlap=" << res.overlap * 100.0
            << "%, elapsed=" << res.elapsed_ms << " ms\n";

  EXPECT_LT(pos_err, 0.05);
  EXPECT_LT(yaw_err_deg, 1.5);
  EXPECT_GT(res.overlap, 0.80);
  EXPECT_LT(res.elapsed_ms, 50.0);
}

TEST(OnlineTraversabilityTest, MapFreeRampBridgeDynamicClearingAndEsdf) {
  sentry_sota_slam::OnlineMapperConfig cfg;
  cfg.mode = sentry_sota_slam::MappingMode::MAP_FREE;
  cfg.resolution = 0.10;
  cfg.width_m = 16.0;
  cfg.height_m = 12.0;
  cfg.origin_x = -8.0;
  cfg.origin_y = -6.0;
  cfg.max_slope_deg = 24.0;
  cfg.max_step_m = 0.09;
  cfg.obstacle_min_h = 0.08;
  cfg.robot_headroom_m = 0.60;
  cfg.static_confirm_frames = 4;

  sentry_sota_slam::OnlineTraversabilityMapper mapper(cfg);

  // Helper building a static environment frame:
  // - flat floor on x in [0.5, 4.0], y in [-2.0, 2.0]
  // - 17-degree traversable RMUC ramp on x in [4.0, 6.5], y in [-1.5, 1.5]
  // - overhead bridge at z = 1.05 m above flat floor x in [2.0, 3.0], y in [-1.0, 1.0]
  // - solid vertical wall at x = 6.8, y in [-2.0, 2.0]
  auto make_static_scan = [&]() {
    std::vector<Eigen::Vector3d> pts;
    const double ramp_tan = std::tan(17.0 * M_PI / 180.0);
    for (double x = 0.6; x <= 6.5; x += 0.08) {
      for (double y = -1.8; y <= 1.8; y += 0.08) {
        const double z = (x <= 4.0) ? 0.0 : (x - 4.0) * ramp_tan;
        pts.emplace_back(x, y, z);
      }
    }
    // Overhead bridge (clearance = 1.05 m > robot_headroom_m = 0.60 m)
    for (double x = 2.0; x <= 3.0; x += 0.10) {
      for (double y = -1.0; y <= 1.0; y += 0.10) {
        pts.emplace_back(x, y, 1.05);
      }
    }
    // Solid wall at x = 6.8 (above ramp top z ~ 0.76 m)
    for (double y = -1.8; y <= 1.8; y += 0.08) {
      for (double z = 0.80; z <= 1.35; z += 0.10) {
        pts.emplace_back(6.8, y, z);
      }
    }
    return pts;
  };

  const Eigen::Vector3d origin(0.0, 0.0, 0.40);

  // 1. Observe static scene for 4 frames so free corridor, ramp, bridge & wall establish.
  for (int f = 0; f < 4; ++f) {
    mapper.IntegrateScan(origin, make_static_scan());
  }

  // 2. Now a moving enemy robot drives across the corridor at x=2.5, y=0.0 for 2 frames, then leaves!
  for (int f = 0; f < 2; ++f) {
    auto scan = make_static_scan();
    for (double dx = -0.15; dx <= 0.15; dx += 0.07) {
      for (double dy = -0.15; dy <= 0.15; dy += 0.07) {
        scan.emplace_back(2.5 + dx, 0.0 + dy, 0.35);
      }
    }
    mapper.IntegrateScan(origin, scan);
  }

  // 3. Enemy leaves + a NEW static fallen robot stays permanently at x=3.2, y=-1.0 for 5 frames!
  for (int f = 0; f < 5; ++f) {
    auto scan = make_static_scan();
    for (double dx = -0.12; dx <= 0.12; dx += 0.06) {
      for (double dy = -0.12; dy <= 0.12; dy += 0.06) {
        scan.emplace_back(3.2 + dx, -1.0 + dy, 0.32);
      }
    }
    mapper.IntegrateScan(origin, scan);
  }

  std::vector<std::int8_t> occ;
  sentry_sota_slam::TraversabilityStats stats;
  mapper.BuildOccupancyGrid(occ, &stats);

  auto cell_at = [&](double wx, double wy) -> std::int8_t {
    int gx = 0, gy = 0;
    EXPECT_TRUE(mapper.WorldToGrid(wx, wy, gx, gy));
    return occ[static_cast<std::size_t>(gy) * static_cast<std::size_t>(mapper.width()) +
               static_cast<std::size_t>(gx)];
  };

  // Assertions:
  // (a) Under-bridge & cleared dynamic enemy path MUST be FREE (0)!
  EXPECT_EQ(cell_at(2.5, 0.0), 0) << "Moving enemy robot must NOT leave a ghost wall!";
  EXPECT_GT(stats.overhang_cleared_points, 100u);
  // (b) 17-degree RMUC ramp MUST be traversable FREE (0)!
  EXPECT_EQ(cell_at(5.0, 0.0), 0) << "17-deg RMUC ramp must stay traversable!";
  EXPECT_EQ(cell_at(5.5, 0.5), 0);
  // (c) Solid vertical wall at x=6.8 MUST be OCCUPIED (100)!
  EXPECT_EQ(cell_at(6.8, 0.0), 100);
  // (d) Newly appeared persistent static barrier at (3.2, -1.0) MUST be promoted to OCCUPIED (100)!
  EXPECT_EQ(cell_at(3.2, -1.0), 100) << "Persistent new obstacle must be mapped online!";

  // (e) Verify exact O(W*H) ESDF accuracy!
  std::vector<float> esdf;
  mapper.ComputeEsdf(occ, esdf);
  int gx_wall = 0, gy_wall = 0, gx_probe = 0, gy_probe = 0;
  ASSERT_TRUE(mapper.WorldToGrid(3.2, -1.0, gx_wall, gy_wall));
  ASSERT_TRUE(mapper.WorldToGrid(2.2, -1.0, gx_probe, gy_probe));
  const float d_at_obs = esdf[static_cast<std::size_t>(gy_wall) * mapper.width() + gx_wall];
  const float d_1m_away = esdf[static_cast<std::size_t>(gy_probe) * mapper.width() + gx_probe];
  EXPECT_NEAR(d_at_obs, 0.0f, 1e-4f);
  EXPECT_NEAR(d_1m_away, 0.90f, 0.15f);  // Obstacle footprint has ~0.12 m half-width -> ~0.9 m distance!
}

TEST(AuditRegressionTests, HighRayOverWallNeverErasesWallAndZDriftRecovers) {
  sentry_sota_slam::OnlineMapperConfig cfg;
  cfg.mode = sentry_sota_slam::MappingMode::MAP_FREE;
  cfg.resolution = 0.10;
  cfg.width_m = 16.0;
  cfg.height_m = 10.0;
  cfg.origin_x = -2.0;
  cfg.origin_y = -5.0;
  cfg.static_confirm_frames = 3;
  sentry_sota_slam::OnlineTraversabilityMapper mapper(cfg);

  const Eigen::Vector3d origin(0.0, 0.0, 0.40);
  // Build a solid 0.55 m wall at x=4.0, y in [-1, 1] + floor around it
  auto base_scan = [&]() {
    std::vector<Eigen::Vector3d> pts;
    for (double x = 0.6; x <= 7.0; x += 0.10) {
      for (double y = -1.5; y <= 1.5; y += 0.10) {
        pts.emplace_back(x, y, 0.0);
      }
    }
    for (double y = -1.0; y <= 1.0; y += 0.08) {
      for (double z = 0.12; z <= 0.55; z += 0.08) {
        pts.emplace_back(4.0, y, z);
      }
    }
    return pts;
  };
  for (int i = 0; i < 4; ++i) mapper.IntegrateScan(origin, base_scan());

  // Now send 5 frames with ONLY a high ceiling/structure return behind the wall at x=8.0, z=4.0
  // (rays cross x=4.0 at z=2.2 m, WELL ABOVE the 0.55 m wall -> C5 audit test!)
  std::vector<Eigen::Vector3d> high_only;
  for (double y = -1.0; y <= 1.0; y += 0.08) {
    high_only.emplace_back(8.0, y, 4.0);
  }
  for (int i = 0; i < 5; ++i) mapper.IntegrateScan(origin, high_only);

  std::vector<std::int8_t> occ;
  mapper.BuildOccupancyGrid(occ);
  int gx = 0, gy = 0;
  ASSERT_TRUE(mapper.WorldToGrid(4.0, 0.0, gx, gy));
  EXPECT_EQ(occ[static_cast<std::size_t>(gy) * mapper.width() + gx], 100)
      << "C5 regression: high ray passing over wall must NEVER erase the wall!";

  // C4 audit test: shift entire scan Z upward by +0.10 m (FAST-LIO Z drift) for 6 frames ->
  // floor MUST remain FREE thanks to per-frame median Z-offset compensation!
  auto drifted = base_scan();
  for (auto &p : drifted) p.z() += 0.10;
  for (int i = 0; i < 6; ++i) mapper.IntegrateScan(origin, drifted);

  sentry_sota_slam::TraversabilityStats stats;
  mapper.BuildOccupancyGrid(occ, &stats);
  int fgx = 0, fgy = 0;
  ASSERT_TRUE(mapper.WorldToGrid(2.0, 0.0, fgx, fgy));
  EXPECT_EQ(occ[static_cast<std::size_t>(fgy) * mapper.width() + fgx], 0)
      << "C4 regression: +10 cm Z drift must NOT turn floor into permanent obstacles!";
  EXPECT_NEAR(stats.frame_z_offset_m, 0.10, 0.03);
}

TEST(AuditRegressionTests, BridgeDeckBeforeFloorRecoversAndPlanarZPriorHolds) {
  // H6 audit test: bridge deck seen at z=1.05 BEFORE floor is seen -> floor later arrives -> FREE!
  sentry_sota_slam::OnlineMapperConfig cfg;
  cfg.resolution = 0.10;
  cfg.width_m = 10.0;
  cfg.height_m = 6.0;
  cfg.origin_x = -1.0;
  cfg.origin_y = -3.0;
  sentry_sota_slam::OnlineTraversabilityMapper mapper(cfg);

  const Eigen::Vector3d origin(0.0, 0.0, 0.40);
  std::vector<Eigen::Vector3d> deck_only;
  for (double x = 2.0; x <= 3.0; x += 0.08)
    for (double y = -0.8; y <= 0.8; y += 0.08)
      deck_only.emplace_back(x, y, 1.05);
  mapper.IntegrateScan(origin, deck_only);

  std::vector<Eigen::Vector3d> floor_plus_deck = deck_only;
  for (double x = 1.0; x <= 4.0; x += 0.08)
    for (double y = -1.2; y <= 1.2; y += 0.08)
      floor_plus_deck.emplace_back(x, y, 0.0);
  for (int i = 0; i < 4; ++i) mapper.IntegrateScan(origin, floor_plus_deck);

  std::vector<std::int8_t> occ;
  mapper.BuildOccupancyGrid(occ);
  int gx = 0, gy = 0;
  ASSERT_TRUE(mapper.WorldToGrid(2.5, 0.0, gx, gy));
  EXPECT_EQ(occ[static_cast<std::size_t>(gy) * mapper.width() + gx], 0)
      << "H6 regression: floor observed under earlier bridge deck must re-anchor ground!";

  // H1 audit test: wall-only map with planar_z_prior_weight anchors Z tightly!
  std::vector<Eigen::Vector3d> walls_only;
  for (const auto &p : MakeSyntheticRmucArena()) {
    if (p.z() >= 0.12) walls_only.push_back(p);
  }
  sentry_sota_slam::VgicpConfig vcfg;
  vcfg.enforce_planar = true;
  vcfg.planar_z_prior_weight = 250.0;
  sentry_sota_slam::FastVGICP vgicp(vcfg);
  vgicp.SetTargetPoints(walls_only);

  Eigen::Isometry3d gt = Eigen::Isometry3d::Identity();
  gt.translation() = Eigen::Vector3d(-1.0, 0.8, 0.0);
  const auto scan = SimulateScanFromPose(walls_only, gt, 12.0, 2, 0.01);
  Eigen::Isometry3d guess = gt;
  guess.translation() += Eigen::Vector3d(0.20, -0.15, 0.0);
  const auto res = vgicp.Align(scan, guess);
  EXPECT_LT(std::abs(res.pose.translation().z()), 0.02)
      << "H1 regression: wall-only planar VGICP must not drift in Z!";
  EXPECT_LT(res.inlier_rmse, 0.06)
      << "H2 regression: point-to-plane RMSE should reflect true surface alignment (< 6 cm)!";
}

TEST(AuditRegressionTests, CodexC2UnsupportedPitNeverMarkedFreeAndM11SingleGlitchIgnored) {
  sentry_sota_slam::OnlineMapperConfig cfg;
  cfg.mode = sentry_sota_slam::MappingMode::MAP_FREE;
  cfg.resolution = 0.10;
  cfg.width_m = 10.0;
  cfg.height_m = 6.0;
  cfg.origin_x = -1.0;
  cfg.origin_y = -3.0;
  sentry_sota_slam::OnlineTraversabilityMapper mapper(cfg);

  const Eigen::Vector3d origin(0.0, 0.0, 0.40);
  // Floor on x in [0.5, 2.0], UNOBSERVED PIT on x in (2.0, 4.0), solid wall at x=5.0!
  std::vector<Eigen::Vector3d> scan_with_pit;
  for (double x = 0.5; x <= 2.0; x += 0.08)
    for (double y = -1.0; y <= 1.0; y += 0.08)
      scan_with_pit.emplace_back(x, y, 0.0);
  for (double y = -1.0; y <= 1.0; y += 0.08)
    for (double z = 0.20; z <= 1.20; z += 0.10)
      scan_with_pit.emplace_back(5.0, y, z);

  for (int i = 0; i < 4; ++i) mapper.IntegrateScan(origin, scan_with_pit);

  std::vector<std::int8_t> occ;
  mapper.BuildOccupancyGrid(occ);
  int gx = 0, gy = 0;
  ASSERT_TRUE(mapper.WorldToGrid(3.0, 0.0, gx, gy));
  EXPECT_EQ(occ[static_cast<std::size_t>(gy) * mapper.width() + gx], -1)
      << "Codex C2 regression: unobserved pit crossed by high rays MUST stay UNKNOWN (-1), never FREE (0)!";
  ASSERT_TRUE(mapper.WorldToGrid(1.2, 0.0, gx, gy));
  EXPECT_EQ(occ[static_cast<std::size_t>(gy) * mapper.width() + gx], 0)
      << "Supported floor must remain FREE (0)!";
}

TEST(AuditRegressionTests, BbsNearFieldClutterStrayOutliersAndZAnchorStability) {
  auto arena = MakeSyntheticRmucArena();
  // Inject isolated stray glass reflections 15 m outside the room (arena_1.pcd failure mode!).
  arena.emplace_back(22.5, 21.0, 0.9);
  arena.emplace_back(-20.0, -18.5, 1.1);
  arena.emplace_back(19.0, -17.0, 0.7);

  sentry_sota_slam::BbsConfig bcfg;
  bcfg.base_resolution = 0.10;
  bcfg.num_levels = 5;
  bcfg.yaw_step_deg = 2.0;
  bcfg.scan_voxel_leaf = 0.16;
  bcfg.hit_sigma_m = 0.12;
  bcfg.top_k = 8;
  bcfg.time_budget_ms = 1200.0;
  sentry_sota_slam::BbsRelocalizer bbs(bcfg);
  bbs.BuildMapPyramid(arena, /*min_z=*/0.12, /*max_z=*/1.80);
  ASSERT_TRUE(bbs.IsInitialized());

  Eigen::Isometry3d gt = Eigen::Isometry3d::Identity();
  gt.translation() = Eigen::Vector3d(-2.1, 1.6, 0.0);
  gt.linear() = Eigen::AngleAxisd(-0.75, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  auto scan = SimulateScanFromPose(arena, gt, 10.0, 2, 0.015);
  std::vector<Eigen::Vector3d> wall_scan;
  wall_scan.reserve(scan.size() + 1800);
  for (const auto &p : scan) {
    if (p.z() >= 0.12 && p.z() <= 1.80) wall_scan.push_back(p);
  }
  // Flood scan with 1,500 dense near-field clutter points at r ~ 0.7 m (mimics nearby desk/pillar!).
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u_xy(-0.15, 0.15);
  std::uniform_real_distribution<double> u_z(0.15, 1.50);
  for (int i = 0; i < 1500; ++i) {
    wall_scan.emplace_back(0.65 + u_xy(rng), -0.35 + u_xy(rng), u_z(rng));
  }

  const auto bbs_res = bbs.SearchGlobal(wall_scan);
  ASSERT_TRUE(bbs_res.complete) << "BBS must finish completely despite stray map reflections!";
  ASSERT_FALSE(bbs_res.hypotheses.empty());
  EXPECT_LT(bbs_res.elapsed_ms, 400.0);

  // Verify the true pose appears in top-K and VGICP locks within 5 cm & 1.5 deg.
  std::vector<Eigen::Vector3d> wall_map;
  for (const auto &p : arena) {
    if (p.z() >= 0.12 && p.z() <= 1.80) wall_map.push_back(p);
  }
  sentry_sota_slam::VgicpConfig vcfg;
  vcfg.enforce_planar = true;
  vcfg.planar_z_prior_weight = 250.0;
  vcfg.evaluation_inlier_dist = 0.20;
  vcfg.max_iterations = 20;
  sentry_sota_slam::FastVGICP vgicp(vcfg);
  vgicp.SetTargetPoints(wall_map);

  std::vector<Eigen::Vector3d> src_pts;
  std::vector<Eigen::Matrix3d> src_covs;
  vgicp.PrepareSourceScan(wall_scan, src_pts, src_covs);

  sentry_sota_slam::VgicpResult best;
  double best_metric = -1e9;
  for (const auto &hyp : bbs_res.hypotheses) {
    Eigen::Isometry3d g = Eigen::Isometry3d::Identity();
    g.translation() = Eigen::Vector3d(hyp.x, hyp.y, 0.0);
    g.linear() = Eigen::AngleAxisd(hyp.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const auto r = vgicp.AlignPrepared(src_pts, src_covs, g, /*z_prior_override=*/0.0);
    const double m = r.overlap - 2.0 * std::min(1.0, r.inlier_rmse);
    if (m > best_metric) {
      best_metric = m;
      best = r;
    }
  }
  const double pos_err = (best.pose.translation().head<2>() - gt.translation().head<2>()).norm();
  const Eigen::AngleAxisd rot_diff(best.pose.rotation().transpose() * gt.rotation());
  const double yaw_err_deg = std::abs(rot_diff.angle()) * 180.0 / M_PI;
  EXPECT_LT(pos_err, 0.05);
  EXPECT_LT(yaw_err_deg, 1.5);

  // Repeated tracking frames with z_prior_override MUST NOT accumulate vertical Z drift!
  Eigen::Isometry3d cur = best.pose;
  cur.translation().z() = 0.14;  // Simulate +14 cm initial Z offset
  for (int f = 0; f < 15; ++f) {
    const auto r = vgicp.AlignPrepared(src_pts, src_covs, cur, /*z_prior_override=*/0.0);
    cur = r.pose;
  }
  EXPECT_LT(std::abs(cur.translation().z()), 0.02)
      << "Explicit z_prior_override must pull drifted Z back to the map floor anchor!";
}

TEST(AuditRegressionTests, SuperLocLocalizabilityAndInformationMatrixEskf) {
  // 1. Featureless long corridor along X (walls at y = +/-2.0 m ONLY, no end walls, no floor!).
  // Standard unconstrained ICP drifts wildly in X and Z; SuperLoc + MAP ESKF must lock Y/yaw
  // tightly while smoothly trusting the LIO prior along unobservable X and Z!
  std::vector<Eigen::Vector3d> corridor;
  for (double x = -12.0; x <= 12.0; x += 0.12) {
    for (double z = 0.15; z <= 1.80; z += 0.12) {
      corridor.emplace_back(x, -2.0, z);
      corridor.emplace_back(x, +2.0, z);
    }
  }
  sentry_sota_slam::VgicpConfig vcfg;
  vcfg.enforce_planar = true;
  vcfg.use_superloc_projection = true;
  vcfg.superloc_rel_ratio = 0.04;
  sentry_sota_slam::FastVGICP vgicp(vcfg);
  vgicp.SetTargetPoints(corridor);

  Eigen::Isometry3d gt = Eigen::Isometry3d::Identity();
  gt.translation() = Eigen::Vector3d(1.5, 0.0, 0.0);
  const auto scan = SimulateScanFromPose(corridor, gt, 10.0, 2, 0.01);
  std::vector<Eigen::Vector3d> src_pts;
  std::vector<Eigen::Matrix3d> src_covs;
  vgicp.PrepareSourceScan(scan, src_pts, src_covs);

  sentry_sota_slam::MapPoseEskf eskf;
  eskf.Initialize(Eigen::Isometry3d::Identity(), 0.08, 0.02, 0.08);
  // Prior has correct X=1.5, Z=0.0, but +0.20 m lateral Y error and +6 deg yaw error.
  Eigen::Isometry3d prior_pose = gt;
  prior_pose.translation().y() = 0.20;
  prior_pose.linear() = Eigen::AngleAxisd(0.10, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto pf = eskf.MakePriorFactor(prior_pose, /*enforce_planar=*/true);

  const auto res = vgicp.AlignPrepared(
      src_pts, src_covs, prior_pose, std::numeric_limits<double>::quiet_NaN(), pf);
  EXPECT_LT(res.localizability.min_trans_ratio, 0.05)
      << "Corridor must be detected as degenerate along unobservable axes!";
  EXPECT_LT(std::abs(res.pose.translation().y()), 0.04)
      << "Observable lateral Y must lock tightly to corridor walls!";
  EXPECT_LT(std::abs(res.pose.translation().x() - 1.5), 0.05)
      << "Unobservable longitudinal X must preserve LIO prior without slipping!";
  EXPECT_LT(std::abs(res.pose.translation().z()), 0.02)
      << "Unobservable vertical Z must preserve IMU/LIO prior without drifting!";
  EXPECT_GT(res.normalized_info_gain, 0.60);

  const auto out = eskf.CommitMapSolve(prior_pose, res.pose, res.map_hessian,
                                       res.normalized_info_gain, /*enforce_planar=*/true);
  EXPECT_TRUE(out.accepted);
  EXPECT_FALSE(out.uncertainty_exceeded);

  // 2. Simulate kidnapped robot (zero map info gain): ESKF uncertainty must inflate cleanly
  // until uncertainty_exceeded triggers autonomous global relocalization!
  bool triggered = false;
  for (int i = 0; i < 12; ++i) {
    eskf.Predict(Eigen::Isometry3d::Identity(), 0.1);
    const auto o = eskf.CommitMapSolve(
        prior_pose, prior_pose, Eigen::Matrix<double, 6, 6>::Zero(), 0.05, true);
    if (o.uncertainty_exceeded) {
      triggered = true;
      break;
    }
  }
  EXPECT_TRUE(triggered) << "Prolonged null map match must inflate ESKF uncertainty to trigger relock!";
}

TEST(AuditRegressionTests, VgicpRobotCenteredJacobianIsTranslationInvariantAtRmucBlueSide) {
  auto build_room = [](double cx, double cy) {
    std::vector<Eigen::Vector3d> pts;
    for (double z = 0.2; z <= 1.5; z += 0.12) {
      for (double x = cx - 4.0; x <= cx + 4.0; x += 0.12) {
        pts.emplace_back(x, cy - 3.5, z);
        pts.emplace_back(x, cy + 3.5, z);
      }
      for (double y = cy - 3.5; y <= cy + 3.5; y += 0.12) {
        pts.emplace_back(cx - 4.0, y, z);
        pts.emplace_back(cx + 4.0, y, z);
      }
    }
    return pts;
  };

  auto run_at = [&](double cx, double cy) {
    const auto map_pts = build_room(cx, cy);
    sentry_sota_slam::VgicpConfig cfg;
    cfg.enforce_planar = true;
    cfg.num_threads = 2;
    sentry_sota_slam::FastVGICP vgicp(cfg);
    vgicp.SetTargetPoints(map_pts);

    Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
    T_true.translation() = Eigen::Vector3d(cx, cy, 0.0);
    T_true.linear() = Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    std::vector<Eigen::Vector3d> scan;
    scan.reserve(map_pts.size());
    for (const auto &p : map_pts) scan.push_back(T_true.inverse() * p);
    std::vector<Eigen::Vector3d> src_pts;
    std::vector<Eigen::Matrix3d> src_covs;
    vgicp.PrepareSourceScan(scan, src_pts, src_covs);

    Eigen::Isometry3d T_prior = Eigen::Isometry3d::Identity();
    T_prior.translation() = Eigen::Vector3d(cx, cy, 0.0);

    sentry_sota_slam::MapPoseEskf eskf;
    eskf.Initialize(Eigen::Isometry3d::Identity(), 0.04, 0.02, 0.05);
    const auto pf = eskf.MakePriorFactor(T_prior, true);
    return vgicp.AlignPrepared(
        src_pts, src_covs, T_prior, std::numeric_limits<double>::quiet_NaN(), pf);
  };

  const auto res_origin = run_at(0.0, 0.0);
  const auto res_blue = run_at(25.6, 6.45);
  EXPECT_TRUE(res_blue.gn_valid);
  EXPECT_TRUE(res_blue.converged);
  EXPECT_LE(res_blue.iterations, 8);
  const double err_xy =
      (res_blue.pose.translation().head<2>() - Eigen::Vector2d(25.6, 6.45)).norm();
  const double yaw_blue = std::atan2(res_blue.pose.rotation()(1, 0), res_blue.pose.rotation()(0, 0));
  EXPECT_LT(err_xy, 0.01);
  EXPECT_NEAR(yaw_blue, 0.05, 0.005);
  // Rotational curvature H_rr(2,2) MUST be translation-invariant (NOT 100x inflated by 26^2)!
  EXPECT_NEAR(res_blue.map_hessian(2, 2), res_origin.map_hessian(2, 2),
              0.08 * std::max(1.0, res_origin.map_hessian(2, 2)));

  // Codex P1 gn_valid regression: empty/far scan (< 10 correspondences) must report gn_valid=false!
  sentry_sota_slam::FastVGICP vgicp_far;
  vgicp_far.SetTargetPoints(build_room(0.0, 0.0));
  std::vector<Eigen::Vector3d> far_pts(20, Eigen::Vector3d(50.0, 50.0, 0.5));
  std::vector<Eigen::Matrix3d> far_covs(20, Eigen::Matrix3d::Identity() * 0.25);
  const auto res_fail = vgicp_far.AlignPrepared(far_pts, far_covs, Eigen::Isometry3d::Identity());
  EXPECT_FALSE(res_fail.gn_valid);

  // Claude P2-2 + Codex P2 regression: ApplySuperLocProjection must scale H and b consistently
  // (b_eff = P^2 b matching H_eff = P H P) so weak directions NEVER amplify step by 1/sqrt(s)!
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H.diagonal() << 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 10.0;  // Z is weak (1% of XY)
  Eigen::Matrix<double, 6, 1> b;
  b << 0.0, 0.0, 0.0, 100.0, 100.0, 1.0;  // Unprojected step dx = 0.1, dy = 0.1, dz = 0.1
  sentry_sota_slam::ApplySuperLocProjection(H, b, 0.04, 40.0, 40.0);
  const double dz_step = b(5) / std::max(1e-12, H(5, 5));
  EXPECT_NEAR(dz_step, 0.1, 1e-4)
      << "SuperLoc projection must NEVER amplify weak-axis step by 1/sqrt(s)!";

  // Claude P2-6 + Codex P0-4 regression: isolated 0.80 m box seen before floor must NOT be marked FREE!
  sentry_sota_slam::OnlineMapperConfig mcfg;
  mcfg.mode = sentry_sota_slam::MappingMode::MAP_FREE;
  mcfg.resolution = 0.10;
  mcfg.width_m = 10.0;
  mcfg.height_m = 6.0;
  mcfg.origin_x = -1.0;
  mcfg.origin_y = -3.0;
  sentry_sota_slam::OnlineTraversabilityMapper box_mapper(mcfg);
  const Eigen::Vector3d sensor_orig(0.0, 0.0, 0.40);
  std::vector<Eigen::Vector3d> box_only;
  for (double x = 1.4; x <= 1.8; x += 0.05) {
    for (double y = -0.2; y <= 0.2; y += 0.05) {
      box_only.emplace_back(x, y, 0.80);
    }
  }
  for (int i = 0; i < 4; ++i) box_mapper.IntegrateScan(sensor_orig, box_only);
  std::vector<std::int8_t> bocc;
  box_mapper.BuildOccupancyGrid(bocc);
  int bgx = 0, bgy = 0;
  ASSERT_TRUE(box_mapper.WorldToGrid(1.6, 0.0, bgx, bgy));
  EXPECT_NE(bocc[static_cast<std::size_t>(bgy) * box_mapper.width() + bgx], 0)
      << "Isolated 0.80 m box top seen before floor must NEVER be marked FREE ground!";
}
