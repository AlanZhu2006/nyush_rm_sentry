#include "rmuc_sim/bvh_mesh.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <iostream>
#include <string>

int main(int argc, char **argv) {
  std::string stl_path =
      "/home/nyush/robot_ws/sim_assets/rmu_gazebo_simulator/rmu_gazebo_simulator/"
      "resource/models/rmuc_2025/meshes/rmuc_2025.stl";
  std::string out_pcd = "/home/nyush/robot_ws/sim_assets/rmuc_2025_arena.pcd";
  std::size_t n_points = 350000;

  for (int i = 1; i + 1 < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--stl") stl_path = argv[++i];
    else if (arg == "--output") out_pcd = argv[++i];
    else if (arg == "--points") n_points = static_cast<std::size_t>(std::stoull(argv[++i]));
  }

  rmuc_sim::BvhMesh mesh;
  if (!mesh.LoadBinaryStl(stl_path, Eigen::Vector3f(14.5f, 8.0f, 0.2f), 1.0f, 3.2f)) {
    std::cerr << "Failed to load STL: " << stl_path << "\n";
    return 1;
  }

  const auto pts = mesh.SampleSurface(n_points, 2.5f);
  pcl::PointCloud<pcl::PointXYZI> cloud;
  cloud.reserve(pts.size());
  for (const auto &p : pts) {
    pcl::PointXYZI pt;
    pt.x = p.x();
    pt.y = p.y();
    pt.z = p.z();
    pt.intensity = 100.0f;
    cloud.push_back(pt);
  }
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;

  if (pcl::io::savePCDFileBinary(out_pcd, cloud) != 0) {
    std::cerr << "Failed to save PCD: " << out_pcd << "\n";
    return 1;
  }
  std::cout << "Exported RMUC 2025 arena PCD (" << cloud.size() << " pts from "
            << mesh.TriangleCount() << " triangles) -> " << out_pcd << "\n";
  return 0;
}
