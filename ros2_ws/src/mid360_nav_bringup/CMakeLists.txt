cmake_minimum_required(VERSION 3.8)
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
project(mid360_nav_bringup)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io kdtree registration)

# Header-only perception cores (Patchwork++ ground segmentation, dynamic MOT).
add_library(mid360_perception INTERFACE)
target_include_directories(mid360_perception INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(mid360_perception SYSTEM INTERFACE ${EIGEN3_INCLUDE_DIR})
target_link_libraries(mid360_perception INTERFACE nlohmann_json::nlohmann_json)
target_compile_features(mid360_perception INTERFACE cxx_std_17)

add_executable(dual_mid360_fusion src/dual_mid360_fusion.cpp)
target_compile_features(dual_mid360_fusion PRIVATE cxx_std_17)
target_compile_options(dual_mid360_fusion PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(dual_mid360_fusion
  geometry_msgs livox_ros_driver2 rclcpp sensor_msgs tf2 tf2_ros
)
target_link_libraries(dual_mid360_fusion mid360_perception)
install(TARGETS dual_mid360_fusion DESTINATION lib/${PROJECT_NAME})

add_executable(dynamic_obstacle_node src/dynamic_obstacle_node.cpp)
target_compile_features(dynamic_obstacle_node PRIVATE cxx_std_17)
target_compile_options(dynamic_obstacle_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(dynamic_obstacle_node
  geometry_msgs rclcpp sensor_msgs std_msgs tf2 tf2_ros visualization_msgs
)
target_include_directories(dynamic_obstacle_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(dynamic_obstacle_node mid360_perception ${PCL_LIBRARIES})
install(TARGETS dynamic_obstacle_node DESTINATION lib/${PROJECT_NAME})

add_executable(dual_mid360_map src/dual_mid360_map.cpp)
target_compile_features(dual_mid360_map PRIVATE cxx_std_17)
target_compile_options(dual_mid360_map PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(dual_mid360_map geometry_msgs rclcpp sensor_msgs std_srvs tf2 tf2_ros)
install(TARGETS dual_mid360_map DESTINATION lib/${PROJECT_NAME})

add_executable(dual_mid360_static_calibrator src/dual_mid360_static_calibrator.cpp)
target_compile_features(dual_mid360_static_calibrator PRIVATE cxx_std_17)
target_compile_options(dual_mid360_static_calibrator PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(dual_mid360_static_calibrator
  livox_ros_driver2 pcl_conversions rclcpp sensor_msgs
)
target_include_directories(dual_mid360_static_calibrator SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(dual_mid360_static_calibrator ${PCL_LIBRARIES})
install(TARGETS dual_mid360_static_calibrator DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config urdf maps rviz web
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

install(PROGRAMS
  scripts/calibrate_base_extrinsics.py
  scripts/calibrate_self_mask.py
  scripts/check_lidar_geometry.py
  scripts/check_navigation.sh
  scripts/fastlio_odom_adapter.py
  scripts/navigation_guard.py
  scripts/request_map_save.py
  scripts/save_map.sh
  scripts/sentry_nav2_bridge.py
  scripts/sentry_vision_transport.py
  scripts/start_mapping.sh
  scripts/start_navigation.sh
  scripts/start_wasd.sh
  scripts/wasd_teleop.py
  scripts/wasd_web_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)
# Track 3 adds this recorder; install it once it exists without breaking builds before.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/record_blackbox.sh")
  install(PROGRAMS scripts/record_blackbox.sh DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_perception_pipeline test/test_perception_pipeline.cpp TIMEOUT 300)
  if(TARGET test_perception_pipeline)
    target_compile_options(test_perception_pipeline PRIVATE -Wall -Wextra -Wpedantic)
    target_include_directories(test_perception_pipeline SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
    target_link_libraries(test_perception_pipeline mid360_perception ${PCL_LIBRARIES})
    # pcd_to_pgm from the icp_probe package being tested alongside (falls back
    # to PATH lookup / PCD_TO_PGM_BINARY env at runtime when not found here).
    find_package(icp_probe QUIET)
    set(_pcd_to_pgm "")
    if(icp_probe_DIR)
      get_filename_component(_icp_prefix "${icp_probe_DIR}/../../.." ABSOLUTE)
      set(_pcd_to_pgm "${_icp_prefix}/lib/icp_probe/pcd_to_pgm")
    endif()
    target_compile_definitions(test_perception_pipeline PRIVATE
      MID360_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
      PCD_TO_PGM_DEFAULT_BINARY="${_pcd_to_pgm}"
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_dependencies(Eigen3 nlohmann_json)
ament_package()
