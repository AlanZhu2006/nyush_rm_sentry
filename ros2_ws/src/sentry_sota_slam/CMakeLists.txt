cmake_minimum_required(VERSION 3.8)
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
project(sentry_sota_slam)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenMP QUIET)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(sentry_sota_slam_core INTERFACE)
target_compile_features(sentry_sota_slam_core INTERFACE cxx_std_17)
target_include_directories(sentry_sota_slam_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(sentry_sota_slam_core INTERFACE Eigen3::Eigen)
if(OpenMP_CXX_FOUND)
  target_link_libraries(sentry_sota_slam_core INTERFACE OpenMP::OpenMP_CXX)
endif()

add_executable(sota_relocalizer_node src/sota_relocalizer_node.cpp)
target_compile_features(sota_relocalizer_node PRIVATE cxx_std_17)
target_include_directories(sota_relocalizer_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(sota_relocalizer_node sentry_sota_slam_core ${PCL_LIBRARIES})
ament_target_dependencies(sota_relocalizer_node
  geometry_msgs pcl_conversions rclcpp sensor_msgs std_msgs tf2 tf2_ros
)

add_executable(online_traversability_node src/online_traversability_node.cpp)
target_compile_features(online_traversability_node PRIVATE cxx_std_17)
target_include_directories(online_traversability_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(online_traversability_node sentry_sota_slam_core ${PCL_LIBRARIES})
ament_target_dependencies(online_traversability_node
  geometry_msgs nav_msgs pcl_conversions rclcpp sensor_msgs std_msgs tf2 tf2_ros visualization_msgs
)

install(TARGETS sota_relocalizer_node online_traversability_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sota_slam test/test_sota_slam.cpp)
  if(TARGET test_sota_slam)
    target_compile_features(test_sota_slam PRIVATE cxx_std_17)
    target_include_directories(test_sota_slam SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
    target_link_libraries(test_sota_slam sentry_sota_slam_core ${PCL_LIBRARIES})
  endif()
endif()

ament_package()
