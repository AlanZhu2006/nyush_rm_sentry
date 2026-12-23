cmake_minimum_required(VERSION 3.8)
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
project(rmuc_sim)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenMP QUIET)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(rmuc_sim_bvh INTERFACE)
target_compile_features(rmuc_sim_bvh INTERFACE cxx_std_17)
target_include_directories(rmuc_sim_bvh INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(rmuc_sim_bvh INTERFACE Eigen3::Eigen)
if(OpenMP_CXX_FOUND)
  target_link_libraries(rmuc_sim_bvh INTERFACE OpenMP::OpenMP_CXX)
endif()

add_executable(rmuc_map_exporter src/rmuc_map_exporter.cpp)
target_compile_features(rmuc_map_exporter PRIVATE cxx_std_17)
target_include_directories(rmuc_map_exporter SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(rmuc_map_exporter rmuc_sim_bvh ${PCL_LIBRARIES})

add_executable(rmuc_sentry_sim_node src/rmuc_sentry_sim_node.cpp)
target_compile_features(rmuc_sentry_sim_node PRIVATE cxx_std_17)
target_link_libraries(rmuc_sentry_sim_node rmuc_sim_bvh)
ament_target_dependencies(rmuc_sentry_sim_node
  geometry_msgs livox_ros_driver2 nav_msgs rclcpp sensor_msgs std_msgs tf2_ros visualization_msgs
)

install(TARGETS rmuc_map_exporter rmuc_sentry_sim_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
