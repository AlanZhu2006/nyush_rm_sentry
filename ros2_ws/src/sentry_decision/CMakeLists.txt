cmake_minimum_required(VERSION 3.8)
project(sentry_decision)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)

add_library(sentry_decision_core STATIC
  src/tactical_engine.cpp src/waypoint_scheduler.cpp src/nav_dispatcher.cpp src/safety_tree.cpp)
target_compile_features(sentry_decision_core PUBLIC cxx_std_17)
target_compile_options(sentry_decision_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(sentry_decision_core PUBLIC include)
ament_target_dependencies(sentry_decision_core behaviortree_cpp_v3)
target_link_libraries(sentry_decision_core nlohmann_json::nlohmann_json yaml-cpp)

add_executable(sentry_decision_node src/decision_node.cpp)
target_compile_options(sentry_decision_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(sentry_decision_node
  action_msgs ament_index_cpp geometry_msgs nav_msgs nav2_msgs rclcpp rclcpp_action sensor_msgs std_msgs tf2 tf2_ros)
target_link_libraries(sentry_decision_node sentry_decision_core)
install(TARGETS sentry_decision_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/rmuc_sim_bench.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sentry_decision test/test_sentry_decision.cpp)
  target_compile_definitions(test_sentry_decision PRIVATE
    SENTRY_ZONES_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/rmuc_arena_zones.yaml"
    SENTRY_TREE_XML="${CMAKE_CURRENT_SOURCE_DIR}/config/rmuc_tactical_bt.xml")
  target_link_libraries(test_sentry_decision sentry_decision_core)

  option(SENTRY_TEST_DDS "Also run the local ROS action server test (requires loopback)" OFF)
  if(SENTRY_TEST_DDS)
    add_test(NAME test_nav_dispatch_ros COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_nav_dispatch.py $<TARGET_FILE:sentry_decision_node>)
    set_tests_properties(test_nav_dispatch_ros PROPERTIES TIMEOUT 45
      ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=188;AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}:$ENV{AMENT_PREFIX_PATH}")
  endif()
endif()
ament_package()
