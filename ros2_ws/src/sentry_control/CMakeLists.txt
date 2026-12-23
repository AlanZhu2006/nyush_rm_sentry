cmake_minimum_required(VERSION 3.16)
project(sentry_control LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
set(plugin_deps nav2_core nav2_costmap_2d pluginlib rclcpp rclcpp_lifecycle
  geometry_msgs nav_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs)
foreach(dep IN LISTS plugin_deps)
  find_package(${dep} REQUIRED)
endforeach()

add_library(sentry_control_core STATIC src/omni_mpc_core.cpp src/control_inputs.cpp)
set_target_properties(sentry_control_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(sentry_control_core PRIVATE nlohmann_json::nlohmann_json)
target_compile_features(sentry_control_core PUBLIC cxx_std_17)
target_include_directories(sentry_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(sentry_control_plugin SHARED src/omni_mpc_controller.cpp)
target_link_libraries(sentry_control_plugin sentry_control_core)
ament_target_dependencies(sentry_control_plugin ${plugin_deps})
pluginlib_export_plugin_description_file(nav2_core sentry_control_plugins.xml)
ament_export_dependencies(nlohmann_json ${plugin_deps})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS sentry_control_core sentry_control_plugin EXPORT export_sentry_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_sentry_control HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_omni_mpc test/test_omni_mpc.cpp)
  target_link_libraries(test_omni_mpc sentry_control_core)

  ament_add_gtest(test_controller_plugin test/test_controller_plugin.cpp
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187
    APPEND_ENV "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}")
  ament_target_dependencies(test_controller_plugin ${plugin_deps})

  set(bridge_scripts "${CMAKE_CURRENT_SOURCE_DIR}/../mid360_nav_bringup/scripts")
  if(EXISTS "${bridge_scripts}/sentry_nav2_bridge.py")
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_bridge_diagnostics test/test_bridge_diagnostics.py
      APPEND_ENV "PYTHONPATH=${bridge_scripts}")
  endif()
endif()

ament_package()
