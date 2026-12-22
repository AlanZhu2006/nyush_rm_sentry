#!/usr/bin/env bash
# Shared ROS 2 workspace & CycloneDDS environment for terminal scripts,
# Just recipes, and the Foxglove operator service so all tools share one
# consistent localhost DDS graph without leaking point clouds onto LAN/Wi-Fi.

_sentry_ros_env_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [ -z "${ROBOT_WS:-}" ]; then
  if [ -d "${HOME}/robot_ws/install" ]; then
    ROBOT_WS="${HOME}/robot_ws"
  elif [ -d "/home/nyush/robot_ws/install" ]; then
    ROBOT_WS="/home/nyush/robot_ws"
  else
    ROBOT_WS="${HOME}/robot_ws"
  fi
fi
export ROBOT_WS

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
# /opt/ros/humble/setup.bash exports ROS_LOCALHOST_ONLY=0 via ros_environment
# whenever unset. Default to localhost-only unless SENTRY_ALLOW_LAN_DDS=1 is set.
if [ "${SENTRY_ALLOW_LAN_DDS:-0}" = "1" ]; then
  export ROS_LOCALHOST_ONLY=0
else
  export ROS_LOCALHOST_ONLY=1
fi

if [ "${ROS_LOCALHOST_ONLY}" = "1" ] && [ -z "${CYCLONEDDS_URI:-}" ] &&
   [ -r "${_sentry_ros_env_dir}/cyclonedds.xml" ]; then
  export CYCLONEDDS_URI="file://${_sentry_ros_env_dir}/cyclonedds.xml"
fi
unset _sentry_ros_env_dir
