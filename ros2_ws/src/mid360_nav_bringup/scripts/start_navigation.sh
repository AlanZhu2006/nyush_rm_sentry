#!/usr/bin/env bash
set -euo pipefail

script_real_dir="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
ros_env_script="$(cd -- "$script_real_dir/../../.." 2>/dev/null && pwd)/system/ros_env.sh"
if [ -r "$ros_env_script" ]; then
  # shellcheck disable=SC1090
  source "$ros_env_script"
fi

workspace_root="${ROBOT_WS:-${HOME}/robot_ws}"
maps_dir="${MID360_MAPS_DIR:-$workspace_root/src/mid360_nav_bringup/maps}"
ros_setup="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
stack_lock="${MID360_STACK_LOCK:-$workspace_root/.mid360_mapping_navigation.lock}"

# Mapping and navigation own the MID-360, FAST-LIO frames and chassis command
# path exclusively.  Never allow a second stack to create duplicate drivers,
# odometry publishers or map->odom transforms.
exec 9>"$stack_lock"
if ! flock -n 9; then
  echo "Error: another MID-360 mapping/navigation stack is already running." >&2
  echo "Stop its terminal with Ctrl-C before starting a new stack." >&2
  exit 1
fi

source_relaxed() {
  local setup_file="$1"
  local restore_nounset=0
  case $- in
    *u*) restore_nounset=1; set +u ;;
  esac
  # shellcheck disable=SC1090
  source "$setup_file"
  if [ "$restore_nounset" -eq 1 ]; then
    set -u
  fi
}

configure_rviz_display() {
  if [ -n "${NAV_RVIZ_DISPLAY:-}" ]; then
    export DISPLAY="$NAV_RVIZ_DISPLAY"
    if [[ "$DISPLAY" == :* ]]; then
      export XAUTHORITY="${NAV_RVIZ_XAUTHORITY:-${HOME}/.Xauthority}"
    fi
    return
  fi

  # Prefer the NUC TigerVNC desktop (:2). Do not keep an SSH forwarded DISPLAY
  # such as localhost:10.0 — RViz would abort there instead of appearing in VNC.
  if [ -S /tmp/.X11-unix/X2 ] && [ -r "${HOME}/.vnc/sentry-Xauthority" ]; then
    export DISPLAY=:2
    export XAUTHORITY="${HOME}/.vnc/sentry-Xauthority"
    return
  fi

  if [ -S /tmp/.X11-unix/X1 ]; then
    export DISPLAY=:1
    export XAUTHORITY="${NAV_RVIZ_XAUTHORITY:-${HOME}/.Xauthority}"
    return
  fi

  if [ -n "${SSH_CONNECTION:-}" ]; then
    echo "Warning: SSH detected but no VNC display (:2 or :1) is available; RViz may not start." >&2
  fi
}

if [ ! -r "$ros_setup" ] || [ ! -r "$workspace_root/install/setup.bash" ]; then
  echo "Error: ROS 2 or workspace setup is missing. See ros2_ws/README.md." >&2
  exit 2
fi
source_relaxed "$ros_setup"
source_relaxed "$workspace_root/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
configure_rviz_display

# Navigation must own the bridge so losing a standalone WASD terminal cannot
# silently remove the controller velocity feedback halfway through a route.
node_list="$(timeout 3 ros2 node list --no-daemon --spin-time 0.2 2>/dev/null || true)"
if grep -Eq '^/(sentry_nav2_bridge|twist_mux)$' <<<"$node_list"; then
  echo "Error: a standalone chassis bridge or twist_mux is already running." >&2
  echo "Stop the current 'just wasd' terminal, start navigation, then run 'just wasd' again." >&2
  echo "The restarted WASD controller will reuse Nav2's bridge and retain higher priority." >&2
  exit 1
fi

map_yaml=""
pcd_map=""
map_free_mode="false"

if [ "$#" -gt 0 ] && [[ "$1" == "map_free" || "$1" == "live_mapfree" || "$1" == "mapfree" ]]; then
  map_free_mode="true"
  shift
elif [ -n "${NAV_MAP_YAML:-}" ]; then
  map_yaml="$(realpath -m "$NAV_MAP_YAML")"
  pcd_map="$(realpath -m "${NAV_PCD_MAP:-${map_yaml%.yaml}.pcd}")"
elif [ -n "${NAV_PCD_MAP:-}" ]; then
  echo "Error: NAV_PCD_MAP requires NAV_MAP_YAML." >&2
  exit 2
elif [ "$#" -gt 0 ] && [[ "$1" != -* ]] && [[ "$1" != *":="* ]]; then
  map_selection="$1"
  shift
  if [[ "$map_selection" == *.yaml ]] || [[ "$map_selection" == */* ]]; then
    map_yaml="$(realpath -m "$map_selection")"
    pcd_map="${map_yaml%.yaml}.pcd"
  else
    if [[ ! "$map_selection" =~ ^[A-Za-z0-9._-]+$ ]]; then
      echo "Error: invalid map name: $map_selection" >&2
      exit 2
    fi
    map_yaml="$maps_dir/$map_selection.yaml"
    pcd_map="$maps_dir/$map_selection.pcd"
  fi
else
  echo "Error: a map name is required (example: just nav arena)." >&2
  echo "Alternatively set NAV_MAP_YAML and optionally NAV_PCD_MAP." >&2
  exit 2
fi

if [ "$map_free_mode" = "true" ]; then
  echo ">>> Starting SOTA Map-Free Navigation (边建图边导航: Dual MID-360 FAST-LIO2 + Online 2.5D Mapper + 50 Hz OmniMPC)"
  echo "    Mode: map_free (simultaneous online mapping + navigation, map == odom)"
  echo "    Indoor speed cap: 0.80 m/s (synchronized across OmniMPC, velocity_smoother, and bridge)"
  echo "    RViz display: ${DISPLAY:-not set}"
  exec ros2 launch mid360_nav_bringup navigation_icp.launch.py \
    localization_backend:=sota \
    map_free_mode:=true \
    "$@"
fi

if [ ! -f "$map_yaml" ]; then
  echo "Error: Nav2 map YAML not found: $map_yaml" >&2
  exit 1
fi
if [ ! -f "$pcd_map" ]; then
  echo "Error: Prior PCD map not found: $pcd_map" >&2
  echo "The YAML/PGM and PCD must come from the same mapping coordinate frame." >&2
  exit 1
fi

echo ">>> Starting SOTA Primary Navigation (Dual MID-360 FAST-LIO2 + BBS+VGICP 10 Hz Relocalizer + 50 Hz OmniMPC + MOT)"
echo "    Nav2 map: $map_yaml"
echo "    3D PCD:   $pcd_map"
echo "    RViz display: ${DISPLAY:-not set}"
echo "    Pose/TF: FAST-LIO2 (/lidar/custom_fused) + SOTA BBS+VGICP continuous relocalization"
echo "    Indoor speed cap: 0.80 m/s (synchronized across OmniMPC, velocity_smoother, and bridge)"
echo "    Full-map BBS locks automatically from any heading; Foxglove/RViz 2D Pose Estimate seeds an instant ROI relock."
echo "    Legacy fallback: just nav-legacy <map>"

exec ros2 launch mid360_nav_bringup navigation_icp.launch.py \
  map:="$map_yaml" \
  pcd_map:="$pcd_map" \
  "$@"
