#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: record_blackbox.sh [--output DIRECTORY] [--include-raw-lidar]

Record match telemetry to a new rosbag directory. The default is a timestamped
directory in the current directory. Ctrl-C closes the bag. Each split is
256,000,000 bytes. Recording stops when less than 512 MiB of free space remains.
EOF
}

raw=false
output="blackbox_$(date -u +%Y%m%dT%H%M%SZ)"
while (($#)); do
    case "$1" in
        --output)
            if (($# < 2)) || [[ -z "$2" ]]; then usage >&2; exit 2; fi
            output=$2
            shift 2
            ;;
        --include-raw-lidar) raw=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done

parent=$(dirname -- "$output")
if [[ ! -d "$parent" || -e "$output" || -L "$output" ]]; then
    echo "Choose a new bag directory inside an existing directory: $output" >&2
    exit 1
fi

has_space() {
    local available
    available=$(df -k --output=avail -- "$parent" | tail -n 1) || return 1
    [[ $available =~ ^[[:space:]]*[0-9]+[[:space:]]*$ ]] && ((available >= 524288))
}
if ! has_space; then
    echo "Cannot confirm 512 MiB of free space on $parent" >&2
    exit 1
fi

storage_plugins=$(ros2 bag list storage)
if grep -Fxq mcap <<<"$storage_plugins"; then
    storage=mcap
elif grep -Fxq sqlite3 <<<"$storage_plugins"; then
    storage=sqlite3
else
    echo "rosbag2 requires an installed MCAP or sqlite3 storage plugin" >&2
    exit 1
fi
options=(--storage "$storage" --output "$output" --max-bag-size 256000000 --include-hidden-topics)
compressors=$(ros2 bag list compressor)
if grep -Fxq zstd <<<"$compressors"; then
    options+=(--compression-mode file --compression-format zstd --compression-threads 1)
fi
topics=(
    /Odometry /odom /wheel/odom /tf /tf_static /livox/imu_192_168_1_182
    /cmd_vel /cmd_vel_nav /cmd_vel_nav_smoothed /cmd_vel_nav_monitored /cmd_vel_nav_ready
    /scan /icp_probe/pose /icp_probe/ready /sota_slam/localization_status /initialpose
    /referee/state /sentry/health /sentry/control_flags
    /emergency_stop /navigation_manual_override /navigate_to_pose/_action/status
    /rosout /plan
    /perception/dynamic_obstacles /decision/state /decision/spin_profile /decision/threat_bearing
)
if [[ $raw == true ]]; then
    topics+=(/livox/lidar /livox/lidar_192_168_1_182 /livox/lidar_192_168_1_3 /lidar/custom_fused)
fi

# Give the CLI its own process group. The wrapper forwards terminal and service
# stop signals as SIGINT so rosbag2 can flush indexes, compression and metadata.
recorder=
stopping=false
stop_recorder() {
    stopping=true
    if [[ -n $recorder ]]; then kill -INT "$recorder" 2>/dev/null || true; fi
}
trap stop_recorder INT TERM HUP
setsid env --default-signal=INT ros2 bag record "${options[@]}" "${topics[@]}" </dev/null &
recorder=$!
if [[ $stopping == true ]]; then stop_recorder; fi
disk_status=0
while [[ $stopping == false ]] && kill -0 "$recorder" 2>/dev/null; do
    sleep 1 || true
    if ! has_space; then
        echo "Free-space reserve reached or unreadable. Closing $output" >&2
        disk_status=1
        stop_recorder
    fi
done
record_status=0
while true; do
    wait "$recorder" && break
    record_status=$?
    if ! kill -0 "$recorder" 2>/dev/null; then break; fi
    record_status=0
done
if ((disk_status)); then exit "$disk_status"; fi
exit "$record_status"
