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

if [ ! -r "$ros_setup" ] || [ ! -r "$workspace_root/install/setup.bash" ]; then
  echo "Error: ROS 2 or workspace setup is missing. See ros2_ws/README.md." >&2
  exit 2
fi
source_relaxed "$ros_setup"
source_relaxed "$workspace_root/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

map_name="${FASTLIO_MAP_NAME:-fastlio_map}"
if [ "$#" -gt 0 ] && [[ "$1" != -* ]]; then
  map_name="$1"
  shift
fi
if [[ ! "$map_name" =~ ^[A-Za-z0-9._-]+$ ]]; then
  echo "Error: invalid map name: $map_name" >&2
  exit 1
fi

mkdir -p "$maps_dir"
maps_dir="$(realpath -- "$maps_dir")"
map_base="$maps_dir/$map_name"
pcd_path="$map_base.pcd"
pcd2pgm_params="$workspace_root/src/mid360_nav_bringup/config/pcd2pgm.yaml"

if [ "$#" -ne 0 ]; then
  echo "Error: unexpected arguments: $*" >&2
  echo "pcd2pgm parameters are configured in $pcd2pgm_params" >&2
  exit 2
fi

converter_mode="${MAP_SAVE_CONVERTER:-traversability}"
pcd_to_pgm_bin=""
if icp_probe_prefix="$(ros2 pkg prefix icp_probe 2>/dev/null)" &&
   [ -x "$icp_probe_prefix/lib/icp_probe/pcd_to_pgm" ]; then
  pcd_to_pgm_bin="$icp_probe_prefix/lib/icp_probe/pcd_to_pgm"
fi

pcd2pgm_node=""
if [[ "$converter_mode" == "legacy" || -z "$pcd_to_pgm_bin" ]]; then
  if ! pcd2pgm_prefix="$(ros2 pkg prefix pcd2pgm 2>/dev/null)"; then
    echo "Error: neither icp_probe/pcd_to_pgm nor upstream pcd2pgm is installed in $workspace_root/install." >&2
    exit 1
  fi
  pcd2pgm_node="$pcd2pgm_prefix/lib/pcd2pgm/pcd2pgm_node"
  if [ ! -x "$pcd2pgm_node" ]; then
    echo "Error: installed PCD converter executable is missing: $pcd2pgm_node" >&2
    exit 1
  fi
  if [ ! -r "$pcd2pgm_params" ]; then
    echo "Error: pcd2pgm parameter file is missing: $pcd2pgm_params" >&2
    exit 1
  fi
  converter_mode="legacy"
fi

# Lock the maps directory itself so a concurrent manual or automatic save
# cannot replace a set while another converter is still running.
exec 8<"$maps_dir"
if ! flock -n 8; then
  echo "Error: a map save is already in progress in $maps_dir." >&2
  exit 1
fi

map_files=("$pcd_path" "$map_base.pgm" "$map_base.yaml" "$map_base.lidar-mode")
for file in "${map_files[@]}"; do
  if [ -e "$file" ] && [ ! -f "$file" ] && [ ! -L "$file" ]; then
    echo "Error: map output is not a regular file: $file" >&2
    exit 1
  fi
done
stage_dir="$(mktemp -d -- "$maps_dir/.$map_name.save.XXXXXX")"
backup_dir="$stage_dir/previous"
staged_base="$stage_dir/$map_name"
map_topic="/pcd2pgm_map_save_${BASHPID}"
pcd2pgm_pid=""
backup_complete=0
committed=0

stop_pcd2pgm() {
  local attempt
  if [ -n "$pcd2pgm_pid" ] && kill -0 "$pcd2pgm_pid" 2>/dev/null; then
    kill -TERM "$pcd2pgm_pid" 2>/dev/null || true
    for ((attempt = 0; attempt < 20; attempt++)); do
      kill -0 "$pcd2pgm_pid" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "$pcd2pgm_pid" 2>/dev/null; then
      kill -KILL "$pcd2pgm_pid" 2>/dev/null || true
    fi
    wait "$pcd2pgm_pid" 2>/dev/null || true
  fi
}

cleanup() {
  stop_pcd2pgm
  local file backup restore_failed=0
  if [ "$committed" -eq 0 ]; then
    if [ "$backup_complete" -eq 1 ] && ! rm -f -- "${map_files[@]}"; then
      restore_failed=1
    fi
    for file in "${map_files[@]}"; do
      backup="$backup_dir/${file##*/}"
      if [ -e "$backup" ] || [ -L "$backup" ]; then
        mv -fT -- "$backup" "$file" || restore_failed=1
      fi
    done
  fi
  if [ "$restore_failed" -eq 0 ]; then
    rm -rf -- "$stage_dir"
  else
    echo "Error: map restoration incomplete. Remaining backup files are in $backup_dir." >&2
  fi
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
mkdir -- "$backup_dir"
# Both writers save to their launch-time path. Move the previous set out of
# the way so a missing or failed service write cannot reuse an old PCD.
for file in "${map_files[@]}"; do
  if [ -e "$file" ] || [ -L "$file" ]; then
    mv -- "$file" "$backup_dir/"
  fi
done
backup_complete=1

# Keep discovery, parameter validation and the save request in one short-lived
# ROS node. The helper verifies the producer path before requesting a write.
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if ! map_mode="$(python3 "$script_dir/request_map_save.py" "$pcd_path")" ||
   [ ! -s "$pcd_path" ]; then
  echo "Error: the map producer did not save a new PCD at $pcd_path." >&2
  exit 1
fi

if [[ "$converter_mode" == "traversability" ]]; then
  echo ">>> Converting PCD to 2.5D traversability occupancy grid (pcd_to_pgm --traversability-mode)"
  traversability_args=(
    --input "$pcd_path"
    --output "$staged_base"
    --resolution "${MAP_SAVE_RESOLUTION:-0.05}"
    --traversability-mode
    --dilation-cells "${MAP_SAVE_DILATION_CELLS:-0}"
    --seed-x 0.0
    --seed-y 0.0
  )
  if [[ "${MAP_SAVE_MARK_UNREACHABLE_UNKNOWN:-1}" != "0" ]]; then
    traversability_args+=(--mark-unreachable-unknown)
  fi
  "$pcd_to_pgm_bin" "${traversability_args[@]}"
  if [ ! -s "$staged_base.pgm" ] || [ ! -s "$staged_base.yaml" ]; then
    echo "Error: pcd_to_pgm --traversability-mode did not create both PGM and YAML files." >&2
    exit 1
  fi
else
  echo ">>> Filtering PCD and publishing the occupancy grid with upstream pcd2pgm (legacy mode)"
  "$pcd2pgm_node" --ros-args \
    --params-file "$pcd2pgm_params" \
    -p pcd_file:="$pcd_path" \
    -p map_topic_name:="$map_topic" &
  pcd2pgm_pid=$!

  # Subscribe while the converter is still filtering. Transient-local durability
  # also covers a first grid published before the saver discovers the topic.
  echo ">>> Saving the filtered occupancy grid as Nav2 PGM/YAML"
  ros2 run nav2_map_server map_saver_cli \
    -t "$map_topic" \
    -f "$staged_base" \
    --fmt pgm \
    --mode trinary \
    --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=75.0

  stop_pcd2pgm
  pcd2pgm_pid=""

  if [ ! -s "$staged_base.pgm" ] || [ ! -s "$staged_base.yaml" ]; then
    echo "Error: map_saver_cli did not create both the PGM and YAML files." >&2
    exit 1
  fi

  # pcd2pgm marks one fixed z band, which turns a slightly tilted or thick floor
  # into walls. Re-grid the same PCD with obstacle heights measured from the local
  # floor, on the same origin and size. Keep the pcd2pgm grid if that fails.
  if [[ "${MAP_SAVE_FLOOR_RELATIVE:-1}" != "0" ]]; then
    echo ">>> Re-gridding obstacles relative to the local floor"
    if ! python3 "$script_real_dir/pcd_floor_grid.py" "$pcd_path" "$staged_base" \
         --like "$staged_base.yaml" --report; then
      echo "Warning: floor-relative grid failed; keeping the pcd2pgm grid." >&2
    fi
  fi

  if [[ "${MAP_SAVE_MARK_UNREACHABLE_UNKNOWN:-1}" != "0" ]]; then
    echo ">>> Marking cells unreachable from mapping origin (0, 0) as unknown (205)"
    python3 - "$staged_base.pgm" "$staged_base.yaml" <<'PY'
from collections import deque
import math
import pathlib
import sys
import yaml

pgm_path = pathlib.Path(sys.argv[1])
yaml_path = pathlib.Path(sys.argv[2])
meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8')) or {}
resolution = float(meta.get('resolution', 0.05))
origin = meta.get('origin', [0.0, 0.0, 0.0])
ox, oy = float(origin[0]), float(origin[1])

raw = pgm_path.read_bytes()
idx = 0
tokens = []
while len(tokens) < 4 and idx < len(raw):
    while idx < len(raw) and raw[idx] in b' \t\r\n':
        idx += 1
    if idx < len(raw) and raw[idx:idx + 1] == b'#':
        while idx < len(raw) and raw[idx:idx + 1] != b'\n':
            idx += 1
        continue
    start = idx
    while idx < len(raw) and raw[idx] not in b' \t\r\n#':
        idx += 1
    if idx > start:
        tokens.append(raw[start:idx].decode('ascii'))

if len(tokens) < 4 or tokens[0] != 'P5':
    print('Warning: skipping unreachable-unknown pass (unsupported PGM header).', file=sys.stderr)
    sys.exit(0)
if idx < len(raw) and raw[idx] in b' \t\r\n':
    idx += 1

width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
if maxval != 255 or len(raw) - idx < width * height:
    print('Warning: skipping unreachable-unknown pass (unexpected PGM payload size).', file=sys.stderr)
    sys.exit(0)

header = raw[:idx]
pixels = bytearray(raw[idx:idx + width * height])

seed_gx = int(math.floor((0.0 - ox) / resolution))
seed_gy = int(math.floor((0.0 - oy) / resolution))
seed_px = seed_gx
seed_py = (height - 1) - seed_gy

def is_free(px, py):
    return 0 <= px < width and 0 <= py < height and pixels[py * width + px] >= 250

start_cell = None
if is_free(seed_px, seed_py):
    start_cell = (seed_px, seed_py)
else:
    for radius in range(1, 12):
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if max(abs(dx), abs(dy)) != radius:
                    continue
                if is_free(seed_px + dx, seed_py + dy):
                    start_cell = (seed_px + dx, seed_py + dy)
                    break
            if start_cell is not None:
                break
        if start_cell is not None:
            break

if start_cell is None:
    print('Warning: mapping origin (0, 0) is not near a free cell; leaving PGM unchanged.', file=sys.stderr)
    sys.exit(0)

visited = bytearray(width * height)
queue = deque([start_cell])
visited[start_cell[1] * width + start_cell[0]] = 1
reachable = 0
while queue:
    cx, cy = queue.popleft()
    reachable += 1
    for nx, ny in ((cx - 1, cy), (cx + 1, cy), (cx, cy - 1), (cx, cy + 1)):
        if 0 <= nx < width and 0 <= ny < height:
            pos = ny * width + nx
            if not visited[pos] and pixels[pos] >= 250:
                visited[pos] = 1
                queue.append((nx, ny))

if reachable < 100:
    print(f'Warning: reachable free area around (0, 0) is too small ({reachable} cells); leaving PGM unchanged.', file=sys.stderr)
    sys.exit(0)

converted = 0
for pos in range(width * height):
    if pixels[pos] >= 250 and not visited[pos]:
        pixels[pos] = 205
        converted += 1

pgm_path.write_bytes(header + bytes(pixels))
print(f'    Reachable free cells: {reachable}, exterior/unreachable marked unknown: {converted}')
PY
  fi
fi

printf '%s\n' "$map_mode" > "$staged_base.lidar-mode"
for extension in pgm yaml lidar-mode; do
  mv -T -- "$staged_base.$extension" "$map_base.$extension"
done
committed=1

echo ">>> $map_mode map set is ready"
echo "    $pcd_path"
echo "    $map_base.pgm"
echo "    $map_base.yaml"
echo "    $map_base.lidar-mode"
echo "Navigate with: just nav $map_name"
