# Foxglove robot operator

The NUC runs `foxglove_bridge` directly on loopback port `8766` alongside `sentry_operator.py` (workflow supervisor + direct low-latency teleop). The **NYUSH Sentry Console** (`0.3.0`) extension is a zero-scroll operator sidebar designed to sit beside Foxglove's native **3D** panel — subscribing to zero point-cloud or TF streams inside the extension while letting native WebGL render all LiDAR, costmap, plan, and goal markers.

## Install on the NUC

Set up the [ROS 2 Humble robot workspace](../README.md). The NUC needs Bash, Just, `python3-venv`, and `ros-humble-foxglove-bridge` (v3.x with `client_topic_whitelist`, or set `FOXGLOVE_BRIDGE_PREFIX`).

For optional RTT WebSocket telemetry forwarding in `logger_feed.py`, install `websockets` into `.venv`. From the checkout, run `just foxglove` for a foreground session, or use the user systemd unit:

```bash
install -Dm644 ros2_ws/foxglove/nyush-foxglove.service \
  "$HOME/.config/systemd/user/nyush-foxglove.service"
systemctl --user daemon-reload
systemctl --user enable --now nyush-foxglove.service
systemctl --user status nyush-foxglove.service
```

Ensure CycloneDDS uses `ros2_ws/system/cyclonedds.xml` (`AllowMulticast=false`, `MaxAutoParticipantIndex=64`, loopback peer `127.0.0.1`) so high-rate LiDAR DDS traffic stays on loopback.

## Connect

1. Install `ros2_ws/foxglove/panel/nyushrobotics.sentry-operator-0.3.0.foxe` in Foxglove Desktop / Web.
2. Import `ros2_ws/foxglove/nyush-sentry-console.foxglove-layout.json` (65% native 3D panel pre-wired to `/sentry/operator/goal`, `/sentry/operator/initialpose`, and `/sentry/operator/staged_goal` + 35% **NYUSH Sentry Console**).
3. Open the SSH loopback tunnel (`ssh -N -L 127.0.0.1:8766:127.0.0.1:8766 <nuc-alias>`) and connect Foxglove WebSocket to `ws://127.0.0.1:8766`.

## Architecture & latency optimizations (v0.3.0)

- **Zero-compression, 4 MiB write-buffer WebSocket gateway (`ws_filter.py` + `foxglove_bridge` on `18766`)**: Live testing showed `ros-humble-foxglove-bridge 3.6.3` does not enforce `client_topic_whitelist` on local WebSocket `clientAdvertise`, so `ws_filter.py` remains the hard 4-topic write boundary (`command`, `drive`, `goal`, `initialpose`) in front of a read-only `foxglove_bridge` (`capabilities: [connectionGraph]`), while eliminating the `permessage-deflate` CPU stall (`compression=None`, `write_limit=4 MiB`, `TCP_NODELAY`, `max_queue=32` -> **0.48 ms** overhead per 625 KB PointCloud2 frame vs **14.54 ms** before). `foxglove_bridge` is tuned with `use_compression: false`, `send_buffer_limit: 4000000`, `message_backlog_size: 32`, `best_effort_qos_topic_whitelist`, and `sysinfo: false`.
- **Direct in-process teleop**: `sentry_operator.py` publishes `/cmd_vel_teleop`, `/sentry/gimbal_manual`, and `/navigation_manual_override` (`TRANSIENT_LOCAL`) directly on incoming `/sentry/operator/drive` events (preserving exact `wasd_web_teleop.py` kinematics, head-yaw limit checks, `350 ms` deadman watchdog, and 4-frame zero bursts). Acquiring manual control during navigation or mapping is instant (<15 ms, zero subprocess); standalone idle drive launches only `teleop_base.launch.py`.
- **Zero-deserialization LiDAR watchdog**: Subscribes to `/lidar/points_fused` with `raw=True` and reads only the 8-byte CDR `header.stamp`.
- **Persistent 3D staged goal marker**: Publishes a `TRANSIENT_LOCAL` `visualization_msgs/msg/Marker` arrow on `/sentry/operator/staged_goal` (violet when staged, emerald when active, deleted on clear/completion).
- **Zero-scroll Console Mode**: Custom panel subscribes only to lightweight JSON/telemetry topics (<5 KB/s), combines dark/light semantic tokens with clickable hardware health chips + inline diagnostics drawer, pitch travel gauge, plain-language `goal_reason`, and one-click `Stop` / `Resume`.

## Rebuild the panel & offline demo

```bash
cd ros2_ws/foxglove/panel
npm ci
npm run check
npm run package
python3 scripts/build-demo.py
```
