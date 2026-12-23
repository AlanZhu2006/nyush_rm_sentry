# Foxglove Robot Operator (`v0.3.4`)

The NUC runs `foxglove_bridge` directly on loopback port `8766` alongside `sentry_operator.py` (workflow supervisor + direct low-latency teleop) and `hik_camera_node.py` (on-demand Hikrobot USB3 Vision preview).

The **NYUSH Sentry Operator** (`0.3.4`) extension provides two docked panels:
1. **NYUSH Sentry Console** — Zero-scroll operator sidebar sitting beside Foxglove's native **3D** panel (subscribes to zero PointCloud2/TF streams inside the extension). Features mission launch (`Navigation` / `Mapping` / `LiDAR preview`), direct low-latency teleop (`W A S D`, `Q/E` `1.5 rad/s` spin, `J/L` yaw with active lease hold, `I/K` pitch), continuous **Friction Roller RPM (`1000–9000 RPM`)** and **Fire Rate (`1–30 Hz`)** sliders + quick presets (`R/F/G/V` shortcuts), clickable hardware health drawer, pitch gauge, RTT logger workspace, and one-click `Stop`/`Resume`.
2. **NYUSH Hikrobot Camera** — Live JPEG preview of the Hikrobot USB3 Vision camera (`2bdf:0001`) with `Low 480p / Smooth 640p / HD 1280p` profiles, `Auto / Armor 3ms / Manual` exposure & gain controls, aiming reticle, PNG snapshot export, and automatic USB ownership release when stopped so `nyush-rm-vision` can claim the camera cleanly.

## Install on the NUC

Set up the [ROS 2 Humble robot workspace](../README.md) and install udev rules (`ros2_ws/system/70-nyush-sentry.rules`, covering STM32 CDC, DFU, J-Link, and Hikrobot `2bdf` USB3 Vision) plus Aravis (`libaravis-0.8-0 gir1.2-aravis-0.8`) or `/opt/MVS` for the Hikrobot camera.

From the checkout, run `just foxglove` for a foreground session, or install the user systemd unit:

```bash
install -Dm644 ros2_ws/foxglove/nyush-foxglove.service \
  "$HOME/.config/systemd/user/nyush-foxglove.service"
systemctl --user daemon-reload
systemctl --user enable --now nyush-foxglove.service
systemctl --user status nyush-foxglove.service
```

Ensure CycloneDDS uses `ros2_ws/system/cyclonedds.xml` (`AllowMulticast=false`, `MaxAutoParticipantIndex=64`, loopback peer `127.0.0.1`) so high-rate LiDAR DDS traffic stays on loopback.

## Connect

1. Install `ros2_ws/foxglove/panel/nyushrobotics.sentry-operator-0.3.4.foxe` (also copied to `~/.local/share/sentry-foxglove/`) in Foxglove Desktop / Web.
2. Import `ros2_ws/foxglove/nyush-sentry-console.foxglove-layout.json` (3D Nav + Hikrobot Camera + NYUSH Sentry Console pre-wired to `/sentry/operator/goal`, `/sentry/operator/initialpose`, and `/sentry/operator/staged_goal`).
3. Open the SSH loopback tunnel (`ssh -N -L 127.0.0.1:8766:127.0.0.1:8766 <nuc-alias>`) and connect Foxglove WebSocket to `ws://127.0.0.1:8766`.

## Architecture & Safety Highlights

- **Zero-compression, 4 MiB write-buffer WebSocket gateway (`ws_filter.py` + `foxglove_bridge` on `18766`)**: Enforces a hard write whitelist (`command`, `drive`, `goal`, `initialpose`) in front of a read-only `foxglove_bridge`, eliminating `permessage-deflate` CPU stalls (**0.48 ms** vs **14.54 ms** per 625 KB PointCloud2 frame).
- **Direct in-process teleop & feed control**: `sentry_operator.py` publishes `/cmd_vel_teleop`, `/sentry/gimbal_manual`, `/sentry/feed_command`, and `/navigation_manual_override` (`TRANSIENT_LOCAL`) directly on incoming `/sentry/operator/drive` events with a `350 ms` deadman watchdog, 4-frame zero stop bursts, active Head Yaw hold during lease, and strict finite/range validation (`1000–9000 RPM` rollers, `6–180 RPM` = `1–30 Hz` indexer).
- **Zero-deserialization LiDAR watchdog**: Subscribes to `/lidar/points_fused` with `raw=True` and reads only the 8-byte CDR `header.stamp`.
- **Dual-backend Hikrobot USB3 camera (`hik_camera_node.py`)**: Automatically selects MVS SDK or Aravis 0.8 (`BayerGB8` → calibrated BGR JPEG), releases USB cleanly when stopped, and refuses to contend with `nyush-rm-vision`.

## Rebuild the Panel & Offline Demo

```bash
cd ros2_ws/foxglove/panel
npm ci
npm run check
npm run package
python3 scripts/build-demo.py
```
