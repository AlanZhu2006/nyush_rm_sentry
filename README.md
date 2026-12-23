# NYUSH RoboMaster Sentry (`nyush_rm_sentry`)

Full-stack embedded firmware, autonomous navigation, vision bridge, and Foxglove operator console for the **NYU Shanghai Robotics Club** omnidirectional 4-wheel swerve sentry robot.

- **MCU**: STM32H723VGH6 (OmniCtrl Pro 2, FreeRTOS @ 1 kHz, 3× Classic FDCAN @ 1 Mbps)
- **Onboard Compute**: Intel NUC 13 (Ubuntu 22.04, ROS 2 Humble, CycloneDDS loopback)
- **Sensors**: Dual Livox MID-360 LiDARs, Hikrobot USB3 Vision camera (`MV-CA013-A0UC`), BMI088 INS, RMUC Referee (USART6)
- **Operator Console**: Foxglove extension `nyushrobotics.sentry-operator` **v0.3.4** (`ws://127.0.0.1:8766`)
- **Base Firmware Framework**: Adapted from [HNUYueLuRM/basic_framework](https://github.com/HNUYueLuRM/basic_framework)

---

## System Architecture

```text
+-----------------------------------------------------------------------------------+
|                        Intel NUC 13 (Ubuntu 22.04 / ROS 2 Humble)                 |
|                                                                                   |
|  Dual MID-360 (UDP)  --> FAST-LIO2 + Patchwork++ + Kalman MOT (mid360_nav_bringup)|
|                      --> BBS+VGICP Relocalizer & Map-Free SLAM (sentry_sota_slam) |
|                      --> 50 Hz OmniMPC + Swept-SAT CBF-QP (sentry_control)        |
|                      --> RMUC Tactical Behavior Tree (sentry_decision)            |
|                                                                                   |
|  Foxglove Operator (ws://127.0.0.1:8766) <--> ws_filter + foxglove_bridge         |
|    - Direct in-process teleop, 1.5 rad/s spin, 1k-9k RPM / 1-30 Hz feed sliders   |
|    - Hikrobot USB3 Vision Camera (MVS / Aravis dual backend, hik_camera_node.py)  |
|                                                                                   |
|  SP Vision Client <---> Shared PTY <---> sentry_nav2_bridge.py (50 Hz / E-Stop)   |
+-----------------------------------------+-----------------------------------------+
                                          | USB CDC (/dev/sentry-controller, 200 Hz)
                                          v
+-----------------------------------------------------------------------------------+
|                      STM32H723VG Mainboard (FreeRTOS 1 kHz)                       |
|                                                                                   |
|  - Swerve IK/FK + Power Allocation + BMI088 INS Yaw + Referee 0x84 Telemetry      |
|  - 12-Motor Live-Tuned PID v2 + Core controller.c Deadband/dt Hardening           |
|  - Guarded SP Vision Auto-Aim (C1 Damped Yaw Tracker + Direct DaMiao Pitch)       |
|  - 1 kHz Closed-Loop Feed (Interlock, Multi-Level Anti-Jam, Barrel Heat Governor) |
|  - Fail-Fast FDCAN Bus-Off / Error-Passive Recovery (bsp_can.c)                   |
+--------+--------------------------------+--------------------------------+--------+
         | FDCAN1 (1 Mbps)                | FDCAN2 (1 Mbps)                | FDCAN3 (1 Mbps)
         v                                v                                v
   LF Steer GM6020 (ID1)            RF Steer GM6020 (ID2)            Head Yaw GM6020 (ID4, 0x208)
   LF Drive M3508  (ID1)            RF Drive M3508  (ID2)            Pitch DaMiao    (ID7, MST 0)
   LB Steer GM6020 (ID4)            RB Steer GM6020 (ID3)            Indexer M2006   (ID6, 0x206)
   LB Drive M3508  (ID4)            RB Drive M3508  (ID3)            Roller L M3508  (ID1, 0x201)
                                                                     Roller R M3508  (ID3, 0x203)
```

---

## Hardware & Calibrated Configuration (`robot_sentry_swerve.h`)

| Subsystem | Bus & Motor IDs | Controller & Verified Hardware Settings |
|---|---|---|
| **Chassis Drive (×4)** | CAN1 ID1/4 (`LF`/`LB`), CAN2 ID2/3 (`RF`/`RB`) — M3508 / C620 | Direct `SPEED_LOOP` PI to C620 FOC (`Kp=2.2, Ki=16.0, IntLim=7000, DB=18 deg/s, Max=12000`); eliminates 60.6% nested current-loop attenuation & 42 Hz resonance (4-wheel tracking spread `1.8–3.2%`). |
| **Chassis Steer (×4)** | CAN1 ID1/4 (`LF`/`LB`), CAN2 ID2/3 (`RF`/`RB`) — GM6020 | Cascade `ANGLE` (`Kp=22, DB=0.20°`) → `SPEED` PI (`Kp=45, Ki=120, IntLim=4500, LPF=8 ms, Max=8500/13000`); cruise RMS `0.05–0.19°`, zero hold buzz. |
| **Head Yaw** | CAN3 ID4 (`0x208`) — GM6020 | Cascade `ANGLE` (`Kp=24, DB=0.03°`) → `SPEED` PI (`Kp=58, Ki=260, IntLim=6000, LPF=6 ms, FF=1.0, Max=16000`) + C1 damped SP vision tracker (`2800 mrad/s`, `35/52 rad/s²`). Hard limits: **Left `6351` / Right `98` ECD** (wrapped across 0, span **`85.21°`**, `16 ECD` inward guards). |
| **Head Pitch** | CAN3 ID7 (`MST 0`) — DaMiao | Speed mode with outer position loop + post-clamp velocity feedforward (`Kp=14.0, VEL_FF=0.85, Max=2.2 rad/s`) + direct SP vision tracking (`SentryPitchUpdateVision`). Hard limits: **Upper `-0.980 rad` / Lower `-0.224 rad`** (span **`43.3°`**, soft stops **`[-0.930, -0.274] rad`**). |
| **Feed & Rollers (×3)** | CAN3 ID6 M2006 (Indexer), ID1/3 M3508 (Rollers L/R) | 1 kHz closed-loop controller: Rollers **`1000–9000 RPM`** (`MaxOut=15000`, `Kp=5, Ki=25`, `40 RPM/LSB` telemetry up to `10,200 RPM`), Indexer **`1–30 Hz`** (`6–180` output RPM, `MaxOut=8000`, 10 pieces/rev), roller-ready interlock, L1/L2/L3 anti-jam recovery, local barrel heat governor. |
| **USB & Peripherals** | `/dev/sentry-controller` (`0483:00ca`), Hikrobot (`2bdf:*`), SEGGER J-Link (`1366:*`) | Udev rules in [`ros2_ws/system/70-nyush-sentry.rules`](ros2_ws/system/70-nyush-sentry.rules). 200 Hz USB telemetry (`0x81` chassis, `0x82` head yaw, `0x83` 12-motor & CAN health, `0x84` referee, SP vision frames) + 50 Hz command path (`0x01` chassis, `0x02` head, `0x03` feed, SP vision) with all-axis E-Stop dominance. |

---

## Quick Start (`just` Recipes)

All firmware, ROS 2, Foxglove, calibration, simulation, and diagnostic tasks are exposed through [`justfile`](justfile).

### 1. Firmware Build, Flash & RTT Telemetry

```bash
# Pin local target robot (creates .robot_type with `sentry_swerve`)
echo sentry_swerve > .robot_type

# Build & flash STM32H723 firmware (auto-detects pyOCD / J-Link / DFU)
just build sentry_swerve
just flash jlink                 # or: just flash / just flash pyocd / just flash dfu

# Real-time 100 Hz SEGGER RTT telemetry & WebSocket dashboard (port 8765)
just logger                      # web viewer + logger_*.txt export
just logger-cli --mode split     # terminal dashboard
```

### 2. Foxglove Operator Console (`v0.3.4`)

```bash
# Foreground launch (ws://127.0.0.1:8766), or install ros2_ws/foxglove/nyush-foxglove.service
just foxglove
```

- Install extension [`ros2_ws/foxglove/panel/nyushrobotics.sentry-operator-0.3.4.foxe`](ros2_ws/foxglove/panel/) and import [`ros2_ws/foxglove/nyush-sentry-console.foxglove-layout.json`](ros2_ws/foxglove/nyush-sentry-console.foxglove-layout.json).
- Provides 3D Nav view, **NYUSH Hikrobot Camera** live preview (`Cam` toggle releases USB3 when stopped so `nyush-rm-vision` can claim it), direct teleop (`W A S D`, `Q/E` `1.5 rad/s` spin, `J/L` yaw, `I/K` pitch), continuous **Roller RPM (`1k–9k`)** & **Fire Rate (`1–30 Hz`)** sliders + `R/F/G/V` shortcuts, hardware health drawer, and one-click `Stop`/`Resume`.
- See [`ros2_ws/foxglove/README.md`](ros2_ws/foxglove/README.md) for SSH tunnel and systemd setup.

### 3. Autonomous Navigation, Mapping & Simulation (NUC)

```bash
# One-time NUC ROS 2 workspace bootstrap & sequential build (16 GB RAM safe)
just ros-setup
just livox-sdk 4
just ros-build-all 4

# Sensors, calibration & mapping
just sensors                     # dual MID-360 stationary preview
just calibrate-static            # Stage-1 IMU gravity + floor + 6-DoF GICP calibration
just map arena                   # FAST-LIO2 mapping
just map-save arena              # save PCD + PGM + YAML

# Autonomous navigation & competition
just nav arena                   # SOTA stack: Dual MID-360 FAST-LIO2 + BBS+VGICP + 50 Hz OmniMPC + MOT
just nav-mapfree                 # Map-free simultaneous mapping & navigation (no prior map)
just comp arena                  # Full RMUC competition stack (+ tactical BT decision node)
just nav-legacy arena            # Legacy fallback (icp_probe + 20 Hz MPPI)
just blackbox                    # Record bounded zstd competition bag

# 3D BVH Digital-Twin Simulation (no hardware required)
just sim-rmuc                    # Prior-map BBS+VGICP closed-loop RMUC arena sim
just sim-rmuc-mapfree            # Map-free closed-loop sim
```

---

## Verification & Diagnostics Suite

Host-side unit tests, C physics digital twins, and localhost ROS checks run without touching physical hardware:

| Check | Command | What It Verifies |
|---|---|---|
| **Feed Controller (20 tests)** | `python3 scripts/diagnostics/check_feed_control.py` | 1 kHz physics twin (normal & reverse polarity), L1/L2/L3 anti-jam, roller interlock, STEP lead cap, heat governor, 112-byte J-Link ABI, negative builds. |
| **Feed Bridge & Operator (7 tests)** | `python3 scripts/diagnostics/check_feed_bridge.py` | All-axis E-Stop in-flight abort, strict feed JSON validation, `9000 RPM` / `180 RPM` wire packing, `0x83` `40 RPM/LSB` & inhibit-bit decoding. |
| **Pitch Controller (16 tests)** | `python3 scripts/diagnostics/check_pitch_control.py` | DaMiao arming, soft-limit clamping, outward-speed guard, rate cap, `OUT_OF_RANGE` & `LOST` fault latching. |
| **Head Yaw & Teleop (72 tests)** | `just head-yaw-check` | Wrapped encoder limits, S-curve profile braking, flash verification, browser/operator shared state & `1.5 rad/s` spin. |
| **SP Vision Protocol (5 suites)** | `just vision-protocol-check` | SP CRC/fragmentation, C1 damped yaw adapter & soft-edge clamp, multi-turn IMU quaternion phase. |
| **Swerve Kinematics & Power (3408 checks)** | `cc -O2 -Iapplication/sentry -Iapplication/robot_configs -Imodules scripts/diagnostics/test_swerve_kinematics_power.c application/sentry/sentry_swerve_kinematics.c application/sentry/sentry_vision.c -lm -o /tmp/t && /tmp/t` | Swerve IK/FK, cosine cutoff, world-frame phase lead, quadratic power allocation, brake settle & gyro watchdog. |
| **ROS/USB Offline Loopback** | `just offline-check` | Full PTY bridge + `wasd_web_teleop` + `fastlio_odom_adapter` on isolated localhost DDS domain 181. |
| **Deployment Hygiene** | `just deployment-check` | Shell syntax, Python AST, VSCode JSON validity, `git diff --check`. |

Hardware-only read-only probes (non-halting J-Link): `scripts/diagnostics/axis_limit_probe.py` (Yaw/Pitch hard-stop calibration), `scripts/diagnostics/feed_board_test.py` (bench feed control).

---

## Repository Structure

```text
nyush_rm_sentry/
├── application/
│   ├── robot_configs/           # Per-robot configs (active sentry: robot_sentry_swerve.h)
│   ├── sentry/                  # Swerve nav2 controller, kinematics/power, feed, pitch, SP vision
│   ├── chassis/ gimbal/ feed/   # Shared infantry/hero/legacy robot modules
│   └── dashboard/               # 100 Hz SEGGER RTT Channel 1 telemetry publisher
├── bsp/                         # STM32H7 HAL wrappers (fail-fast bsp_can.c, bsp_usb.c, DWT, RTT)
├── modules/                     # DJI/DaMiao/LK motor drivers, hardened controller.c, BMI088 INS, referee
├── ros2_ws/
│   ├── foxglove/                # Operator supervisor, ws_filter, Hikrobot camera node, v0.3.4 panel
│   ├── src/
│   │   ├── mid360_nav_bringup/  # Launches, USB bridge, vision transport, Patchwork++, MOT, maps
│   │   ├── sentry_sota_slam/    # BBS+VGICP relocalizer & map-free online traversability
│   │   ├── sentry_control/      # 50 Hz OmniMpcController Nav2 plugin + OBB Swept-SAT CBF-QP
│   │   ├── sentry_decision/     # RMUC tactical Behavior Tree & safety tree
│   │   ├── rmuc_sim/            # 3D BVH digital-twin simulation harness
│   │   └── icp_probe/           # Legacy full-map ICP/GICP probe & pcd_to_pgm
│   └── system/                  # NUC installer, udev rules, CycloneDDS config, offline/runtime checks
├── scripts/
│   ├── dashboard/               # RTT WebSocket/CLI dashboard & monitor log export
│   └── diagnostics/             # Host verification suites & non-halting J-Link hardware probes
├── docs/                        # Setup, flashing, CAN protocol, RTT, basic_framework manuals
├── justfile                     # Unified build, flash, Foxglove, nav, sim, and test recipes
└── Makefile                     # ARM GNU Toolchain STM32H723 build system
```

---

## Documentation

- **[NUC 13 Deployment Guide](ros2_ws/NUC13_DEPLOYMENT.md)** & **[ROS 2 Stack Guide](ros2_ws/README.md)** — Full host setup, calibration, mapping, and navigation reproduction
- **[Foxglove Operator Console](ros2_ws/foxglove/README.md)** — WebSocket gateway, systemd unit, Hikrobot camera, and panel development
- **[Sentry Nav2 Firmware Notes](application/sentry/SENTRY_STEER_NAV2.md)** — Protocol frames, limit guards, and swerve module conventions
- **[Setup Guide](docs/setup-guide.md)** & **[Flashing Guide](docs/flashing-guide.md)** — Cross-platform ARM toolchain, pyOCD, J-Link, and DFU
- **[CAN Communication](docs/can.md)** & **[RTT Dashboard](docs/rtt-dashboard.md)** — Motor bus protocol and 100 Hz telemetry tuning workflow
- **[Basic Framework Docs](docs/basic_framework/README.md)** — Upstream HNUYueLuRM 3-layer architecture and Ozone debugging guide (Chinese)

---

## Credits & License

- **NYUSH Robotics Club** — Sentry swerve firmware, CAN3 feed & vision integration, SOTA navigation stack, and Foxglove operator console.
- **Hunan University YueLu RoboMaster Team (2022–2023)** — Original [basic_framework](https://github.com/HNUYueLuRM/basic_framework).
- License: MIT
