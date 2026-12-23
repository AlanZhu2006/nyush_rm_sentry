# NYUSH RoboMaster Sentry (`nyush_rm_sentry`)

Full-stack embedded firmware, autonomous navigation, vision bridge, and Foxglove operator console for the **NYU Shanghai Robotics Club** omnidirectional 4-wheel swerve sentry robot.

- **MCU**: STM32H723VGH6 (OmniCtrl Pro 2, FreeRTOS @ 1 kHz, 3× Classic FDCAN @ 1 Mbps)
- **Onboard Compute**: Intel NUC 13 (Ubuntu 22.04, ROS 2 Humble, CycloneDDS loopback)
- **Sensors**: Dual Livox MID-360 LiDARs, Hikrobot USB3 Vision camera (`MV-CA013-A0UC`), BMI088 INS, RMUC Referee (USART6)
- **Operator Console**: Foxglove extension [NYUSH Sentry Operator](ros2_ws/foxglove/panel/package.json) **v0.3.4** (`ws://127.0.0.1:8766`)
- **Base Firmware Framework**: Adapted from [HNUYueLuRM/basic_framework](https://github.com/HNUYueLuRM/basic_framework)

---

[Quick start](#quick-start) · [Vision bridge](#vision-bridge) · [Mapping and navigation](#mapping-and-navigation) · [Diagnostics](#verification--diagnostics-suite) · [Documentation](#documentation)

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

## Quick start

Run `just` commands from the repository root. Pick the section for the machine you are using.

| Goal | Start here | What you need |
|---|---|---|
| Check the vision protocol | [Offline checks](#offline-checks) | Python 3, a C11 compiler and [just](https://github.com/casey/just) |
| Build the controller | [STM32 firmware](#stm32-firmware) | GNU Make and the Arm GNU `arm-none-eabi` toolchain |
| Run simulation or bring up the robot | [ROS 2 workspace](#ros-2-workspace) | Ubuntu 22.04, ROS 2 Humble and the project dependencies |
| Connect an SP client | [Vision bridge](#vision-bridge) | One running USB bridge and a Linux PTY |
| Use the operator console | [Foxglove](#foxglove) | A configured NUC and Foxglove on the operator machine |

### Offline checks

```bash
git clone https://github.com/AlanZhu2006/nyush_rm_sentry.git
cd nyush_rm_sentry
just vision-protocol-check
just vision-bridge-check     # Linux PTY tests, no ROS installation required
just deployment-check
```

The protocol check compiles host-side C tests and prints five `PASS` lines. The bridge suite uses temporary pseudo-terminals and a simulated serial port. Run it on Linux for the disconnect and backlog tests. On macOS, a nonblocking 5,800-byte write can return only 1,024 bytes, and closing the client can produce different hangup behavior.

### STM32 firmware

Select [`sentry_swerve`](application/robot_configs/robot_sentry_swerve.h) for the four-module STM32H723 robot. The [target selector](application/robot_config_select.h) treats `sentry` as a separate configuration. Without a target or a local `.robot_type`, `just build` selects `infantry`.

```bash
just build sentry_swerve
just artifact-check
```

The output files are `build/nyush_rm_control_h723.{elf,hex,bin}`. The artifact check prints their SHA-256 hashes and looks for `T SentrySteerNav2Init` in the ELF. It requires `sha256sum` and `arm-none-eabi-nm`.

- To pin this checkout, put `sentry_swerve` alone on the first line of `.robot_type`. Check for an existing selection first. An explicit target that conflicts with the file stops the recipe.
- After switching targets, use `just rebuild sentry_swerve` to discard objects compiled with the previous robot's defines. All configurations share `build/`.
- **Hardware only.** Review the [flashing guide](docs/flashing-guide.md) and confirm the board, probe and target before programming. For J-Link the explicit command is `just flash jlink --robot sentry_swerve`. Building and checking the artifact do not flash the board.
- For RTT telemetry on a connected board, use `just logger-cli --mode split` or `just logger` for the [web dashboard](docs/rtt-dashboard.md) on port 8765.

### ROS 2 workspace

Install the [host packages](ros2_ws/README.md#1-host-packages) first. Check the network interface and device permissions against the [NUC deployment notes](ros2_ws/NUC13_DEPLOYMENT.md). The workspace defaults to `~/robot_ws`. To use another location, export an absolute `ROBOT_WS` in every terminal before setup.

```bash
just ros-setup          # Import pinned dependencies and link the project packages
just ros-deps-check     # Resolve any missing packages before building
just livox-sdk 4        # Install Livox-SDK2 under ~/.local
just ros-build-all 4    # Build packages sequentially, four build jobs per package
just offline-check      # Local ROS loopback on domain 181
```

For a hardware-free navigation run, choose `just sim-rmuc` for a prior map or `just sim-rmuc-mapfree` for online mapping. Both use localhost ROS domain 184. The [normal robot environment](ros2_ws/system/ros_env.sh) defaults to domain 42 and loopback CycloneDDS.

### Mapping and navigation

Use one LiDAR workflow at a time. Stop the current foreground process before starting another. Check the sensor IPs and mounting geometry for this robot before recording a map.

1. Run `just sensors` to inspect both stationary MID-360s, then stop it. For static calibration, run `just calibrate-static` and review `/tmp/dual_mid360_static_cal.yaml`. The recipe writes a candidate file.
2. Choose a new map name, for example `just map practice_01`. Press Ctrl-C in that terminal to save and stop. To save a snapshot while mapping continues, run `just map-save practice_01` in a second terminal. Set `FASTLIO_MAP_AUTOSAVE=0` before starting mapping to skip the save on exit.
3. Keep the `.pcd`, `.pgm`, `.yaml` and `.lidar-mode` files together under `$ROBOT_WS/src/mid360_nav_bringup/maps` or the same `MID360_MAPS_DIR` override in both terminals. The tracked [arena and arena_nuc maps](ros2_ws/src/mid360_nav_bringup/maps/README.md) use different coordinates.
4. Start one mode below. For a prior map, check that the live cloud aligns with the map and the displayed pose matches the robot before sending a goal.

| Command | Mode |
|---|---|
| `just nav practice_01` | Prior map with BBS + VGICP relocalization, moving-object tracking and OmniMPC |
| `just nav-mapfree` | Build the local map while navigating, with no saved map required |
| `just nav-legacy practice_01` | Legacy ICP and MPPI configuration |
| `just comp practice_01` | Competition launch with navigation and the tactical behavior tree |

Use `just blackbox` in a separate terminal to record a bounded competition bag.

### Vision bridge

The [ROS bridge](ros2_ws/src/mid360_nav_bringup/scripts/sentry_nav2_bridge.py) owns the controller's USB CDC device. The SP client opens the bridge's pseudo-terminal. **Only one process should open the physical controller.**

1. On the NUC, check `ls -l /dev/sentry-controller` and the [udev rules](ros2_ws/system/70-nyush-sentry.rules) for USB ID `0483:00ca`.
2. If navigation already runs `sentry_nav2_bridge`, reuse that bridge. For a standalone session, run `source ros2_ws/system/ros_env.sh` followed by `just vision-bridge` in Bash. Stop the standalone bridge before starting navigation.
3. In another terminal, check `readlink -f /tmp/nyush-rm-sentry-vision`. Point the SP client at the symlink. The bridge can replace the underlying `/dev/pts/*` device on reconnect. If you override the ROS parameter `vision_pty`, use the same path on the client.
4. Inspect both the status and telemetry streams. A PTY can exist before the MCU link is healthy. Check the feedback-fresh and armed flags, the available axes and the work mode before expecting tracking.

#### Frames and control behavior

| Frame | Direction | Payload highlights |
|---|---|---|
| `SP` · 29 bytes | Client → MCU | Command mode, yaw and pitch with angular rates and accelerations |
| `SP` · 43 bytes | MCU → client | Work mode, quaternion in `wxyz` order, yaw and pitch with rates, piece speed and count |
| `SC` · 12 bytes | MCU → client | Protocol version, capabilities, status flags, last command mode and accepted/rejected counters |

The [wire definitions](application/sentry/sentry_vision_protocol.h) and [Python transport](ros2_ws/src/mid360_nav_bringup/scripts/sentry_vision_transport.py) use little-endian fields with a trailing CRC16. Angles use radians and angular rates use rad/s. The SP convention is positive right for yaw and positive up for pitch. The work mode in telemetry and the command mode have different meanings.

- **Yaw reference.** The [controller](application/sentry/sentry_steer_nav2.c) combines relative head angle with chassis INS yaw measured from the initial heading. It subtracts chassis rotation from the requested world yaw rate. The reference is local to the robot's initialization. If an established INS reference drops out, tracking loses authority. Recovery establishes a new offset and requires a fresh command.
- **Manual takeover.** A nonzero enabled manual head command or lower-spin request clears the cached vision command. Releasing manual control requires a new vision command to resume tracking. On leaving vision control, the active [pitch loop](application/sentry/sentry_pitch_dm.c) anchors its target to the measured angle within the soft limits. Vision cannot clear a CAN ID conflict or registration fault.
- **Timeouts.** The [firmware](application/sentry/sentry_vision.c) limits command age to 200 ms and feedback age to 100 ms. It tolerates up to 10 ms of negative tick skew. The host bridge separately checks status and telemetry freshness within 250 ms. Fresh host traffic alone cannot extend the MCU deadlines.
- **Emergency stop.** The bridge drops unsent commands and invalidates the remaining bytes of a partially written frame once. Repeated aborts cannot reverse that change. The bridge queues a release and stop commands. This behavior only affects bytes still under host control.

### Foxglove

On the NUC, install `ros-humble-foxglove-bridge` and ensure the gateway Python environment has `websockets>=15`. Run `just foxglove` in the foreground or use the [user service](ros2_ws/foxglove/README.md#install-on-the-nuc). Use one instance.

The extension package is generated locally and ignored by Git. If you need a package, run these commands with Node.js and npm on the development machine.

```bash
cd ros2_ws/foxglove/panel
npm ci
npm run check
npm run package
cd ../../..
```

Install the generated `.foxe` in Foxglove, import the [console layout](ros2_ws/foxglove/nyush-sentry-console.foxglove-layout.json) and connect to `ws://127.0.0.1:8766`. For a remote workstation, set up the [loopback tunnel](ros2_ws/foxglove/README.md#connect) first.

The console provides navigation, mapping, hardware health, manual control and Stop/Resume. Stop the Hikrobot camera preview before starting another vision process that needs the same USB3 camera. See the [operator guide](ros2_ws/foxglove/README.md) for controls and camera settings.

---


## Verification & Diagnostics Suite

The following software checks do not require a physical controller. The ROS checks require the configured Humble environment.

| Check | Command | What It Verifies |
|---|---|---|
| **Feed Controller (20 tests)** | `python3 scripts/diagnostics/check_feed_control.py` | 1 kHz physics twin (normal & reverse polarity), L1/L2/L3 anti-jam, roller interlock, STEP lead cap, heat governor, 112-byte J-Link ABI, negative builds. |
| **Feed Bridge & Operator (7 tests)** | `python3 scripts/diagnostics/check_feed_bridge.py` | All-axis E-Stop in-flight abort, strict feed JSON validation, `9000 RPM` / `180 RPM` wire packing, `0x83` `40 RPM/LSB` & inhibit-bit decoding. |
| **Pitch Controller (16 tests)** | `python3 scripts/diagnostics/check_pitch_control.py` | DaMiao arming, soft-limit clamping, outward-speed guard, rate cap, `OUT_OF_RANGE` & `LOST` fault latching. |
| **Head Yaw & Teleop (72 tests)** | `just head-yaw-check` | Wrapped encoder limits, S-curve profile braking, flash verification, browser/operator shared state & `1.5 rad/s` spin. |
| **Vision USB and PTY** | `just vision-bridge-check` | Linux PTY disconnects, backlog flushing, mixed-frame parsing, stale commands and feedback recovery. |
| **SP Vision Protocol (5 suites)** | `just vision-protocol-check` | CRC and fragmentation, tick skew, manual revocation, chassis counter-rotation, yaw limits and quaternion phase. |
| **Swerve Kinematics & Power (3408 checks)** | `cc -O2 -Iapplication/sentry -Iapplication/robot_configs -Imodules scripts/diagnostics/test_swerve_kinematics_power.c application/sentry/sentry_swerve_kinematics.c application/sentry/sentry_vision.c -lm -o /tmp/t && /tmp/t` | Swerve IK/FK, cosine cutoff, world-frame phase lead, quadratic power allocation, brake settle & gyro watchdog. |
| **ROS/USB Offline Loopback** | `just offline-check` | Full PTY bridge + `wasd_web_teleop` + `fastlio_odom_adapter` on isolated localhost DDS domain 181. |
| **Deployment Hygiene** | `just deployment-check` | Shell syntax, Python AST, VSCode JSON validity, `git diff --check`. |

**Hardware diagnostics can change controller state.** [feed_board_test.py](scripts/diagnostics/feed_board_test.py) provides a read-only `status` snapshot, but its motor test modes write commands to the board. [axis_limit_probe.py](scripts/diagnostics/axis_limit_probe.py) can transmit CAN register queries or disable frames. Keep both tools out of offline test runs.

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
