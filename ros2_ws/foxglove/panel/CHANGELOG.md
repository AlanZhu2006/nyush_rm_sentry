# Changelog

## 0.1.21

- Failed goals explain themselves. The goal box turns red, and a plain-language
  reason from the operator's `goal_reason` appears under Execute/Cancel, e.g.
  no path on the map, or the robot is stuck. When a motor is offline, that
  reason is added too. A note under the buttons says why Execute is unavailable.
- Hardware health chips in the header: Chassis, Pitch, Feed and CAN, built from
  `/sentry/health` (MCU frame 0x83 via the bridge). A red chip names the
  problem. Clicking any chip opens a diagnostics drawer with each chassis
  motor, the pitch state and fault, the feed motors, the CAN error counters and
  the USB reconnect count and cause.
- The Goal section now sits above the Map section, so Execute stays visible
  when the WASD dock is open.
- WASD dock: a pitch travel bar (position and target between the stops), a
  one-line key legend, and the summary reads "Chassis disabled" when a motor
  is offline.

## 0.1.20

- Keyboard control works anywhere in the panel once it has focus (click the
  panel), not only on the Keyboard control button. Text fields keep their keys.
- Space is no longer required: holding a key is the dead-man. Releasing it,
  leaving the panel or losing window focus stops.
- Hold J/L to turn the head (small yaw) while the chassis keys are released.
  The Camera pan buttons now appear: the operator reports
  `camera_pan_supported` and relays `camera_pan` to the teleop J/L keys.

## 0.1.19

- Add head pitch control in the manual dock: hold I/K (with Space) or the pitch
  buttons. The MCU enforces the calibrated pitch limits and holds the angle on
  release. Shown only when the operator reports `head_pitch_supported`.
- Follow the firmware rename: subscribe to `/sentry/head_yaw_*` (was
  `/sentry/aim_yaw_*`) and call the diagnostics Head Yaw.
- Restore the 0.1.4-0.1.18 panel source, recovered from the 0.1.18 bundle's
  source map, to the repository.

## 0.1.18

- Wait for goal staging and cancellation acknowledgements before enabling Execute goal. Match the acknowledged target with the updated NUC operator.
- Require a fresh operator heartbeat after reconnecting and clear previous localization and dynamic TF during navigation session changes.
- Reset Logger entries and telemetry on playback seeks.

## 0.1.17

- Add a top-right software chassis stop with backend capability and stop feedback.
- Prevent overlapping session commands and retain the active task controls.
- Release pending WASD leases when switching workspaces and update LiDAR status on topic loss.

## 0.1.16

- Show the 2D navigation map and pose tools alongside an independently rendered raw LiDAR view.
- Distinguish LiDAR handoff, localization, Nav2 startup, and missing chassis feedback.

## 0.1.15

- Keep live scans in the navigation or mapping frame and hold the last aligned scans while matching transforms arrive.
- Save the selected cloud source, color, view, and scan overlay in the Foxglove layout.

## 0.1.14

- Show the localized robot position and heading in the navigation map, with a separate marker for the goal.

## 0.1.13

- Keep the selected LiDAR view stable when point-cloud topics are added or withdrawn.

## 0.1.12

- Open Navigation in 2D with a timestamp-aligned scan overlay and retain maps delivered during startup.
- Show LiDAR startup separately from localization and keep stale alerts for a real scan dropout.
- Draw the goal heading arrow from the anchor to the drag position.

## 0.1.11

- Show a live occupancy preview during Mapping using fused LiDAR scans and timestamped transforms.
- Keep the saved occupancy grid and pose controls in Navigation.

## 0.1.10

- Show Starting LiDAR during the handoff to mapping.
- Keep stale-stream alerts after the mapping session first reaches Ready.

## 0.1.9

- Compare the primary, secondary, and fused point clouds in one live Map & Navigation view.
- Use shared camera and scale when a common coordinate frame is available.
- Subscribe to all three streams only for comparison and drop the live cloud feeds in Logger and Replay.

## 0.1.8

- Allow Foxglove-managed standalone WASD and LiDAR preview to run together.
- Keep independent start and stop controls with the corresponding NUC operator.
- Preserve the workspace lock during either workflow and through the map/navigation handoff.

## 0.1.7

- Add hold-to-move camera pan for a confirmed standalone Head Yaw camera joint.
- Use the existing control lease, controller freshness, and travel limit feedback.
- Simulate camera movement independently in the offline demo.

## 0.1.6

- Add 20%, 35%, and 50% WASD speed presets and explain why control acquisition is unavailable.
- Display read-only Head Yaw controller and limit status.
- Report owned LiDAR shutdown separately from ROS publisher discovery.

## 0.1.5

- Add one-click start and stop for stationary dual-LiDAR capture in Map & Navigation.
- Display sensor startup, readiness, and errors reported by the NUC operator.
- Hand off an operator-owned preview to the existing mapping and navigation workflows.

## 0.1.4

- Keep full-density LiDAR in Map & Navigation and use ROS transforms for the level reference.
- Dock WASD, wheel feedback, and read-only Head Yaw diagnostics below the map controls.
- Use the original RTT dashboard structure for Logger, with local severity, source, and text filtering.
- Stage goals and set initial poses on the in-panel occupancy map.

## 0.1.3

- Show dense scan returns, separate map layers, and compact stream diagnostics.
- Use English for the console, demo fixtures, and documentation.
- Add Head Yaw diagnostics, source filtering for logs, and clearer wheel feedback.

## 0.1.2

- Merge mapping and navigation and add a standalone scan replay demo.
- Add dedicated chassis control and RTT workspaces.

## 0.1.1

- Add navigation and mapping view presets, LiDAR status, and staged goal coordinates.

## 0.1.0

- Add mapping, navigation, chassis control, and RTT logging.
