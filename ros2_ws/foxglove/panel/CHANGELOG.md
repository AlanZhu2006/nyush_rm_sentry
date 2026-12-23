# Changelog

## 0.3.4

- Expanded friction roller speed range to **1000–9000 RPM** (with continuous slider + `2.5k / 5k / 7k / 9k` quick presets and `40 RPM/LSB` `0x83` telemetry up to `10,200 RPM`) and raised C620 peak output to `15000` (`~18.3 A`) for full-power launch speed.
- Added continuous **Fire Rate (`射频`)** slider **1–30 Hz** (`6–180` indexer output RPM) with `3 / 8 / 15 / 25 Hz` quick presets and live adjustment while firing.

## 0.3.3

- Added dedicated **NYUSH Hikrobot Camera** Foxglove panel (`sentry-operator.NYUSH Hikrobot Camera`) with live JPEG stream rendering, aiming crosshair reticle, `Low 480p / Smooth 640p / HD 1280p` bandwidth presets, `Auto / Armor 3ms / Manual` exposure & gain controls, PNG snapshot export, and actionable USB/driver diagnostics.
- Added on-demand `Cam` Start/Stop toggle in **NYUSH Sentry Console** so USB3 Vision (`2bdf:0001`) stays free for `nyush-rm-vision` whenever preview is stopped.
- Updated `nyush-sentry-console.foxglove-layout.json` to dock 3D Nav + Hikrobot Camera + Sentry Console together.

## 0.3.2

- Add end-to-end **Feed / Fire** controls inside the Drive card (`Rollers ON/OFF` [`R`], `1× Shot` [`F`], `Hold Fire` [`G`], `↺ Unjam` [`V`], and `1500 / 2500 / 3500` RPM presets) backed by the MCU USB `0x03` feed command and `0x83` live feed runtime telemetry (`roller_rpm`, `stalled`, `steps_done`, `usb_supported`).
- Enforce roller spin-up safety interlock before single-shot or burst fire, plus immediate cutoff on E-Stop, Release, window blur, or 300 ms heartbeat timeout.
- Surface live feed runtime telemetry and stall alerts in the Feed header chip and Hardware diagnostics drawer.

## 0.3.1

- Fix WebSocket reconnect hygiene: reset advertised publisher channels and subscription cache in `invalidateOperator()` so panel commands and subscriptions automatically re-register cleanly after a NUC power cycle or `nyush-foxglove.service` restart.
- Make `Idle` status guidance explicit in the Mission card so operators immediately know whether NUC is connected-idle vs streaming live LiDAR preview.

## 0.3.0

- **Console Mode architecture (Option A)**: Decouple the custom panel into a
  dedicated, zero-scroll operator console designed to sit beside Foxglove's
  native 3D panel. Remove the redundant embedded 3D/2D `mapWorkspace` renderer
  so the console subscribes to zero PointCloud2/CustomMsg/TF streams (<5 KB/s),
  eliminating duplicate WebGL rendering, 400k JS object/s GC churn, and the
  connect-time subscribe/unsubscribe storm.
- **Unify `0.2.0` design system + `0.1.22` hardware & safety capabilities**:
  Combine the dark-first / light-compatible token theme and tactile Drive keypad
  with clickable header hardware health chips (`Chassis`, `Pitch`, `Feed`, `CAN`),
  the inline hardware diagnostics drawer, the live head pitch travel gauge,
  plain-language Nav2 `goal_reason` alerts, and the `Resume` button to clear
  software motion stop without restarting the operator.
- **State-driven Mission Card**: In `Idle`, surface the map selector and
  `Start navigation` / `Start mapping` immediately at the top with a compact
  inline `LiDAR preview` pill. In `Navigation`, promote the 3-step readiness
  rail (`LiDAR -> ICP Lock -> Nav2`) and Goal execution card. In `Mapping`,
  promote `Save snapshot`, `Save & stop`, and confirmed `Discard`.
- **Direct `foxglove_bridge 3.6.3` compatibility**: Pairs with the direct C++
  `foxglove_bridge` endpoint on `:8766` (removing `ws_filter.py`) and
  persistent `/sentry/operator/staged_goal` 3D arrow markers.

## 0.2.0

- Redesign the console as a dark-first operator instrument that follows the
  Foxglove color scheme, with a matching light theme. Shared design tokens
  (`src/theme.ts`) style the panel, the map, Head Yaw and the Logger.
- The header shows four link lights: Operator, LiDAR, Chassis and Control
  (who holds the chassis lease).
- The Drive card (was WASD) is open by default. Acquire control now explains
  every blocked state, including a connection to the read-only telemetry
  bridge or a connection that cannot publish, and names the operator endpoint
  to use instead.
- Keycaps light up while a key is held, speed is a 20/35/50% segmented
  control, and the keyboard button shows when keys are armed.
- Map colors follow one meaning per color: violet goal, green plan, gold
  robot, cyan trail and initial pose, orange live scan.
- The wheel speed chart reads its colors from the theme.

## 0.1.22

- Add a Resume button next to Stop robot. It sends `robot_resume` to clear the
  software motion stop.

## 0.1.21

- Failed goals explain themselves (`goal_reason`), hardware health chips and
  diagnostics drawer from `/sentry/health`, and pitch travel bar.

## 0.1.20

- Keyboard control works anywhere in the panel once focused; Space is no longer
  required. Hold J/L to pan head yaw while chassis keys are released.
