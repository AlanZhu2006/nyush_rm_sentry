# Changelog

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
