# Match monitor and waypoint dispatcher

The 10 Hz BehaviorTree.CPP v3 tree publishes JSON on `/decision/state` and
`/decision/spin_profile`. Nav2 owns path planning. The downstream controller
enforces the published speed ceiling.

## Launch modes

The default `competition.launch.py` in `mid360_nav_bringup` observes an existing
graph or bag. It runs the safety monitor, publishes an OFF profile and never
creates an action client. The observer retains the original `STANDBY_HOLD`,
`SENSOR_HOLD`, `STUCK_HOLD`, `LOW_HP_HOLD`, `HEAT_HOLD` and `READY` diagnostics.
Set `enable_dynamic_tracker:=false` when replaying recorded obstacle messages.

Setting `launch_navigation:=true` starts the robot and navigation stack with
`match_mode:=true`, the competition Nav2 parameters, obstacle tracking and
mission dispatch. The optional `use_sota_relocalizer:=true` replaces the single
`direct_icp_probe` action in the shared navigation launch. Both localizers own
the same TF and readiness topic, so the replacement checks for exactly one
probe. Install the current bringup, control and decision packages together.
The optional replacement also requires `sentry_sota_slam`.

The node by itself defaults to mission mode and `enable_nav_dispatch=true`.
Set `enable_nav_dispatch:=false` to evaluate mission goals without an action
client. Use `observer_mode:=true` for the hold-only monitor.

## Coordinates and inputs

The default `zones_file` is `config/rmuc_arena_zones.yaml`. Each pose contains
`[x_m, y_m, yaw_rad]` in `map`. The red and blue examples use the tracked
`arena.yaml` fixture. The `local_test` example assumes a room-centered map.
**Survey the actual zones before deployment.** Select matching `map` and
`pcd_map` files together. The tracker uses the same PCD as localization.
With `arena_profile=auto`, the accepted referee team selects red or blue.
An unknown team holds. A named profile pins the map independently of team.

The monitor checks latched `/icp_probe/ready`, fresh `map` to `base_link` TF,
`/odom`, USB telemetry on `/sentry/health`, the primary and secondary filtered
clouds and advancing `/referee/state` timestamps. One fresh LiDAR caps speed
at 1.0 m/s. Two allow up to 2.2 m/s. The default `data_timeout_s` is 0.60.
The `command_topic` defaults to `/cmd_vel_nav_ready` in the body frame.
The scheduler rotates the planar command by TF yaw and consumes fresh
map-frame obstacle positions and radii from `/perception/dynamic_obstacles`.

## Mission priority

| State | Trigger and behavior |
| --- | --- |
| `HOLD` | Localization, match phase 4 or sensor checks fail. Cancel the owned goal and request zero speed. |
| `STUCK_ESCAPE` | Choose the clearer perpendicular target 0.85 m away. Freeze it until arrival or five seconds. |
| `SERVICE_RETURN` | Below 32% HP, stay assigned to the service zone through recovery to 78%. |
| `OPERATOR_GOAL` | Accept a stamped `map` pose on `/referee/map_command` until reached or `map_cmd_timeout_s` (15 s) expires. |
| `UTILITY` | Score the central, outpost, base and ordered patrol coordinates by remaining time, health, heat and congestion. |

A wedge requires commanded speed above 0.25 m/s and measured speed below
0.06 m/s for 0.65 s, or two distinct Nav2 aborts within six seconds. The
first retained status snapshot establishes a baseline. For ten seconds,
ordinary destinations within 1.2 m of the wedge are ineligible. A blocked
service destination causes a hold. The blacklist filters destinations only.
Nav2 still plans the path between them.

Utility switches require a gain strictly above `switch_margin` (0.15) after
`min_dwell_s` (3 s). Arrival within 0.20 m or action success retires a visited
point until the route cycles. Heat at 85% of a positive limit favors patrol
and base, disables spin and caps speed at 0.8 m/s. Normal utility travel uses
`cruise_wz_rad_s` (0.6, set zero to disable). The HP latch parameters are
`retreat_hp_ratio` and `recover_hp_ratio`.

The action client compares the desired goal with the last sent pose. A new
objective or displacement above 0.35 m triggers cancellation. The client
waits for the terminal result before sending the latest replacement, including
when the original request was pending at preemption.

## Offline checks

Run from the repository root with the isolated Release install.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=188
source /opt/ros/humble/setup.bash
source /tmp/install_track3/local_setup.bash
ctest --test-dir /tmp/build_track3/sentry_decision --output-on-failure
python3 ros2_ws/src/sentry_decision/scripts/rmuc_sim_bench.py
```

The default GTests run without DDS and exercise both tree modes and the
action dispatch state machine. On hosts allowing loopback DDS, the build
option `-DSENTRY_TEST_DDS=ON` adds a synthetic ROS action server test on
localhost domain 188. It supplies synthetic TF, odometry, LiDAR and referee
messages and deliberately delays accepting a goal across a hold.

The independent Python bench models a holonomic chassis, ramps, fixed
pillars, crossing carts and a 48 W supply with a 60 J buffer. Its five legacy
scenarios include HP and wedging holds. The C++ tests cover mission behavior.
The blackbox recorder is `ros2_ws/src/mid360_nav_bringup/scripts/record_blackbox.sh`.
