#!/usr/bin/env python3
"""Gate autonomous velocity before the chassis command mux."""

import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool


NAVIGATION_ACTIONS = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints')
ACTIVE_GOAL_STATES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
TERMINAL_GOAL_STATES = (
    GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
)
MAX_CANCEL_ATTEMPTS = 6


class NavigationGuard(Node):
    def __init__(self):
        super().__init__('navigation_guard')
        persistent_state = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._publisher = self.create_publisher(Twist, '/cmd_vel_nav_ready', 1)
        self._localized = False
        self._manual_override = False
        self._emergency_stop = False
        self._forwarding = False
        self._max_age_s = float(self.declare_parameter('max_age_s', 0.60).value)
        self._max_ros_lag_ns = int(
            float(self.declare_parameter('max_ros_lag_s', 0.60).value) * 1_000_000_000
        )
        allow_fallback = bool(
            self.declare_parameter('allow_single_lidar_fallback', False).value
        )
        cmd_vel_in = str(
            self.declare_parameter('cmd_vel_in_topic', '/cmd_vel_nav_smoothed').value
        )
        raw_cmd_topic = str(
            self.declare_parameter('raw_cmd_vel_topic', '/cmd_vel_nav').value
        )
        self._raw_cmd_timeout_s = float(
            self.declare_parameter('raw_cmd_timeout_s', 0.15).value
        )
        self._check_raw_cmd = bool(raw_cmd_topic) and raw_cmd_topic != cmd_vel_in
        self._last_raw_cmd_at = 0.0
        require_dual = bool(self.declare_parameter('require_dual_lidar', False).value)
        self._freshness = {'odometry': (0, 0.0)} if require_dual else {'odometry': (0, 0.0), 'scan': (0, 0.0)}
        if require_dual:
            dual_topics = (
                ('/lidar/points_fused', '/lidar/points_primary', '/perception/non_ground')
                if allow_fallback
                else ('/lidar/points_fused', '/lidar/points_primary', '/lidar/points_secondary', '/perception/non_ground')
            )
            for topic in dual_topics:
                self._freshness[topic] = (0, 0.0)
                self.create_subscription(
                    PointCloud2, topic, lambda msg, topic=topic: self._observe(topic, msg.header.stamp),
                    qos_profile_sensor_data,
                )
        self._cancel_clients = {
            name: self.create_client(CancelGoal, f'/{name}/_action/cancel_goal')
            for name in NAVIGATION_ACTIONS
        }
        self._goal_states = {name: {} for name in NAVIGATION_ACTIONS}
        self._interrupted_goals = {name: set() for name in NAVIGATION_ACTIONS}
        self._pending_cancel = set()
        self._cancel_attempts = {name: 0 for name in NAVIGATION_ACTIONS}
        self._cancel_requests = {}
        self._cancel_request_started = {}
        self._cancel_request_timeout_s = 2.0
        self._canceling = {name: set() for name in NAVIGATION_ACTIONS}
        for name in NAVIGATION_ACTIONS:
            self.create_subscription(
                GoalStatusArray, f'/{name}/_action/status',
                lambda msg, name=name: self._on_status(name, msg), persistent_state,
            )
        self.create_subscription(Bool, '/icp_probe/ready', self._on_ready, persistent_state)
        self.create_subscription(
            Bool, '/navigation_manual_override', self._on_manual, persistent_state,
        )
        # Subscribe with BOTH VOLATILE (CLI/tests) and TRANSIENT_LOCAL (late-joiner latched operator E-Stop).
        self.create_subscription(Bool, '/emergency_stop', self._on_stop, 10)
        self.create_subscription(Bool, '/emergency_stop', self._on_stop, persistent_state)
        self.create_subscription(
            Odometry, '/odom', lambda msg: self._observe('odometry', msg.header.stamp),
            qos_profile_sensor_data,
        )
        if not require_dual:
            self.create_subscription(
                LaserScan, '/scan', lambda msg: self._observe('scan', msg.header.stamp),
                qos_profile_sensor_data,
            )
        if self._check_raw_cmd:
            self.create_subscription(Twist, raw_cmd_topic, self._on_raw_velocity, 1)
        self.create_subscription(Twist, cmd_vel_in, self._on_velocity, 1)
        self.create_timer(0.05, self._check_motion, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.5, self._cancel_goals, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'Navigation guard active: in={cmd_vel_in}, out=/cmd_vel_nav_ready, '
            f'monitored={sorted(self._freshness.keys())}, '
            f'single_lidar_fallback={allow_fallback}'
        )

    def _on_raw_velocity(self, _message):
        self._last_raw_cmd_at = time.monotonic()

    def _observe(self, name, stamp):
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns <= 0:
            return
        prev_stamp, _ = self._freshness[name]
        # Reset baseline if sensor/clock restarts backward by more than 1 s.
        if stamp_ns > prev_stamp or prev_stamp - stamp_ns > 1_000_000_000:
            self._freshness[name] = stamp_ns, time.monotonic()

    def _has_executing_goal(self):
        return any(
            state == GoalStatus.STATUS_EXECUTING and goal not in self._interrupted_goals[name]
            for name, states in self._goal_states.items() for goal, state in states.items()
        )

    def _block_reason(self):
        if not self._localized:
            return 'waiting for ICP localization (/icp_probe/ready)'
        if self._manual_override:
            return 'manual override active'
        if self._emergency_stop:
            return 'emergency stop active'
        if self._pending_cancel or any(self._canceling.values()):
            return f'canceling previous goal (pending={sorted(self._pending_cancel)})'
        if not self._has_executing_goal():
            return 'no executing navigation goal'
        now = time.monotonic()
        # Catch controller_server hangs BEFORE velocity_smoother finishes coasting (Codex P0-3!).
        if self._check_raw_cmd and (
            self._last_raw_cmd_at <= 0.0 or (now - self._last_raw_cmd_at) > self._raw_cmd_timeout_s
        ):
            age_ms = (now - self._last_raw_cmd_at) * 1000.0 if self._last_raw_cmd_at > 0.0 else -1.0
            return f'raw /cmd_vel_nav stale (age={age_ms:.0f}ms > {self._raw_cmd_timeout_s * 1000.0:.0f}ms)'
        ros_now = self.get_clock().now().nanoseconds
        for name, (stamp, received) in self._freshness.items():
            if received <= 0.0:
                return f'no messages received on {name}'
            age = now - received
            if age > self._max_age_s:
                return f'{name} stale (age={age * 1000.0:.0f}ms > {self._max_age_s * 1000.0:.0f}ms)'
            ros_lag_ns = ros_now - stamp
            if ros_lag_ns < -150_000_000 or ros_lag_ns > self._max_ros_lag_ns:
                return f'{name} stamp lag out of bounds ({ros_lag_ns / 1e6:.0f}ms)'
        return None

    def _check_motion(self):
        reason = self._block_reason()
        if reason is not None and self._forwarding:
            self._forwarding = False
            self._publisher.publish(Twist())
            if reason != 'no executing navigation goal':
                self.get_logger().warning(
                    f'Autonomous motion halted by navigation_guard: {reason}',
                    throttle_duration_sec=1.0,
                )

    def _on_velocity(self, message):
        reason = self._block_reason()
        if reason is None:
            self._publisher.publish(message)
            self._forwarding = True
        else:
            if self._forwarding:
                self._forwarding = False
                self._publisher.publish(Twist())
            if (message.linear.x or message.linear.y or message.angular.z) and (
                reason != 'no executing navigation goal'
            ):
                self.get_logger().warning(
                    f'Blocking Nav2 velocity command: {reason}',
                    throttle_duration_sec=1.0,
                )

    def _on_ready(self, message):
        lost_alignment = self._localized and not message.data
        self._localized = message.data
        if lost_alignment:
            self._request_cancel('localization reset')
        self._check_motion()

    def _on_manual(self, message):
        takeover = message.data and not self._manual_override
        self._manual_override = message.data
        if takeover:
            self._request_cancel('manual chassis takeover')
        self._check_motion()

    def _on_stop(self, message):
        stopped = message.data and not self._emergency_stop
        self._emergency_stop = message.data
        if stopped:
            self._request_cancel('chassis stop')
        self._check_motion()

    def _request_cancel(self, reason):
        self.get_logger().info(f'Canceling navigation goals after {reason}')
        for name, states in self._goal_states.items():
            active_goals = [
                goal for goal, state in states.items() if state in ACTIVE_GOAL_STATES
            ]
            if active_goals:
                self._interrupted_goals[name].update(active_goals)
                self._pending_cancel.add(name)
                self._cancel_attempts[name] = 0
        self._cancel_goals()

    def _on_status(self, name, message):
        states = {bytes(goal.goal_info.goal_id.uuid): goal.status for goal in message.status_list}
        previous_states = self._goal_states[name]
        self._goal_states[name] = states
        # Intersect with still-live (active or canceling) UUIDs so goals pruned from status_list
        # never leave stale UUIDs wedging _canceling or _interrupted_goals forever!
        still_live = {
            goal for goal, state in states.items()
            if state in ACTIVE_GOAL_STATES or state == GoalStatus.STATUS_CANCELING
        }
        self._canceling[name].intersection_update(still_live)
        self._interrupted_goals[name].intersection_update(still_live)
        if not still_live:
            self._pending_cancel.discard(name)
            self._canceling[name].clear()
        if self._manual_override or self._emergency_stop:
            self._interrupted_goals[name].update(
                goal for goal, state in states.items() if state in ACTIVE_GOAL_STATES
            )
            if any(state in ACTIVE_GOAL_STATES and previous_states.get(goal) not in ACTIVE_GOAL_STATES
                   for goal, state in states.items()):
                self._pending_cancel.add(name)
                self._cancel_attempts[name] = 0

    def _cancel_goals(self):
        now = time.monotonic()
        for name in list(self._pending_cancel):
            # Cancel ONLY goals explicitly marked in _interrupted_goals so a delayed retry can
            # never kill a newly accepted goal after takeover cleared (Codex P1!).
            active_ids = [
                goal_id for goal_id, state in self._goal_states[name].items()
                if state in ACTIVE_GOAL_STATES
                and goal_id in self._interrupted_goals[name]
                and goal_id not in self._canceling[name]
            ]
            if not active_ids:
                self._pending_cancel.discard(name)
                continue
            client = self._cancel_clients[name]
            if name in self._cancel_requests:
                started = self._cancel_request_started.get(name, now)
                if now - started < self._cancel_request_timeout_s:
                    continue
                self.get_logger().warning(
                    f'{name} cancel request timed out after {self._cancel_request_timeout_s:.1f}s; retrying',
                    throttle_duration_sec=2.0,
                )
                self._cancel_requests.pop(name, None)
                self._cancel_request_started.pop(name, None)
                self._cancel_attempts[name] += 1
                if self._cancel_attempts[name] >= MAX_CANCEL_ATTEMPTS:
                    self._pending_cancel.discard(name)
                    continue
            if not client.service_is_ready():
                self._cancel_attempts[name] += 1
                if self._cancel_attempts[name] >= MAX_CANCEL_ATTEMPTS:
                    self.get_logger().warning(
                        f'Cancel service for {name} unavailable; dropping pending cancel lock',
                        throttle_duration_sec=2.0,
                    )
                    self._pending_cancel.discard(name)
                continue
            # Cancel a specific interrupted goal UUID rather than a blank wildcard request
            # so a late cancel response can never kill a newly accepted goal (Codex P1!).
            target_id = active_ids[0]
            req = CancelGoal.Request()
            req.goal_info.goal_id.uuid = list(target_id)
            future = client.call_async(req)
            self._cancel_requests[name] = future
            self._cancel_request_started[name] = now
            future.add_done_callback(
                lambda result, name=name, fut=future: self._cancel_response(name, fut, result)
            )

    def _cancel_response(self, name, expected_future, future):
        if self._cancel_requests.get(name) is expected_future:
            self._cancel_requests.pop(name, None)
            self._cancel_request_started.pop(name, None)
        else:
            return
        try:
            result = future.result()
        except Exception as error:
            self.get_logger().warning(
                f'{name} cancel call failed ({error}); retrying',
                throttle_duration_sec=2.0,
            )
            self._cancel_attempts[name] += 1
            if self._cancel_attempts[name] >= MAX_CANCEL_ATTEMPTS:
                self._pending_cancel.discard(name)
            return

        if result.return_code == CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID:
            self._pending_cancel.discard(name)
            return
        if result.return_code != CancelGoal.Response.ERROR_NONE:
            self._cancel_attempts[name] += 1
            self.get_logger().warning(
                f'{name} rejected cancellation (code={result.return_code}); '
                f'attempt {self._cancel_attempts[name]}/{MAX_CANCEL_ATTEMPTS}',
                throttle_duration_sec=2.0,
            )
            if self._cancel_attempts[name] >= MAX_CANCEL_ATTEMPTS:
                self._pending_cancel.discard(name)
            return
        for goal in result.goals_canceling:
            goal_id = bytes(goal.goal_id.uuid)
            if self._goal_states[name].get(goal_id) not in TERMINAL_GOAL_STATES:
                self._interrupted_goals[name].add(goal_id)
                self._canceling[name].add(goal_id)
        remaining_uncanceled = any(
            state in ACTIVE_GOAL_STATES and goal_id not in self._canceling[name]
            for goal_id, state in self._goal_states[name].items()
        )
        if not remaining_uncanceled:
            self._pending_cancel.discard(name)
        elif self._manual_override or self._emergency_stop or not self._localized:
            self._pending_cancel.add(name)


def main():
    rclpy.init()
    node = NavigationGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
