#!/usr/bin/env python3
"""Run the NUC's fixed operator workflows behind a direct local Foxglove Bridge."""

from __future__ import annotations

from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import re
import secrets
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, Float64, Float64MultiArray, String
from visualization_msgs.msg import Marker

from hik_camera_node import (
    DEFAULT_CAMERA_CONFIG,
    SETUP_COMMAND as CAMERA_SETUP_COMMAND,
    detect_camera_backend,
    normalize_camera_config,
    probe_hikrobot_usb,
    vision_process_owner,
)
from logger_feed import LoggerFeed
from map_artifacts import MAP_NAME, MAP_SUFFIXES, map_files_exist, publish_map
from processes import ProcessManager

# Nav2 Humble results carry no error code. These nodes' warnings during a goal
# explain an abort; the first matching rule gives the operator a plain reason.
NAV_REASON_NODES = {'planner_server', 'controller_server', 'bt_navigator', 'behavior_server',
                    'smoother_server', 'collision_monitor', 'global_costmap.global_costmap',
                    'local_costmap.local_costmap'}
NAV_REASONS = (
    (re.compile(r'start.*(lethal|occupied|obstacle)|robot.*(lethal|in collision)', re.I),
     'The robot is inside an obstacle on the costmap. Drive it into open space, then retry.'),
    (re.compile(r'goal.*(lethal|occupied|obstacle)', re.I),
     'The goal is inside an obstacle. Pick a goal in open space.'),
    (re.compile(r'no valid path|failed to create plan|failed to generate a valid path', re.I),
     'No path to the goal. The map has no gap wide enough for the robot between it and the goal '
     '(check the map for false obstacles), or the goal is outside the mapped area.'),
    (re.compile(r'failed to make progress|progress checker', re.I),
     'The robot stopped making progress: it is stuck or blocked.'),
    (re.compile(r'collision', re.I), 'Stopped for a collision risk ahead.'),
    (re.compile(r'transform|extrapolation|lookup', re.I),
     'Localization or TF was unavailable during the goal.'),
)


def nav_failure_reason(warnings):
    for pattern, reason in NAV_REASONS:
        if any(pattern.search(text) for _, text in warnings):
            return reason
    return f'Nav2: {warnings[-1][1]}' if warnings else 'Nav2 aborted the goal without a reason.'


PREFIX = '/sentry/operator'
IDENTIFIER = re.compile(r'[A-Za-z0-9_-]{8,100}')
LOGGER_PORT = 18765
FUSED_LIDAR = '/lidar/points_fused'
SENSOR_NODES = {'livox_lidar_publisher', 'dual_mid360_fusion', 'livox_secondary_mount'}
MANUAL_SPEEDS = (0.20, 0.35, 0.50)
MOTION_STOP_ACTIVE = 'Software motion stop is active'
MOTION_STOP_RELEASE_RETRY_SECONDS = 2.0

# Direct teleop kinematics and safety bounds (matching wasd_web_teleop.py)
TELEOP_LINEAR_SPEED = 0.80
TELEOP_ANGULAR_SPEED = 2.40
BEYBLADE_SPIN_RATE_RAD_S = 1.50
HEAD_YAW_RATE_RAD_S = 0.60
HEAD_PITCH_RATE_RAD_S = 0.20
FEED_ROLLER_RPM_MIN = 1000
FEED_ROLLER_RPM_MAX = 9000
FEED_ROLLER_RPMS = (2500, 5000, 7000, 9000)
FEED_DEFAULT_ROLLER_RPM = 4500
FEED_INDEXER_RPM_MIN = 6.0   # 1 piece/s (10 pieces per output rev)
FEED_INDEXER_RPM_MAX = 180.0 # 30 pieces/s
FEED_FIRE_INDEXER_RPM = 30.0 # default 5 pieces/s
FEED_UNJAM_INDEXER_RPM = -15.0
FEED_STEP_ARM_S = 0.04
FEED_STEP_HOLD_S = 0.55
FEED_UNJAM_CLEAR_S = 0.06
TELEOP_WATCHDOG_S = 0.35
TELEOP_PUBLISH_HZ = 30.0
ZERO_BURST_FRAMES = 4
CONTROLLER_STATUS_TIMEOUT_S = 0.25
GRAPH_CACHE_TTL_S = 1.0


def decode(message):
    try:
        value = json.loads(message.data) if len(message.data) <= 2048 else None
    except (ValueError, RecursionError):
        return None
    return value if isinstance(value, dict) else None


def identifier(value):
    return isinstance(value, str) and IDENTIFIER.fullmatch(value) is not None


def pose_summary(pose_stamped):
    if pose_stamped is None:
        return None
    p = pose_stamped.pose.position
    q = pose_stamped.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return {
        'x': round(float(p.x), 3),
        'y': round(float(p.y), 3),
        'yaw_deg': round(math.degrees(yaw), 1),
    }


class Operator(Node):
    def __init__(self, project, workspace):
        super().__init__('sentry_foxglove_operator')
        self.project = Path(project).resolve()
        self.maps_dir = Path(os.environ.get('MID360_MAPS_DIR', workspace / 'src/mid360_nav_bringup/maps'))
        self.stack_lock = Path(os.environ.get('MID360_STACK_LOCK', workspace / '.mid360_mapping_navigation.lock'))
        self.standalone_lock = None
        self.lock = threading.RLock()
        self.done = threading.Event()
        environment = {key: value for key, value in os.environ.items()
                       if key not in {'NAV_MAP_YAML', 'NAV_PCD_MAP'}}
        self.processes = ProcessManager(project, environment, self.add_log)
        self.rtt_frame = None
        self.rtt = LoggerFeed(LOGGER_PORT, self.add_log, self.add_telemetry)
        self.logs = deque(maxlen=250)
        self.receipts = {}
        self.seen = deque(maxlen=512)
        self.mode = 'idle'
        self.map_name = None
        self.map_stage = None
        self.started = 0.0
        self.sensors_started = None
        self.sensors_stopping = False
        self.sensors_stopped_at = 0.0
        self.phase_override = None
        self.message = 'Ready'
        self.busy = None

        # Direct in-process teleop lease & safety state
        self.owner = None
        self.owner_seen = 0.0
        self.sequence = -1
        self.teleop_axes = (0, 0, 0)
        self.teleop_pitch = 0
        self.teleop_pan = 0
        self.teleop_speed = 0.50
        self.teleop_last_drive_at = 0.0
        self.teleop_was_armed = False
        self.teleop_zero_frames = 0
        self.gimbal_was_armed = False
        self.gimbal_zero_frames = 0
        self.feed_rollers = False
        self.feed_roller_rpm = FEED_DEFAULT_ROLLER_RPM
        self.feed_indexer_rpm = FEED_FIRE_INDEXER_RPM
        self.feed_mode = 'stop'
        self.feed_requested_step = None
        self.feed_sent_step = 0
        self.feed_pending_steps = 0
        self.feed_step_armed_at = 0.0
        self.feed_step_hold_until = 0.0
        self.feed_unjam_clear_until = 0.0
        self.feed_clear_fault_armed = True
        self.feed_was_armed = False
        self.feed_zero_frames = 0
        self.manual_override_active = False
        self.external_estop = False
        self.spin_requires_release = False
        self.head_yaw_online = None
        self.head_yaw_online_at = 0.0
        self.head_yaw_left_limit = None
        self.head_yaw_left_at = 0.0
        self.head_yaw_right_limit = None
        self.head_yaw_right_at = 0.0

        self.motion_stop_active = False
        self.motion_stop_published = False
        self.motion_stop_release_retry_at = 0.0
        self.samples = {}
        self.localized = False
        self.sota_localization = None
        self.sota_localization_at = 0.0
        self.goal_candidate = None
        self.active_goal_pose = None
        self.goal_pending = False
        self.cancel_on_accept = False
        self.goal_handle = None
        self.goal_epoch = 0
        self.goal = 'idle'
        self.goal_reason = None
        self.nav_warnings = deque(maxlen=40)
        self.health = None
        self.health_at = 0.0
        self.camera_config = dict(DEFAULT_CAMERA_CONFIG)
        self.camera_status = None
        self.camera_status_at = 0.0

        # 1 Hz DDS graph & disk scan cache to keep idle CPU < 0.5%
        self._cache_at = 0.0
        self._cached_nodes = frozenset()
        self._cached_lidar_pubs = 0
        self._cached_maps = []
        self._cached_stack_busy = False
        self._camera_probe_at = 0.0
        self._cached_camera_usb = probe_hikrobot_usb()
        self._cached_camera_backend = detect_camera_backend()[0]
        self._cached_vision_owner = None

        self.goal_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_pub = self.create_publisher(String, f'{PREFIX}/status', 1)
        self.log_pub = self.create_publisher(String, f'{PREFIX}/log', 20)
        self.staged_goal_pub = self.create_publisher(Marker, f'{PREFIX}/staged_goal', latched_qos)
        self.motion_stop_pub = self.create_publisher(Bool, '/emergency_stop', latched_qos)
        self.teleop_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.gimbal_pub = self.create_publisher(Vector3, '/sentry/gimbal_manual', 10)
        self.feed_pub = self.create_publisher(String, '/sentry/feed_command', 10)
        self.camera_config_pub = self.create_publisher(String, '/hik_camera/config', latched_qos)
        self.manual_override_pub = self.create_publisher(Bool, '/navigation_manual_override', latched_qos)
        self.manual_override_pub.publish(Bool(data=False))

        self.rtt_pubs = {
            name: self.create_publisher(kind, f'{PREFIX}/rtt/{name}', 4)
            for name, kind in (('chassis_power_w', Float64), ('chassis_voltage_v', Float64),
                               ('wheel_rpm', Float64MultiArray), ('wheel_target_rpm', Float64MultiArray))
        }
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 5)

        self.create_subscription(String, f'{PREFIX}/command', self.command, 20)
        self.create_subscription(String, f'{PREFIX}/drive', self.drive, 1)
        self.create_subscription(PoseStamped, f'{PREFIX}/goal', self.stage_goal, 1)
        self.create_subscription(PoseWithCovarianceStamped, f'{PREFIX}/initialpose', self.seed_pose, 1)
        self.create_subscription(String, '/sentry/health', self.observe_health, 5)
        self.create_subscription(String, '/hik_camera/status', self.observe_camera_status, latched_qos)
        self.create_subscription(Log, '/rosout', self.observe_rosout, 100)
        self.create_subscription(Bool, '/emergency_stop', self.observe_estop, latched_qos)
        self.create_subscription(Bool, '/emergency_stop', self.observe_estop, 10)
        self.create_subscription(Bool, '/sentry/head_yaw_online', self.observe_head_yaw_online, 10)
        self.create_subscription(Bool, '/sentry/head_yaw_left_limit', self.observe_head_yaw_left_limit, 10)
        self.create_subscription(Bool, '/sentry/head_yaw_right_limit', self.observe_head_yaw_right_limit, 10)
        self.create_subscription(Float64MultiArray, '/sentry/head_yaw_feedback', self.observe_head_yaw_feedback, 10)
        for topic, kind in (('/odom', Odometry), ('/wheel/odom', Odometry), ('/scan', LaserScan)):
            self.create_subscription(
                kind, topic, lambda msg, topic=topic: self.observe(topic, msg), qos_profile_sensor_data,
            )
        # Zero-deserialization raw CDR header.stamp reader for 625 KB PointCloud2
        self.create_subscription(
            PointCloud2, FUSED_LIDAR, self.observe_raw_lidar, qos_profile_sensor_data, raw=True,
        )
        self.create_subscription(Bool, '/icp_probe/ready', self.observe_localized, latched_qos)
        self.create_subscription(
            String, '/sota_slam/localization_status', self.observe_sota_localization, 10,
        )

        self.create_timer(0.25, self.tick)
        self.telemetry_timer = self.create_timer(0.05, self.publish_telemetry)
        self.telemetry_timer.cancel()
        self.teleop_timer = self.create_timer(1.0 / TELEOP_PUBLISH_HZ, self._teleop_tick)
        self.teleop_timer.cancel()

    def _ensure_teleop_timer_locked(self):
        if self.teleop_timer.is_canceled():
            self.teleop_timer.reset()

    def invalidate_caches(self):
        with self.lock:
            self._cache_at = 0.0

    def _refresh_caches_locked(self, force=False):
        now = time.monotonic()
        if not force and now - self._cache_at < GRAPH_CACHE_TTL_S:
            return
        self._cached_nodes = frozenset(self.get_node_names())
        self._cached_lidar_pubs = self.count_publishers(FUSED_LIDAR)
        self._cached_maps = self._scan_maps()
        self._cached_stack_busy = self._check_stack_busy()
        self._cache_at = now
        if force or now - self._camera_probe_at >= 2.0:
            self._cached_camera_usb = probe_hikrobot_usb()
            self._cached_camera_backend = detect_camera_backend()[0]
            self._cached_vision_owner = vision_process_owner()
            self._camera_probe_at = now

    def add_log(self, source, text):
        with self.lock:
            self.logs.append((source[:40], text[:1000]))

    def add_telemetry(self, frame):
        with self.lock:
            self.rtt_frame = frame

    def publish_telemetry(self):
        with self.lock:
            frame = self.rtt_frame
            self.rtt_frame = None
        if frame is None:
            return
        for name, value in (('chassis_power_w', frame.chassis_power),
                            ('chassis_voltage_v', frame.chassis_volt)):
            if math.isfinite(value):
                self.rtt_pubs[name].publish(Float64(data=float(value)))
        for name, values in (('wheel_rpm', frame.motor_rpm), ('wheel_target_rpm', frame.motor_target_rpm)):
            if len(values) == 4 and all(math.isfinite(value) for value in values):
                self.rtt_pubs[name].publish(Float64MultiArray(data=[float(value) for value in values]))

    def _record_stamp(self, topic, sec, nanosec):
        stamp_ns = sec * 1_000_000_000 + nanosec
        previous_stamp, _ = self.samples.get(topic, (0, 0.0))
        if stamp_ns > previous_stamp or previous_stamp - stamp_ns > 1_000_000_000:
            self.samples[topic] = stamp_ns, time.monotonic()

    def observe(self, topic, msg):
        stamp = msg.header.stamp
        self._record_stamp(topic, stamp.sec, stamp.nanosec)

    def observe_raw_lidar(self, raw):
        if len(raw) < 12:
            return
        fmt = '<iI' if (raw[1] & 1) else '>iI'
        sec, nanosec = struct.unpack_from(fmt, raw, 4)
        self._record_stamp(FUSED_LIDAR, sec, nanosec)

    def observe_localized(self, msg):
        val = bool(msg.data)
        with self.lock:
            changed = self.localized != val
            self.localized = val
            if changed:
                self.publish_status_locked()

    def observe_sota_localization(self, msg):
        data = decode(msg)
        if not data:
            return
        with self.lock:
            self.sota_localization = {
                'localized': bool(data.get('localized', False)),
                'relocalizing': bool(data.get('relocalizing', False)),
                'overlap': data.get('overlap'),
                'plane_rmse_m': data.get('plane_rmse_m'),
                'vgicp_ms': data.get('vgicp_ms'),
                'bbs_ms': data.get('bbs_ms'),
            }
            self.sota_localization_at = time.monotonic()

    def observe_estop(self, msg):
        with self.lock:
            self.external_estop = bool(msg.data)
            if self.external_estop:
                self.spin_requires_release = True
                self.feed_rollers = False
                self.feed_mode = 'stop'
                self.feed_pending_steps = 0
                self.feed_step_armed_at = 0.0
                self.feed_step_hold_until = 0.0
                self.feed_clear_fault_armed = True

    def observe_head_yaw_online(self, msg):
        with self.lock:
            self.head_yaw_online = bool(msg.data)
            self.head_yaw_online_at = time.monotonic()

    def observe_head_yaw_left_limit(self, msg):
        with self.lock:
            self.head_yaw_left_limit = bool(msg.data)
            self.head_yaw_left_at = time.monotonic()

    def observe_head_yaw_right_limit(self, msg):
        with self.lock:
            self.head_yaw_right_limit = bool(msg.data)
            self.head_yaw_right_at = time.monotonic()

    def observe_head_yaw_feedback(self, msg):
        values = msg.data
        if len(values) != 7 or not all(math.isfinite(v) for v in values):
            return
        flags = values[5]
        if flags != int(flags) or not 0 <= flags <= 0xFF:
            return
        flag_bits = int(flags)
        now = time.monotonic()
        with self.lock:
            self.head_yaw_online = bool(flag_bits & 0x01)
            self.head_yaw_online_at = now
            self.head_yaw_left_limit = bool(flag_bits & 0x02)
            self.head_yaw_left_at = now
            self.head_yaw_right_limit = bool(flag_bits & 0x04)
            self.head_yaw_right_at = now

    def fresh(self, topic, since=None):
        _, arrived = self.samples.get(topic, (0, 0.0))
        return arrived > (self.started if since is None else since) and time.monotonic() - arrived < 0.9

    def sample_age_ms(self, topic):
        _, arrived = self.samples.get(topic, (0, 0.0))
        if arrived <= 0.0:
            return None
        age = max(0.0, time.monotonic() - arrived)
        return int(round(age * 1000.0)) if age < 60.0 else None

    def map_exists(self, name):
        return map_files_exist(self.maps_dir, name)

    def _scan_maps(self):
        maps = sorted(path.stem for path in self.maps_dir.glob('*.yaml')
                      if MAP_NAME.fullmatch(path.stem) and self.map_exists(path.stem))
        if 'map_free' not in maps:
            maps.append('map_free')
        return maps

    def available_maps(self, cached=True):
        if cached:
            self._refresh_caches_locked()
            return list(self._cached_maps)
        return self._scan_maps()

    def _check_stack_busy(self):
        try:
            with self.stack_lock.open('rb') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return False
        except FileNotFoundError:
            return False
        except OSError:
            return True

    def stack_busy(self, cached=False):
        if cached:
            self._refresh_caches_locked()
            return self._cached_stack_busy
        return self._check_stack_busy()

    def standalone_lock_fd(self):
        with self.lock:
            if self.done.is_set():
                raise RuntimeError('Operator is shutting down')
            if self.standalone_lock is None:
                handle = self.stack_lock.open('ab')
                try:
                    fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except OSError:
                    handle.close()
                    raise RuntimeError('Another workflow owns the ROS workspace') from None
                self.standalone_lock = handle
            return self.standalone_lock.fileno()

    def release_standalone_lock_if_unused(self):
        with self.lock:
            if self.standalone_lock is not None and not (
                self.processes.running('sensors') or self.processes.running('teleop_base')
            ):
                # Close our reference. Children keep the same lock while alive.
                self.standalone_lock.close()
                self.standalone_lock = None

    def _node_names(self, cached=False):
        if cached:
            self._refresh_caches_locked()
            return self._cached_nodes
        return frozenset(self.get_node_names())

    def external_nodes(self, cached=False):
        names = self._node_names(cached=cached)
        return bool(names & {'sentry_nav2_bridge', 'twist_mux', 'wasd_web_teleop'})

    def external_sensors(self, cached=False):
        if cached:
            self._refresh_caches_locked()
            return bool(SENSOR_NODES & self._cached_nodes) or self._cached_lidar_pubs > 0
        return bool(SENSOR_NODES.intersection(self.get_node_names())) or self.count_publishers(FUSED_LIDAR) > 0

    def sensors_phase(self, running, cached=False):
        if self.sensors_stopping:
            return 'stopping'
        if running:
            since = self.sensors_started
            if since is not None and self.fresh(FUSED_LIDAR, since):
                return 'ready'
            return 'fault' if since is not None and time.monotonic() - since > 15 else 'starting'
        if self.mode != 'idle':
            return 'idle'
        if (self.standalone_lock is None and self.stack_busy(cached=cached)) or self.external_sensors(cached=cached):
            return 'external'
        if not self.processes.running('teleop_base') and self.external_nodes(cached=cached):
            return 'external'
        return 'fault' if self.sensors_started is not None else 'idle'

    def phase(self, cached=False):
        if self.phase_override:
            return self.phase_override
        if self.mode == 'idle':
            if not (self.processes.running('teleop_base') or self.processes.running('sensors')):
                if (self.stack_busy(cached=cached) or self.external_nodes(cached=cached)
                        or self.external_sensors(cached=cached)):
                    return 'external'
            return 'idle'
        if self.processes.poll('stack') is not None or not self.processes.running('stack'):
            return 'fault'
        if self.mode == 'map':
            ready = self.fresh('/odom') and self.fresh(FUSED_LIDAR)
        else:
            ready = (self.localized and self.fresh('/odom') and self.fresh('/scan')
                     and self.fresh(FUSED_LIDAR) and self.goal_client.server_is_ready())
        return 'ready' if ready else 'starting'

    def receipt(self, request_id, ok, message):
        self.receipts[request_id] = dict(id=request_id, ok=ok, message=message)
        if len(self.receipts) > 28:
            del self.receipts[next(iter(self.receipts))]
        self.message = message

    def _set_manual_override_locked(self, active):
        if self.manual_override_active != active:
            self.manual_override_active = active
            try:
                self.manual_override_pub.publish(Bool(data=active))
            except RuntimeError:
                pass

    def _clear_teleop_motion_locked(self, burst=True):
        self.teleop_axes = (0, 0, 0)
        self.teleop_pitch = 0
        self.teleop_pan = 0
        self._set_manual_override_locked(False)
        if burst or self.teleop_was_armed:
            self.teleop_was_armed = False
            self.teleop_zero_frames = ZERO_BURST_FRAMES
            self._ensure_teleop_timer_locked()
            try:
                self.teleop_pub.publish(Twist())
                self.teleop_zero_frames -= 1
            except RuntimeError:
                pass
        if burst or self.gimbal_was_armed:
            self.gimbal_was_armed = False
            self.gimbal_zero_frames = ZERO_BURST_FRAMES
            self._ensure_teleop_timer_locked()
            try:
                self.gimbal_pub.publish(Vector3())
                self.gimbal_zero_frames -= 1
            except RuntimeError:
                pass
        self.feed_rollers = False
        self.feed_mode = 'stop'
        self.feed_requested_step = None
        self.feed_pending_steps = 0
        self.feed_step_armed_at = 0.0
        self.feed_step_hold_until = 0.0
        self.feed_unjam_clear_until = 0.0
        if burst or self.feed_was_armed:
            self.feed_was_armed = False
            self.feed_zero_frames = ZERO_BURST_FRAMES
            self._ensure_teleop_timer_locked()
            try:
                self._publish_feed_msg_locked(False, False, 0, 'stop', 0.0, 0)
                self.feed_zero_frames -= 1
            except RuntimeError:
                pass

    def _publish_feed_msg_locked(self, enabled, rollers_on, roller_rpm, indexer_mode, indexer_rpm,
                                 step_request, clear_fault=False):
        self.feed_pub.publish(String(data=json.dumps({
            'enabled': bool(enabled),
            'rollers_on': bool(rollers_on),
            'clear_fault': bool(clear_fault),
            'roller_rpm': int(roller_rpm),
            'indexer_mode': str(indexer_mode),
            'indexer_rpm': float(indexer_rpm),
            'step_request': int(step_request) & 0xFF,
        }, separators=(',', ':'))))

    def _publish_teleop_locked(self, now):
        active_owner = self.owner is not None
        watchdog_expired = active_owner and (now - self.teleop_last_drive_at > TELEOP_WATCHDOG_S)
        allow_motion = (
            active_owner
            and not watchdog_expired
            and not self.motion_stop_active
            and not self.external_estop
            and self.fresh('/wheel/odom')
            and self.phase_override not in {'saving', 'stopping'}
        )

        if allow_motion:
            forward, left, turn = self.teleop_axes
            pitch = self.teleop_pitch
            pan = self.teleop_pan
            scale = self.teleop_speed
        else:
            forward = left = turn = pitch = pan = 0
            scale = self.teleop_speed

        # Enforce head yaw online + limit switch gating identically to wasd_web_teleop.py
        if pan != 0:
            yaw_online = (
                self.head_yaw_online
                if (now - self.head_yaw_online_at <= CONTROLLER_STATUS_TIMEOUT_S)
                else None
            )
            left_lim = (
                self.head_yaw_left_limit
                if (now - self.head_yaw_left_at <= CONTROLLER_STATUS_TIMEOUT_S)
                else None
            )
            right_lim = (
                self.head_yaw_right_limit
                if (now - self.head_yaw_right_at <= CONTROLLER_STATUS_TIMEOUT_S)
                else None
            )
            if (yaw_online is not True
                    or (pan < 0 and left_lim is not False)
                    or (pan > 0 and right_lim is not False)):
                pan = 0

        spin_in_place = turn != 0
        if not spin_in_place:
            self.spin_requires_release = False
        elif self.motion_stop_active or self.external_estop:
            self.spin_requires_release = True

        chassis_armed = bool(forward or left or turn or pitch)
        if chassis_armed:
            twist = Twist()
            if spin_in_place:
                if not self.spin_requires_release:
                    spin_rate = min(TELEOP_ANGULAR_SPEED, BEYBLADE_SPIN_RATE_RAD_S)
                    twist.angular.z = float(turn) * spin_rate
            else:
                vx = float(forward)
                vy = float(left)
                norm = math.hypot(vx, vy)
                if norm > 1.0:
                    vx /= norm
                    vy /= norm
                twist.linear.x = vx * TELEOP_LINEAR_SPEED * scale
                twist.linear.y = vy * TELEOP_LINEAR_SPEED * scale
            if twist.linear.x or twist.linear.y or twist.angular.z:
                self._set_manual_override_locked(True)
            self.teleop_pub.publish(twist)
            self.teleop_was_armed = True
            self.teleop_zero_frames = 0
        else:
            self._set_manual_override_locked(False)
            if self.teleop_was_armed:
                self.teleop_zero_frames = ZERO_BURST_FRAMES
                self.teleop_was_armed = False
            if self.teleop_zero_frames > 0:
                self.teleop_pub.publish(Twist())
                self.teleop_zero_frames -= 1

        head_yaw_armed = pan != 0
        if allow_motion:
            # Keep head yaw actively locked while Acquire lease is held (never goes limp on key release);
            # Release / E-Stop / watchdog expiry immediately stops publishing so MCU disarms cleanly.
            gimbal = Vector3()
            if head_yaw_armed:
                # pan = -1 is left (j -> +rad/s), pan = +1 is right (l -> -rad/s)
                gimbal.x = -float(pan) * HEAD_YAW_RATE_RAD_S * scale
            gimbal.y = float(pitch) * HEAD_PITCH_RATE_RAD_S
            gimbal.z = 0.0
            self.gimbal_pub.publish(gimbal)
            self.gimbal_was_armed = True
            self.gimbal_zero_frames = 0
        else:
            if self.gimbal_was_armed:
                self.gimbal_zero_frames = ZERO_BURST_FRAMES
                self.gimbal_was_armed = False
            if self.gimbal_zero_frames > 0:
                self.gimbal_pub.publish(Vector3())
                self.gimbal_zero_frames -= 1

        health_fresh = (
            isinstance(self.health, dict)
            and self.health_at > 0.0
            and (now - self.health_at) <= 1.0
        )
        mcu_health = ((self.health or {}).get('mcu') or {}) if health_fresh else {}
        feed_state = mcu_health.get('feed_state') or {}
        feed_requested = (
            allow_motion
            and health_fresh
            and bool(feed_state)
            and (self.feed_rollers or self.feed_mode == 'unjam')
        )
        if feed_requested:
            rollers_on = bool(self.feed_rollers)
            roller_rpm = self.feed_roller_rpm if rollers_on else 0
            stalled = bool(feed_state.get('stalled', False))
            clear_fault = False
            if self.feed_mode == 'unjam':
                self.feed_pending_steps = 0
                self.feed_step_armed_at = 0.0
                self.feed_step_hold_until = 0.0
                if stalled and getattr(self, 'feed_clear_fault_armed', True):
                    # One-shot clear_fault per Hold Unjam press; wait for MCU !stalled confirmation.
                    idx_mode, idx_rpm, clear_fault = 'stop', 0.0, True
                elif stalled:
                    idx_mode, idx_rpm, clear_fault = 'stop', 0.0, False
                else:
                    self.feed_clear_fault_armed = False
                    idx_mode, idx_rpm = 'speed', FEED_UNJAM_INDEXER_RPM
            else:
                self.feed_unjam_clear_until = 0.0
                self.feed_clear_fault_armed = True
                if self.feed_mode == 'fire' and rollers_on:
                    self.feed_pending_steps = 0
                    self.feed_step_armed_at = 0.0
                    self.feed_step_hold_until = 0.0
                    idx_mode = 'speed'
                    idx_rpm = float(getattr(self, 'feed_indexer_rpm', FEED_FIRE_INDEXER_RPM))
                elif rollers_on and (self.feed_pending_steps > 0 or now < self.feed_step_hold_until):
                    if self.feed_step_armed_at == 0.0:
                        self.feed_step_armed_at = now
                        self.feed_step_hold_until = now + FEED_STEP_HOLD_S
                    elif self.feed_pending_steps > 0 and (now - self.feed_step_armed_at) >= FEED_STEP_ARM_S:
                        self.feed_sent_step = (self.feed_sent_step + 1) & 0xFF
                        self.feed_pending_steps -= 1
                        self.feed_step_hold_until = now + FEED_STEP_HOLD_S
                    idx_mode, idx_rpm = 'step', 0.0
                else:
                    self.feed_step_armed_at = 0.0
                    idx_mode, idx_rpm = 'stop', 0.0
            self._publish_feed_msg_locked(True, rollers_on, roller_rpm, idx_mode, idx_rpm,
                                          self.feed_sent_step, clear_fault=clear_fault)
            self.feed_was_armed = True
            self.feed_zero_frames = 0
        else:
            self.feed_pending_steps = 0
            self.feed_step_armed_at = 0.0
            self.feed_step_hold_until = 0.0
            self.feed_unjam_clear_until = 0.0
            if self.feed_was_armed:
                self.feed_zero_frames = ZERO_BURST_FRAMES
                self.feed_was_armed = False
            if self.feed_zero_frames > 0:
                self._publish_feed_msg_locked(False, False, 0, 'stop', 0.0, 0)
                self.feed_zero_frames -= 1

    def _teleop_tick(self):
        with self.lock:
            if (self.owner is None and self.teleop_zero_frames == 0
                    and self.gimbal_zero_frames == 0 and self.feed_zero_frames == 0
                    and not self.manual_override_active):
                self.teleop_timer.cancel()
                return
            self._publish_teleop_locked(time.monotonic())

    def publish_goal_marker_locked(self, pose_stamped, state):
        marker = Marker()
        marker.header.frame_id = pose_stamped.header.frame_id if pose_stamped else 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'sentry_goal'
        marker.id = 0
        if pose_stamped is None:
            marker.action = Marker.DELETE
        else:
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose = pose_stamped.pose
            if state == 'active':
                marker.scale.x, marker.scale.y, marker.scale.z = 0.72, 0.13, 0.13
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.20, 0.85, 0.56, 0.95
            else:
                marker.scale.x, marker.scale.y, marker.scale.z = 0.65, 0.12, 0.12
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.58, 0.45, 0.98, 0.95
        try:
            self.staged_goal_pub.publish(marker)
        except RuntimeError:
            pass

    def publish_motion_stop(self):
        try:
            self.motion_stop_pub.publish(Bool(data=True))
        except RuntimeError as error:
            self.motion_stop_published = False
            self.add_log('operator', f'Software motion stop publish failed: {error}')
            return False
        self.motion_stop_published = True
        return True

    def assert_motion_stop(self):
        self.motion_stop_active = True
        self.spin_requires_release = True
        self.owner = None
        self.owner_seen = 0.0
        self._clear_teleop_motion_locked(burst=True)
        published = self.publish_motion_stop()
        try:
            self.cancel_goal()
        except RuntimeError as error:
            self.add_log('operator', f'Could not cancel the operator goal: {error}')
        return published

    def clear_motion_stop(self):
        self.motion_stop_active = False
        self.motion_stop_release_retry_at = 0.0
        try:
            self.motion_stop_pub.publish(Bool(data=False))
            self.motion_stop_published = False
            return True
        except RuntimeError as error:
            self.add_log('operator', f'Software motion stop clear failed: {error}')
            return False

    def command(self, msg):
        data = decode(msg)
        if not data or not identifier(data.get('id')):
            return
        request_id = data['id']
        action = data.get('action')
        if not isinstance(action, str):
            return
        with self.lock:
            if request_id in self.seen:
                return
            self.seen.append(request_id)
            if action == 'robot_stop':
                if self.assert_motion_stop():
                    self.receipt(request_id, True, 'Software motion stop asserted')
                else:
                    self.receipt(request_id, False, 'Software motion stop publish failed; retrying')
                self.publish_status_locked()
                return
            if action == 'robot_resume':
                if self.clear_motion_stop():
                    self.receipt(request_id, True, 'Software motion stop cleared')
                else:
                    self.receipt(request_id, False, 'Software motion stop clear failed')
                self.publish_status_locked()
                return
            if action == 'manual_start' and self.motion_stop_active:
                self.receipt(request_id, False, MOTION_STOP_ACTIVE)
                self.publish_status_locked()
                return
            if action == 'nav_cancel':
                self.receipt(request_id, True, self.cancel_goal())
                self.publish_status_locked()
                return
            if action == 'camera_config':
                self.camera_config = normalize_camera_config(data, self.camera_config)
                self._publish_camera_config_locked()
                self.receipt(
                    request_id,
                    True,
                    f"Camera updated ({self.camera_config['profile']}, {self.camera_config['exposure_mode']})",
                )
                self.publish_status_locked()
                return
            if action == 'goal_send':
                if 'goal_stage_token' in data:
                    token = data['goal_stage_token']
                    if not isinstance(token, str) or token != self.staged_goal_token():
                        self.receipt(request_id, False, 'Staged goal changed; confirm the current goal')
                        self.publish_status_locked()
                        return
                try:
                    self.send_goal()
                    self.receipt(request_id, True, 'Goal sent to Nav2')
                except ValueError as error:
                    self.receipt(request_id, False, str(error))
                self.publish_status_locked()
                return

            # Fast in-process manual lease when stack already runs bridge + twist_mux
            if action == 'manual_start' and self.mode != 'idle' and not self.busy:
                try:
                    result = self.start_manual_fast_locked(data.get('owner'))
                    self.receipt(request_id, True, result)
                except (OSError, RuntimeError, ValueError) as error:
                    self.receipt(request_id, False, str(error))
                self.publish_status_locked()
                return
            if action == 'manual_stop' and not self.processes.running('teleop_base') and not self.busy:
                try:
                    result = self.stop_manual_fast_locked(data.get('owner'))
                    self.receipt(request_id, True, result)
                except (OSError, RuntimeError, ValueError) as error:
                    self.receipt(request_id, False, str(error))
                self.publish_status_locked()
                return

            handlers = {
                'sensors_start': self.start_sensors,
                'sensors_stop': self.stop_sensors,
                'map_start': lambda: self.start_stack('map', data.get('name')),
                'nav_start': lambda: self.start_stack('nav', data.get('name')),
                'nav_mapfree_start': lambda: self.start_stack('nav', 'map_free'),
                'map_save': self.save_map,
                'stop': self.stop_stack,
                'discard': self.discard_map,
                'manual_start': lambda: self.start_manual(data.get('owner')),
                'manual_stop': lambda: self.stop_manual(data.get('owner')),
                'logger_start': self.start_logger,
                'logger_stop': self.stop_logger,
                'camera_start': self.start_camera,
                'camera_stop': self.stop_camera,
            }
            if action not in handlers:
                self.receipt(request_id, False, 'Unknown operator command')
                self.publish_status_locked()
                return
            if self.busy:
                self.receipt(request_id, False, 'Another operation is in progress')
                self.publish_status_locked()
                return
            self.busy = threading.Thread(target=self.operate, args=(request_id, handlers[action]), daemon=True)
            self.busy.start()
            self.publish_status_locked()

    def operate(self, request_id, handler):
        try:
            result = handler()
            with self.lock:
                self.receipt(request_id, True, result)
        except (OSError, RuntimeError, ValueError) as error:
            with self.lock:
                self.receipt(request_id, False, str(error))
            self.add_log('operator', str(error))
        finally:
            with self.lock:
                self.phase_override = None
                self.busy = None
                self._cache_at = 0.0
                self.publish_status_locked()

    def start_sensors(self):
        if self.mode != 'idle' or self.processes.running('stack'):
            raise RuntimeError('Mapping or navigation already manages LiDAR')
        if self.processes.running('sensors'):
            return 'LiDAR preview is already running'
        teleop_running = self.processes.running('teleop_base')
        own_teleop = teleop_running and self.standalone_lock is not None
        if self.external_sensors() or (not own_teleop and (teleop_running or self.owner or self.external_nodes())):
            raise RuntimeError('Another workflow owns the ROS stack or LiDAR')
        fd = self.standalone_lock_fd()
        try:
            with self.lock:
                self.samples.pop(FUSED_LIDAR, None)
                self.sensors_started = time.monotonic()
                self.processes.start('sensors', ['sensors'], {'MID360_STACK_LOCK_FD': str(fd)}, pass_fds=(fd,))
        except (OSError, RuntimeError):
            self.release_standalone_lock_if_unused()
            raise
        self.invalidate_caches()
        return 'LiDAR starting; waiting for both sensors'

    def stop_sensors(self):
        if not self.processes.running('sensors'):
            self.sensors_started = None
            self.release_standalone_lock_if_unused()
            return 'No Foxglove-owned LiDAR preview is running'
        self.sensors_stopping = True
        try:
            self.processes.stop('sensors')
            self.sensors_started = None
            self.sensors_stopped_at = time.monotonic()
        finally:
            self.sensors_stopping = False
            self.release_standalone_lock_if_unused()
            self.invalidate_caches()
        return 'LiDAR preview stopped'

    def sensors_discovering(self, running, cached=False):
        return (self.mode == 'idle' and not running and self.sensors_stopped_at > 0
                and time.monotonic() - self.sensors_stopped_at < 20
                and (self.standalone_lock is not None or not self.stack_busy(cached=cached))
                and (self.processes.running('teleop_base') or not self.external_nodes(cached=cached))
                and self.external_sensors(cached=cached))

    def wait_for_sensor_graph(self):
        deadline = time.monotonic() + 12
        while self.external_sensors():
            if self.done.wait(0.1):
                raise RuntimeError('Operator is shutting down')
            if time.monotonic() >= deadline:
                raise RuntimeError('LiDAR preview stopped; ROS still reports its sensor publishers')

    def start_stack(self, mode, name):
        if not isinstance(name, str) or not MAP_NAME.fullmatch(name):
            raise ValueError('Use a map name with letters, numbers, dots, dashes or underscores')
        if self.mode != 'idle' or self.processes.running('stack'):
            raise RuntimeError('Stop the current mapping or navigation session first')
        if mode == 'map' and name == 'map_free':
            raise ValueError('Use a regular map name for mapping; map_free is for live map-free navigation')
        if mode == 'nav' and name != 'map_free' and not self.map_exists(name):
            raise ValueError('The saved map requires matching PCD, PGM and YAML files')
        if self.processes.running('teleop_base') or self.owner:
            self.stop_manual()
            self.done.wait(0.3)
        had_preview = self.processes.running('sensors')
        if had_preview:
            self.stop_sensors()
            self.wait_for_sensor_graph()
        self.release_standalone_lock_if_unused()
        if self.stack_busy() or self.external_nodes() or self.external_sensors():
            raise RuntimeError('Another terminal owns a ROS stack. Stop it before using Foxglove')
        if self.done.is_set():
            raise RuntimeError('Operator is shutting down')
        try:
            environment = {'FASTLIO_MAP_AUTOSAVE': '0'}
            if mode == 'map' and any(os.path.lexists(self.maps_dir / (name + suffix))
                                     for suffix in MAP_SUFFIXES):
                self.map_stage = Path(tempfile.mkdtemp(prefix=f'.foxglove-{name}-', dir=self.maps_dir)).resolve()
                environment['MID360_MAPS_DIR'] = str(self.map_stage)
            with self.lock:
                self.phase_override = 'starting'
                self.samples.clear()
                self.localized = False
                self.sota_localization = None
                self.sota_localization_at = 0.0
                self.started = time.monotonic()
                self.goal = 'idle'
                self.goal_reason = None
                self.goal_candidate = None
                self.active_goal_pose = None
                self.publish_goal_marker_locked(None, 'delete')
                launch_args = [mode, name, 'use_rviz:=false']
                nav_label = None
                if mode == 'nav':
                    nav_backend = os.environ.get('SENTRY_NAV_BACKEND', 'sota').strip() or 'sota'
                    nav_controller = os.environ.get('SENTRY_NAV_CONTROLLER', 'mpc').strip() or 'mpc'
                    nav_max_speed = os.environ.get('SENTRY_NAV_MAX_SPEED', '0.80').strip() or '0.80'
                    effective_backend = 'sota' if name == 'map_free' else nav_backend
                    launch_args.extend([
                        f'localization_backend:={effective_backend}',
                        'match_mode:=true',
                        f'max_translation_m_s:={nav_max_speed}',
                    ])
                    cfg_name = (
                        'nav2_params_competition.yaml'
                        if nav_controller == 'mpc'
                        else 'nav2_params.yaml'
                    )
                    nav_cfg = Path(__file__).resolve().parents[2] / 'ros2_ws/src/mid360_nav_bringup/config' / cfg_name
                    if nav_cfg.is_file():
                        launch_args.append(f'params_file:={nav_cfg}')
                    ctrl_tag = '50Hz OmniMPC' if nav_controller == 'mpc' else '20Hz MPPI'
                    loc_tag = 'SOTA online SLAM' if name == 'map_free' else (
                        'SOTA BBS+VGICP' if effective_backend == 'sota' else 'legacy ICP'
                    )
                    nav_label = f'{loc_tag} + {ctrl_tag}, {nav_max_speed} m/s cap'
                self.processes.start('stack', launch_args, environment)
                self.mode, self.map_name = mode, name
        except (OSError, RuntimeError):
            self.clear_map_stage()
            if had_preview and not self.done.is_set():
                try:
                    self.start_sensors()
                except (OSError, RuntimeError) as error:
                    self.add_log('sensors', f'Could not restore LiDAR preview: {error}')
            raise
        self.invalidate_caches()
        if self.map_stage is not None:
            return f'Mapping with {name}; saving will replace the previous map'
        if nav_label:
            return f'nav starting with {name} ({nav_label}); waiting for live ROS data'
        return f'{mode} starting with {name}; waiting for live ROS data'

    def clear_map_stage(self):
        staging, self.map_stage = self.map_stage, None
        if staging is not None:
            try:
                shutil.rmtree(staging)
            except OSError as error:
                self.add_log('map', f'Could not clean up temporary map files: {error}')

    def save_map(self):
        if self.mode != 'map' or self.phase() != 'ready':
            raise RuntimeError('Mapping needs live dual-LiDAR and odometry data before saving')
        self.phase_override = 'saving'
        if self.owner or self.processes.running('teleop_base'):
            self.stop_manual()
        staging = self.map_stage
        environment = {'MID360_MAPS_DIR': str(staging)} if staging is not None else None
        self.processes.start('save', ['map-save', self.map_name], environment)
        deadline = time.monotonic() + 120
        while self.processes.running('save') and not self.done.wait(0.1):
            if time.monotonic() >= deadline:
                self.processes.stop('save')
                raise RuntimeError('Map save timed out; mapping remains running')
        if (self.done.is_set() or self.processes.running('save') or self.processes.poll('save') != 0
                or not map_files_exist(staging or self.maps_dir, self.map_name)):
            raise RuntimeError('Map save failed; see the log. Mapping remains running')
        self.invalidate_caches()
        if staging is not None:
            try:
                backup = publish_map(staging, self.maps_dir, self.map_name)
            except (OSError, RuntimeError, ValueError) as error:
                raise RuntimeError(f'Could not replace {self.map_name}; mapping remains running: {error}') from error
            if backup is not None:
                self.add_log('map', f'Archived previous map in {backup}')
                return f'Saved {self.map_name} and archived the previous map'
        return f'Saved {self.map_name} (PCD, PGM, YAML)'

    def stop_stack(self):
        if self.mode != 'map':
            return self.end_stack()
        if self.phase() != 'ready':
            raise RuntimeError('Mapping is not ready to save yet; use Discard to stop without saving')
        saved = self.save_map()
        self.end_stack()
        return f'{saved}; mapping stopped'

    def discard_map(self):
        if self.mode != 'map':
            raise RuntimeError('Only a mapping session can be stopped without saving')
        return self.end_stack()

    def end_stack(self):
        self.phase_override = 'stopping'
        if self.owner or self.processes.running('teleop_base'):
            self.stop_manual()
        with self.lock:
            self.cancel_goal()
        self.processes.stop('stack')
        self.clear_map_stage()
        with self.lock:
            self.mode, self.map_name = 'idle', None
            self.localized = False
            self.goal_epoch += 1
            self.goal_pending = False
            self.goal_handle = None
            self.goal_candidate = None
            self.active_goal_pose = None
            self.goal = 'idle'
            self.goal_reason = None
            self.publish_goal_marker_locked(None, 'delete')
        self.invalidate_caches()
        return 'Stack stopped'

    def _validate_manual_start_locked(self, owner):
        if not identifier(owner):
            raise ValueError('Invalid manual-control owner')
        if self.motion_stop_active:
            raise RuntimeError(MOTION_STOP_ACTIVE)
        if self.owner:
            raise RuntimeError('Manual control is already reserved')
        if 'wasd_web_teleop' in self.get_node_names():
            raise RuntimeError('An existing terminal owns WASD')

    def start_manual_fast_locked(self, owner):
        self._validate_manual_start_locked(owner)
        if self.phase() not in {'starting', 'ready'}:
            raise RuntimeError('Wait for the chassis bridge or stop the failed stack')
        if not self.fresh('/wheel/odom'):
            raise RuntimeError('Waiting for live chassis telemetry')
        now = time.monotonic()
        self.owner = owner
        self.owner_seen = now
        self.teleop_last_drive_at = now
        self.sequence = -1
        self.teleop_axes = (0, 0, 0)
        self.teleop_pitch = 0
        self.teleop_pan = 0
        self._ensure_teleop_timer_locked()
        self.cancel_goal()
        return 'Direct teleop lease granted. Hold a key to move'

    def stop_manual_fast_locked(self, owner=None):
        if owner is not None and self.owner != owner:
            raise RuntimeError('This panel does not own manual control')
        self.owner = None
        self.owner_seen = 0.0
        self._clear_teleop_motion_locked(burst=True)
        return 'Manual control released'

    def start_manual(self, owner):
        with self.lock:
            self._validate_manual_start_locked(owner)
            stack_ready = self.mode != 'idle' and self.phase() in {'starting', 'ready'}
            if stack_ready:
                return self.start_manual_fast_locked(owner)
            if self.mode != 'idle':
                raise RuntimeError('Wait for the chassis bridge or stop the failed stack')

        own_sensors = self.standalone_lock is not None and self.processes.running('sensors')
        if self.external_nodes() or (not own_sensors and self.external_sensors()):
            raise RuntimeError('Another terminal owns the ROS workspace or chassis')
        pass_fds = (self.standalone_lock_fd(),)
        with self.lock:
            self.samples.pop('/wheel/odom', None)
        try:
            with self.lock:
                if self.motion_stop_active:
                    raise RuntimeError(MOTION_STOP_ACTIVE)
                self.processes.start_command(
                    'teleop_base',
                    ['ros2', 'launch', 'mid360_nav_bringup', 'teleop_base.launch.py'],
                    pass_fds=pass_fds,
                )
            deadline = time.monotonic() + 20.0
            while (time.monotonic() < deadline
                   and self.processes.running('teleop_base')
                   and not self.done.is_set()):
                if self.motion_stop_active:
                    raise RuntimeError(MOTION_STOP_ACTIVE)
                nodes = set(self.get_node_names())
                if {'sentry_nav2_bridge', 'twist_mux'}.issubset(nodes) and self.fresh('/wheel/odom'):
                    break
                self.done.wait(0.1)
            else:
                raise RuntimeError('Chassis bridge did not become ready; see the log')
            with self.lock:
                if self.motion_stop_active:
                    raise RuntimeError(MOTION_STOP_ACTIVE)
                now = time.monotonic()
                self.owner = owner
                self.owner_seen = now
                self.teleop_last_drive_at = now
                self.sequence = -1
                self.teleop_axes = (0, 0, 0)
                self.teleop_pitch = 0
                self.teleop_pan = 0
                self.feed_rollers = False
                self.feed_mode = 'stop'
                self.feed_requested_step = None
                self.feed_pending_steps = 0
                self.feed_step_armed_at = 0.0
                self.feed_step_hold_until = 0.0
                self.feed_unjam_clear_until = 0.0
                self._ensure_teleop_timer_locked()
                self.cancel_goal()
        except (OSError, RuntimeError, ValueError):
            self.stop_manual()
            raise
        self.invalidate_caches()
        return 'Direct teleop ready. Hold a key to move'

    def stop_manual(self, owner=None):
        with self.lock:
            if owner is not None and self.owner != owner:
                raise RuntimeError('This panel does not own manual control')
            self.owner = None
            self.owner_seen = 0.0
            self._clear_teleop_motion_locked(burst=True)
        try:
            self.processes.stop('teleop_base')
        finally:
            with self.lock:
                if self.motion_stop_active:
                    self.motion_stop_release_retry_at = (
                        time.monotonic() + MOTION_STOP_RELEASE_RETRY_SECONDS
                    )
                self.release_standalone_lock_if_unused()
                self._cache_at = 0.0
        return 'Manual control released'

    def drive(self, msg):
        data = decode(msg)
        if not data:
            return
        seq = data.get('seq')
        speed = data.get('speed_scale', 0.50)
        if type(speed) not in (int, float) or speed not in MANUAL_SPEEDS:
            return
        axes = tuple(data.get(key) for key in ('forward', 'left', 'turn'))
        pitch = data.get('pitch', 0)  # +1 = head up; MCU enforces stops
        pan = data.get('camera_pan', 0)  # -1 = left (j), +1 = right (l)
        feed_rollers = data.get('feed_rollers', False)
        feed_roller_rpm = data.get('feed_roller_rpm', FEED_DEFAULT_ROLLER_RPM)
        feed_indexer_rpm = data.get('feed_indexer_rpm', None)
        feed_mode = data.get('feed_mode', 'stop')
        feed_step = data.get('feed_step')
        if type(seq) is not int or not all(type(axis) in (int, float) and axis in (-1, 0, 1)
                                           for axis in (*axes, pitch, pan)):
            return
        if type(feed_rollers) is not bool:
            return
        if (type(feed_roller_rpm) not in (int, float)
                or not math.isfinite(feed_roller_rpm)
                or feed_roller_rpm != int(feed_roller_rpm)
                or not (FEED_ROLLER_RPM_MIN <= int(feed_roller_rpm) <= FEED_ROLLER_RPM_MAX)):
            return
        if feed_indexer_rpm is not None:
            if (type(feed_indexer_rpm) not in (int, float)
                    or not math.isfinite(feed_indexer_rpm)
                    or not (FEED_INDEXER_RPM_MIN <= float(feed_indexer_rpm) <= FEED_INDEXER_RPM_MAX)):
                return
        if feed_mode not in ('stop', 'fire', 'unjam'):
            return
        if feed_step is not None and (type(feed_step) is not int or not (0 <= feed_step <= 1_000_000_000)):
            return
        now = time.monotonic()
        with self.lock:
            if (self.motion_stop_active or self.external_estop
                    or not self.owner or self.owner != data.get('owner')
                    or seq <= self.sequence):
                return
            self.sequence = seq
            self.owner_seen = now
            self.teleop_last_drive_at = now
            self.teleop_speed = float(speed)
            if not self.fresh('/wheel/odom') or self.phase_override in {'saving', 'stopping'}:
                self.teleop_axes = (0, 0, 0)
                self.teleop_pitch = 0
                self.teleop_pan = 0
                self.feed_rollers = False
                self.feed_mode = 'stop'
                self.feed_pending_steps = 0
            else:
                self.teleop_axes = (int(axes[0]), int(axes[1]), int(axes[2]))
                self.teleop_pitch = int(pitch)
                self.teleop_pan = int(pan)
                self.feed_rollers = feed_rollers
                self.feed_roller_rpm = int(feed_roller_rpm)
                if feed_indexer_rpm is not None:
                    self.feed_indexer_rpm = float(feed_indexer_rpm)
                self.feed_mode = feed_mode
                if feed_step is not None:
                    if self.feed_requested_step is None:
                        self.feed_requested_step = feed_step
                    elif feed_step > self.feed_requested_step:
                        delta = min(3, feed_step - self.feed_requested_step)
                        self.feed_requested_step = feed_step
                        if self.feed_rollers:
                            self.feed_pending_steps = min(5, self.feed_pending_steps + delta)
                if not self.feed_rollers:
                    self.feed_pending_steps = 0
            # Event-driven immediate publish eliminates 25 ms relay sleep + HTTP hop
            self._ensure_teleop_timer_locked()
            self._publish_teleop_locked(now)

    def start_logger(self):
        if self.processes.running('logger'):
            raise RuntimeError('Logger is already running')
        if subprocess.run(['pgrep', '-f', r'rtt_(ws_bridge|dashboard)\.py'],
                          stdout=subprocess.DEVNULL, check=False).returncode == 0:
            raise RuntimeError('Another terminal is using the RTT logger')
        port = str(LOGGER_PORT)
        self.processes.start('logger', ['logger', '--connect', 'normal', '--ws-host', '127.0.0.1',
                                        '--ws-port', port, '--http-host', '127.0.0.1', '--http-port', port])
        self.rtt.start()
        with self.lock:
            if self.telemetry_timer.is_canceled():
                self.telemetry_timer.reset()
        return 'RTT logger starting; the log will report probe connection'

    def stop_logger(self):
        self.rtt.stop()
        with self.lock:
            self.rtt_frame = None
            self.telemetry_timer.cancel()
        self.processes.stop('logger')
        return 'RTT logger stopped'

    def _publish_camera_config_locked(self):
        try:
            self.camera_config_pub.publish(
                String(data=json.dumps(self.camera_config, separators=(',', ':')))
            )
        except RuntimeError:
            pass

    def observe_camera_status(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(payload, dict):
            return
        with self.lock:
            self.camera_status = payload
            self.camera_status_at = time.monotonic()

    def _camera_summary_locked(self, running):
        now = time.monotonic()
        self._refresh_caches_locked()
        usb = self._cached_camera_usb
        backend = self._cached_camera_backend
        owner = self._cached_vision_owner
        live = (
            self.camera_status
            if running and self.camera_status is not None and (now - self.camera_status_at <= 4.0)
            else None
        )
        if live is not None:
            return dict(
                state=str(live.get('state', 'starting')),
                backend=live.get('backend') or backend,
                usb_detected=bool(live.get('usb_detected', usb['detected'])),
                usb_model=live.get('usb_model') or usb['model'],
                usb_serial=live.get('usb_serial') or usb['serial'],
                usb_vid_pid=live.get('usb_vid_pid') or usb['vid_pid'],
                usb_writable=bool(live.get('usb_writable', usb['writable'])),
                vision_owner=owner,
                native_width=live.get('native_width'),
                native_height=live.get('native_height'),
                output_width=live.get('output_width'),
                output_height=live.get('output_height'),
                pixel_format=live.get('pixel_format'),
                fps=live.get('fps', 0.0),
                bitrate_kbps=live.get('bitrate_kbps', 0.0),
                exposure_mode=live.get('exposure_mode', self.camera_config['exposure_mode']),
                exposure_ms=live.get('exposure_ms', self.camera_config['exposure_ms']),
                gain_db=live.get('gain_db', self.camera_config['gain_db']),
                profile=live.get('profile', self.camera_config['profile']),
                message=live.get('message') or 'Hikrobot camera running',
                hint=live.get('hint'),
                setup_cmd=live.get('setup_cmd'),
            )
        if running:
            state = 'starting'
            message = f"Starting {usb['model'] or 'Hikrobot camera'}…"
            hint = None
            setup_cmd = None
        elif not usb['detected']:
            state = 'no_device'
            message = 'No Hikrobot USB camera detected (VID 2bdf)'
            hint = 'Plug the Hikrobot USB 3.0 camera into the NUC.'
            setup_cmd = None
        elif owner is not None:
            state = 'busy'
            message = f'Camera busy (owned by {owner})'
            hint = 'Stop nyush-rm-vision before starting Foxglove camera preview.'
            setup_cmd = None
        elif not usb['writable']:
            state = 'permission_denied'
            message = f"USB permission needed on {usb['devnode']} ({usb['model']})"
            hint = 'Install the Hikrobot udev rule and Aravis runtime on the NUC.'
            setup_cmd = CAMERA_SETUP_COMMAND
        elif backend is None:
            state = 'missing_driver'
            message = f"{usb['model']} detected, but no USB3 Vision runtime is installed"
            hint = 'Install libaravis-0.8-0 gir1.2-aravis-0.8 (or /opt/MVS).'
            setup_cmd = CAMERA_SETUP_COMMAND
        else:
            state = 'stopped'
            message = f"{usb['model']} ready ({backend.upper()})"
            hint = 'Click Start Camera to stream; USB stays free for nyush-rm-vision while stopped.'
            setup_cmd = None
        return dict(
            state=state,
            backend=backend,
            usb_detected=usb['detected'],
            usb_model=usb['model'],
            usb_serial=usb['serial'],
            usb_vid_pid=usb['vid_pid'],
            usb_writable=usb['writable'],
            vision_owner=owner,
            native_width=None,
            native_height=None,
            output_width=None,
            output_height=None,
            pixel_format=None,
            fps=0.0,
            bitrate_kbps=0.0,
            exposure_mode=self.camera_config['exposure_mode'],
            exposure_ms=self.camera_config['exposure_ms'],
            gain_db=self.camera_config['gain_db'],
            profile=self.camera_config['profile'],
            message=message,
            hint=hint,
            setup_cmd=setup_cmd,
        )

    def start_camera(self):
        if self.processes.running('camera'):
            return 'Hikrobot camera is already streaming'
        usb = probe_hikrobot_usb()
        backend, _ = detect_camera_backend()
        owner = vision_process_owner()
        with self.lock:
            self._cached_camera_usb = usb
            self._cached_camera_backend = backend
            self._cached_vision_owner = owner
            self._camera_probe_at = time.monotonic()
            cfg = dict(self.camera_config)
        if not usb['detected']:
            raise RuntimeError('No Hikrobot USB camera detected (VID 2bdf)')
        if owner is not None:
            raise RuntimeError(f'Camera is busy (owned by {owner}); stop nyush-rm-vision first')
        if not usb['writable']:
            raise RuntimeError(f"USB permission denied on {usb['devnode']}; run the Hikrobot udev/Aravis setup command first")
        if backend is None:
            raise RuntimeError('No USB3 Vision runtime found; install libaravis-0.8-0 gir1.2-aravis-0.8 or /opt/MVS')
        script = Path(__file__).resolve().parent / 'hik_camera_node.py'
        cmd = [
            sys.executable, '-u', str(script),
            '--profile', str(cfg['profile']),
            '--exposure-mode', str(cfg['exposure_mode']),
            '--exposure-ms', str(cfg['exposure_ms']),
            '--gain-db', str(cfg['gain_db']),
        ]
        with self.lock:
            self.camera_status = None
            self.camera_status_at = 0.0
            self.processes.start_command('camera', cmd)
            self._publish_camera_config_locked()
        self.invalidate_caches()
        return f"Hikrobot camera starting ({usb['model']}, {backend.upper()})"

    def stop_camera(self):
        if not self.processes.running('camera'):
            return 'Hikrobot camera is not running'
        self.processes.stop('camera', grace=4)
        with self.lock:
            self.camera_status = None
            self.camera_status_at = 0.0
        self.invalidate_caches()
        return 'Hikrobot camera stopped (USB released)'

    def valid_pose(self, message, pose):
        return (self.mode == 'nav' and message.header.frame_id == 'map'
                and all(math.isfinite(value) for value in
                        (pose.position.x, pose.position.y, pose.position.z, pose.orientation.x,
                         pose.orientation.y, pose.orientation.z, pose.orientation.w))
                and abs(math.sqrt(sum(getattr(pose.orientation, axis)**2 for axis in 'xyzw')) - 1) < 0.01)

    def stage_goal(self, msg):
        with self.lock:
            if not self.motion_stop_active and self.valid_pose(msg, msg.pose):
                self.goal_candidate = msg
                self.goal_reason = None
                self.message = 'Goal staged. Press Execute goal after checking the 3D marker'
                self.publish_goal_marker_locked(msg, 'staged')
                self.publish_status_locked()

    def staged_goal_token(self):
        if self.goal_candidate is None:
            return None
        stamp = self.goal_candidate.header.stamp
        return f'{stamp.sec}:{stamp.nanosec}'

    def seed_pose(self, msg):
        with self.lock:
            if self.mode == 'nav' and self.map_name == 'map_free':
                self.message = 'Map-free navigation uses live odometry; no prior map pose estimate needed'
                self.publish_status_locked()
                return
            if (self.valid_pose(msg, msg.pose.pose) and self.phase() in {'starting', 'ready'}
                    and all(math.isfinite(value) for value in msg.pose.covariance)):
                self.cancel_goal()
                self.localized = False
                msg.header.stamp = self.get_clock().now().to_msg()
                self.initialpose_pub.publish(msg)
                self.message = 'Initial pose sent to SOTA BBS+VGICP; waiting for localization'
                self.publish_status_locked()

    def send_goal(self):
        if self.motion_stop_active:
            raise ValueError(MOTION_STOP_ACTIVE)
        if (self.mode != 'nav' or self.phase() != 'ready' or not self.fresh('/wheel/odom')
                or self.owner or self.busy):
            raise ValueError('Goal requires live navigation and chassis telemetry with manual control released')
        if self.goal_pending or self.goal_handle:
            raise ValueError('Cancel the active goal first')
        if self.goal_candidate is None:
            raise ValueError('Choose a goal with the Foxglove 3D 2D Pose tool first')
        pose = self.goal_candidate
        self.goal_candidate = None
        self.active_goal_pose = pose
        pose.header.stamp = self.get_clock().now().to_msg()
        self.goal_pending, self.cancel_on_accept = True, False
        self.goal = 'sending'
        self.goal_reason = None
        self.nav_warnings.clear()
        self.publish_goal_marker_locked(pose, 'active')
        future = self.goal_client.send_goal_async(NavigateToPose.Goal(pose=pose))
        epoch = self.goal_epoch
        future.add_done_callback(lambda result: self.goal_response(result, epoch))

    def goal_response(self, future, epoch):
        with self.lock:
            if epoch != self.goal_epoch:
                return
            self.goal_pending = False
            try:
                handle = future.result()
            except Exception as error:
                self.add_log('navigation', f'Goal request failed: {error}')
                self.goal = 'rejected'
                self.active_goal_pose = None
                self.publish_goal_marker_locked(self.goal_candidate, 'staged' if self.goal_candidate else 'delete')
                self.publish_status_locked()
                return
            if not handle or not handle.accepted:
                self.goal = 'rejected'
                self.active_goal_pose = None
                self.publish_goal_marker_locked(self.goal_candidate, 'staged' if self.goal_candidate else 'delete')
                self.publish_status_locked()
                return
            self.goal_handle = handle
            self.goal = 'active'
            handle.get_result_async().add_done_callback(lambda result: self.goal_result(result, epoch))
            if self.cancel_on_accept or self.mode != 'nav':
                self.cancel_goal()
            self.publish_status_locked()

    def goal_result(self, future, epoch):
        with self.lock:
            if epoch != self.goal_epoch:
                return
            self.goal_handle = None
            self.active_goal_pose = None
            try:
                status = future.result().status
            except Exception as error:
                self.add_log('navigation', f'Goal result unavailable: {error}')
                status = GoalStatus.STATUS_UNKNOWN
            self.goal = {GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                         GoalStatus.STATUS_CANCELED: 'canceled'}.get(status, 'aborted')
            if self.goal == 'aborted':
                self.goal_reason = nav_failure_reason(list(self.nav_warnings))
                self.message = f'Goal failed: {self.goal_reason}'
                self.add_log('navigation', self.message)
            self.publish_goal_marker_locked(self.goal_candidate, 'staged' if self.goal_candidate else 'delete')
            self.publish_status_locked()

    def observe_health(self, msg):
        try:
            health = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(health, dict):
            return
        with self.lock:
            self.health, self.health_at = health, time.monotonic()

    def observe_rosout(self, msg):
        # Log.level is a ROS `byte`: rclpy may hand it (and Log.WARN) over as bytes.
        level = lambda value: value[0] if isinstance(value, (bytes, bytearray)) else int(value)
        if level(msg.level) < level(Log.WARN) or msg.name not in NAV_REASON_NODES:
            return
        with self.lock:
            if self.goal_pending or self.goal_handle:
                self.nav_warnings.append((msg.name, msg.msg))

    def cancel_goal(self):
        self.goal_candidate = None
        self.active_goal_pose = None
        self.cancel_on_accept = True
        self.publish_goal_marker_locked(None, 'delete')
        if self.goal_handle:
            self.goal = 'canceling'
            self.goal_handle.cancel_goal_async()
            return 'Goal cancellation requested'
        return 'Staged goal cleared'

    def publish_status_locked(self):
        if self.done.is_set():
            return
        sensors_running = self.processes.running('sensors')
        phase = self.phase(cached=True)
        display_pose = self.goal_candidate or self.active_goal_pose
        goal_target = None
        if self.goal_candidate:
            p = self.goal_candidate.pose.position
            goal_target = f'{p.x:.2f}, {p.y:.2f} m'
        status = dict(
            mode=self.mode,
            phase=phase,
            map=self.map_name,
            maps=self.available_maps(cached=True),
            manual=self.owner is not None,
            manual_owner=self.owner,
            direct_teleop_supported=True,
            logger=self.processes.running('logger'),
            logger_attached=self.rtt.connected,
            serial=self.fresh('/wheel/odom'),
            localized=bool(self.localized),
            sota_localization=(
                self.sota_localization
                if time.monotonic() - self.sota_localization_at <= 3.0
                else None
            ),
            map_free_supported=True,
            lidar_live=self.fresh(FUSED_LIDAR),
            lidar_age_ms=self.sample_age_ms(FUSED_LIDAR),
            odom_live=self.fresh('/odom'),
            busy=self.busy is not None,
            sensors_supported=True,
            sensors_running=sensors_running,
            standalone_parallel_supported=True,
            sensors_phase=self.sensors_phase(sensors_running, cached=True),
            sensors_discovering=self.sensors_discovering(sensors_running, cached=True),
            manual_speed_supported=True,
            head_pitch_supported=True,
            camera_pan_supported=True,
            feed_control_supported=True,
            camera_supported=True,
            camera_running=self.processes.running('camera'),
            camera=self._camera_summary_locked(self.processes.running('camera')),
            motion_stop_supported=True,
            motion_stop_active=self.motion_stop_active,
            motion_stop_published=self.motion_stop_published,
            goal=self.goal,
            goal_target=goal_target,
            goal_pose=pose_summary(display_pose),
            goal_stage_token=self.staged_goal_token(),
            goal_reason=self.goal_reason,
            health=self.health if time.monotonic() - self.health_at <= 1.0 else None,
            message=self.message,
            receipts=list(self.receipts.values()),
        )
        try:
            self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
        except RuntimeError:
            pass

    def tick(self):
        with self.lock:
            if self.motion_stop_active:
                self.publish_motion_stop()
            if not self.busy:
                self.release_standalone_lock_if_unused()
                now = time.monotonic()
                teleop_running = self.processes.running('teleop_base')
                if self.owner is not None:
                    bridge_lost = (self.mode == 'idle' and not teleop_running)
                    lease_expired = now - self.owner_seen > 2.5
                    if bridge_lost or lease_expired:
                        if teleop_running:
                            self.busy = threading.Thread(
                                target=self.operate,
                                args=(secrets.token_hex(12), self.stop_manual),
                                daemon=True,
                            )
                            self.busy.start()
                        else:
                            self.stop_manual_fast_locked()
                elif (self.motion_stop_active
                      and now >= self.motion_stop_release_retry_at
                      and teleop_running):
                    self.busy = threading.Thread(
                        target=self.operate,
                        args=(secrets.token_hex(12), self.stop_manual),
                        daemon=True,
                    )
                    self.busy.start()
            self.publish_status_locked()
            for _ in range(min(len(self.logs), 20)):
                source, text = self.logs.popleft()
                self.log_pub.publish(String(data=json.dumps(dict(source=source, text=text), ensure_ascii=False)))

    def close(self):
        self.done.set()
        if self.busy:
            self.busy.join(timeout=3)
        self.stop_manual()
        self.stop_camera()
        self.stop_logger()
        try:
            self.processes.close()
            self.clear_map_stage()
        finally:
            self.release_standalone_lock_if_unused()


def run(project, workspace):
    shutdown = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: shutdown.set())
    node = Operator(project, workspace)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not shutdown.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.25)
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    project = Path(__file__).resolve().parents[2]
    workspace = Path(os.environ['ROBOT_WS']).resolve()
    with (workspace / '.foxglove-operator.lock').open('ab') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('A Foxglove operator is already running in this workspace') from None
        run(project, workspace)


if __name__ == '__main__':
    main()
