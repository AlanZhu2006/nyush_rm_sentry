#!/usr/bin/env python3
"""Run the NUC's fixed operator workflows behind a local Foxglove Bridge."""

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
import subprocess
import tempfile
import threading
import time
from urllib.parse import urlencode
from urllib.request import Request, urlopen

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, Float64, Float64MultiArray, String

from logger_feed import LoggerFeed
from map_artifacts import MAP_NAME, MAP_SUFFIXES, map_files_exist, publish_map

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
from processes import ProcessManager


PREFIX = '/sentry/operator'
IDENTIFIER = re.compile(r'[A-Za-z0-9_-]{8,100}')
WASD_PORT = 18088
LOGGER_PORT = 18765
FUSED_LIDAR = '/lidar/points_fused'
SENSOR_NODES = {'livox_lidar_publisher', 'dual_mid360_fusion', 'livox_secondary_mount'}
MANUAL_SPEEDS = (0.20, 0.35, 0.50)
MOTION_STOP_ACTIVE = 'Software motion stop is active'
MOTION_STOP_RELEASE_RETRY_SECONDS = 2.0


def decode(message):
    try:
        value = json.loads(message.data) if len(message.data) <= 2048 else None
    except (ValueError, RecursionError):
        return None
    return value if isinstance(value, dict) else None


def identifier(value):
    return isinstance(value, str) and IDENTIFIER.fullmatch(value) is not None


class Operator(Node):
    def __init__(self, project, workspace):
        super().__init__('sentry_foxglove_operator')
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
        self.owner = None
        self.owner_seen = 0.0
        self.sequence = -1
        self.claimed = None
        self.pending_drive = None
        self.was_token = None
        self.motion_stop_active = False
        self.motion_stop_published = False
        self.motion_stop_release_retry_at = 0.0
        self.samples = {}
        self.localized = False
        self.goal_candidate = None
        self.goal_pending = False
        self.cancel_on_accept = False
        self.goal_handle = None
        self.goal_epoch = 0
        self.goal = 'idle'
        self.goal_reason = None
        self.nav_warnings = deque(maxlen=40)
        self.health = None
        self.health_at = 0.0
        self.goal_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self.status_pub = self.create_publisher(String, f'{PREFIX}/status', 1)
        self.log_pub = self.create_publisher(String, f'{PREFIX}/log', 20)
        self.motion_stop_pub = self.create_publisher(Bool, '/emergency_stop', 1)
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
        self.create_subscription(Log, '/rosout', self.observe_rosout, 100)
        for topic, kind in (('/odom', Odometry), ('/wheel/odom', Odometry), ('/scan', LaserScan),
                            (FUSED_LIDAR, PointCloud2)):
            self.create_subscription(
                kind, topic, lambda msg, topic=topic: self.observe(topic, msg), qos_profile_sensor_data,
            )
        self.create_subscription(
            Bool, '/icp_probe/ready', self.observe_localized,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(0.25, self.tick)
        self.create_timer(0.05, self.publish_telemetry)
        self.relay = threading.Thread(target=self.relay_drive, daemon=True)
        self.relay.start()

    def add_log(self, source, text):
        with self.lock:
            # The existing WASD banner includes its local HTTP token.
            if self.was_token:
                text = text.replace(self.was_token, '[redacted]')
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

    def observe(self, topic, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        previous_stamp, _ = self.samples.get(topic, (0, 0.0))
        if stamp_ns > previous_stamp:
            self.samples[topic] = stamp_ns, time.monotonic()

    def observe_localized(self, msg):
        self.localized = bool(msg.data)

    def fresh(self, topic, since=None):
        _, arrived = self.samples.get(topic, (0, 0.0))
        return arrived > (self.started if since is None else since) and time.monotonic() - arrived < 0.9

    def map_exists(self, name):
        return map_files_exist(self.maps_dir, name)

    def available_maps(self):
        return sorted(path.stem for path in self.maps_dir.glob('*.yaml')
                      if MAP_NAME.fullmatch(path.stem) and self.map_exists(path.stem))

    def stack_busy(self):
        try:
            with self.stack_lock.open('rb') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return False
        except FileNotFoundError:
            return False
        except OSError:
            return True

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
                self.processes.running('sensors') or self.processes.running('wasd')
            ):
                # Close our reference. Children keep the same lock while alive.
                self.standalone_lock.close()
                self.standalone_lock = None

    def external_nodes(self):
        names = set(self.get_node_names())
        return bool(names & {'sentry_nav2_bridge', 'twist_mux', 'wasd_web_teleop'})

    def external_sensors(self):
        return bool(SENSOR_NODES.intersection(self.get_node_names())) or self.count_publishers(FUSED_LIDAR) > 0

    def sensors_phase(self, running):
        if self.sensors_stopping:
            return 'stopping'
        if running:
            since = self.sensors_started
            if since is not None and self.fresh(FUSED_LIDAR, since):
                return 'ready'
            return 'fault' if since is not None and time.monotonic() - since > 15 else 'starting'
        if self.mode != 'idle':
            return 'idle'
        if (self.standalone_lock is None and self.stack_busy()) or self.external_sensors():
            return 'external'
        if not self.processes.running('wasd') and self.external_nodes():
            return 'external'
        return 'fault' if self.sensors_started is not None else 'idle'

    def phase(self):
        if self.phase_override:
            return self.phase_override
        if self.mode == 'idle':
            if not (self.processes.running('wasd') or self.processes.running('sensors')):
                if self.stack_busy() or self.external_nodes() or self.external_sensors():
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
        self.pending_drive = None
        # Invalidates incoming drive messages now while retaining the claimed
        # WASD lease details for the asynchronous release in tick().
        self.owner = None
        self.owner_seen = 0.0
        published = self.publish_motion_stop()
        try:
            self.cancel_goal()
        except RuntimeError as error:
            self.add_log('operator', f'Could not cancel the operator goal: {error}')
        return published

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
                return
            if action == 'manual_start' and self.motion_stop_active:
                self.receipt(request_id, False, MOTION_STOP_ACTIVE)
                return
            if action == 'nav_cancel':
                self.receipt(request_id, True, self.cancel_goal())
                return
            if action == 'goal_send':
                if 'goal_stage_token' in data:
                    token = data['goal_stage_token']
                    if not isinstance(token, str) or token != self.staged_goal_token():
                        self.receipt(request_id, False, 'Staged goal changed; confirm the current goal')
                        return
                try:
                    self.send_goal()
                    self.receipt(request_id, True, 'Goal sent to Nav2')
                except ValueError as error:
                    self.receipt(request_id, False, str(error))
                return
            handlers = {
                'sensors_start': self.start_sensors,
                'sensors_stop': self.stop_sensors,
                'map_start': lambda: self.start_stack('map', data.get('name')),
                'nav_start': lambda: self.start_stack('nav', data.get('name')),
                'map_save': self.save_map,
                'stop': self.stop_stack,
                'discard': self.discard_map,
                'manual_start': lambda: self.start_manual(data.get('owner')),
                'manual_stop': lambda: self.stop_manual(data.get('owner')),
                'logger_start': self.start_logger,
                'logger_stop': self.stop_logger,
            }
            if action not in handlers:
                self.receipt(request_id, False, 'Unknown operator command')
                return
            if self.busy:
                self.receipt(request_id, False, 'Another operation is in progress')
                return
            self.busy = threading.Thread(target=self.operate, args=(request_id, handlers[action]), daemon=True)
            self.busy.start()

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

    def start_sensors(self):
        if self.mode != 'idle' or self.processes.running('stack'):
            raise RuntimeError('Mapping or navigation already manages LiDAR')
        if self.processes.running('sensors'):
            return 'LiDAR preview is already running'
        wasd_running = self.processes.running('wasd')
        own_wasd = wasd_running and self.standalone_lock is not None
        if self.external_sensors() or (not own_wasd and (wasd_running or self.owner or self.external_nodes())):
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
        return 'LiDAR preview stopped'

    def sensors_discovering(self, running):
        return (self.mode == 'idle' and not running and self.sensors_stopped_at > 0
                and time.monotonic() - self.sensors_stopped_at < 20
                and (self.standalone_lock is not None or not self.stack_busy())
                and (self.processes.running('wasd') or not self.external_nodes())
                and self.external_sensors())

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
        if mode == 'nav' and not self.map_exists(name):
            raise ValueError('The saved map requires matching PCD, PGM and YAML files')
        if self.processes.running('wasd') or self.owner:
            self.stop_manual()
            self.done.wait(0.5)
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
                self.started = time.monotonic()
                self.goal = 'idle'
                self.processes.start('stack', [mode, name, 'use_rviz:=false'], environment)
                self.mode, self.map_name = mode, name
        except (OSError, RuntimeError):
            self.clear_map_stage()
            if had_preview and not self.done.is_set():
                try:
                    self.start_sensors()
                except (OSError, RuntimeError) as error:
                    self.add_log('sensors', f'Could not restore LiDAR preview: {error}')
            raise
        if self.map_stage is not None:
            return f'Mapping with {name}; saving will replace the previous map'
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
        if self.owner or self.processes.running('wasd'):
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
        saved = self.save_map()
        try:
            self.end_stack()
        except (OSError, RuntimeError) as error:
            raise RuntimeError(f'{saved}. Could not stop mapping: {error}') from error
        return f'{saved}. Mapping stopped'

    def discard_map(self):
        if self.mode != 'map':
            raise RuntimeError('Only a mapping session can be stopped without saving')
        return self.end_stack()

    def end_stack(self):
        self.phase_override = 'stopping'
        if self.owner or self.processes.running('wasd'):
            self.stop_manual()
        with self.lock:
            self.cancel_goal()
        self.processes.stop('stack')
        self.clear_map_stage()
        with self.lock:
            self.mode, self.map_name = 'idle', None
            self.goal_epoch += 1
            self.goal_pending = False
            self.goal_handle = None
            self.goal = 'idle'
        return 'Stack stopped'

    def wasd_request(self, action, data, token):
        query = urlencode({'token': token})
        req = Request(f'http://127.0.0.1:{WASD_PORT}/api/{action}?{query}',
                      data=json.dumps(data).encode(), headers={'Content-Type': 'application/json'})
        with urlopen(req, timeout=0.2) as response:
            return json.load(response)

    def start_manual(self, owner):
        if not identifier(owner):
            raise ValueError('Invalid manual-control owner')
        if self.motion_stop_active:
            raise RuntimeError(MOTION_STOP_ACTIVE)
        if self.owner:
            raise RuntimeError('Manual control is already reserved')
        stack_ready = self.mode != 'idle' and self.phase() in {'starting', 'ready'}
        if not (self.mode == 'idle' or stack_ready):
            raise RuntimeError('Wait for the chassis bridge or stop the failed stack')
        if 'wasd_web_teleop' in self.get_node_names():
            raise RuntimeError('An existing terminal owns WASD')
        if stack_ready and not self.fresh('/wheel/odom'):
            raise RuntimeError('Waiting for live chassis telemetry')
        pass_fds = ()
        if not stack_ready:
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
                self.was_token = secrets.token_urlsafe(24)
                self.processes.start('wasd', ['wasd', '--host', '127.0.0.1', '--port', str(WASD_PORT),
                                              '--token', self.was_token], pass_fds=pass_fds)
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline and self.processes.running('wasd') and not self.done.is_set():
                if self.motion_stop_active:
                    raise RuntimeError(MOTION_STOP_ACTIVE)
                try:
                    if self.wasd_request('claim', {'client': owner}, self.was_token)['ok']:
                        break
                except (OSError, ValueError):
                    pass
                self.done.wait(0.15)
            else:
                raise RuntimeError('WASD did not become ready; see the log')
            with self.lock:
                self.claimed = owner
                if self.motion_stop_active:
                    raise RuntimeError(MOTION_STOP_ACTIVE)
                self.owner = owner
                self.owner_seen = time.monotonic()
                self.sequence = -1
                self.cancel_goal()
        except (OSError, RuntimeError, ValueError):
            self.stop_manual()
            raise
        return 'Manual control reserved. Hold a direction to move'

    def stop_manual(self, owner=None):
        with self.lock:
            if owner is not None and self.owner != owner:
                raise RuntimeError('This panel does not own manual control')
            old_owner, token = self.claimed, self.was_token
            self.owner = self.claimed = self.pending_drive = None
        if old_owner and token:
            try:
                self.wasd_request('release', {'client': old_owner}, token)
            except (OSError, ValueError):
                pass  # The WASD watchdog also expires the lease.
        try:
            self.processes.stop('wasd')
        finally:
            with self.lock:
                self.was_token = None
                if self.motion_stop_active:
                    self.motion_stop_release_retry_at = (
                        time.monotonic() + MOTION_STOP_RELEASE_RETRY_SECONDS
                    )
                self.release_standalone_lock_if_unused()
        return 'Manual control released'

    def drive(self, msg):
        data = decode(msg)
        if not data:
            return
        seq = data.get('seq')
        speed = data.get('speed_scale', 0.50)
        if type(speed) not in (int, float) or speed not in MANUAL_SPEEDS:
            return
        axes = [data.get(key) for key in ('forward', 'left', 'turn')]
        pitch = data.get('pitch', 0)  # +1 = head up; the MCU enforces the pitch limits
        pan = data.get('camera_pan', 0)  # head yaw: -1 = left (j), +1 = right (l)
        if type(seq) is not int or not all(type(axis) in (int, float) and axis in (-1, 0, 1)
                                           for axis in (*axes, pitch, pan)):
            return
        now = time.monotonic()
        with self.lock:
            if (self.motion_stop_active or not self.owner or self.owner != data.get('owner')
                    or seq <= self.sequence):
                return
            self.sequence = seq
            self.owner_seen = now
            if not self.fresh('/wheel/odom') or self.phase_override in {'saving', 'stopping'}:
                axes = [0, 0, 0]
                pitch = pan = 0
            keys = [pair[axis < 0] for pair, axis in zip(('ws', 'ad', 'qe', 'ik'), (*axes, pitch)) if axis]
            armed = bool(keys)
            if pan:
                keys.append('j' if pan < 0 else 'l')  # teleop drops it at the yaw limit
            self.pending_drive = (now, self.was_token, {
                'client': self.owner, 'sequence': seq, 'armed': armed, 'keys': keys, 'speed_scale': speed,
                'head_yaw_armed': bool(pan),
            })

    def relay_drive(self):
        while not self.done.wait(0.025):
            with self.lock:
                pending = self.pending_drive
                self.pending_drive = None
            if not pending:
                continue
            received, token, payload = pending
            if self.motion_stop_active or time.monotonic() - received > 0.2 or token is None:
                continue
            try:
                self.wasd_request('control', payload, token)
            except (OSError, ValueError):
                with self.lock:
                    if self.owner == payload['client'] and self.was_token == token:
                        self.owner_seen = 0.0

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
        return 'RTT logger starting; the log will report probe connection'

    def stop_logger(self):
        self.rtt.stop()
        with self.lock:
            self.rtt_frame = None
        self.processes.stop('logger')
        return 'RTT logger stopped'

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
                self.message = 'Goal staged. Press Send goal after checking the location'

    def staged_goal_token(self):
        if self.goal_candidate is None:
            return None
        stamp = self.goal_candidate.header.stamp
        return f'{stamp.sec}:{stamp.nanosec}'

    def seed_pose(self, msg):
        if (self.valid_pose(msg, msg.pose.pose) and self.phase() in {'starting', 'ready'}
                and all(math.isfinite(value) for value in msg.pose.covariance)):
            self.cancel_goal()
            self.localized = False
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initialpose_pub.publish(msg)
            self.message = 'Initial pose sent to ICP; waiting for localization'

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
        pose.header.stamp = self.get_clock().now().to_msg()
        self.goal_pending, self.cancel_on_accept = True, False
        self.goal = 'sending'
        self.goal_reason = None
        self.nav_warnings.clear()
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
                return
            if not handle or not handle.accepted:
                self.goal = 'rejected'
                return
            self.goal_handle = handle
            self.goal = 'active'
            handle.get_result_async().add_done_callback(lambda result: self.goal_result(result, epoch))
            if self.cancel_on_accept or self.mode != 'nav':
                self.cancel_goal()

    def goal_result(self, future, epoch):
        with self.lock:
            if epoch != self.goal_epoch:
                return
            self.goal_handle = None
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

    def observe_health(self, msg):
        try:
            health = json.loads(msg.data)
        except ValueError:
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
        self.cancel_on_accept = True
        if self.goal_handle:
            self.goal = 'canceling'
            self.goal_handle.cancel_goal_async()
            return 'Goal cancellation requested'
        return 'Staged goal cleared'

    def tick(self):
        with self.lock:
            if self.motion_stop_active:
                self.publish_motion_stop()
            if not self.busy:
                self.release_standalone_lock_if_unused()
                now = time.monotonic()
                wasd_running = ((self.owner is not None or self.motion_stop_active)
                                and self.processes.running('wasd'))
                manual_expired = self.owner and (not wasd_running or now - self.owner_seen > 2.5)
                # Check only our managed process so a failed teardown can be
                # retried after stop_manual() has revoked the lease.
                stop_release_due = (self.motion_stop_active and now >= self.motion_stop_release_retry_at
                                    and (self.claimed is not None or wasd_running))
                if stop_release_due or manual_expired:
                    self.busy = threading.Thread(
                        target=self.operate, args=(secrets.token_hex(12), self.stop_manual), daemon=True,
                    )
                    self.busy.start()
            sensors_running = self.processes.running('sensors')
            phase = self.phase()
            goal_target = None
            if self.goal_candidate:
                p = self.goal_candidate.pose.position
                goal_target = f'{p.x:.2f}, {p.y:.2f} m'
            status = dict(mode=self.mode, phase=phase, map=self.map_name, maps=self.available_maps(),
                          manual=self.owner is not None, manual_owner=self.owner,
                          logger=self.processes.running('logger'), logger_attached=self.rtt.connected,
                          serial=self.fresh('/wheel/odom'), busy=self.busy is not None,
                          sensors_supported=True, sensors_running=sensors_running,
                          standalone_parallel_supported=True,
                          sensors_phase=self.sensors_phase(sensors_running),
                          sensors_discovering=self.sensors_discovering(sensors_running),
                          manual_speed_supported=True, head_pitch_supported=True,
                          camera_pan_supported=True,
                          motion_stop_supported=True, motion_stop_active=self.motion_stop_active,
                          motion_stop_published=self.motion_stop_published,
                          goal=self.goal, goal_target=goal_target, goal_stage_token=self.staged_goal_token(),
                          goal_reason=self.goal_reason,
                          health=self.health if time.monotonic() - self.health_at <= 1.0 else None,
                          message=self.message,
                          receipts=list(self.receipts.values()))
            self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
            for _ in range(min(len(self.logs), 20)):
                source, text = self.logs.popleft()
                self.log_pub.publish(String(data=json.dumps(dict(source=source, text=text), ensure_ascii=False)))

    def close(self):
        self.done.set()
        if self.busy:
            self.busy.join(timeout=3)
        self.stop_manual()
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
    try:
        while not shutdown.is_set():
            rclpy.spin_once(node, timeout_sec=0.15)
    finally:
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
