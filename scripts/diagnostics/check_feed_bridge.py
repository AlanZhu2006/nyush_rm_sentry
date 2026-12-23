#!/usr/bin/env python3
"""Host tests for feed bridge E-Stop dominance (P0), JSON validation (P1),
0x83 bit 6 decoding, and operator null-MCU / explicit fault-clear safety.
"""
from __future__ import annotations

import json
import struct
import sys
import time
import types
import unittest
from pathlib import Path
from unittest import mock

REPO = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO / "ros2_ws" / "src" / "mid360_nav_bringup" / "scripts"
FOXGLOVE_DIR = REPO / "ros2_ws" / "foxglove"
sys.path.insert(0, str(SCRIPTS_DIR))


def _load_bridge_module():
    """Import sentry_nav2_bridge with lightweight ROS 2 stubs if rclpy isn't sourced."""
    try:
        import sentry_nav2_bridge  # noqa: F401
        return sys.modules["sentry_nav2_bridge"]
    except ImportError:
        pass

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_qos = types.ModuleType("rclpy.qos")

    class _Node:
        pass

    class _QoSProfile:
        def __init__(self, **kw):
            self.kw = kw

    class _Durability:
        TRANSIENT_LOCAL = 1

    class _Reliability:
        RELIABLE = 1

    rclpy_node.Node = _Node
    rclpy_qos.QoSProfile = _QoSProfile
    rclpy_qos.DurabilityPolicy = _Durability
    rclpy_qos.ReliabilityPolicy = _Reliability

    geom = types.ModuleType("geometry_msgs")
    geom_msg = types.ModuleType("geometry_msgs.msg")

    class _Vec3:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    class _Twist:
        def __init__(self):
            self.linear = _Vec3()
            self.angular = _Vec3()

    geom_msg.Twist = _Twist
    geom_msg.Vector3 = _Vec3

    nav = types.ModuleType("nav_msgs")
    nav_msg = types.ModuleType("nav_msgs.msg")
    nav_msg.Odometry = type("Odometry", (), {})

    std = types.ModuleType("std_msgs")
    std_msg = types.ModuleType("std_msgs.msg")

    class _ValMsg:
        def __init__(self, data=None):
            self.data = data

    std_msg.Bool = _ValMsg
    std_msg.Float64 = _ValMsg
    std_msg.Float64MultiArray = _ValMsg
    std_msg.String = _ValMsg
    std_msg.UInt8 = _ValMsg
    std.msg = std_msg

    for name, mod in [
        ("rclpy", rclpy_mod),
        ("rclpy.node", rclpy_node),
        ("rclpy.qos", rclpy_qos),
        ("geometry_msgs", geom),
        ("geometry_msgs.msg", geom_msg),
        ("nav_msgs", nav),
        ("nav_msgs.msg", nav_msg),
        ("std_msgs", std),
        ("std_msgs.msg", std_msg),
    ]:
        sys.modules.setdefault(name, mod)

    import sentry_nav2_bridge
    return sentry_nav2_bridge


bridge_mod = _load_bridge_module()
from sentry_vision_transport import SharedVisionTransport, RELEASE  # noqa: E402


class _FakeSerial:
    def __init__(self):
        self.written: list[bytes] = []
        self.in_waiting = 0

    def write(self, data: bytes) -> int:
        self.written.append(bytes(data))
        return len(data)

    def read(self, n: int) -> bytes:
        return b""


class _FakeParam:
    def __init__(self, value):
        self.value = value


def _make_bridge():
    b = object.__new__(bridge_mod.SentryNav2Bridge)
    b._serial = _FakeSerial()
    b._serial_port = "/dev/fake"
    b._vision = SharedVisionTransport(None)
    b._command_sequence = 0
    b._emergency_stop = False
    b._estop_latched = False
    b._estop_volatile = False
    b._latest_twist = bridge_mod.Twist()
    b._last_twist_monotonic = None
    b._world_frame = False
    b._control_flags = 0
    b._latest_gimbal = bridge_mod.Vector3()
    b._last_gimbal_monotonic = None
    b._latest_feed = None
    b._last_feed_monotonic = None
    b._feed_active_on_wire = False
    b._feed_stop_burst = 0
    b._health = None
    b._health_monotonic = None
    b._params = {
        "command_timeout_s": 0.3,
        "max_translation_m_s": 2.8,
        "max_angular_rad_s": 8.0,
    }
    b.get_parameter = lambda k: _FakeParam(b._params[k])
    b._disconnect_serial = lambda reason: setattr(b, "_disconnected_reason", reason)
    return b


class FeedBridgeSafetyTest(unittest.TestCase):
    def test_p0_estop_cancels_queued_feed_enable_before_flushing(self):
        b = _make_bridge()
        now = time.monotonic()
        # Simulate a stale queued enabled feed frame & active vision command in TxQueue
        stale_feed = b._pack_feed_frame(True, True, 2500.0, "speed", 20.0, 0)
        b._vision.tx.put(stale_feed, now, "feed")
        b._vision.active = True
        b._feed_active_on_wire = True
        b._latest_gimbal = bridge_mod.Vector3()
        b._latest_gimbal.x = 0.5
        b._last_gimbal_monotonic = now

        # Trigger E-Stop!
        b._emergency_stop_callback(bridge_mod.Bool(data=True))

        # Verify ZERO enabled feed frames (0x03 with flags bit0=1) were ever written!
        frames = b._serial.written
        self.assertGreaterEqual(len(frames), 3)
        saw_feed_disable = False
        saw_vision_release = False
        saw_gimbal_disable = False
        for f in frames:
            if f[:2] == b"SP":
                self.assertEqual(f[2], 0, "vision frame during E-stop must be RELEASE (mode=0)")
                saw_vision_release = True
            elif f[:2] == bridge_mod.MAGIC and f[3] == bridge_mod.FEED_COMMAND_TYPE:
                self.assertEqual(f[12] & bridge_mod.FEED_FLAG_ENABLE, 0,
                                 "stale enabled feed frame leaked out on E-stop!")
                saw_feed_disable = True
            elif f[:2] == bridge_mod.MAGIC and f[3] == bridge_mod.GIMBAL_COMMAND_TYPE:
                self.assertEqual(f[12] & bridge_mod.COMMAND_ENABLE, 0,
                                 "gimbal remained enabled during E-stop!")
                saw_gimbal_disable = True
            elif f[:2] == bridge_mod.MAGIC and f[3] == bridge_mod.COMMAND_TYPE:
                self.assertEqual(f[12] & bridge_mod.COMMAND_ENABLE, 0)
        self.assertTrue(saw_feed_disable)
        self.assertTrue(saw_vision_release)
        self.assertTrue(saw_gimbal_disable)

        # While E-stop is held, incoming gimbal & feed callbacks must be ignored!
        g = bridge_mod.Vector3()
        g.x = 0.4
        b._gimbal_callback(g)
        self.assertIsNone(b._last_gimbal_monotonic)
        b._feed_callback(bridge_mod.String(data=json.dumps({
            "enabled": True, "rollers_on": True, "roller_rpm": 2000,
            "indexer_mode": "speed", "indexer_rpm": 20.0, "step_request": 0,
        })))
        self.assertIsNone(b._latest_feed)

    def test_p1_feed_json_strict_type_validation(self):
        b = _make_bridge()
        bad_payloads = [
            "not-json",
            json.dumps([1, 2, 3]),
            json.dumps({"enabled": "false", "rollers_on": True}),
            json.dumps({"enabled": True, "rollers_on": "true"}),
            json.dumps({"enabled": True, "roller_rpm": None}),
            json.dumps({"enabled": True, "roller_rpm": float("nan")}),
            json.dumps({"enabled": True, "roller_rpm": True}),
            json.dumps({"enabled": True, "indexer_rpm": "20"}),
            json.dumps({"enabled": True, "indexer_mode": "turbo"}),
            json.dumps({"enabled": True, "step_request": "1"}),
            json.dumps({"enabled": True, "step_request": True}),
            json.dumps({"enabled": True, "clear_fault": "yes"}),
        ]
        for raw in bad_payloads:
            b._feed_callback(bridge_mod.String(data=raw))
            self.assertIsNone(b._latest_feed, f"malformed payload accepted: {raw}")
            self.assertIsNone(b._last_feed_monotonic)

        good = {
            "enabled": True, "rollers_on": True, "clear_fault": True,
            "roller_rpm": 2500, "indexer_mode": "stop", "indexer_rpm": 0.0, "step_request": 3,
        }
        b._feed_callback(bridge_mod.String(data=json.dumps(good)))
        self.assertIsNotNone(b._latest_feed)
        frame = b._pack_feed_frame(
            True, True, 2500.0, "stop", 0.0, 3, clear_fault=True
        )
        self.assertEqual(frame[12] & bridge_mod.FEED_FLAG_CLEAR_FAULT, bridge_mod.FEED_FLAG_CLEAR_FAULT)

    def test_0x83_health_decodes_inhibited_bit6(self):
        b = _make_bridge()
        # Bit7 usb_supported | bit6 inhibited | bit1 rollers | bit0 active | mode=1 (<<4)
        feed_flags = 0x80 | 0x40 | 0x02 | 0x01 | (1 << 4)
        body = bridge_mod.HEALTH_BODY.pack(
            bridge_mod.MAGIC, 1, bridge_mod.HEALTH_TELEMETRY_TYPE, 1,
            0xFF, 3, 0x77, 0x03, 0x04,
            -500, -500, -889, -271, 0, 0, 0, 0,
            feed_flags, 42, 60,
        )
        b._handle_health(body)
        fs = b._health["feed_state"]
        self.assertTrue(fs["usb_supported"])
        self.assertTrue(fs["inhibited"])
        self.assertTrue(fs["rollers_on"])
        self.assertEqual(fs["mode"], "speed")
        self.assertEqual(fs["steps_done"], 42)
        self.assertEqual(fs["roller_rpm"], 2400)

    def test_r2_dual_estop_sources_and_unconditional_vision_release(self):
        b = _make_bridge()
        now = time.monotonic()
        # Simulate a pending RELEASE already dropped by cancel_unsent while active is False!
        b._vision.active = False
        b._vision.tx.put(RELEASE, now, "vision")
        # Latched E-stop asserts -> must STILL unconditionally emit RELEASE!
        b._set_estop_source("latched", True)
        self.assertTrue(b._emergency_stop)
        self.assertTrue(any(f == RELEASE for f in b._serial.written),
                        "E-stop must unconditionally enqueue vision RELEASE even if active was already False")

        # Volatile False MUST NOT clear an active latched E-stop!
        b._set_estop_source("volatile", False)
        self.assertTrue(b._emergency_stop, "volatile False must not clear active latched E-stop")
        b._set_estop_source("latched", False)
        self.assertFalse(b._emergency_stop)

    def test_r2_json_overflow_step_bounds_disable_burst_and_timeout_clamp(self):
        b = _make_bridge()
        # Huge integer causing OverflowError on float(), out-of-range step_request, huge RPM
        huge_int_json = '{"enabled": true, "roller_rpm": ' + ('9' * 400) + ', "indexer_mode": "stop"}'
        for raw in (
            huge_int_json,
            json.dumps({"enabled": True, "step_request": 256}),
            json.dumps({"enabled": True, "step_request": -1}),
            json.dumps({"enabled": True, "roller_rpm": 200000}),
            json.dumps({"enabled": True, "indexer_rpm": 50000}),
        ):
            b._feed_callback(bridge_mod.String(data=raw))
            self.assertIsNone(b._latest_feed, f"invalid payload accepted: {raw[:60]}")

        # Explicit enabled=False clears _latest_feed and arms stop burst
        b._feed_callback(bridge_mod.String(data=json.dumps({
            "enabled": True, "rollers_on": True, "roller_rpm": 1500,
            "indexer_mode": "stop", "indexer_rpm": 0.0, "step_request": 0,
        })))
        self.assertIsNotNone(b._latest_feed)
        b._feed_callback(bridge_mod.String(data=json.dumps({
            "enabled": False, "rollers_on": False, "roller_rpm": 0,
            "indexer_mode": "stop", "indexer_rpm": 0.0, "step_request": 0,
        })))
        self.assertIsNone(b._latest_feed)
        self.assertGreaterEqual(b._feed_stop_burst, 4)

        # Unbounded command_timeout_s parameter must be clamped to <= 1.0 s!
        b._params["command_timeout_s"] = 999.0
        b._latest_twist.linear.x = 0.5
        b._last_twist_monotonic = time.monotonic() - 1.5
        b._serial.written.clear()
        b._send_command()
        nav_frames = [f for f in b._serial.written if f[:2] == bridge_mod.MAGIC and f[3] == bridge_mod.COMMAND_TYPE]
        self.assertEqual(nav_frames[-1][12] & bridge_mod.COMMAND_ENABLE, 0,
                         "command older than 1.0 s must be disabled despite huge command_timeout_s")

    def test_r2_partial_serial_write_never_interleaves_estop_frames(self):
        class _ChunkedSerial(_FakeSerial):
            def __init__(self, chunk=3):
                super().__init__()
                self.chunk = chunk
                self.stream = bytearray()

            def write(self, data: bytes) -> int:
                n = min(self.chunk, len(data))
                self.stream.extend(data[:n])
                return n

        b = _make_bridge()
        chunked = _ChunkedSerial(chunk=4)
        b._serial = chunked
        now = time.monotonic()
        # Put a partially transmitted nav frame + an unsent enabled feed frame in TxQueue
        nav_frame = bridge_mod.COMMAND_BODY.pack(
            bridge_mod.MAGIC, bridge_mod.PROTOCOL_VERSION, bridge_mod.COMMAND_TYPE, 1, 100, 0, 0, 1
        )
        nav_frame += bridge_mod.CRC.pack(bridge_mod.crc16_ccitt(nav_frame))
        stale_feed = b._pack_feed_frame(True, True, 2500.0, "speed", 20.0, 0)
        b._vision.tx.put(nav_frame, now, "nav")
        b._vision.tx.put(stale_feed, now, "feed")
        # Partially transmit first 4 bytes of nav_frame
        b._vision.tx.flush(chunked.write, now)
        self.assertEqual(len(chunked.stream), 4)
        # Trigger E-Stop: unsent stale_feed MUST be cancelled, partial nav_frame corrupted (bad CRC),
        # and RELEASE emitted intact without interleaving!
        b._emergency_stop_callback(bridge_mod.Bool(data=True))
        for _ in range(40):
            b._vision.tx.flush(chunked.write, time.monotonic())
        # Parse stream cleanly: zero enabled feed frames and zero valid partial nav_frame!
        self.assertNotIn(stale_feed, bytes(chunked.stream))
        self.assertNotIn(nav_frame, bytes(chunked.stream),
                         "in-flight enable frame tail must be invalidated on E-stop (bad CRC)")
        self.assertIn(RELEASE, bytes(chunked.stream))

        # Malformed feed JSON while active must immediately fail-safe clear and arm stop burst!
        b2 = _make_bridge()
        b2._feed_callback(bridge_mod.String(data=json.dumps({
            "enabled": True, "rollers_on": True, "roller_rpm": 1500,
            "indexer_mode": "stop", "indexer_rpm": 0.0, "step_request": 0,
        })))
        self.assertIsNotNone(b2._latest_feed)
        b2._feed_callback(bridge_mod.String(data='{"enabled": false, "roller_rpm": null}'))
        self.assertIsNone(b2._latest_feed)
        self.assertGreaterEqual(b2._feed_stop_burst, 4)

    def test_r2_operator_null_health_and_nonfinite_drive_rpm_rejected(self):
        # Verify sentry_operator.py defensive guards directly on source-loaded module when ROS is present,
        # or via lightweight stubs when run offline.
        import importlib
        import threading

        if str(FOXGLOVE_DIR) not in sys.path:
            sys.path.insert(0, str(FOXGLOVE_DIR))
        # Ensure stub ROS modules exist if running without ROS sourced
        for mod_name, attrs in (
            ("action_msgs", {}),
            ("action_msgs.msg", {"GoalStatus": type("GoalStatus", (), {"STATUS_SUCCEEDED": 4, "STATUS_CANCELED": 5, "STATUS_UNKNOWN": 0})}),
            ("geometry_msgs.msg", {"PoseStamped": type("PoseStamped", (), {}), "PoseWithCovarianceStamped": type("PoseWithCovarianceStamped", (), {})}),
            ("nav2_msgs", {}),
            ("nav2_msgs.action", {"NavigateToPose": type("NavigateToPose", (), {})}),
            ("rcl_interfaces", {}),
            ("rcl_interfaces.msg", {"Log": type("Log", (), {})}),
            ("rclpy.action", {"ActionClient": type("ActionClient", (), {})}),
            ("rclpy.executors", {"SingleThreadedExecutor": type("SingleThreadedExecutor", (), {})}),
            ("rclpy.signals", {"SignalHandlerOptions": type("SignalHandlerOptions", (), {})}),
            ("sensor_msgs", {}),
            ("sensor_msgs.msg", {"LaserScan": type("LaserScan", (), {}), "PointCloud2": type("PointCloud2", (), {})}),
            ("visualization_msgs", {}),
            ("visualization_msgs.msg", {"Marker": type("Marker", (), {})}),
        ):
            mod = sys.modules.get(mod_name)
            if mod is None:
                mod = types.ModuleType(mod_name)
                sys.modules[mod_name] = mod
            for k, v in attrs.items():
                if not hasattr(mod, k):
                    setattr(mod, k, v)
        if not hasattr(sys.modules["rclpy.qos"], "qos_profile_sensor_data"):
            sys.modules["rclpy.qos"].qos_profile_sensor_data = object()

        op_mod = importlib.import_module("sentry_operator")
        op = object.__new__(op_mod.Operator)
        op.lock = threading.Lock()
        op.health = None
        op.health_at = 0.0
        # Non-dict JSON payloads must be rejected without crashing
        for raw in ("null", "[1,2,3]", '"hello"', "not-json"):
            op.observe_health(bridge_mod.String(data=raw))
            self.assertIsNone(op.health)
        # Valid dict with mcu=None accepted safely
        op.observe_health(bridge_mod.String(data=json.dumps({"usb": {"connected": True}, "mcu": None})))
        self.assertIsInstance(op.health, dict)
        self.assertIsNone(op.health["mcu"])

        # Malformed feed_roller_rpm / feed_indexer_rpm (NaN / out-of-range) must be rejected cleanly
        op.owner = "panel-1"
        op.motion_stop_active = False
        op.external_estop = False
        op.mode = "manual"
        op.feed_roller_rpm = 4500
        op.feed_indexer_rpm = 30.0
        for bad_rpm in (float("nan"), float("inf"), 9999, 500, "2500", True):
            raw = json.dumps({"seq": 1, "speed_scale": 0.50, "forward": 0, "left": 0, "turn": 0,
                              "feed_rollers": True, "feed_roller_rpm": bad_rpm, "feed_mode": "stop"},
                             allow_nan=True)
            op.drive(bridge_mod.String(data=raw))
            self.assertEqual(op.feed_roller_rpm, 4500)
        for bad_irpm in (float("nan"), float("inf"), 0.0, 250.0, "30", True):
            raw = json.dumps({"seq": 1, "speed_scale": 0.50, "forward": 0, "left": 0, "turn": 0,
                              "feed_rollers": True, "feed_roller_rpm": 7000,
                              "feed_indexer_rpm": bad_irpm, "feed_mode": "fire"},
                             allow_nan=True)
            op.drive(bridge_mod.String(data=raw))
            self.assertEqual(op.feed_indexer_rpm, 30.0)
        # Valid high-range roller (9000 RPM) and indexer (180 RPM = 30 Hz) must pack cleanly on wire
        hi_frame = bridge_mod.SentryNav2Bridge._pack_feed_frame(
            _make_bridge(), True, True, 9000.0, "speed", 180.0, 0
        )
        _, _, _, _, irpm_x10, rrpm_wire, _, _ = bridge_mod.COMMAND_BODY.unpack(hi_frame[:-2])
        self.assertEqual(irpm_x10, 1800)
        self.assertEqual(rrpm_wire, 9000)

        # End-to-end _publish_teleop_locked: fresh observe_health() MUST publish /sentry/feed_command,
        # and stale health (> 1.0 s) MUST stop publishing!
        published_feed = []

        class _FakePub:
            def __init__(self, out=None):
                self.out = out if out is not None else []
            def publish(self, msg):
                self.out.append(msg)

        op.teleop_pub = _FakePub()
        op.gimbal_pub = _FakePub()
        op.feed_pub = _FakePub(published_feed)
        op.teleop_axes = (0, 0, 0)
        op.teleop_pitch = 0
        op.teleop_pan = 0
        op.teleop_speed = 0.5
        op.teleop_last_drive_at = time.monotonic()
        op.teleop_was_armed = False
        op.teleop_zero_frames = 0
        op.gimbal_was_armed = False
        op.gimbal_zero_frames = 0
        op.feed_was_armed = False
        op.feed_zero_frames = 0
        op.feed_rollers = True
        op.feed_roller_rpm = 1500
        op.feed_mode = "stop"
        op.feed_pending_steps = 0
        op.feed_step_armed_at = 0.0
        op.feed_step_hold_until = 0.0
        op.feed_sent_step = 0
        op.feed_clear_fault_armed = True
        op.feed_unjam_clear_until = 0.0
        op.spin_requires_release = False
        op.phase_override = None
        op.started = 0.0
        op.samples = {"/wheel/odom": (1, time.monotonic())}
        op._set_manual_override_locked = lambda active: None

        op.observe_health(bridge_mod.String(data=json.dumps({
            "usb": {"connected": True},
            "mcu": {"feed_state": {"usb_supported": True, "stalled": False}},
        })))
        op._publish_teleop_locked(time.monotonic())
        self.assertEqual(len(published_feed), 1, "fresh observe_health() must allow /sentry/feed_command publish")
        payload = json.loads(published_feed[0].data)
        self.assertTrue(payload["enabled"])
        self.assertTrue(payload["rollers_on"])
        self.assertEqual(payload["roller_rpm"], 1500)

        # Stale health (> 1.0 s) must disable feed publication and emit stop burst
        published_feed.clear()
        op.health_at = time.monotonic() - 2.0
        op._publish_teleop_locked(time.monotonic())
        self.assertEqual(len(published_feed), 1)
        self.assertFalse(json.loads(published_feed[0].data)["enabled"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
