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
        self.assertEqual(fs["roller_rpm"], 1500)


if __name__ == "__main__":
    unittest.main(verbosity=2)
