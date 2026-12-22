"""Exercise the workspace bridge reader with in-memory serial input and ROS messages."""

from binascii import crc_hqx
import json
import math
import time
import struct
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Twist
from rclpy.time import Time
from sentry_nav2_bridge import SentryNav2Bridge
from sentry_vision_transport import MixedParser, SharedVisionTransport


def yaw_frame(flags, yaw_cdeg):
    body = struct.pack("<2sBBHB18xh", b"\xa5\x5a", 1, 0x84, 0x1234, flags, yaw_cdeg)
    return body + struct.pack("<H", crc_hqx(body, 0xffff))


def test_referee_framing_at_every_split():
    frame = bytes.fromhex("a55a01843412020000000000000000000000000000000000002efb6bfe")
    assert yaw_frame(2, -1234) == frame
    for split in range(len(frame) + 1):
        parser = MixedParser()
        frames = parser.feed(frame[:split]) + parser.feed(frame[split:])
        assert frames == [("referee", frame)]


def test_yaw_requires_crc_ins_validity_and_in_range_measurement():
    damaged = bytearray(yaw_frame(2, 0))
    damaged[-1] ^= 1
    stream = b"".join([
        damaged, yaw_frame(2, -1234), yaw_frame(1, 9000), yaw_frame(2, -18001),
        yaw_frame(2, 18001), yaw_frame(2, -18000), yaw_frame(2, 18000),
    ])
    reader = SimpleNamespace(
        _serial=SimpleNamespace(in_waiting=len(stream), read=lambda n: stream[:n], write=len),
        _vision=SharedVisionTransport(None), _imu_yaw_publisher=Mock(),
        _referee_publisher=Mock(), get_clock=lambda: SimpleNamespace(now=Time),
        _rx_bytes_total=0, _valid_frame_count=0,
    )
    SentryNav2Bridge._read_telemetry(reader)
    samples = [call.args[0].data for call in reader._imu_yaw_publisher.publish.call_args_list]
    expected = [math.radians(-12.34), -math.pi, math.pi]
    assert len(samples) == len(expected)
    assert all(math.isclose(actual, target, abs_tol=1e-12) for actual, target in zip(samples, expected))
    assert reader._referee_publisher.publish.call_count == 6
    assert reader._valid_frame_count == 6
    assert reader._crc_error_count == 1


def test_wheel_odometry_from_each_encoder_channel():
    # Roll one wheel at a time along each axis to measure the signed lever arms.
    positions = [(0.150, -0.175), (-0.150, -0.175), (0.150, 0.175), (-0.150, 0.175)]
    zero_encoders = [6141, 6814, 4081, 1358]
    positive_rolling_rpm = [-190, 190, -190, 190]
    wheel_speed = 10 * math.tau * 0.060 / 60
    radius_sq_sum = sum(x*x + y*y for x, y in positions)
    reader = SimpleNamespace(
        _last_telemetry_monotonic=None, _last_mcu_time_ms=None, _serial_port="memory",
        _valid_frame_count=0, _crc_error_count=0, get_logger=Mock(),
        _x=0.0, _y=0.0, _yaw=0.0, _odom_publisher=Mock(),
        get_clock=lambda: SimpleNamespace(now=Time),
    )
    for i, (x, y) in enumerate(positions):
        for along_x in (True, False):
            encoders = zero_encoders.copy()
            rpm = [0] * 4
            rpm[i] = positive_rolling_rpm[i]
            if not along_x:
                encoders[i] = (encoders[i] - 2048) % 8192
            SentryNav2Bridge._handle_telemetry(reader, 1, tuple(encoders), tuple(rpm))
            twist = reader._odom_publisher.publish.call_args.args[0].twist.twist
            assert math.isclose(twist.linear.x, wheel_speed / 4 if along_x else 0.0, abs_tol=1e-12)
            assert math.isclose(twist.linear.y, 0.0 if along_x else wheel_speed / 4, abs_tol=1e-12)
            expected_wz = wheel_speed * (-y if along_x else x) / radius_sq_sum
            assert math.isclose(twist.angular.z, expected_wz, abs_tol=1e-12)


def test_full_referee_state_and_ins_yaw():
    frame = bytes.fromhex("a55a018434124f6b810183019001640070023a42ff290190012efb1152")
    reader = SimpleNamespace(
        _serial=SimpleNamespace(in_waiting=len(frame), read=lambda n: frame[:n], write=len),
        _vision=SharedVisionTransport(None), _imu_yaw_publisher=Mock(),
        _referee_publisher=Mock(), get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=12)),
        _rx_bytes_total=0, _valid_frame_count=0,
    )
    SentryNav2Bridge._read_telemetry(reader)
    state = json.loads(reader._referee_publisher.publish.call_args.args[0].data)
    assert state == {
        "stamp_s": 12.0, "referee_online": True, "ins_online": True, "power_limit_active": True,
        "team": "blue", "robot_id": 107, "game_progress": 4, "stage_remain_time_s": 385,
        "current_hp": 387, "max_hp": 400, "chassis_power_limit_w": 100, "chassis_power_w": 62.4,
        "buffer_energy_j": 58, "hurt_armor_id": 2, "hurt_type": 4, "hurt_counter": 255,
        "barrel_heat": 297, "barrel_heat_limit": 400, "mcu_yaw_rad": math.radians(-12.34),
    }
    assert reader._imu_yaw_publisher.publish.call_args.args[0].data == state["mcu_yaw_rad"]


def test_optional_flags_world_and_timeout():
    output = bytearray()

    def write(data):
        output.extend(data)
        return len(data)

    args = {"command_timeout_s": 0.25, "max_translation_m_s": 0.8, "max_angular_rad_s": 2.4}
    node = SimpleNamespace(
        _vision=SharedVisionTransport(None), _serial=SimpleNamespace(write=write),
        _emergency_stop=False, _command_sequence=0,
        get_parameter=lambda name: SimpleNamespace(value=args[name]),
    )
    msg = Twist()
    msg.linear.x = 2.0
    msg.angular.z = 3.0
    for world, control, expected in [(False, 0, 1), (True, 0xff, 15), (False, 8, 9), (True, 4, 7)]:
        SentryNav2Bridge._twist_callback(node, msg, world_frame=world)
        SentryNav2Bridge._flags_callback(node, SimpleNamespace(data=control))
        SentryNav2Bridge._send_command(node, chassis_only=True)
        packet = output[-15:]
        assert struct.unpack_from("<hhhB", packet, 6) == (800, 0, 2400, expected)
        assert crc_hqx(packet[:13], 0xffff) == struct.unpack_from("<H", packet, 13)[0]
    node._last_twist_monotonic = time.monotonic() - 1.0
    SentryNav2Bridge._send_command(node, chassis_only=True)
    assert struct.unpack_from("<hhhB", output[-15:], 6) == (0, 0, 0, 0)
