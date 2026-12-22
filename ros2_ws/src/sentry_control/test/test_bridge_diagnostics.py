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


def test_fastlio_odom_adapter_delayed_anchor_zero_yaw_lag():
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    import fastlio_odom_adapter as foa

    rclpy.init(args=[
        "--ros-args",
        "-p", "imu_topic:=/livox/imu_test",
        "-p", "imu_publish_rate_hz:=100.0",
        "-p", "max_imu_extrapolation_s:=0.25",
        "-p", "base_to_lidar_x:=0.0", "-p", "base_to_lidar_y:=0.0", "-p", "base_to_lidar_z:=0.0",
        "-p", "base_to_lidar_roll:=0.0", "-p", "base_to_lidar_pitch:=0.0", "-p", "base_to_lidar_yaw:=0.0",
        "-p", "body_to_lidar_x:=0.0", "-p", "body_to_lidar_y:=0.0", "-p", "body_to_lidar_z:=0.0",
    ])
    try:
        adapter = foa.FastlioOdomAdapter()
        odoms = []
        tfs = []
        adapter._publisher.publish = lambda m: odoms.append(m)
        adapter._tf_broadcaster.sendTransform = lambda m: tfs.append(m)

        vx_w, wz, gyro_bias_z = 1.0, 6.0, 0.05
        t0_ns = 1_700_000_000_000_000_000
        pending = []
        for step in range(400):
            t_s = step * 0.005
            t_ns = t0_ns + step * 5_000_000
            imu = Imu()
            imu.header.stamp = foa.ns_to_stamp(t_ns)
            imu.angular_velocity.z = wz + gyro_bias_z
            adapter._imu_callback(imu)
            if step % 20 == 0:
                gt_x = vx_w * t_s + (0.020 if t_s >= 1.0 else 0.0)
                q = foa.quaternion_from_rpy(0.0, 0.0, wz * t_s)
                vb = foa.rotate_vector(foa.quaternion_conjugate(q), (vx_w, 0.0, 0.0))
                od = Odometry()
                od.header.stamp = foa.ns_to_stamp(t_ns)
                od.header.frame_id = "camera_init"
                od.child_frame_id = "body"
                od.pose.pose.position.x = gt_x
                (od.pose.pose.orientation.x, od.pose.pose.orientation.y,
                 od.pose.pose.orientation.z, od.pose.pose.orientation.w) = q
                od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = vb
                od.twist.twist.angular.z = wz
                od.twist.covariance[0] = 0.02
                od.twist.covariance[35] = 0.015
                pending.append((step + 11, od))  # +55 ms FAST-LIO latency
            while pending and pending[0][0] <= step:
                adapter._odom_callback(pending.pop(0)[1])

        stamps = [foa.stamp_to_ns(m.header.stamp) for m in odoms]
        dts_ms = [(stamps[i] - stamps[i - 1]) * 1e-6 for i in range(1, len(stamps))]
        assert len(odoms) >= 185 and len(tfs) == len(odoms)
        assert all(d > 0.0 for d in dts_ms), "Backward timestamp detected"
        assert max(dts_ms) <= 15.0, f"IMU propagation stalled: max_dt={max(dts_ms)} ms"
        assert max(abs(m.pose.pose.position.y) for m in odoms) < 1e-3, "Fictitious v x wz drift"
        # Verify published yaw tracks ground truth within 1.0 deg during 6 rad/s spin (after bias settles)!
        late_yaw_errs_deg = []
        for m in odoms[-80:]:
            t_s = (foa.stamp_to_ns(m.header.stamp) - t0_ns) * 1e-9
            q = (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                 m.pose.pose.orientation.z, m.pose.pose.orientation.w)
            err = abs(foa.wrap_angle(foa.quaternion_yaw(q) - wz * t_s))
            late_yaw_errs_deg.append(math.degrees(err))
        assert max(late_yaw_errs_deg) < 1.0, f"Yaw lag too large during 6 rad/s spin: {max(late_yaw_errs_deg):.2f} deg"
        adapter.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
