#!/usr/bin/env python3
"""Expose FAST-LIO body odometry as a monotonic, latency-compensated 100 Hz odom -> base_link chain."""

from collections import deque
import math
import time

import rclpy
from builtin_interfaces.msg import Time as RosTimeMsg
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

NS_PER_SEC = 1_000_000_000


def stamp_to_ns(stamp: RosTimeMsg) -> int:
    return int(stamp.sec) * NS_PER_SEC + int(stamp.nanosec)


def ns_to_stamp(stamp_ns: int) -> RosTimeMsg:
    msg = RosTimeMsg()
    msg.sec = int(stamp_ns // NS_PER_SEC)
    msg.nanosec = int(stamp_ns % NS_PER_SEC)
    return msg


def normalize_quaternion(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    norm = math.sqrt(sum(value * value for value in q))
    if norm <= 1.0e-12:
        raise ValueError("zero-length quaternion")
    return tuple(value / norm for value in q)


def quaternion_multiply(
    first: tuple[float, float, float, float],
    second: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return normalize_quaternion((
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ))


def quaternion_conjugate(
    q: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    return (-q[0], -q[1], -q[2], q[3])


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr = math.cos(0.5 * roll)
    sr = math.sin(0.5 * roll)
    cp = math.cos(0.5 * pitch)
    sp = math.sin(0.5 * pitch)
    cy = math.cos(0.5 * yaw)
    sy = math.sin(0.5 * yaw)
    return normalize_quaternion((
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ))


def rotate_vector(
    q: tuple[float, float, float, float],
    vector: tuple[float, float, float],
) -> tuple[float, float, float]:
    x, y, z, w = q
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def compose_transform(
    first_translation: tuple[float, float, float],
    first_rotation: tuple[float, float, float, float],
    second_translation: tuple[float, float, float],
    second_rotation: tuple[float, float, float, float],
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    rotated = rotate_vector(first_rotation, second_translation)
    translation = tuple(a + b for a, b in zip(first_translation, rotated))
    return translation, quaternion_multiply(first_rotation, second_rotation)


def invert_transform(
    translation: tuple[float, float, float],
    rotation: tuple[float, float, float, float],
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    inverse_rotation = quaternion_conjugate(normalize_quaternion(rotation))
    inverse_translation = rotate_vector(
        inverse_rotation, tuple(-value for value in translation)
    )
    return inverse_translation, inverse_rotation


def quaternion_yaw(q: tuple[float, float, float, float]) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_slerp(
    q0: tuple[float, float, float, float],
    q1: tuple[float, float, float, float],
    alpha: float,
) -> tuple[float, float, float, float]:
    alpha = max(0.0, min(1.0, alpha))
    dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3]
    if dot < 0.0:
        q1 = (-q1[0], -q1[1], -q1[2], -q1[3])
        dot = -dot
    if dot > 0.9995:
        return normalize_quaternion(tuple(a + alpha * (b - a) for a, b in zip(q0, q1)))
    theta = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta = math.sin(theta)
    w0 = math.sin((1.0 - alpha) * theta) / sin_theta
    w1 = math.sin(alpha * theta) / sin_theta
    return normalize_quaternion(tuple(w0 * a + w1 * b for a, b in zip(q0, q1)))


def cross_product(
    first: tuple[float, float, float],
    second: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )


def quaternion_from_rotvec(omega: tuple[float, float, float], dt: float) -> tuple[float, float, float, float]:
    wx, wy, wz = omega[0] * dt, omega[1] * dt, omega[2] * dt
    theta = math.sqrt(wx * wx + wy * wy + wz * wz)
    if theta < 1.0e-8:
        return normalize_quaternion((0.5 * wx, 0.5 * wy, 0.5 * wz, 1.0))
    half = 0.5 * theta
    s = math.sin(half) / theta
    return normalize_quaternion((wx * s, wy * s, wz * s, math.cos(half)))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class FastlioOdomAdapter(Node):
    """Convert FAST-LIO camera_init->body into strictly monotonic 100 Hz odom->base_link.

    Architecture:
    - Buffers timestamped raw IMU gyro samples (1.0 s ring buffer, integer ns).
    - When a delayed FAST-LIO anchor arrives at t_anchor_ns (typically 45-65 ms old),
      replays buffered IMU samples forward from t_anchor_ns to t_latest_ns in the
      inertial odom frame (constant world velocity + exact SO(3) gyro integration),
      updating gyro bias using the IMU sample interpolated AT t_anchor_ns.
    - Blends small correction residuals smoothly (tau=0.04 s) into the published
      trajectory so neither /odom nor /tf ever jumps backward in time or creates
      multi-m/s correction velocity spikes.
    - Routes ALL /odom and odom->base_link TF outputs through one monotonic
      integer-nanosecond publication gate with phase-preserving 100 Hz scheduling.
    """

    def __init__(self) -> None:
        super().__init__("fastlio_odom_adapter")
        self.declare_parameter("source_odom_topic", "/Odometry")
        self.declare_parameter("output_odom_topic", "/odom")
        self.declare_parameter("source_world_frame", "camera_init")
        self.declare_parameter("source_body_frame", "body")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("base_to_lidar_x", 0.0106)
        self.declare_parameter("base_to_lidar_y", -0.2073)
        self.declare_parameter("base_to_lidar_z", 0.3916)
        self.declare_parameter("base_to_lidar_roll", 0.00536)
        self.declare_parameter("base_to_lidar_pitch", 1.04879)
        self.declare_parameter("base_to_lidar_yaw", -1.51511)
        # FAST-LIO mid360.yaml defines the LiDAR pose in the IMU body frame.
        self.declare_parameter("body_to_lidar_x", -0.011)
        self.declare_parameter("body_to_lidar_y", -0.02329)
        self.declare_parameter("body_to_lidar_z", 0.04412)
        self.declare_parameter("body_to_lidar_roll", 0.0)
        self.declare_parameter("body_to_lidar_pitch", 0.0)
        self.declare_parameter("body_to_lidar_yaw", 0.0)
        self.declare_parameter("startup_timeout_s", 20.0)
        self.declare_parameter("stale_timeout_s", 2.0)
        self.declare_parameter("velocity_filter_alpha", 0.35)
        # High-rate delayed-anchor IMU forward propagation (100 Hz /odom + TF for 50 Hz MPC).
        self.declare_parameter("imu_topic", "")
        self.declare_parameter("imu_publish_rate_hz", 100.0)
        self.declare_parameter("max_imu_extrapolation_s", 0.25)
        self.declare_parameter("correction_blend_tau_s", 0.04)

        self._source_world_frame = str(self.get_parameter("source_world_frame").value)
        self._source_body_frame = str(self.get_parameter("source_body_frame").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)

        base_to_lidar_translation = self._translation_parameter("base_to_lidar")
        base_to_lidar_rotation = self._rotation_parameter("base_to_lidar")
        self._base_to_lidar_rotation = base_to_lidar_rotation
        body_to_lidar_translation = self._translation_parameter("body_to_lidar")
        body_to_lidar_rotation = self._rotation_parameter("body_to_lidar")
        self._lidar_to_body_rotation = quaternion_conjugate(body_to_lidar_rotation)
        lidar_to_body = invert_transform(body_to_lidar_translation, body_to_lidar_rotation)
        self._base_to_body = compose_transform(
            base_to_lidar_translation,
            base_to_lidar_rotation,
            lidar_to_body[0],
            lidar_to_body[1],
        )
        self._body_to_base = invert_transform(*self._base_to_body)

        output_topic = str(self.get_parameter("output_odom_topic").value)
        source_topic = str(self.get_parameter("source_odom_topic").value)
        imu_topic = str(self.get_parameter("imu_topic").value)
        imu_rate = max(10.0, float(self.get_parameter("imu_publish_rate_hz").value))
        self._imu_period_ns = max(1_000_000, int(round(NS_PER_SEC / imu_rate)))
        self._max_imu_extrapolation_ns = max(
            0, int(round(float(self.get_parameter("max_imu_extrapolation_s").value) * NS_PER_SEC))
        )
        self._correction_blend_tau_s = max(
            0.005, float(self.get_parameter("correction_blend_tau_s").value)
        )
        self._imu_enabled = bool(imu_topic)

        self._publisher = self.create_publisher(Odometry, output_topic, 20)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._static_broadcaster = StaticTransformBroadcaster(self)
        self._publish_base_to_body_static_transform()
        self._subscription = self.create_subscription(
            Odometry, source_topic, self._odom_callback, 20
        )
        self._imu_subscription = None
        if imu_topic:
            self._imu_subscription = self.create_subscription(
                Imu, imu_topic, self._imu_callback, qos_profile_sensor_data
            )

        self._started_at = time.monotonic()
        self._last_source_at: float | None = None
        self._velocity_filter_alpha = max(
            0.0, min(1.0, float(self.get_parameter("velocity_filter_alpha").value))
        )
        self._reset_estimator_state()
        self.create_timer(0.25, self._check_source)

        translation = self._base_to_body[0]
        self.get_logger().info(
            "FAST-LIO is the authoritative Nav2 pose/TF source: "
            f"{source_topic} ({self._source_world_frame}->{self._source_body_frame}) "
            f"-> {output_topic} ({self._odom_frame}->{self._base_frame})"
            + (
                f" [delayed-anchor IMU replay {imu_rate:.0f} Hz via {imu_topic}]"
                if imu_topic
                else ""
            )
            + "; wheel odometry is diagnostics only until dynamically validated; "
            f"base->body xyz=({translation[0]:.5f}, {translation[1]:.5f}, "
            f"{translation[2]:.5f})"
        )

    def _reset_estimator_state(self, *, preserve_watermark: bool = False) -> None:
        self._previous_stamp_ns: int | None = None
        self._previous_translation: tuple[float, float, float] | None = None
        self._previous_rotation: tuple[float, float, float, float] | None = None
        self._filtered_twist_world = [0.0, 0.0, 0.0]
        self._filtered_wz = 0.0
        # Timestamped raw IMU buffer: deque of (stamp_ns, (gx, gy, gz))
        self._imu_buffer: deque[tuple[int, tuple[float, float, float]]] = deque(maxlen=400)
        # Authoritative internal replayed state at _prop_stamp_ns
        self._anchor_stamp_ns: int | None = None
        self._prop_stamp_ns: int | None = None
        self._prop_translation: tuple[float, float, float] | None = None
        self._prop_rotation: tuple[float, float, float, float] | None = None
        self._anchor_v_world: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._anchor_omega_base: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._anchor_pose_cov = None
        self._anchor_has_twist = False
        self._last_omega_base: tuple[float, float, float] = (0.0, 0.0, 0.0)
        # Continuously blended published state (eliminates step velocity spikes on anchor updates)
        self._pub_translation: tuple[float, float, float] | None = None
        self._pub_rotation: tuple[float, float, float, float] | None = None
        if not preserve_watermark:
            self._last_pub_stamp_ns: int = 0
        self._next_pub_target_ns: int = 0
        self._gyro_bias_lidar = [0.0, 0.0, 0.0]
        self._prev_anchor_omega_lidar: tuple[float, float, float] | None = None
        self._backward_odom_streak: int = 0

    def _translation_parameter(self, prefix: str) -> tuple[float, float, float]:
        return tuple(
            float(self.get_parameter(f"{prefix}_{axis}").value)
            for axis in ("x", "y", "z")
        )

    def _rotation_parameter(self, prefix: str) -> tuple[float, float, float, float]:
        return quaternion_from_rpy(*(
            float(self.get_parameter(f"{prefix}_{axis}").value)
            for axis in ("roll", "pitch", "yaw")
        ))

    def _publish_base_to_body_static_transform(self) -> None:
        translation, rotation = self._base_to_body
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self._base_frame
        transform.child_frame_id = self._source_body_frame
        transform.transform.translation.x = translation[0]
        transform.transform.translation.y = translation[1]
        transform.transform.translation.z = translation[2]
        transform.transform.rotation.x = rotation[0]
        transform.transform.rotation.y = rotation[1]
        transform.transform.rotation.z = rotation[2]
        transform.transform.rotation.w = rotation[3]
        self._static_broadcaster.sendTransform(transform)

    def _interpolate_imu_gyro(self, target_ns: int) -> tuple[float, float, float] | None:
        if not self._imu_buffer:
            return None
        if target_ns < self._imu_buffer[0][0] - 20_000_000 or target_ns > self._imu_buffer[-1][0] + 20_000_000:
            return None
        prev_sample = self._imu_buffer[0]
        if target_ns <= prev_sample[0]:
            return prev_sample[1]
        for sample in self._imu_buffer:
            if sample[0] >= target_ns:
                span = sample[0] - prev_sample[0]
                if span <= 0 or span > 50_000_000:
                    # Reject wide (> 50 ms) gaps instead of silently returning a future sample (Codex P1).
                    return None
                u = (target_ns - prev_sample[0]) / float(span)
                return (
                    prev_sample[1][0] + u * (sample[1][0] - prev_sample[1][0]),
                    prev_sample[1][1] + u * (sample[1][1] - prev_sample[1][1]),
                    prev_sample[1][2] + u * (sample[1][2] - prev_sample[1][2]),
                )
            prev_sample = sample
        return self._imu_buffer[-1][1]

    def _step_imu_state(
        self,
        pos: tuple[float, float, float],
        rot: tuple[float, float, float, float],
        v_world: tuple[float, float, float],
        gyro_lidar: tuple[float, float, float],
        dt_s: float,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float, float], tuple[float, float, float]]:
        omega_lidar = (
            gyro_lidar[0] - self._gyro_bias_lidar[0],
            gyro_lidar[1] - self._gyro_bias_lidar[1],
            gyro_lidar[2] - self._gyro_bias_lidar[2],
        )
        omega_base = rotate_vector(self._base_to_lidar_rotation, omega_lidar)
        dq = quaternion_from_rotvec(omega_base, dt_s)
        new_rot = quaternion_multiply(rot, dq)
        new_pos = (
            pos[0] + v_world[0] * dt_s,
            pos[1] + v_world[1] * dt_s,
            pos[2] + v_world[2] * dt_s,
        )
        return new_pos, new_rot, omega_base

    def _replay_from_anchor(
        self,
        anchor_ns: int,
        anchor_pos: tuple[float, float, float],
        anchor_rot: tuple[float, float, float, float],
        v_world: tuple[float, float, float],
    ) -> tuple[int, tuple[float, float, float], tuple[float, float, float, float], tuple[float, float, float]]:
        cur_ns = anchor_ns
        cur_pos = anchor_pos
        cur_rot = anchor_rot
        # Seed angular rate from current anchor (never stale pre-dropout _last_omega_base!).
        cur_omega = self._anchor_omega_base
        for sample_ns, gyro in self._imu_buffer:
            if sample_ns <= cur_ns:
                continue
            if sample_ns - anchor_ns > self._max_imu_extrapolation_ns:
                break
            dt_ns = sample_ns - cur_ns
            if dt_ns > 50_000_000:
                # Gap between adjacent IMU samples > 50 ms: stop replaying cleanly.
                break
            cur_pos, cur_rot, cur_omega = self._step_imu_state(
                cur_pos, cur_rot, v_world, gyro, dt_ns * 1.0e-9
            )
            cur_ns = sample_ns
        return cur_ns, cur_pos, cur_rot, cur_omega

    def _publish_state(
        self,
        stamp_ns: int,
        target_pos: tuple[float, float, float],
        target_rot: tuple[float, float, float, float],
        v_world: tuple[float, float, float],
        omega_z: float,
        pose_cov,
        has_source_twist: bool,
        force_immediate: bool = False,
    ) -> None:
        # Strict single monotonic publication gate for BOTH /odom and odom->base_link TF!
        if stamp_ns <= self._last_pub_stamp_ns:
            return

        if (
            self._pub_translation is None
            or self._pub_rotation is None
            or self._last_pub_stamp_ns <= 0
            or force_immediate
        ):
            pub_pos = target_pos
            pub_rot = target_rot
        else:
            dt_pub_s = max(0.0, (stamp_ns - self._last_pub_stamp_ns) * 1.0e-9)
            # Advance previous published pose smoothly by world velocity + blend residual
            # so delayed FAST-LIO corrections cannot create multi-m/s TF velocity spikes.
            pred_pos = (
                self._pub_translation[0] + v_world[0] * dt_pub_s,
                self._pub_translation[1] + v_world[1] * dt_pub_s,
                self._pub_translation[2] + v_world[2] * dt_pub_s,
            )
            err = math.sqrt(
                (target_pos[0] - pred_pos[0]) ** 2
                + (target_pos[1] - pred_pos[1]) ** 2
                + (target_pos[2] - pred_pos[2]) ** 2
            )
            if err > 1.0 or dt_pub_s > 0.25:
                pub_pos = target_pos
                pub_rot = target_rot
            else:
                alpha = 1.0 - math.exp(-dt_pub_s / self._correction_blend_tau_s)
                # Slew-limit residual correction speed across all normal residuals (<= 1.0 m) so
                # even a 0.26-0.50 m anchor residual never creates a 26 m/s TF velocity spike (Codex P1!).
                corr_x = alpha * (target_pos[0] - pred_pos[0])
                corr_y = alpha * (target_pos[1] - pred_pos[1])
                corr_z = alpha * (target_pos[2] - pred_pos[2])
                corr_norm = math.sqrt(corr_x * corr_x + corr_y * corr_y + corr_z * corr_z)
                max_corr = (0.80 if err > 0.25 else 0.50) * dt_pub_s
                if corr_norm > max_corr and corr_norm > 1.0e-9:
                    scale = max_corr / corr_norm
                    corr_x *= scale
                    corr_y *= scale
                    corr_z *= scale
                pub_pos = (
                    pred_pos[0] + corr_x,
                    pred_pos[1] + corr_y,
                    pred_pos[2] + corr_z,
                )
                # Gyro-propagate previous published orientation before blending residual so
                # high-rate chassis spin (e.g. 6-8 rad/s) suffers ZERO steady-state yaw lag!
                pred_rot = quaternion_multiply(
                    self._pub_rotation,
                    quaternion_from_rotvec(self._last_omega_base, dt_pub_s),
                )
                pub_rot = quaternion_slerp(pred_rot, target_rot, alpha)

        self._pub_translation = pub_pos
        self._pub_rotation = pub_rot
        self._last_pub_stamp_ns = stamp_ns

        # Express inertial world velocity in the instantaneous base_link frame.
        v_base = rotate_vector(quaternion_conjugate(pub_rot), v_world)
        stamp_msg = ns_to_stamp(stamp_ns)

        output = Odometry()
        output.header.stamp = stamp_msg
        output.header.frame_id = self._odom_frame
        output.child_frame_id = self._base_frame
        output.pose.pose.position.x = pub_pos[0]
        output.pose.pose.position.y = pub_pos[1]
        output.pose.pose.position.z = pub_pos[2]
        output.pose.pose.orientation.x = pub_rot[0]
        output.pose.pose.orientation.y = pub_rot[1]
        output.pose.pose.orientation.z = pub_rot[2]
        output.pose.pose.orientation.w = pub_rot[3]
        if pose_cov is not None:
            output.pose.covariance = pose_cov
        output.twist.twist.linear.x = v_base[0]
        output.twist.twist.linear.y = v_base[1]
        output.twist.twist.angular.z = omega_z
        output.twist.covariance[0] = 0.02 if has_source_twist else 0.04
        output.twist.covariance[7] = 0.02 if has_source_twist else 0.04
        output.twist.covariance[35] = 0.012 if self._imu_enabled else (0.015 if has_source_twist else 0.03)
        self._publisher.publish(output)

        transform = TransformStamped()
        transform.header = output.header
        transform.child_frame_id = self._base_frame
        transform.transform.translation.x = pub_pos[0]
        transform.transform.translation.y = pub_pos[1]
        transform.transform.translation.z = pub_pos[2]
        transform.transform.rotation = output.pose.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

    def _odom_callback(self, source: Odometry) -> None:
        if (
            source.header.frame_id != self._source_world_frame
            or source.child_frame_id != self._source_body_frame
        ):
            raise RuntimeError(
                "Unexpected FAST-LIO frames: "
                f"{source.header.frame_id}->{source.child_frame_id}; expected "
                f"{self._source_world_frame}->{self._source_body_frame}"
            )

        stamp_ns = stamp_to_ns(source.header.stamp)
        if stamp_ns <= 0:
            self.get_logger().warning(
                "Ignoring FAST-LIO odometry with a non-positive timestamp",
                throttle_duration_sec=2.0,
            )
            return
        if self._previous_stamp_ns is not None and stamp_ns <= self._previous_stamp_ns:
            if self._previous_stamp_ns - stamp_ns > NS_PER_SEC:
                # Require 2 consecutive backward /Odometry packets before confirming a real clock/bag
                # reset so one delayed stale packet can never wipe the monotonic TF watermark (Codex P1!).
                self._backward_odom_streak += 1
                if self._backward_odom_streak < 2:
                    self.get_logger().warning(
                        "Ignoring isolated late FAST-LIO odometry packet (>1s behind)",
                        throttle_duration_sec=2.0,
                    )
                    return
                self.get_logger().warning(
                    "Confirmed FAST-LIO clock reset; resetting estimator state",
                    throttle_duration_sec=2.0,
                )
                self._reset_estimator_state(preserve_watermark=False)
            else:
                self.get_logger().warning(
                    "Ignoring FAST-LIO odometry with a non-increasing timestamp",
                    throttle_duration_sec=2.0,
                )
                return
        else:
            self._backward_odom_streak = 0

        source_translation = (
            source.pose.pose.position.x,
            source.pose.pose.position.y,
            source.pose.pose.position.z,
        )
        rotation = (
            source.pose.pose.orientation.x,
            source.pose.pose.orientation.y,
            source.pose.pose.orientation.z,
            source.pose.pose.orientation.w,
        )
        if not all(math.isfinite(value) for value in (*source_translation, *rotation)):
            self.get_logger().warning(
                "Ignoring FAST-LIO odometry with a non-finite pose", throttle_duration_sec=2.0,
            )
            return
        source_rotation = normalize_quaternion(rotation)
        base_translation, base_rotation = compose_transform(
            source_translation,
            source_rotation,
            self._body_to_base[0],
            self._body_to_base[1],
        )

        self._update_velocity(stamp_ns, base_translation, base_rotation, source)
        self._last_source_at = time.monotonic()

        has_twist = self._has_source_twist(source)
        v_world = (
            self._filtered_twist_world[0],
            self._filtered_twist_world[1],
            self._filtered_twist_world[2],
        )

        # Timestamp-aligned gyro bias update at t_anchor_ns (gated on low angular acceleration).
        if has_twist and self._imu_enabled:
            omega_body = (
                float(source.twist.twist.angular.x),
                float(source.twist.twist.angular.y),
                float(source.twist.twist.angular.z),
            )
            omega_lidar_ref = rotate_vector(self._lidar_to_body_rotation, omega_body)
            imu_at_anchor = self._interpolate_imu_gyro(stamp_ns)
            steady_spin = (
                self._prev_anchor_omega_lidar is not None
                and max(
                    abs(omega_lidar_ref[i] - self._prev_anchor_omega_lidar[i]) for i in range(3)
                ) < 0.25
            )
            self._prev_anchor_omega_lidar = omega_lidar_ref
            if imu_at_anchor is not None and steady_spin:
                for i in range(3):
                    err = imu_at_anchor[i] - omega_lidar_ref[i]
                    if abs(err) < 0.35:
                        self._gyro_bias_lidar[i] = 0.90 * self._gyro_bias_lidar[i] + 0.10 * err

        # Update anchor & replay buffered IMU samples forward from t_anchor_ns to latest IMU time!
        self._anchor_stamp_ns = stamp_ns
        self._anchor_v_world = v_world
        self._anchor_pose_cov = source.pose.covariance
        self._anchor_has_twist = has_twist

        if self._imu_enabled and self._imu_buffer:
            prop_ns, prop_pos, prop_rot, prop_omega = self._replay_from_anchor(
                stamp_ns, base_translation, base_rotation, v_world
            )
            self._prop_stamp_ns = prop_ns
            self._prop_translation = prop_pos
            self._prop_rotation = prop_rot
            self._last_omega_base = prop_omega
            # Prune IMU samples older than 1.0 s before the anchor.
            cutoff_ns = stamp_ns - NS_PER_SEC
            while self._imu_buffer and self._imu_buffer[0][0] < cutoff_ns:
                self._imu_buffer.popleft()
            # Publish ONLY if the replayed state advances time strictly past _last_pub_stamp_ns.
            if prop_ns > self._last_pub_stamp_ns:
                self._publish_state(
                    prop_ns, prop_pos, prop_rot, v_world, prop_omega[2],
                    self._anchor_pose_cov, has_twist,
                    force_immediate=(self._last_pub_stamp_ns == 0),
                )
                self._next_pub_target_ns = prop_ns + self._imu_period_ns
        else:
            self._prop_stamp_ns = stamp_ns
            self._prop_translation = base_translation
            self._prop_rotation = base_rotation
            self._last_omega_base = (0.0, 0.0, self._filtered_wz)
            self._publish_state(
                stamp_ns, base_translation, base_rotation, v_world, self._filtered_wz,
                source.pose.covariance, has_twist, force_immediate=True,
            )
            self._next_pub_target_ns = stamp_ns + self._imu_period_ns

    def _imu_callback(self, msg: Imu) -> None:
        gx = float(msg.angular_velocity.x)
        gy = float(msg.angular_velocity.y)
        gz = float(msg.angular_velocity.z)
        if not (math.isfinite(gx) and math.isfinite(gy) and math.isfinite(gz)):
            return
        stamp_ns = stamp_to_ns(msg.header.stamp)
        if stamp_ns <= 0:
            return
        if self._imu_buffer and stamp_ns <= self._imu_buffer[-1][0]:
            # Never let a single late out-of-order IMU packet wipe the monotonic TF watermark
            # or full estimator state (Codex P1); full clock-reset is owned by _odom_callback.
            return
        gyro = (gx, gy, gz)
        self._imu_buffer.append((stamp_ns, gyro))

        if (
            self._anchor_stamp_ns is None
            or self._prop_stamp_ns is None
            or self._prop_translation is None
            or self._prop_rotation is None
        ):
            return
        if stamp_ns <= self._prop_stamp_ns:
            return
        if stamp_ns - self._anchor_stamp_ns > self._max_imu_extrapolation_ns:
            return
        dt_ns = stamp_ns - self._prop_stamp_ns
        if dt_ns > 50_000_000:
            # Adjacent IMU dropout > 50 ms: do not extrapolate blindly.
            return

        new_pos, new_rot, omega_base = self._step_imu_state(
            self._prop_translation, self._prop_rotation,
            self._anchor_v_world, gyro, dt_ns * 1.0e-9,
        )
        self._prop_stamp_ns = stamp_ns
        self._prop_translation = new_pos
        self._prop_rotation = new_rot
        self._last_omega_base = omega_base

        # Phase-preserving 100 Hz schedule (with 1.5 ms jitter tolerance so 200 Hz IMU doesn't skip to 15 ms).
        if self._next_pub_target_ns > 0 and stamp_ns + 1_500_000 < self._next_pub_target_ns:
            return
        self._publish_state(
            stamp_ns, new_pos, new_rot, self._anchor_v_world, omega_base[2],
            self._anchor_pose_cov, self._anchor_has_twist,
        )
        if self._next_pub_target_ns <= 0 or stamp_ns - self._next_pub_target_ns > 2 * self._imu_period_ns:
            self._next_pub_target_ns = stamp_ns + self._imu_period_ns
        else:
            self._next_pub_target_ns += self._imu_period_ns

    @staticmethod
    def _has_source_twist(source: Odometry) -> bool:
        twist = source.twist.twist
        values = (
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
        )
        if not all(math.isfinite(value) for value in values):
            return False
        return float(source.twist.covariance[0]) > 0.0 and float(source.twist.covariance[35]) > 0.0

    def _update_velocity(
        self,
        stamp_ns: int,
        translation: tuple[float, float, float],
        rotation: tuple[float, float, float, float],
        source: Odometry,
    ) -> None:
        if self._has_source_twist(source):
            # Transform FAST-LIO's EKF body linear velocity and IMU gyro rate
            # directly into base_link using exact rigid-body kinematics, then
            # store in the inertial odom frame so constant-velocity propagation
            # introduces zero fictitious v x omega drift during chassis spin.
            v_body = (
                float(source.twist.twist.linear.x),
                float(source.twist.twist.linear.y),
                float(source.twist.twist.linear.z),
            )
            omega_body = (
                float(source.twist.twist.angular.x),
                float(source.twist.twist.angular.y),
                float(source.twist.twist.angular.z),
            )
            lever_term = cross_product(omega_body, self._body_to_base[0])
            v_base = rotate_vector(
                self._base_to_body[1],
                (v_body[0] + lever_term[0], v_body[1] + lever_term[1], v_body[2] + lever_term[2]),
            )
            omega_base = rotate_vector(self._base_to_body[1], omega_body)
            v_world = rotate_vector(rotation, (v_base[0], v_base[1], 0.0))
            self._filtered_twist_world = [v_world[0], v_world[1], v_world[2]]
            self._filtered_wz = omega_base[2]
            self._anchor_omega_base = omega_base
        elif (
            self._previous_stamp_ns is not None
            and self._previous_translation is not None
            and self._previous_rotation is not None
        ):
            dt = (stamp_ns - self._previous_stamp_ns) * 1.0e-9
            if 0.02 <= dt <= 0.5:
                world_velocity = tuple(
                    (current - previous) / dt
                    for current, previous in zip(translation, self._previous_translation)
                )
                angular_z = wrap_angle(
                    quaternion_yaw(rotation) - quaternion_yaw(self._previous_rotation)
                ) / dt
                alpha = self._velocity_filter_alpha
                self._filtered_twist_world = [
                    alpha * meas + (1.0 - alpha) * prev
                    for meas, prev in zip(world_velocity, self._filtered_twist_world)
                ]
                self._filtered_wz = alpha * angular_z + (1.0 - alpha) * self._filtered_wz
                self._anchor_omega_base = (0.0, 0.0, self._filtered_wz)
            elif dt > 0.5:
                self._filtered_twist_world = [0.0, 0.0, 0.0]
                self._filtered_wz = 0.0
                self._anchor_omega_base = (0.0, 0.0, 0.0)
        self._previous_stamp_ns = stamp_ns
        self._previous_translation = translation
        self._previous_rotation = rotation

    def _check_source(self) -> None:
        now = time.monotonic()
        if self._last_source_at is None:
            timeout = float(self.get_parameter("startup_timeout_s").value)
            if now - self._started_at > timeout:
                # Warn and keep waiting on slow LiDAR boot instead of killing the entire launch
                # stack via on_exit=Shutdown; navigation_guard blocks motion until /odom is fresh (Claude P2-7!).
                self.get_logger().warning(
                    f"Waiting for initial FAST-LIO odometry ({now - self._started_at:.1f} s > {timeout:.1f} s)",
                    throttle_duration_sec=5.0,
                )
            return
        timeout = float(self.get_parameter("stale_timeout_s").value)
        if now - self._last_source_at > timeout:
            # Stay alive on transient FAST-LIO stalls mid-match instead of triggering
            # on_exit=Shutdown across Nav2, decision, and bridge; navigation_guard already
            # halts autonomous motion at 0.60 s (fixes Claude P1 #3!).
            self.get_logger().error(
                f"FAST-LIO odometry has been stale for {now - self._last_source_at:.2f} s "
                f"(> {timeout:.1f} s); waiting for recovery (navigation_guard holds motion)",
                throttle_duration_sec=2.0,
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: FastlioOdomAdapter | None = None
    try:
        node = FastlioOdomAdapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        if node is not None:
            node.get_logger().fatal(str(error))
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
