#!/usr/bin/env python3
"""Expose FAST-LIO body odometry as the Nav2 odom -> base_link chain."""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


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
    """Convert FAST-LIO's camera_init -> body pose into odom -> base_link."""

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
        # Optional high-rate IMU forward propagation (100 Hz /odom + TF for 50 Hz MPC!).
        self.declare_parameter("imu_topic", "")
        self.declare_parameter("imu_publish_rate_hz", 100.0)
        self.declare_parameter("max_imu_extrapolation_s", 0.15)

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
        self._imu_min_period_s = 1.0 / imu_rate
        self._max_imu_extrapolation_s = max(
            0.0, float(self.get_parameter("max_imu_extrapolation_s").value)
        )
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
        self._previous_stamp: float | None = None
        self._previous_translation: tuple[float, float, float] | None = None
        self._previous_rotation: tuple[float, float, float, float] | None = None
        self._filtered_twist = [0.0, 0.0, 0.0]
        self._velocity_filter_alpha = max(
            0.0, min(1.0, float(self.get_parameter("velocity_filter_alpha").value))
        )
        # High-rate IMU forward-propagation anchor state
        self._anchor_stamp: float | None = None
        self._prop_stamp: float | None = None
        self._prop_translation: tuple[float, float, float] | None = None
        self._prop_rotation: tuple[float, float, float, float] | None = None
        self._anchor_v_base: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._anchor_pose_cov = None
        self._anchor_has_twist = False
        self._last_pub_stamp: float = 0.0
        self._last_imu_gyro: tuple[float, float, float] | None = None
        self._gyro_bias_lidar = [0.0, 0.0, 0.0]
        self.create_timer(0.25, self._check_source)

        translation = self._base_to_body[0]
        self.get_logger().info(
            "FAST-LIO is the authoritative Nav2 pose/TF source: "
            f"{source_topic} ({self._source_world_frame}->{self._source_body_frame}) "
            f"-> {output_topic} ({self._odom_frame}->{self._base_frame})"
            + (f" [IMU-propagated {imu_rate:.0f} Hz via {imu_topic}]" if imu_topic else "")
            + "; wheel odometry is diagnostics only until dynamically validated; "
            f"base->body xyz=({translation[0]:.5f}, {translation[1]:.5f}, "
            f"{translation[2]:.5f})"
        )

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

        stamp = source.header.stamp.sec + source.header.stamp.nanosec * 1.0e-9
        if stamp <= 0.0:
            self.get_logger().warning(
                "Ignoring FAST-LIO odometry with a non-positive timestamp",
                throttle_duration_sec=2.0,
            )
            return
        if self._previous_stamp is not None and stamp <= self._previous_stamp:
            if self._previous_stamp - stamp > 1.0:
                self.get_logger().warning(
                    "FAST-LIO timestamp stepped backward; resetting velocity differentiation state",
                    throttle_duration_sec=2.0,
                )
                self._previous_stamp = None
                self._previous_translation = None
                self._previous_rotation = None
                self._filtered_twist = [0.0, 0.0, 0.0]
            else:
                self.get_logger().warning(
                    "Ignoring FAST-LIO odometry with a non-increasing timestamp",
                    throttle_duration_sec=2.0,
                )
                return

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

        output = Odometry()
        output.header.stamp = source.header.stamp
        output.header.frame_id = self._odom_frame
        output.child_frame_id = self._base_frame
        output.pose.pose.position.x = base_translation[0]
        output.pose.pose.position.y = base_translation[1]
        output.pose.pose.position.z = base_translation[2]
        output.pose.pose.orientation.x = base_rotation[0]
        output.pose.pose.orientation.y = base_rotation[1]
        output.pose.pose.orientation.z = base_rotation[2]
        output.pose.pose.orientation.w = base_rotation[3]
        output.pose.covariance = source.pose.covariance

        self._update_velocity(stamp, base_translation, base_rotation, source)
        output.twist.twist.linear.x = self._filtered_twist[0]
        output.twist.twist.linear.y = self._filtered_twist[1]
        output.twist.twist.angular.z = self._filtered_twist[2]
        output.twist.covariance[0] = 0.02 if self._has_source_twist(source) else 0.04
        output.twist.covariance[7] = 0.02 if self._has_source_twist(source) else 0.04
        output.twist.covariance[35] = 0.015 if self._has_source_twist(source) else 0.03

        self._publisher.publish(output)
        transform = TransformStamped()
        transform.header = output.header
        transform.child_frame_id = self._base_frame
        transform.transform.translation.x = base_translation[0]
        transform.transform.translation.y = base_translation[1]
        transform.transform.translation.z = base_translation[2]
        transform.transform.rotation = output.pose.pose.orientation
        self._tf_broadcaster.sendTransform(transform)
        self._last_source_at = time.monotonic()

        # Refresh high-rate IMU forward-propagation anchor & online gyro bias estimate.
        self._anchor_stamp = stamp
        self._prop_stamp = stamp
        self._prop_translation = base_translation
        self._prop_rotation = base_rotation
        self._anchor_v_base = (self._filtered_twist[0], self._filtered_twist[1], 0.0)
        self._anchor_pose_cov = source.pose.covariance
        self._anchor_has_twist = self._has_source_twist(source)
        self._last_pub_stamp = max(self._last_pub_stamp, stamp)
        if self._anchor_has_twist and self._last_imu_gyro is not None:
            omega_body = (
                float(source.twist.twist.angular.x),
                float(source.twist.twist.angular.y),
                float(source.twist.twist.angular.z),
            )
            omega_lidar_ref = rotate_vector(self._lidar_to_body_rotation, omega_body)
            for i in range(3):
                err = self._last_imu_gyro[i] - omega_lidar_ref[i]
                if abs(err) < 0.5:
                    self._gyro_bias_lidar[i] = 0.85 * self._gyro_bias_lidar[i] + 0.15 * err

    def _imu_callback(self, msg: Imu) -> None:
        gx = float(msg.angular_velocity.x)
        gy = float(msg.angular_velocity.y)
        gz = float(msg.angular_velocity.z)
        if not (math.isfinite(gx) and math.isfinite(gy) and math.isfinite(gz)):
            return
        self._last_imu_gyro = (gx, gy, gz)
        if (
            self._anchor_stamp is None
            or self._prop_stamp is None
            or self._prop_translation is None
            or self._prop_rotation is None
        ):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1.0e-9
        if stamp <= self._prop_stamp or stamp <= self._last_pub_stamp:
            return
        if stamp - self._anchor_stamp > self._max_imu_extrapolation_s:
            return
        dt = stamp - self._prop_stamp
        if dt > 0.05:
            return

        omega_lidar = (
            gx - self._gyro_bias_lidar[0],
            gy - self._gyro_bias_lidar[1],
            gz - self._gyro_bias_lidar[2],
        )
        omega_base = rotate_vector(self._base_to_lidar_rotation, omega_lidar)
        dq = quaternion_from_rotvec(omega_base, dt)
        new_rot = quaternion_multiply(self._prop_rotation, dq)
        v_world = rotate_vector(self._prop_rotation, self._anchor_v_base)
        new_pos = (
            self._prop_translation[0] + v_world[0] * dt,
            self._prop_translation[1] + v_world[1] * dt,
            self._prop_translation[2] + v_world[2] * dt,
        )
        self._prop_stamp = stamp
        self._prop_translation = new_pos
        self._prop_rotation = new_rot

        if stamp - self._last_pub_stamp < self._imu_min_period_s:
            return
        self._last_pub_stamp = stamp

        output = Odometry()
        output.header.stamp = msg.header.stamp
        output.header.frame_id = self._odom_frame
        output.child_frame_id = self._base_frame
        output.pose.pose.position.x = new_pos[0]
        output.pose.pose.position.y = new_pos[1]
        output.pose.pose.position.z = new_pos[2]
        output.pose.pose.orientation.x = new_rot[0]
        output.pose.pose.orientation.y = new_rot[1]
        output.pose.pose.orientation.z = new_rot[2]
        output.pose.pose.orientation.w = new_rot[3]
        if self._anchor_pose_cov is not None:
            output.pose.covariance = self._anchor_pose_cov
        output.twist.twist.linear.x = self._anchor_v_base[0]
        output.twist.twist.linear.y = self._anchor_v_base[1]
        output.twist.twist.angular.z = omega_base[2]
        output.twist.covariance[0] = 0.02 if self._anchor_has_twist else 0.04
        output.twist.covariance[7] = 0.02 if self._anchor_has_twist else 0.04
        output.twist.covariance[35] = 0.012
        self._publisher.publish(output)

        transform = TransformStamped()
        transform.header = output.header
        transform.child_frame_id = self._base_frame
        transform.transform.translation.x = new_pos[0]
        transform.transform.translation.y = new_pos[1]
        transform.transform.translation.z = new_pos[2]
        transform.transform.rotation = output.pose.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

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
        stamp: float,
        translation: tuple[float, float, float],
        rotation: tuple[float, float, float, float],
        source: Odometry,
    ) -> None:
        if self._has_source_twist(source):
            # Transform FAST-LIO's EKF body linear velocity and IMU gyro rate
            # directly into base_link using exact rigid-body kinematics:
            #   v_base = R_{base,body} * (v_body + omega_body x r_{body->base})
            #   omega_base = R_{base,body} * omega_body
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
            self._filtered_twist = [v_base[0], v_base[1], omega_base[2]]
        elif (
            self._previous_stamp is not None
            and self._previous_translation is not None
            and self._previous_rotation is not None
        ):
            dt = stamp - self._previous_stamp
            if 0.02 <= dt <= 0.5:
                world_velocity = tuple(
                    (current - previous) / dt
                    for current, previous in zip(translation, self._previous_translation)
                )
                body_velocity = rotate_vector(quaternion_conjugate(rotation), world_velocity)
                angular_z = wrap_angle(
                    quaternion_yaw(rotation) - quaternion_yaw(self._previous_rotation)
                ) / dt
                alpha = self._velocity_filter_alpha
                measurements = (body_velocity[0], body_velocity[1], angular_z)
                self._filtered_twist = [
                    alpha * measurement + (1.0 - alpha) * previous
                    for measurement, previous in zip(measurements, self._filtered_twist)
                ]
            elif dt > 0.5:
                self._filtered_twist = [0.0, 0.0, 0.0]
        self._previous_stamp = stamp
        self._previous_translation = translation
        self._previous_rotation = rotation

    def _check_source(self) -> None:
        now = time.monotonic()
        if self._last_source_at is None:
            timeout = float(self.get_parameter("startup_timeout_s").value)
            if now - self._started_at > timeout:
                raise RuntimeError(
                    f"No FAST-LIO odometry received within {timeout:.1f} seconds"
                )
            return
        timeout = float(self.get_parameter("stale_timeout_s").value)
        if now - self._last_source_at > timeout:
            raise RuntimeError(
                f"FAST-LIO odometry has been stale for more than {timeout:.1f} seconds"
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
