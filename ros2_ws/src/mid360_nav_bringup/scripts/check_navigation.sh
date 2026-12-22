#!/usr/bin/env bash
set -euo pipefail

script_real_dir="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
ros_env_script="$(cd -- "$script_real_dir/../../.." 2>/dev/null && pwd)/system/ros_env.sh"
if [ -r "$ros_env_script" ]; then
  # shellcheck disable=SC1090
  source "$ros_env_script"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

# Use one local rclpy node for the whole health check.  The ROS 2 CLI daemon on
# Humble can remain in a failed rclpy.ok() state after a command is interrupted,
# which made the previous sequence of `ros2 topic echo` calls report false
# failures even while every topic was healthy.
python3 - <<'PY'
import sys
import time

import rclpy
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener


SINGLE_LIDAR_TOPICS = (
    ('/livox/lidar', CustomMsg, 'MID-360 point cloud'),
    ('/livox/imu', Imu, 'MID-360 IMU'),
)
DUAL_LIDAR_TOPICS = (
    ('/livox/imu_192_168_1_182', Imu, 'Primary MID-360 IMU'),
    ('/livox/imu_192_168_1_3', Imu, 'Secondary MID-360 IMU'),
    ('/lidar/custom_fused', CustomMsg, 'Dual MID-360 FAST-LIO2 fused CustomMsg'),
    ('/lidar/points_fused', PointCloud2, 'Fused MID-360 point cloud'),
    ('/lidar/points_primary', PointCloud2, 'Primary Nav2 obstacle observations'),
    ('/lidar/points_secondary', PointCloud2, 'Secondary Nav2 obstacle observations'),
)
COMMON_TOPICS = (
    ('/Odometry', Odometry, 'FAST-LIO body odometry'),
    ('/cloud_registered_body', PointCloud2,
     'FAST-LIO motion-compensated body cloud'),
    ('/scan', LaserScan, '2D laser scan'),
    ('/odom', Odometry, 'Nav2 FAST-LIO odometry'),
    ('/map', OccupancyGrid, 'Nav2 occupancy map'),
    ('/icp_probe/ready', Bool, 'Localization readiness (/icp_probe/ready)'),
)
OPTIONAL_TOPICS = (
    ('/sota_slam/localization_status', String, 'SOTA BBS+VGICP status telemetry'),
    ('/perception/dynamic_obstacles', String, 'Kalman MOT dynamic obstacle tracker'),
)
EXPECTED_TRANSFORMS = (
    ('base_link', 'livox_frame'),
    ('odom', 'base_link'),
    ('map', 'odom'),
)


class NavigationHealthCheck(Node):
    def __init__(self):
        super().__init__('navigation_health_check')
        self.received = set()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for topic, msg_type, _ in SINGLE_LIDAR_TOPICS + DUAL_LIDAR_TOPICS + COMMON_TOPICS + OPTIONAL_TOPICS:
            if topic in ('/map', '/icp_probe/ready'):
                qos = map_qos
            elif topic in ('/sota_slam/localization_status', '/perception/dynamic_obstacles'):
                qos = 10
            else:
                qos = qos_profile_sensor_data
            self.create_subscription(
                msg_type,
                topic,
                lambda msg, name=topic: self.observe(name, msg),
                qos,
            )

    def observe(self, topic, message):
        if topic != '/lidar/points_fused' or message.width * message.height > 0:
            self.received.add(topic)

    def transform_ready(self, parent, child):
        return self.tf_buffer.can_transform(
            parent, child, Time(), timeout=Duration(seconds=0.0))


rclpy.init()
node = NavigationHealthCheck()
deadline = time.monotonic() + 12.0
graph_topics = set()

while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
    graph_topics = {name for name, _types in node.get_topic_names_and_types()}
    dual = any(node.count_publishers(topic) for topic in (
        '/lidar/points_fused', '/livox/imu_192_168_1_182', '/livox/imu_192_168_1_3'))
    expected_topics = COMMON_TOPICS + (DUAL_LIDAR_TOPICS if dual else SINGLE_LIDAR_TOPICS)
    expected_transforms = EXPECTED_TRANSFORMS + (
        (('base_link', 'livox_secondary_frame'),) if dual else ())
    topics_ready = all(topic in node.received for topic, _, _ in expected_topics)
    transforms_ready = all(
        node.transform_ready(parent, child)
        for parent, child in expected_transforms
    )
    action_ready = '/navigate_to_pose/_action/status' in graph_topics
    if topics_ready and transforms_ready and action_ready:
        break

failed = False
for topic, _msg_type, label in expected_topics:
    if topic in node.received:
        print(f'[OK]   {label} ({topic})')
    else:
        print(f'[FAIL] {label} ({topic})')
        failed = True

for parent, child in expected_transforms:
    if node.transform_ready(parent, child):
        print(f'[OK]   TF {parent} -> {child}')
    else:
        print(f'[FAIL] TF {parent} -> {child}')
        failed = True

for topic, _msg_type, label in OPTIONAL_TOPICS:
    if topic in node.received:
        print(f'[OK]   {label} ({topic})')
    else:
        print(f'[INFO] {label} ({topic}) not active in current mode')

if '/navigate_to_pose/_action/status' in graph_topics:
    print('[OK]   Nav2 navigate_to_pose action')
else:
    print('[FAIL] Nav2 navigate_to_pose action')
    failed = True

node.destroy_node()
rclpy.shutdown()
sys.exit(1 if failed else 0)
PY
