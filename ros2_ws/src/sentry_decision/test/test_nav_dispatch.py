"""Exercise the installed node against a localhost-only synthetic Nav2 server."""

import json
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '188':
        raise RuntimeError('Requires isolated localhost domain 188')
    rclpy.init(args=[])
    node = rclpy.create_node('test_nav_dispatch')
    accepted, canceled, states = [], [], []
    delayed = Future()
    requests = []

    async def accept(goal):
        requests.append(goal.pose)
        if len(requests) == 4:
            await delayed
        return GoalResponse.ACCEPT

    def finish(handle):
        handle.canceled()
        canceled.append(handle)
        return NavigateToPose.Result()

    group = ReentrantCallbackGroup()
    server = ActionServer(node, NavigateToPose, '/track3_test/navigate_to_pose', finish,
                          goal_callback=accept, handle_accepted_callback=accepted.append,
                          cancel_callback=lambda _: CancelResponse.ACCEPT,
                          callback_group=group)
    ready = node.create_publisher(Bool, '/icp_probe/ready', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    tf = node.create_publisher(TFMessage, '/tf', 10)
    odom = node.create_publisher(Odometry, '/odom', 10)
    cloud = node.create_publisher(PointCloud2, '/lidar/points_primary', 10)
    health = node.create_publisher(String, '/sentry/health', 10)
    referee = node.create_publisher(String, '/referee/state', 10)
    command = node.create_publisher(PoseStamped, '/referee/map_command', 10)
    node.create_subscription(String, '/decision/state', lambda m: states.append(json.loads(m.data)), 10, callback_group=group)
    localized = True
    hp = 400

    def feed():
        stamp = node.get_clock().now().to_msg()
        transform = TransformStamped(child_frame_id='base_link')
        transform.header.frame_id = 'map'
        transform.header.stamp = stamp
        transform.transform.rotation.w = 1.0
        tf.publish(TFMessage(transforms=[transform]))
        ready.publish(Bool(data=localized))
        odom.publish(Odometry(header=transform.header))
        cloud.publish(PointCloud2(header=transform.header))
        health.publish(String(data='{"usb":{"connected":true,"telemetry_fresh":true}}'))
        referee.publish(String(data=json.dumps(dict(
            referee_online=True, stamp_s=time.monotonic(), game_progress=4, team='red',
            robot_id=7, stage_remain_time_s=400, current_hp=hp, max_hp=400,
            barrel_heat=0, barrel_heat_limit=400))))

    def override(x):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.orientation.w = 1.0
        command.publish(msg)

    node.create_timer(0.05, feed, callback_group=group)
    process = subprocess.Popen([sys.argv[1], '--ros-args',
                                '-p', 'nav_action_name:=/track3_test/navigate_to_pose',
                                '-p', 'arena_profile:=local_test'])
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    finishing = set()

    def wait_until(condition):
        deadline = time.monotonic() + 5
        while not condition():
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'goals={len(accepted)}, cancels={len(canceled)}, last={states[-1:]}')
            executor.spin_once(timeout_sec=0.04)
            for handle in accepted:
                if handle.is_cancel_requested and id(handle) not in finishing:
                    finishing.add(id(handle))
                    handle.execute()

    try:
        wait_until(lambda: len(accepted) == 1 and command.get_subscription_count())
        assert requests[0].header.frame_id == 'map' and requests[0].pose.position.x == 1.0
        override(3.0)
        wait_until(lambda: len(accepted) == 2)
        assert canceled == accepted[:1] and requests[1].pose.position.x == 3.0
        override(3.2)
        wait_until(lambda: any((s['goal'] or {}).get('x') == 3.2 for s in states))
        assert len(requests) == 2
        override(3.5)
        wait_until(lambda: len(accepted) == 3)
        assert canceled == accepted[:2] and requests[2].pose.position.x == 3.5
        hp = 100
        wait_until(lambda: len(requests) == 4)
        assert canceled == accepted[:3] and requests[3].pose.position.x == -2.0
        localized = False
        ready.publish(Bool(data=False))
        wait_until(lambda: states[-1]['state'] == 'HOLD')
        delayed.set_result(True)
        wait_until(lambda: len(canceled) == 4)
        assert canceled == accepted and states[-1]['goal'] is None
    finally:
        if not delayed.done():
            delayed.set_result(True)
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        executor.shutdown(timeout_sec=1.0)
        server.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
