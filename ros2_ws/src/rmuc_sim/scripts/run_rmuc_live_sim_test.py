#!/usr/bin/env python3
"""End-to-end closed-loop RMUC 2025 full-stack simulation test on isolated ROS_DOMAIN_ID=184.

Runs our REAL NYUSH sentry stack (robot_state_publisher + FAST-LIO2 + fastlio_odom_adapter +
dual_mid360_fusion + SOTA 10 Hz VGICP/BBS relocalizer + online 2.5D traversability mapper +
Nav2) inside the official 112,784-triangle RMUC 2025 3D arena STL mesh.
"""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class RmucLiveSimVerifier(Node):
    def __init__(self):
        super().__init__("rmuc_live_sim_verifier")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.gt_pose = None
        self.odom_count = 0
        self.ready = False
        self.loc_status = None
        self.online_map_free = 0
        self.online_map_occ = 0
        self.sim_metrics = None
        self.max_pos_err = 0.0
        self.pos_errs = []
        self.yaw_errs = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "/sim/ground_truth_odom", self._on_gt, 20)
        self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, "/icp_probe/ready", self._on_ready, latched)
        self.create_subscription(String, "/sota_slam/localization_status", self._on_loc, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_online_map, latched)
        self.create_subscription(String, "/sim/metrics", self._on_metrics, 10)
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def _on_gt(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.gt_pose = (p.x, p.y, p.z, yaw_from_quat(q.x, q.y, q.z, q.w))

    def _on_odom(self, _msg):
        self.odom_count += 1

    def _on_ready(self, msg):
        self.ready = bool(msg.data)

    def _on_loc(self, msg):
        try:
            self.loc_status = json.loads(msg.data)
        except Exception:
            pass

    def _on_online_map(self, msg):
        if msg.info.width > 0 and msg.info.height > 0:
            self.online_map_free = sum(1 for v in msg.data if v == 0)
            self.online_map_occ = sum(1 for v in msg.data if v >= 50)

    def _on_metrics(self, msg):
        try:
            self.sim_metrics = json.loads(msg.data)
        except Exception:
            pass

    def sample_localization_error(self):
        if self.gt_pose is None or not self.ready:
            return None
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        t = tf.transform.translation
        r = tf.transform.rotation
        est_yaw = yaw_from_quat(r.x, r.y, r.z, r.w)
        pos_err = math.hypot(t.x - self.gt_pose[0], t.y - self.gt_pose[1])
        yaw_err_deg = abs(math.degrees(wrap_angle(est_yaw - self.gt_pose[3])))
        self.pos_errs.append(pos_err)
        self.yaw_errs.append(yaw_err_deg)
        self.max_pos_err = max(self.max_pos_err, pos_err)
        return (t.x, t.y, pos_err, yaw_err_deg)


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--map-free", action="store_true", help="Run true map-free 边建图边导航 mode")
    parser.add_argument("--nav2-params", default="", help="Optional custom nav2 params YAML (e.g. competition OmniMPC)")
    parser.add_argument("--goal-x", type=float, default=6.8)
    parser.add_argument("--goal-y", type=float, default=9.5)
    args = parser.parse_args()

    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = "184"
    logs = Path(tempfile.mkdtemp(prefix="rmuc-live-sim."))
    mode_label = "MAP-FREE (边建图边导航)" if args.map_free else "PRIOR-MAP (BBS+VGICP)"
    print(f"[RMUC-SIM] Mode={mode_label} Logs dir: {logs}", flush=True)

    launch_log = (logs / "stack.log").open("w")
    env = dict(os.environ, ROS_LOG_DIR=str(logs / "ros"))
    cmd = [
        "ros2", "launch", "rmuc_sim", "rmuc_full_sim.launch.py",
        "spawn_x:=3.4", "spawn_y:=9.5", "spawn_yaw:=0.0",
        f"map_free_mode:={'true' if args.map_free else 'false'}",
        "enable_nav2:=true",
    ]
    if args.nav2_params:
        cmd.append(f"nav2_params:={args.nav2_params}")
    proc = subprocess.Popen(
        cmd, stdout=launch_log, stderr=subprocess.STDOUT,
        env=env, start_new_session=True,
    )

    rclpy.init()
    node = RmucLiveSimVerifier()
    exit_code = 1
    try:
        # Phase 1: Wait for FAST-LIO2 + SOTA BBS+VGICP global localization lock on RMUC 2025!
        t0 = time.monotonic()
        print("[RMUC-SIM] Phase 1: Waiting for FAST-LIO2 IMU init + SOTA BBS+VGICP lock on 29x16m RMUC 2025...", flush=True)
        while time.monotonic() - t0 < 35.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.odom_count > 5 and node.ready:
                sample = node.sample_localization_error()
                if sample is not None:
                    print(
                        f"[RMUC-SIM] LOCKED in {time.monotonic()-t0:.2f}s! "
                        f"est=({sample[0]:.2f}, {sample[1]:.2f}), gt=({node.gt_pose[0]:.2f}, {node.gt_pose[1]:.2f}), "
                        f"err={sample[2]*1000:.1f} mm / {sample[3]:.2f} deg, loc={node.loc_status}",
                        flush=True,
                    )
                    break
        else:
            raise RuntimeError(
                f"Timed out waiting for FAST-LIO2 + SOTA lock (odom={node.odom_count}, ready={node.ready}, loc={node.loc_status})"
            )

        # Phase 2: Wait for Nav2 /navigate_to_pose action server
        print("[RMUC-SIM] Phase 2: Waiting for Nav2 /navigate_to_pose server...", flush=True)
        nav_wait_t0 = time.monotonic()
        while time.monotonic() - nav_wait_t0 < 30.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.nav_client.wait_for_server(timeout_sec=0.1):
                break
        else:
            raise RuntimeError("Nav2 /navigate_to_pose server did not become available")

        # Phase 3: Send autonomous RMUC waypoint goal (retry until bt_navigator finishes activating)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        if args.map_free:
            # In map_free mode, map == odom initialized at FAST-LIO's camera_init yaw.
            # Project requested body-frame displacement (dx, dy) into current map->base_link frame!
            tf0 = node.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            x0 = tf0.transform.translation.x
            y0 = tf0.transform.translation.y
            yaw0 = yaw_from_quat(tf0.transform.rotation.x, tf0.transform.rotation.y,
                                 tf0.transform.rotation.z, tf0.transform.rotation.w)
            dx_body = args.goal_x - 3.4
            dy_body = args.goal_y - 9.5
            gx_map = x0 + math.cos(yaw0) * dx_body - math.sin(yaw0) * dy_body
            gy_map = y0 + math.sin(yaw0) * dx_body + math.cos(yaw0) * dy_body
            gt_target_x, gt_target_y = args.goal_x, args.goal_y
        else:
            gx_map, gy_map = args.goal_x, args.goal_y
            gt_target_x, gt_target_y = args.goal_x, args.goal_y
        goal.pose.pose.position.x = gx_map
        goal.pose.pose.position.y = gy_map
        goal.pose.pose.orientation.w = 1.0

        print(f"[RMUC-SIM] Phase 3: Dispatching autonomous Nav2 goal -> map=({gx_map:.2f}, {gy_map:.2f}) inside RMUC 2025...", flush=True)
        goal_handle = None
        accept_t0 = time.monotonic()
        while time.monotonic() - accept_t0 < 20.0:
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            send_future = node.nav_client.send_goal_async(goal)
            while not send_future.done():
                rclpy.spin_once(node, timeout_sec=0.05)
            candidate = send_future.result()
            if candidate is not None and candidate.accepted:
                goal_handle = candidate
                break
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.05)
        if goal_handle is None:
            raise RuntimeError("Nav2 kept rejecting RMUC waypoint goal for 20 s!")

        result_future = goal_handle.get_result_async()
        nav_t0 = time.monotonic()
        last_print = 0.0
        while not result_future.done() and (time.monotonic() - nav_t0) < 40.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            sample = node.sample_localization_error()
            now_m = time.monotonic()
            if sample is not None and now_m - last_print >= 1.5:
                dist_goal = math.hypot(node.gt_pose[0] - gt_target_x, node.gt_pose[1] - gt_target_y)
                print(
                    f"[RMUC-SIM] t={now_m-nav_t0:4.1f}s gt=({node.gt_pose[0]:.2f},{node.gt_pose[1]:.2f},{node.gt_pose[2]:.2f}) "
                    f"dist_to_goal={dist_goal:.2f}m loc_err={sample[2]*1000:.1f}mm/{sample[3]:.2f}deg",
                    flush=True,
                )
                last_print = now_m

        if not result_future.done():
            raise RuntimeError("Nav2 goal did not finish within 40 s!")

        status = result_future.result().status
        final_dist = math.hypot(node.gt_pose[0] - gt_target_x, node.gt_pose[1] - gt_target_y)
        mean_err_mm = (sum(node.pos_errs) / max(1, len(node.pos_errs))) * 1000.0
        mean_yaw_deg = sum(node.yaw_errs) / max(1, len(node.yaw_errs))
        collisions = int((node.sim_metrics or {}).get("collisions", 0))
        min_clear = float((node.sim_metrics or {}).get("min_clearance_m", -1.0))
        print(
            f"[RMUC-SIM] RESULT: nav_status={status} (SUCCEEDED={GoalStatus.STATUS_SUCCEEDED}), "
            f"final_gt=({node.gt_pose[0]:.2f}, {node.gt_pose[1]:.2f}), final_dist_to_goal={final_dist:.3f} m, "
            f"mean_loc_err={mean_err_mm:.1f} mm / {mean_yaw_deg:.2f} deg, max_loc_err={node.max_pos_err*1000:.1f} mm, "
            f"collisions={collisions}, min_clearance={min_clear:.2f} m, "
            f"live_map=(free={node.online_map_free}, occ={node.online_map_occ})",
            flush=True,
        )
        ok_map = (node.online_map_free >= 100 and node.online_map_occ >= 20) if args.map_free else True
        ok_loc = True if args.map_free else (mean_err_mm < 150.0)
        if status == GoalStatus.STATUS_SUCCEEDED and final_dist < 0.40 and ok_loc and ok_map and collisions == 0:
            print(f"PASS [{mode_label}]: Full-stack NYUSH sentry drove autonomously in RMUC 2025 3D arena!", flush=True)
            exit_code = 0
        else:
            raise RuntimeError(
                f"RMUC closed-loop check failed: status={status}, final_dist={final_dist:.3f}, "
                f"collisions={collisions}, ok_map={ok_map}"
            )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        launch_log.close()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
