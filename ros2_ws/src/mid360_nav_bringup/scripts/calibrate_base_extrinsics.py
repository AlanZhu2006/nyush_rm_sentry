#!/usr/bin/env python3
"""Stage-2 Kinematic 3-DoF Self-Calibrator (base_link -> primary/secondary MID-360).

Calibrates the remaining 3 horizontal degrees of freedom (x1, y1, yaw1) relative
to the TRUE 4-swerve kinematic rotation center and chassis forward +X axis using:
  Phase 1 (3 s stationary): gravity/gyro bias baseline
  Phase 2 (pure in-place spin CW + CCW): exact linear least-squares circle-center
          fit from FAST-LIO /Odometry + independent MID-360 IMU centripetal check
  Phase 3 (pure straight forward drive ~1.5 m): chassis +X yaw alignment +
          /wheel/odom scale factor audit

Composes with Stage-1 static calibration YAML (from dual_mid360_static_calibrator)
to output complete, verified 12-DoF extrinsics for both MID-360 sensors!
"""

import argparse
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np
import yaml

G_MPS2 = 9.80665
# Official Livox MID-360 body (IMU) -> lidar optical frame translation (meters).
BODY_TO_LIDAR_T = np.array([-0.011, -0.02329, 0.04412], dtype=np.float64)


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def rot_xyz(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def rpy_from_rot(R: np.ndarray) -> tuple[float, float, float]:
    sy = max(-1.0, min(1.0, float(-R[2, 0])))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = math.atan2(float(-R[1, 2]), float(R[1, 1]))
        yaw = 0.0
    return roll, pitch, yaw


def make_tf(xyz, rpy) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rot_xyz(*rpy)
    T[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return T


def solve_spin_center(
    times: np.ndarray,
    positions_xy: np.ndarray,
    thetas: np.ndarray,
    allow_linear_drift: bool = True,
) -> dict:
    """Solve p(t) = p0 + (I - Rz(theta(t))) * c + d * t via linear least squares.

    Returns rotation center c in the sensor-attached horizontal frame L0 (so
    sensor position relative to rotation center in L0 is t_L0 = -c), plus residual RMSE.
    """
    n = len(times)
    if n < 15:
        raise ValueError(f'Too few spin samples ({n} < 15)')
    span_rad = float(np.max(thetas) - np.min(thetas))
    if span_rad < math.radians(120.0):
        raise ValueError(
            f'Insufficient spin rotation span ({math.degrees(span_rad):.1f} deg < 120 deg)'
        )

    t_rel = times - times[0]
    t_scale = max(float(t_rel[-1]), 1.0)
    t_norm = t_rel / t_scale

    cols = 6 if allow_linear_drift else 4
    A = np.zeros((2 * n, cols), dtype=np.float64)
    b = np.zeros(2 * n, dtype=np.float64)
    for i in range(n):
        c_th = math.cos(float(thetas[i]))
        s_th = math.sin(float(thetas[i]))
        # [1 - cos, sin; -sin, 1 - cos] * [cx, cy]^T + [p0x, p0y]^T + t * [dx, dy]^T = [px, py]^T
        A[2 * i, 0] = 1.0 - c_th
        A[2 * i, 1] = s_th
        A[2 * i, 2] = 1.0
        A[2 * i + 1, 0] = -s_th
        A[2 * i + 1, 1] = 1.0 - c_th
        A[2 * i + 1, 3] = 1.0
        if allow_linear_drift:
            A[2 * i, 4] = t_norm[i]
            A[2 * i + 1, 5] = t_norm[i]
        b[2 * i] = positions_xy[i, 0]
        b[2 * i + 1] = positions_xy[i, 1]

    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    resid = (A @ sol - b).reshape(n, 2)
    rmse_m = float(np.sqrt(np.mean(np.sum(resid * resid, axis=1))))
    c_l0 = sol[:2]
    drift_m = sol[4:6] if allow_linear_drift else np.zeros(2)
    return {
        'center_l0': c_l0,
        'lidar_in_l0': -c_l0,
        'rmse_m': rmse_m,
        'span_deg': math.degrees(span_rad),
        'drift_m': drift_m,
    }


def solve_imu_centripetal_check(
    imu_acc: np.ndarray,
    imu_gyr: np.ndarray,
    static_acc_mean: np.ndarray,
    static_gyr_mean: np.ndarray,
    roll_rad: float,
    pitch_rad: float,
    body_to_lidar_t: np.ndarray = BODY_TO_LIDAR_T,
) -> dict | None:
    """Independent physical cross-check of horizontal lever arm via centripetal accel."""
    if len(imu_acc) < 30:
        return None
    g_norm = float(np.linalg.norm(static_acc_mean))
    acc_scale = G_MPS2 if g_norm < 2.5 else 1.0  # Livox MID-360 reports accel in g!
    R_lvl = rot_xyz(roll_rad, pitch_rad, 0.0)

    d_acc_lvl = (R_lvl @ (imu_acc - static_acc_mean).T).T * acc_scale
    gyr_lvl = (R_lvl @ (imu_gyr - static_gyr_mean).T).T
    wz = gyr_lvl[:, 2]

    # Estimate angular acceleration to reject ramp-up/down tangential transients.
    dwz = np.gradient(wz) * 200.0 if len(wz) > 5 else np.zeros_like(wz)
    mask = (np.abs(wz) > 0.35) & (np.abs(dwz) < 0.8)
    if int(mask.sum()) < 20:
        return None

    w2 = wz[mask] ** 2
    a_xy = d_acc_lvl[mask, :2]
    # Centripetal acceleration at IMU: a_xy = -wz^2 * t_body_in_l0
    t_body_l0 = -(w2[:, None] * a_xy).sum(axis=0) / float(np.sum(w2 * w2))
    # Convert IMU lever arm to LiDAR optical frame lever arm
    b2l_lvl = (R_lvl @ body_to_lidar_t)[:2]
    t_lidar_l0 = t_body_l0 + b2l_lvl
    return {
        'lidar_in_l0_imu': t_lidar_l0,
        'samples': int(mask.sum()),
        'median_abs_wz': float(np.median(np.abs(wz[mask]))),
    }


def solve_straight_yaw(
    positions_xy: np.ndarray,
    thetas: np.ndarray,
    cmd_angle_rad: float = 0.0,
) -> dict:
    """Recover primary LiDAR yaw relative to chassis +X from pure straight translation.

    cmd_angle_rad is the commanded motion direction in base_link:
      W (+X): 0, S (-X): pi, A (+Y): +pi/2, D (-Y): -pi/2.
    """
    if len(positions_xy) < 8:
        raise ValueError('Too few straight-drive samples')
    yaw_drift_rad = float(thetas[-1] - thetas[0])
    # Rotate displacement into sensor-attached horizontal frame at the mid-heading of the episode.
    theta_mid = float(np.mean(thetas))
    dp_l0 = positions_xy[-1] - positions_xy[0]
    dist_m = float(np.linalg.norm(dp_l0))
    if dist_m < 0.45:
        raise ValueError(f'Straight drive too short ({dist_m:.2f} m < 0.45 m)')
    c, s = math.cos(-theta_mid), math.sin(-theta_mid)
    dp_sensor_horiz = np.array([c * dp_l0[0] - s * dp_l0[1], s * dp_l0[0] + c * dp_l0[1]])
    meas_angle = math.atan2(float(dp_sensor_horiz[1]), float(dp_sensor_horiz[0]))
    yaw_base_l1 = math.atan2(
        math.sin(cmd_angle_rad - meas_angle),
        math.cos(cmd_angle_rad - meas_angle),
    )
    return {
        'yaw_base_l1_rad': yaw_base_l1,
        'distance_m': dist_m,
        'yaw_drift_deg': math.degrees(yaw_drift_rad),
    }


def combine_stage1_and_stage2(
    lidar_in_l0: np.ndarray,
    yaw_base_l1_rad: float,
    roll1_rad: float,
    pitch1_rad: float,
    z1_m: float,
    t_l1_l2_xyz=None,
    t_l1_l2_rpy=None,
) -> dict:
    """Compose calibrated 12-DoF base_link -> L1 and base_link -> L2 mounts."""
    c, s = math.cos(yaw_base_l1_rad), math.sin(yaw_base_l1_rad)
    xy_base = np.array([
        c * lidar_in_l0[0] - s * lidar_in_l0[1],
        s * lidar_in_l0[0] + c * lidar_in_l0[1],
    ])
    p_xyz = [float(xy_base[0]), float(xy_base[1]), float(z1_m)]
    p_rpy = [float(roll1_rad), float(pitch1_rad), float(yaw_base_l1_rad)]
    result = {'primary_in_base': {'xyz': p_xyz, 'rpy': p_rpy}}

    if t_l1_l2_xyz is not None and t_l1_l2_rpy is not None:
        T_base_l1 = make_tf(p_xyz, p_rpy)
        T_l1_l2 = make_tf(t_l1_l2_xyz, t_l1_l2_rpy)
        T_base_l2 = T_base_l1 @ T_l1_l2
        s_xyz = T_base_l2[:3, 3].tolist()
        s_rpy = list(rpy_from_rot(T_base_l2[:3, :3]))
        result['secondary_in_base'] = {'xyz': s_xyz, 'rpy': s_rpy}
    return result


def run_interactive(args):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    stage1 = None
    if args.stage1_yaml:
        stage1 = yaml.safe_load(Path(args.stage1_yaml).read_text(encoding='utf-8'))

    rclpy.init()

    class Recorder(Node):
        def __init__(self):
            super().__init__('calibrate_base_extrinsics')
            self.lock = threading.Lock()
            self.phase = 'idle'
            self.data = {
                'static_odom': [], 'static_imu': [],
                'spin_odom': [], 'spin_imu': [], 'spin_wheel': [],
                'straight_odom': [], 'straight_wheel': [],
            }
            self.create_subscription(Odometry, args.odom_topic, self._on_odom, 50)
            self.create_subscription(Imu, args.imu_topic, self._on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, args.wheel_odom_topic, self._on_wheel, 50)

        def _on_odom(self, msg: Odometry):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            item = (t, p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            with self.lock:
                if self.phase == 'static':
                    self.data['static_odom'].append(item)
                elif self.phase == 'spin':
                    self.data['spin_odom'].append(item)
                elif self.phase == 'straight':
                    self.data['straight_odom'].append(item)

        def _on_imu(self, msg: Imu):
            item = (
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z,
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
            )
            with self.lock:
                if self.phase == 'static':
                    self.data['static_imu'].append(item)
                elif self.phase == 'spin':
                    self.data['spin_imu'].append(item)

        def _on_wheel(self, msg: Odometry):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            item = (t, p.x, p.y, yaw)
            with self.lock:
                if self.phase == 'spin':
                    self.data['spin_wheel'].append(item)
                elif self.phase == 'straight':
                    self.data['straight_wheel'].append(item)

    node = Recorder()
    stop_spin = threading.Event()

    def spin_loop():
        while not stop_spin.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)

    spinner = threading.Thread(target=spin_loop, daemon=True)
    spinner.start()

    try:
        print('\n=== Stage-2 Kinematic 3-DoF Self-Calibration ===')
        print(f'Listening: odom={args.odom_topic}, imu={args.imu_topic}, wheel={args.wheel_odom_topic}')
        print('Ensure FAST-LIO is running (e.g. just map) and robot is on flat ground with ~2x2m clearance.')

        input('\n[Phase 1/3] Keep the robot COMPLETELY STILL and press Enter to record 3 s baseline...')
        with node.lock:
            node.phase = 'static'
        time.sleep(3.0)
        with node.lock:
            node.phase = 'idle'
            s_odom = list(node.data['static_odom'])
            s_imu = list(node.data['static_imu'])
        if len(s_odom) < 5 or len(s_imu) < 50:
            raise RuntimeError(f'Insufficient baseline data: odom={len(s_odom)}, imu={len(s_imu)}')

        # Establish initial reference pose R_wb0 and L0 frame
        q0 = s_odom[-1][4:8]
        R_wb0 = quat_to_rot(*q0)
        p_wL0 = np.array(s_odom[-1][1:4]) + R_wb0 @ BODY_TO_LIDAR_T
        _, _, psi0 = rpy_from_rot(R_wb0)
        R_z_neg_psi0 = rot_xyz(0.0, 0.0, -psi0)[:2, :2]

        s_imu_arr = np.array(s_imu)
        static_acc = s_imu_arr[:, :3].mean(axis=0)
        static_gyr = s_imu_arr[:, 3:6].mean(axis=0)
        g_hat = static_acc / np.linalg.norm(static_acc)
        imu_pitch = math.asin(max(-1.0, min(1.0, float(-g_hat[0]))))
        imu_roll = math.atan2(float(g_hat[1]), float(g_hat[2]))
        print(f'  Baseline OK: odom={len(s_odom)}, imu={len(s_imu)}, roll={math.degrees(imu_roll):+.2f}°, pitch={math.degrees(imu_pitch):+.2f}°')

        input('\n[Phase 2/3] Press Enter, then spin PURELY IN PLACE ~1.5 turns CW + ~1.5 turns CCW (WASD Q/E only), then press Enter again...')
        with node.lock:
            node.phase = 'spin'
        input('  Recording spin... press Enter AFTER robot has stopped completely: ')
        with node.lock:
            node.phase = 'idle'
            sp_odom = list(node.data['spin_odom'])
            sp_imu = list(node.data['spin_imu'])
            sp_wheel = list(node.data['spin_wheel'])

        def extract_l0_traj(samples):
            ts, xys, ths = [], [], []
            for item in samples:
                t = item[0]
                R_wb = quat_to_rot(*item[4:8])
                p_wL = np.array(item[1:4]) + R_wb @ BODY_TO_LIDAR_T
                dp = p_wL - p_wL0
                xy_l0 = R_z_neg_psi0 @ dp[:2]
                R_rel = R_wb @ R_wb0.T
                th = math.atan2(float(R_rel[1, 0]), float(R_rel[0, 0]))
                ts.append(t)
                xys.append(xy_l0)
                ths.append(th)
            return np.array(ts), np.array(xys), np.unwrap(np.array(ths))

        sp_t, sp_xy, sp_th = extract_l0_traj(sp_odom)
        spin_res = solve_spin_center(sp_t, sp_xy, sp_th, allow_linear_drift=True)
        print(f'  Spin fit OK: span={spin_res["span_deg"]:.1f}°, RMSE={spin_res["rmse_m"]*1000:.1f} mm, drift={np.linalg.norm(spin_res["drift_m"])*1000:.1f} mm')
        print(f'  Primary LiDAR in L0 (from circle fit): ({spin_res["lidar_in_l0"][0]:+.4f}, {spin_res["lidar_in_l0"][1]:+.4f}) m')

        imu_check = solve_imu_centripetal_check(
            np.array(sp_imu)[:, :3] if sp_imu else np.empty((0, 3)),
            np.array(sp_imu)[:, 3:6] if sp_imu else np.empty((0, 3)),
            static_acc, static_gyr, imu_roll, imu_pitch,
        )
        if imu_check is not None:
            diff_cm = float(np.linalg.norm(imu_check['lidar_in_l0_imu'] - spin_res['lidar_in_l0']) * 100.0)
            print(f'  IMU centripetal cross-check (N={imu_check["samples"]}, |wz|={imu_check["median_abs_wz"]:.2f} rad/s): '
                  f'({imu_check["lidar_in_l0_imu"][0]:+.4f}, {imu_check["lidar_in_l0_imu"][1]:+.4f}) m (diff={diff_cm:.1f} cm)')

        input('\n[Phase 3/3] Press Enter, then drive STRAIGHT FORWARD 1.5-2.0 m (WASD W key ONLY, no rotation!), stop, and press Enter...')
        with node.lock:
            node.phase = 'straight'
        input('  Recording straight drive... press Enter AFTER robot has stopped completely: ')
        with node.lock:
            node.phase = 'idle'
            st_odom = list(node.data['straight_odom'])
            st_wheel = list(node.data['straight_wheel'])

        _, st_xy, st_th = extract_l0_traj(st_odom)
        straight_res = solve_straight_yaw(st_xy, st_th)
        print(f'  Straight drive OK: dist={straight_res["distance_m"]:.3f} m, yaw_drift={straight_res["yaw_drift_deg"]:+.2f}°')
        print(f'  Primary LiDAR yaw in base_link: {straight_res["yaw_base_l1_rad"]:+.5f} rad ({math.degrees(straight_res["yaw_base_l1_rad"]):+.2f}°)')

        # Wheel odom scale audit
        if len(st_wheel) >= 5:
            w_dist = math.hypot(st_wheel[-1][1] - st_wheel[0][1], st_wheel[-1][2] - st_wheel[0][2])
            if w_dist > 0.1:
                print(f'  /wheel/odom straight audit: wheel={w_dist:.3f} m vs lidar={straight_res["distance_m"]:.3f} m '
                      f'(scale ratio lidar/wheel = {straight_res["distance_m"] / w_dist:.4f})')

        roll1 = stage1['primary_in_base']['rpy'][0] if stage1 else imu_roll
        pitch1 = stage1['primary_in_base']['rpy'][1] if stage1 else imu_pitch
        z1 = stage1['primary_in_base']['xyz'][2] if stage1 else args.default_z
        t12_xyz = stage1['secondary_in_primary']['xyz'] if stage1 and 'secondary_in_primary' in stage1 else None
        t12_rpy = stage1['secondary_in_primary']['rpy'] if stage1 and 'secondary_in_primary' in stage1 else None

        final = combine_stage1_and_stage2(
            spin_res['lidar_in_l0'], straight_res['yaw_base_l1_rad'],
            roll1, pitch1, z1, t12_xyz, t12_rpy,
        )
        print('\n================ FINAL 12-DoF CALIBRATED EXTRINSICS ================')
        p_xyz = final['primary_in_base']['xyz']
        p_rpy = final['primary_in_base']['rpy']
        print(f'Primary   in base_link: xyz=[{p_xyz[0]:+.4f}, {p_xyz[1]:+.4f}, {p_xyz[2]:+.4f}]  '
              f'rpy=[{p_rpy[0]:+.5f}, {p_rpy[1]:+.5f}, {p_rpy[2]:+.5f}]')
        if 'secondary_in_base' in final:
            s_xyz = final['secondary_in_base']['xyz']
            s_rpy = final['secondary_in_base']['rpy']
            print(f'Secondary in base_link: xyz=[{s_xyz[0]:+.4f}, {s_xyz[1]:+.4f}, {s_xyz[2]:+.4f}]  '
                  f'rpy=[{s_rpy[0]:+.5f}, {s_rpy[1]:+.5f}, {s_rpy[2]:+.5f}]')
        if args.output_yaml:
            Path(args.output_yaml).write_text(yaml.safe_dump(final, sort_keys=False), encoding='utf-8')
            print(f'Saved full calibration YAML to {args.output_yaml}')
    finally:
        stop_spin.set()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()


def _extract_l0_traj(samples, R_wb0, p_wL0, R_z_neg_psi0):
    ts, xys, ths = [], [], []
    for item in samples:
        t = item[0]
        R_wb = quat_to_rot(*item[4:8])
        p_wL = np.array(item[1:4]) + R_wb @ BODY_TO_LIDAR_T
        dp = p_wL - p_wL0
        xy_l0 = R_z_neg_psi0 @ dp[:2]
        R_rel = R_wb @ R_wb0.T
        th = math.atan2(float(R_rel[1, 0]), float(R_rel[0, 0]))
        ts.append(t)
        xys.append(xy_l0)
        ths.append(th)
    return np.array(ts), np.array(xys), np.unwrap(np.array(ths))


def _print_and_save_result(
    stage1, spin_res, straight_res, imu_check,
    imu_roll, imu_pitch, default_z,
    st_wheel, sp_wheel, output_yaml,
):
    print(
        f'\n[Spin] span={spin_res["span_deg"]:.1f}°, '
        f'RMSE={spin_res["rmse_m"]*1000:.1f} mm, '
        f'drift={np.linalg.norm(spin_res["drift_m"])*1000:.1f} mm'
    )
    print(
        f'  Primary LiDAR in L0 (circle fit): '
        f'({spin_res["lidar_in_l0"][0]:+.4f}, {spin_res["lidar_in_l0"][1]:+.4f}) m'
    )
    if imu_check is not None:
        diff_cm = float(np.linalg.norm(imu_check['lidar_in_l0_imu'] - spin_res['lidar_in_l0']) * 100.0)
        print(
            f'  IMU centripetal check (N={imu_check["samples"]}, |wz|={imu_check["median_abs_wz"]:.2f} rad/s): '
            f'({imu_check["lidar_in_l0_imu"][0]:+.4f}, {imu_check["lidar_in_l0_imu"][1]:+.4f}) m '
            f'(diff={diff_cm:.1f} cm)'
        )
    print(
        f'[Straight] dist={straight_res["distance_m"]:.3f} m, '
        f'yaw_drift={straight_res["yaw_drift_deg"]:+.2f}°'
    )
    print(
        f'  Primary LiDAR yaw in base_link: '
        f'{straight_res["yaw_base_l1_rad"]:+.5f} rad ({math.degrees(straight_res["yaw_base_l1_rad"]):+.2f}°)'
    )
    wheel_straight_ratio = None
    if len(st_wheel) >= 5:
        w_dist = math.hypot(st_wheel[-1][1] - st_wheel[0][1], st_wheel[-1][2] - st_wheel[0][2])
        if w_dist > 0.1:
            wheel_straight_ratio = straight_res['distance_m'] / w_dist
            print(
                f'  /wheel/odom straight audit: wheel={w_dist:.3f} m vs lidar={straight_res["distance_m"]:.3f} m '
                f'(lidar/wheel = {wheel_straight_ratio:.4f})'
            )
    wheel_yaw_ratio = None
    if len(sp_wheel) >= 10:
        w_yaws = np.unwrap([item[3] for item in sp_wheel])
        w_span_deg = abs(math.degrees(float(w_yaws[-1] - w_yaws[0])))
        if w_span_deg > 30.0:
            wheel_yaw_ratio = spin_res['span_deg'] / w_span_deg
            print(
                f'  /wheel/odom spin audit: wheel={w_span_deg:.1f}° vs lidar={spin_res["span_deg"]:.1f}° '
                f'(lidar/wheel = {wheel_yaw_ratio:.4f})'
            )

    roll1 = stage1['primary_in_base']['rpy'][0] if stage1 else imu_roll
    pitch1 = stage1['primary_in_base']['rpy'][1] if stage1 else imu_pitch
    z1 = stage1['primary_in_base']['xyz'][2] if stage1 else default_z
    t12_xyz = stage1['secondary_in_primary']['xyz'] if stage1 and 'secondary_in_primary' in stage1 else None
    t12_rpy = stage1['secondary_in_primary']['rpy'] if stage1 and 'secondary_in_primary' in stage1 else None

    final = combine_stage1_and_stage2(
        spin_res['lidar_in_l0'], straight_res['yaw_base_l1_rad'],
        roll1, pitch1, z1, t12_xyz, t12_rpy,
    )
    final['diagnostics'] = {
        'spin_span_deg': float(spin_res['span_deg']),
        'spin_rmse_mm': float(spin_res['rmse_m'] * 1000.0),
        'spin_drift_mm': float(np.linalg.norm(spin_res['drift_m']) * 1000.0),
        'straight_dist_m': float(straight_res['distance_m']),
        'straight_yaw_drift_deg': float(straight_res['yaw_drift_deg']),
        'wheel_straight_ratio': float(wheel_straight_ratio) if wheel_straight_ratio else None,
        'wheel_yaw_ratio': float(wheel_yaw_ratio) if wheel_yaw_ratio else None,
    }
    print('\n================ FINAL 12-DoF CALIBRATED EXTRINSICS ================', flush=True)
    p_xyz = final['primary_in_base']['xyz']
    p_rpy = final['primary_in_base']['rpy']
    print(
        f'Primary   in base_link: xyz=[{p_xyz[0]:+.4f}, {p_xyz[1]:+.4f}, {p_xyz[2]:+.4f}]  '
        f'rpy=[{p_rpy[0]:+.5f}, {p_rpy[1]:+.5f}, {p_rpy[2]:+.5f}]',
        flush=True,
    )
    if 'secondary_in_base' in final:
        s_xyz = final['secondary_in_base']['xyz']
        s_rpy = final['secondary_in_base']['rpy']
        print(
            f'Secondary in base_link: xyz=[{s_xyz[0]:+.4f}, {s_xyz[1]:+.4f}, {s_xyz[2]:+.4f}]  '
            f'rpy=[{s_rpy[0]:+.5f}, {s_rpy[1]:+.5f}, {s_rpy[2]:+.5f}]',
            flush=True,
        )
        inside_p = abs(p_xyz[0]) <= 0.275 and abs(p_xyz[1]) <= 0.275
        inside_s = abs(s_xyz[0]) <= 0.275 and abs(s_xyz[1]) <= 0.275
        print(
            f'Footprint check (+/-0.275 m): primary={"INSIDE" if inside_p else "OUTSIDE"}, '
            f'secondary={"INSIDE" if inside_s else "OUTSIDE"}',
            flush=True,
        )
    if output_yaml:
        Path(output_yaml).write_text(yaml.safe_dump(final, sort_keys=False), encoding='utf-8')
        print(f'Saved full calibration YAML to {output_yaml}', flush=True)
    return final


def run_auto_foxglove(args):
    """Hands-free calibration listener designed for Foxglove Mapping + Manual Control."""
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    stage1 = None
    if args.stage1_yaml and Path(args.stage1_yaml).is_file():
        stage1 = yaml.safe_load(Path(args.stage1_yaml).read_text(encoding='utf-8'))

    rclpy.init()

    class AutoRecorder(Node):
        def __init__(self):
            super().__init__('calibrate_base_extrinsics')
            self.odom_all = []
            self.imu_all = []
            self.wheel_all = []
            self.latest_cmd = (0.0, 0.0, 0.0, 0.0)  # mono_t, vx, vy, wz
            self.create_subscription(Odometry, args.odom_topic, self._on_odom, 50)
            self.create_subscription(Imu, args.imu_topic, self._on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, args.wheel_odom_topic, self._on_wheel, 50)
            self.create_subscription(Twist, args.cmd_vel_topic, self._on_cmd, 20)

        def _on_cmd(self, msg: Twist):
            self.latest_cmd = (time.monotonic(), msg.linear.x, msg.linear.y, msg.angular.z)

        def _on_odom(self, msg: Odometry):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            mono = time.monotonic()
            ct, vx, vy, wz = self.latest_cmd
            if mono - ct > 0.35:
                vx = vy = wz = 0.0
            self.odom_all.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, vx, vy, wz, mono))

        def _on_imu(self, msg: Imu):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.imu_all.append((
                t,
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z,
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                time.monotonic(),
            ))

        def _on_wheel(self, msg: Odometry):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.wheel_all.append((t, p.x, p.y, yaw, time.monotonic()))

    node = AutoRecorder()
    print('=== Hands-Free Foxglove Calibration Listener (--auto) ===', flush=True)
    print(f'Topics: odom={args.odom_topic}, imu={args.imu_topic}, cmd={args.cmd_vel_topic}, wheel={args.wheel_odom_topic}', flush=True)
    print('Waiting for FAST-LIO /Odometry (click "Start mapping" in Foxglove)...', flush=True)

    baseline_done = False
    R_wb0 = p_wL0 = R_z_neg_psi0 = None
    static_acc = static_gyr = None
    imu_roll = imu_pitch = 0.0
    still_since = None

    active_mode = None  # 'spin' | 'straight' | None
    active_cmd_angle = 0.0
    ep_start_idx = 0
    ep_start_imu = 0
    ep_start_wheel = 0
    ep_pause_since = None

    best_spin = None      # (span_deg, spin_res, imu_check, sp_wheel)
    best_straight = None  # (dist_m, straight_res, st_wheel)
    last_status_t = time.monotonic()
    last_n_odom = 0

    saved_archive = False

    def save_raw_archive():
        nonlocal saved_archive
        if saved_archive:
            return
        if args.save_npz and node.odom_all:
            np.savez(
                args.save_npz,
                odom=np.array(node.odom_all),
                imu=np.array(node.imu_all) if node.imu_all else np.empty((0, 8)),
                wheel=np.array(node.wheel_all) if node.wheel_all else np.empty((0, 5)),
            )
            saved_archive = True
            print(f'Saved raw recording ({len(node.odom_all)} odom, {len(node.imu_all)} imu) to {args.save_npz}', flush=True)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            n_odom = len(node.odom_all)
            if n_odom < 2 or n_odom == last_n_odom:
                continue
            last_n_odom = n_odom

            cur = node.odom_all[-1]
            # Use a ~0.8s window (8 samples at 10 Hz) so 3-4mm scan-to-scan FAST-LIO
            # jitter never triggers false motion or resets stillness detection.
            win_idx = max(0, n_odom - 9)
            ref = node.odom_all[win_idx]
            win_dt = max(cur[0] - ref[0], 0.05)
            R_cur = quat_to_rot(*cur[4:8])
            R_ref = quat_to_rot(*ref[4:8])
            R_win = R_cur @ R_ref.T
            win_dyaw = abs(math.atan2(float(R_win[1, 0]), float(R_win[0, 0])))
            win_dxy = math.hypot(cur[1] - ref[1], cur[2] - ref[2])
            lin_speed = win_dxy / win_dt
            ang_speed = win_dyaw / win_dt
            cmd_vx, cmd_vy, cmd_wz = cur[8], cur[9], cur[10]
            cmd_lin = math.hypot(cmd_vx, cmd_vy)
            is_still = (
                win_dxy < 0.04 and win_dyaw < 0.04
                and cmd_lin < 0.01 and abs(cmd_wz) < 0.01
            )

            # 1. Capture 2.0s stationary baseline right after FAST-LIO starts
            if not baseline_done:
                if is_still:
                    if still_since is None:
                        still_since = now
                        base_odom_start = n_odom - 1
                        base_imu_start = len(node.imu_all)
                    elif now - still_since >= 2.0 and (n_odom - base_odom_start) >= 12 and (len(node.imu_all) - base_imu_start) >= 80:
                        R_wb0 = R_cur
                        p_wL0 = np.array(cur[1:4]) + R_wb0 @ BODY_TO_LIDAR_T
                        _, _, psi0 = rpy_from_rot(R_wb0)
                        R_z_neg_psi0 = rot_xyz(0.0, 0.0, -psi0)[:2, :2]
                        s_imu = np.array([x[1:7] for x in node.imu_all[base_imu_start:]])
                        static_acc = s_imu[:, :3].mean(axis=0)
                        static_gyr = s_imu[:, 3:6].mean(axis=0)
                        g_hat = static_acc / np.linalg.norm(static_acc)
                        imu_pitch = math.asin(max(-1.0, min(1.0, float(-g_hat[0]))))
                        imu_roll = math.atan2(float(g_hat[1]), float(g_hat[2]))
                        baseline_done = True
                        print(
                            f'[READY] Static baseline locked (odom={n_odom}, imu={len(node.imu_all)}, '
                            f'roll={math.degrees(imu_roll):+.2f}°, pitch={math.degrees(imu_pitch):+.2f}°). '
                            'Now drive in Foxglove Manual control:\n'
                            '  - Spin: hold Q (or E) for ~1.5 turns (>= 320°), then pause 2 s;\n'
                            '  - Straight: hold W (or S/A/D) for ~1.2-2.0 m, then pause 2 s.',
                            flush=True,
                        )
                else:
                    still_since = None
                continue

            # 2. Classify current motion intent (prefer /cmd_vel when active, fallback to kinematics)
            cmd_spin = abs(cmd_wz) > 0.10 and cmd_lin < 0.01
            cmd_straight = cmd_lin > 0.05 and abs(cmd_wz) < 0.01
            kin_spin = ang_speed > 0.18 and lin_speed < 0.28 and cmd_lin < 0.01
            kin_straight = lin_speed > 0.08 and ang_speed < 0.08 and abs(cmd_wz) < 0.01

            if active_mode is None:
                if cmd_spin or kin_spin:
                    active_mode = 'spin'
                    ep_start_idx = max(0, n_odom - 5)
                    ep_start_imu = max(0, len(node.imu_all) - 40)
                    ep_start_wheel = max(0, len(node.wheel_all) - 5)
                    ep_pause_since = None
                    print('[AUTO] Spin episode started...', flush=True)
                elif cmd_straight or kin_straight:
                    active_mode = 'straight'
                    active_cmd_angle = math.atan2(cmd_vy, cmd_vx) if cmd_straight else 0.0
                    ep_start_idx = max(0, n_odom - 5)
                    ep_start_wheel = max(0, len(node.wheel_all) - 5)
                    ep_pause_since = None
                    print(
                        f'[AUTO] Straight episode started (cmd_dir={math.degrees(active_cmd_angle):+.0f}°)...',
                        flush=True,
                    )
            else:
                # If command direction changes mid-episode (e.g. W -> S without 2s pause),
                # finalize the current episode cleanly before starting the new one!
                direction_switched = False
                if active_mode == 'straight' and cmd_straight:
                    new_ang = math.atan2(cmd_vy, cmd_vx)
                    ang_diff = abs(math.atan2(math.sin(new_ang - active_cmd_angle), math.cos(new_ang - active_cmd_angle)))
                    if ang_diff > math.radians(30.0):
                        direction_switched = True
                elif active_mode == 'straight' and cmd_spin:
                    direction_switched = True
                elif active_mode == 'spin' and cmd_straight:
                    direction_switched = True

                finalize_now = direction_switched
                if is_still and not direction_switched:
                    if ep_pause_since is None:
                        ep_pause_since = now
                    elif now - ep_pause_since >= 1.5:
                        finalize_now = True
                elif not direction_switched:
                    ep_pause_since = None

                if finalize_now:
                    end_idx = max(ep_start_idx + 2, n_odom - (2 if direction_switched else 0))
                    ep_odom = node.odom_all[ep_start_idx:end_idx]
                    ep_wheel = node.wheel_all[ep_start_wheel:]
                    ts, xys, ths = _extract_l0_traj(ep_odom, R_wb0, p_wL0, R_z_neg_psi0)
                    if active_mode == 'spin':
                        span_deg = math.degrees(float(np.max(ths) - np.min(ths)))
                        if span_deg >= args.min_spin_deg:
                            try:
                                s_res = solve_spin_center(ts, xys, ths, allow_linear_drift=True)
                                ep_imu = np.array([x[1:7] for x in node.imu_all[ep_start_imu:]])
                                i_chk = solve_imu_centripetal_check(
                                    ep_imu[:, :3] if len(ep_imu) else np.empty((0, 3)),
                                    ep_imu[:, 3:6] if len(ep_imu) else np.empty((0, 3)),
                                    static_acc, static_gyr, imu_roll, imu_pitch,
                                )
                                if best_spin is None or span_deg > best_spin[0]:
                                    best_spin = (span_deg, s_res, i_chk, ep_wheel)
                                print(
                                    f'[OK] Spin episode locked: span={span_deg:.1f}°, '
                                    f'RMSE={s_res["rmse_m"]*1000:.1f} mm, '
                                    f't_L0=({s_res["lidar_in_l0"][0]:+.4f}, {s_res["lidar_in_l0"][1]:+.4f}) m',
                                    flush=True,
                                )
                            except ValueError as exc:
                                print(f'[WARN] Spin episode rejected: {exc}', flush=True)
                        else:
                            print(
                                f'[INFO] Spin too short ({span_deg:.1f}° < {args.min_spin_deg:.0f}°); keep spinning more turns.',
                                flush=True,
                            )
                    elif active_mode == 'straight':
                        dist_m = float(np.linalg.norm(xys[-1] - xys[0]))
                        yaw_drift = abs(math.degrees(float(ths[-1] - ths[0])))
                        if dist_m >= args.min_straight_m and yaw_drift <= 12.0:
                            try:
                                st_res = solve_straight_yaw(xys, ths, cmd_angle_rad=active_cmd_angle)
                                if best_straight is None or dist_m > best_straight[0]:
                                    best_straight = (dist_m, st_res, ep_wheel)
                                print(
                                    f'[OK] Straight episode locked (cmd={math.degrees(active_cmd_angle):+.0f}°): '
                                    f'dist={dist_m:.3f} m, yaw_drift={st_res["yaw_drift_deg"]:+.2f}°, '
                                    f'yaw1={math.degrees(st_res["yaw_base_l1_rad"]):+.2f}°',
                                    flush=True,
                                )
                            except ValueError as exc:
                                print(f'[WARN] Straight episode rejected: {exc}', flush=True)
                        else:
                            print(
                                f'[INFO] Straight drive rejected (dist={dist_m:.2f}m, yaw_drift={yaw_drift:.1f}°); '
                                f'need >= {args.min_straight_m:.1f}m straight.',
                                flush=True,
                            )
                    active_mode = None
                    ep_pause_since = None

                    if best_spin is not None and best_straight is not None:
                        save_raw_archive()
                        _print_and_save_result(
                            stage1, best_spin[1], best_straight[1], best_spin[2],
                            imu_roll, imu_pitch, args.default_z,
                            best_straight[2], best_spin[3], args.output_yaml,
                        )
                        return
                elif now - last_status_t >= 2.5:
                    last_status_t = now
                    ep_odom = node.odom_all[ep_start_idx:n_odom]
                    _, xys, ths = _extract_l0_traj(ep_odom, R_wb0, p_wL0, R_z_neg_psi0)
                    if active_mode == 'spin':
                        span_deg = math.degrees(float(np.max(ths) - np.min(ths)))
                        print(f'  ...spinning: accumulated {span_deg:.0f}° (target >= {args.min_spin_deg:.0f}°)', flush=True)
                    else:
                        dist_m = float(np.linalg.norm(xys[-1] - xys[0]))
                        print(f'  ...driving straight: {dist_m:.2f} m (target >= {args.min_straight_m:.1f} m)', flush=True)
    except KeyboardInterrupt:
        print('\nInterrupted — saving raw archive before exit...', flush=True)
        save_raw_archive()
    finally:
        save_raw_archive()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--auto', action='store_true', help='Hands-free mode for Foxglove control (auto-detects static/spin/straight)')
    parser.add_argument('--stage1-yaml', default='', help='YAML generated by dual_mid360_static_calibrator')
    parser.add_argument('--output-yaml', default='', help='Path to save combined 12-DoF YAML')
    parser.add_argument('--save-npz', default='', help='Optional path to archive raw odom/imu/wheel trace in --auto mode')
    parser.add_argument('--odom-topic', default='/Odometry', help='FAST-LIO body odometry topic')
    parser.add_argument('--imu-topic', default='/livox/imu_192_168_1_182', help='Primary MID-360 IMU topic')
    parser.add_argument('--wheel-odom-topic', default='/wheel/odom', help='Wheel odometry topic for scale audit')
    parser.add_argument('--cmd-vel-topic', default='/cmd_vel', help='Command velocity topic for episode segmentation')
    parser.add_argument('--min-spin-deg', type=float, default=320.0, help='Minimum spin span in degrees (--auto mode)')
    parser.add_argument('--min-straight-m', type=float, default=1.0, help='Minimum straight distance in meters (--auto mode)')
    parser.add_argument('--default-z', type=float, default=0.40, help='Fallback z if --stage1-yaml omitted')
    args = parser.parse_args()
    if args.auto:
        run_auto_foxglove(args)
    else:
        run_interactive(args)


if __name__ == '__main__':
    main()
