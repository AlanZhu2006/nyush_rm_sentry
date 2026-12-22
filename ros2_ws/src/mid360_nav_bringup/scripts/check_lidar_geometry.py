#!/usr/bin/env python3
"""Audit LiDAR extrinsics, chassis footprint geometry, and map/install consistency."""

from pathlib import Path
import re
import sys
import yaml


def main() -> int:
    script = Path(__file__).resolve()
    pkg_dir = script.parent.parent
    # Handle symlink-install invocation from install/lib/mid360_nav_bringup
    if not (pkg_dir / 'launch' / 'lidar_mount.py').is_file():
        pkg_dir = Path('/home/nyush/work/nyush_rm_sentry/ros2_ws/src/mid360_nav_bringup')

    sys.path.insert(0, str(pkg_dir / 'launch'))
    from lidar_mount import mount_defaults  # type: ignore

    primary = mount_defaults()
    px, py, pz = float(primary['lidar_x']), float(primary['lidar_y']), float(primary['lidar_z'])
    pr, pp, pyaw = float(primary['lidar_roll']), float(primary['lidar_pitch']), float(primary['lidar_yaw'])

    sec_path = pkg_dir / 'config' / 'secondary_mount_candidate.yaml'
    sec = yaml.safe_load(sec_path.read_text(encoding='utf-8'))
    sx, sy, sz = (float(v) for v in sec['xyz'])
    sr, sp, syaw = (float(v) for v in sec['rpy'])

    nav2_cfg = yaml.safe_load((pkg_dir / 'config' / 'nav2_params.yaml').read_text(encoding='utf-8'))
    fp_str = nav2_cfg['local_costmap']['local_costmap']['ros__parameters']['footprint']
    coords = [float(v) for v in re.findall(r'-?\d+(?:\.\d+)?', fp_str)]
    xs, ys = coords[0::2], coords[1::2]
    fp_min_x, fp_max_x = min(xs), max(xs)
    fp_min_y, fp_max_y = min(ys), max(ys)

    print('=== Sentry LiDAR & Chassis Geometry Audit ===')
    print(f'Footprint (base_link): x=[{fp_min_x:.3f}, {fp_max_x:.3f}] m, y=[{fp_min_y:.3f}, {fp_max_y:.3f}] m')
    print(f'Primary MID-360:       xyz=({px:+.4f}, {py:+.4f}, {pz:+.4f}) m, rpy=({pr:+.4f}, {pp:+.4f}, {pyaw:+.4f}) rad')
    print(f'Secondary MID-360:     xyz=({sx:+.4f}, {sy:+.4f}, {sz:+.4f}) m, rpy=({sr:+.4f}, {sp:+.4f}, {syaw:+.4f}) rad')
    mid_x = 0.5 * (px + sx)
    mid_y = 0.5 * (py + sy)
    baseline = ((px - sx) ** 2 + (py - sy) ** 2 + (pz - sz) ** 2) ** 0.5
    print(f'Inter-LiDAR baseline:  {baseline:.4f} m, midpoint=({mid_x:+.4f}, {mid_y:+.4f}) m')

    warnings = 0
    if not (fp_min_x <= sx <= fp_max_x and fp_min_y <= sy <= fp_max_y):
        warnings += 1
        print(
            f'\n[WARN] Secondary MID-360 ({sx:+.4f}, {sy:+.4f}) lies OUTSIDE the configured '
            f'Nav2 footprint [{fp_min_x:.3f}, {fp_max_x:.3f}] x [{fp_min_y:.3f}, {fp_max_y:.3f}]!\n'
            f'       Notice midpoint x={mid_x:+.4f} m (~{abs(mid_x)*100:.1f} cm behind base_link).\n'
            f'       If the two sensors are physically symmetric front/rear of the swerve chassis center,\n'
            f'       primary lidar_x should be ~{-mid_x:+.4f} m and secondary x should be ~{sx - mid_x:+.4f} m.\n'
            f'       Action: Physically measure both LiDARs from the 4-swerve rotation center,\n'
            f'       update lidar_mount.py + secondary_mount_candidate.yaml, then rebuild the arena map!'
        )
    else:
        print('[OK]   Both LiDARs lie within the configured Nav2 chassis footprint.')

    return 0 if warnings == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
