"""Shared default MID-360 mounting geometry for mapping and navigation."""

import os


def mount_defaults():
    # Calibrated 2026-12-06 via dual_mid360_static_calibrator (floor plane +
    # 200 Hz IMU + GICP) and calibrate_base_extrinsics.py (352 deg in-place
    # spin circle fit + V1/V2 straight-drive yaw repeatability 0.69 deg).
    # Primary MID-360 (.182) sits on the RIGHT side of base_link (+X = W drive),
    # tilted ~60.1 deg down-right; secondary (.3) sits symmetrically on the LEFT.
    profiles = {
        'level': ('0.0', '0.0'),
        'tilted': ('0.00536', '1.04879'),
    }
    profile = os.environ.get('MID360_MOUNT_PROFILE', 'tilted')
    try:
        roll, pitch = profiles[profile]
    except KeyError as error:
        raise ValueError(
            f'Unknown MID360_MOUNT_PROFILE {profile!r}. Use level or tilted.'
        ) from error
    return {
        'lidar_x': '0.0106',
        'lidar_y': '-0.2073',
        'lidar_z': '0.3916',
        'lidar_roll': roll,
        'lidar_pitch': pitch,
        'lidar_yaw': '-1.51511',
    }
