#!/usr/bin/env python3
"""Auto-calibrate deterministic 3D spherical self-occlusion masks for dual MID-360 LiDARs.

Replaces manual self_filter_min/max_x/y box guessing with exact per-ray sensor-frame
(azimuth, elevation) -> max_self_range lookup tables. Run stationary for ~2 s in an
open area (or offline on a recorded snapshot) whenever chassis armor/cables change.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np


def quat_to_rot(q: list[float]) -> np.ndarray:
    qx, qy, qz, qw = q
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def build_sensor_mask(
    frames_sensor: list[np.ndarray],
    R_base_from_sensor: np.ndarray,
    t_base_from_sensor: np.ndarray,
    *,
    max_body_radius_m: float = 0.44,
    min_body_z_m: float = 0.04,
    max_body_z_m: float = 0.70,
    min_persistence_ratio: float = 0.12,
    range_margin_m: float = 0.03,
    angular_dilate_deg: int = 2,
) -> dict[tuple[int, int], float]:
    """Identify persistent near-chassis self-returns in native sensor spherical coordinates."""
    if not frames_sensor:
        return {}

    n_frames = len(frames_sensor)
    min_hits = max(2, int(math.ceil(n_frames * min_persistence_ratio)))
    bin_ranges: dict[tuple[int, int], list[float]] = {}
    bin_frame_hits: dict[tuple[int, int], int] = {}

    for pts_raw in frames_sensor:
        if pts_raw is None or len(pts_raw) == 0:
            continue
        xyz = np.asarray(pts_raw[:, :3], dtype=np.float64)
        p_base = (R_base_from_sensor @ xyz.T).T + t_base_from_sensor
        r_base_xy = np.hypot(p_base[:, 0], p_base[:, 1])
        self_sel = (
            (r_base_xy <= max_body_radius_m)
            & (p_base[:, 2] >= min_body_z_m)
            & (p_base[:, 2] <= max_body_z_m)
        )
        if not np.any(self_sel):
            continue
        spts = xyz[self_sel]
        r_s = np.linalg.norm(spts, axis=1)
        az = np.floor(np.degrees(np.arctan2(spts[:, 1], spts[:, 0]))).astype(np.int32) % 360
        el = np.clip(
            np.floor(np.degrees(np.arctan2(spts[:, 2], np.hypot(spts[:, 0], spts[:, 1])))).astype(np.int32),
            -90, 89,
        )
        seen_this_frame: set[tuple[int, int]] = set()
        for a, e, dist in zip(az, el, r_s):
            key = (int(a), int(e))
            bin_ranges.setdefault(key, []).append(float(dist))
            seen_this_frame.add(key)
        for key in seen_this_frame:
            bin_frame_hits[key] = bin_frame_hits.get(key, 0) + 1

    core_mask: dict[tuple[int, int], float] = {}
    for key, hits in bin_frame_hits.items():
        if hits >= min_hits:
            r98 = float(np.percentile(bin_ranges[key], 98)) + range_margin_m
            core_mask[key] = min(r98, 0.85)

    # Dilate angularly by +/-angular_dilate_deg to cover laser divergence & sub-degree jitter.
    dilated: dict[tuple[int, int], float] = {}
    for (az, el), r_max in core_mask.items():
        for de in range(-angular_dilate_deg, angular_dilate_deg + 1):
            ne = max(-90, min(89, el + de))
            for da in range(-angular_dilate_deg, angular_dilate_deg + 1):
                na = (az + da) % 360
                k = (na, ne)
                if r_max > dilated.get(k, 0.0):
                    dilated[k] = r_max
    return dilated


def write_mask_yaml(
    output_path: Path,
    primary_bins: dict[tuple[int, int], float],
    secondary_bins: dict[tuple[int, int], float],
    meta: str,
) -> None:
    lines = [
        "# Auto-calibrated dual MID-360 spherical self-occlusion mask (sensor frame)",
        f"# {meta}",
        "# Entry format: [azimuth_deg (0..359), elevation_deg (-90..89), max_self_range_m]",
        "primary:",
    ]
    for (az, el), r in sorted(primary_bins.items()):
        lines.append(f"  - [{az}, {el}, {r:.4f}]")
    lines.append("secondary:")
    for (az, el), r in sorted(secondary_bins.items()):
        lines.append(f"  - [{az}, {el}, {r:.4f}]")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def capture_live(duration_s: float, primary_topic: str, secondary_topic: str) -> tuple[list, list, dict]:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from livox_ros_driver2.msg import CustomMsg
    import tf2_ros

    class Capturer(Node):
        def __init__(self) -> None:
            super().__init__("self_mask_calibrator")
            self.raw_p: list[np.ndarray] = []
            self.raw_s: list[np.ndarray] = []
            self.tf_buf = tf2_ros.Buffer()
            self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)
            qos = QoSProfile(
                depth=20,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
            )
            self.create_subscription(CustomMsg, primary_topic, lambda m: self._cb(self.raw_p, m), qos)
            self.create_subscription(CustomMsg, secondary_topic, lambda m: self._cb(self.raw_s, m), qos)

        @staticmethod
        def _cb(dst: list[np.ndarray], msg: CustomMsg) -> None:
            pts = np.array(
                [[p.x, p.y, p.z] for p in msg.points if (p.x * p.x + p.y * p.y + p.z * p.z) > 1e-4],
                dtype=np.float32,
            )
            if len(pts) > 0:
                dst.append(pts)

    rclpy.init()
    node = Capturer()
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration_s:
        rclpy.spin_once(node, timeout_sec=0.02)

    tfs = {}
    for child in ("livox_frame", "livox_secondary_frame"):
        tf = node.tf_buf.lookup_transform("base_link", child, rclpy.time.Time())
        tr, q = tf.transform.translation, tf.transform.rotation
        tfs[f"base_link->{child}"] = {"xyz": [tr.x, tr.y, tr.z], "quat": [q.x, q.y, q.z, q.w]}

    raw_p, raw_s = node.raw_p, node.raw_s
    node.destroy_node()
    rclpy.shutdown()
    return raw_p, raw_s, tfs


def main() -> int:
    parser = argparse.ArgumentParser(description="Auto-calibrate dual MID-360 spherical self-occlusion mask")
    parser.add_argument("--from-npz", type=str, default="", help="Offline .npz snapshot path")
    parser.add_argument("--duration", type=float, default=2.5, help="Live capture duration [s]")
    parser.add_argument("--primary-topic", type=str, default="/livox/lidar_192_168_1_182")
    parser.add_argument("--secondary-topic", type=str, default="/livox/lidar_192_168_1_3")
    parser.add_argument("--max-body-radius", type=float, default=0.44, help="Max robot chassis radius [m]")
    parser.add_argument(
        "--output",
        type=str,
        default="/home/nyush/work/nyush_rm_sentry/ros2_ws/src/mid360_nav_bringup/config/lidar_self_mask.yaml",
    )
    args = parser.parse_args()

    if args.from_npz:
        data = np.load(args.from_npz, allow_pickle=True)
        raw_p = list(data["raw_p"])
        raw_s = list(data["raw_s"])
        tfs = json.loads(str(data["tfs"]))
        src_desc = f"offline snapshot {Path(args.from_npz).name}"
    else:
        raw_p, raw_s, tfs = capture_live(args.duration, args.primary_topic, args.secondary_topic)
        src_desc = f"live capture ({args.duration:.1f}s)"

    tf_p = tfs["base_link->livox_frame"]
    tf_s = tfs["base_link->livox_secondary_frame"]
    mask_p = build_sensor_mask(
        raw_p, quat_to_rot(tf_p["quat"]), np.array(tf_p["xyz"], dtype=np.float64),
        max_body_radius_m=args.max_body_radius,
    )
    mask_s = build_sensor_mask(
        raw_s, quat_to_rot(tf_s["quat"]), np.array(tf_s["xyz"], dtype=np.float64),
        max_body_radius_m=args.max_body_radius,
    )
    out = Path(args.output)
    write_mask_yaml(
        out, mask_p, mask_s,
        f"calibrated from {src_desc}: primary={len(raw_p)}f/{len(mask_p)} bins, "
        f"secondary={len(raw_s)}f/{len(mask_s)} bins, max_body_r={args.max_body_radius:.2f}m",
    )
    print(f"Wrote {out}: primary={len(mask_p)} masked bins, secondary={len(mask_s)} masked bins")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
