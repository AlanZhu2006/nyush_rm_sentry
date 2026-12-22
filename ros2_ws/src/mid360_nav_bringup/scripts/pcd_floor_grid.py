#!/usr/bin/env python3
"""Floor-relative PCD -> Nav2 occupancy grid (PGM + YAML).

pcd2pgm marks every point inside one fixed z band as an obstacle. FAST-LIO maps
are not perfectly level (about 1-2 degrees), and the floor itself is several
centimetres thick, so a fixed band turns floor into walls in some places.
That band also hides real low obstacles elsewhere.

This converter first estimates the floor height under every 25 cm patch:
  1. Per patch, take the floor candidate. That is the median of the lowest
     points in the patch, not the single lowest point, so noise does not pull
     it down.
  2. Fit one robust plane to the candidates with RANSAC. Then add a smoothed
     local correction, so gentle slopes and map tilt are followed.
  3. A candidate far from that surface (the top of a box, a patch where the
     floor is hidden) is NOT accepted as floor. Its patch takes the
     surrounding floor instead.
Every point is then judged by its height above the local floor. Repeated
FAST-LIO passes leave the floor layer about +/-12 cm thick, so evidence is
tiered:
  * above --low-height (20 cm): an obstacle needs --min-cell-points in the
    cell and --radius-points within --radius (the pcd2pgm outlier rule);
  * between --min-height (12 cm) and --low-height: only a dense low object
    (a curb, a bumper) counts. That needs --low-cell-points and
    --low-radius-points. Sparse floor noise in that layer is ignored.

Usage:
  pcd_floor_grid.py MAP.pcd OUT_BASE [--like EXISTING.yaml] [--report]
writes OUT_BASE.pgm and OUT_BASE.yaml. With --like, the existing map's
resolution, origin and size are reused, so cell indices stay comparable.
"""
import argparse
import math
import pathlib
import sys
import warnings

import numpy as np
import yaml
from scipy import ndimage


def load_pcd(path):
    raw = pathlib.Path(path).read_bytes()
    header = {}
    offset = 0
    while True:
        end = raw.index(b'\n', offset)
        line = raw[offset:end].decode('ascii', 'replace').strip()
        offset = end + 1
        if not line or line.startswith('#'):
            continue
        key, _, value = line.partition(' ')
        header[key.upper()] = value.split()
        if key.upper() == 'DATA':
            break
    fields = header['FIELDS']
    sizes = [int(s) for s in header.get('SIZE', ['4'] * len(fields))]
    types = header.get('TYPE', ['F'] * len(fields))
    counts = [int(c) for c in header.get('COUNT', ['1'] * len(fields))]
    points = int(header.get('POINTS', header.get('WIDTH'))[0])
    mode = header['DATA'][0]
    kinds = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4',
             ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4'}
    if mode == 'ascii':
        table = np.loadtxt(raw[offset:].decode('ascii').splitlines(), ndmin=2)
        column = {}
        index = 0
        for name, count in zip(fields, counts):
            column[name] = index
            index += count
        xyz = table[:, [column['x'], column['y'], column['z']]]
    elif mode == 'binary':
        dtype = np.dtype([(f'{name}' if count == 1 else f'{name}', f'<{kinds[(t, s)]}', (count,) if count > 1 else ())
                          for name, s, t, count in zip(fields, sizes, types, counts)])
        data = np.frombuffer(raw, dtype=dtype, count=points, offset=offset)
        xyz = np.stack([data['x'], data['y'], data['z']], axis=1).astype(np.float64)
    else:
        raise SystemExit(f'Unsupported PCD encoding "{mode}" (expected ascii or binary)')
    return xyz[np.all(np.isfinite(xyz), axis=1)]


def group_low_median(cells, z, low_fraction, band):
    """For each group of points, return the median z of the points within `band` above the
    `low_fraction` quantile. That is the floor level, robust to a few stray low points."""
    order = np.lexsort((z, cells))
    cells_sorted, z_sorted = cells[order], z[order]
    starts = np.r_[0, np.flatnonzero(np.diff(cells_sorted)) + 1]
    counts = np.diff(np.r_[starts, len(z_sorted)])
    keys = cells_sorted[starts]
    result = np.empty(len(starts))
    for i, (start, count) in enumerate(zip(starts, counts)):
        group = z_sorted[start:start + count]
        low = group[min(count - 1, int(low_fraction * count))]
        result[i] = np.median(group[(group >= low) & (group <= low + band)])
    return keys, counts, result


def fit_plane_ransac(x, y, z, tolerance, iterations=400, seed=7):
    rng = np.random.default_rng(seed)
    best = None
    a_matrix = np.c_[x, y, np.ones_like(x)]
    for _ in range(iterations):
        sample = rng.choice(len(x), 3, replace=False)
        try:
            coef = np.linalg.solve(a_matrix[sample], z[sample])
        except np.linalg.LinAlgError:
            continue
        # A floor is near level: reject steep planes (walls, ramps seen edge-on).
        if math.hypot(coef[0], coef[1]) > math.tan(math.radians(8.0)):
            continue
        inliers = np.abs(a_matrix @ coef - z) < tolerance
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < 3:
        raise SystemExit('Could not find a floor plane in the point cloud')
    coef, *_ = np.linalg.lstsq(a_matrix[best], z[best], rcond=None)
    return coef, best


def estimate_floor(xyz, cell, plane_tolerance, local_tolerance, smooth_radius, min_points):
    x, y, z = xyz.T
    x0, y0 = x.min(), y.min()
    ix = np.floor((x - x0) / cell).astype(np.int64)
    iy = np.floor((y - y0) / cell).astype(np.int64)
    nx, ny = ix.max() + 1, iy.max() + 1
    keys, counts, candidate = group_low_median(iy * nx + ix, z, 0.05, 0.06)
    keep = counts >= min_points
    keys, candidate = keys[keep], candidate[keep]
    cy, cx = np.divmod(keys, nx)
    centre_x, centre_y = x0 + (cx + 0.5) * cell, y0 + (cy + 0.5) * cell
    coef, _ = fit_plane_ransac(centre_x, centre_y, candidate, plane_tolerance)
    residual = candidate - (coef[0] * centre_x + coef[1] * centre_y + coef[2])
    floor_ok = np.abs(residual) < local_tolerance

    # Smoothed residual surface over accepted floor patches; rejected/missing patches are filled
    # from the nearest accepted ones, so a box top never becomes "floor".
    grid = np.full((ny, nx), np.nan)
    grid[cy[floor_ok], cx[floor_ok]] = residual[floor_ok]
    radius = max(1, int(round(smooth_radius / cell)))
    footprint = np.hypot(*np.mgrid[-radius:radius + 1, -radius:radius + 1]) <= radius
    with warnings.catch_warnings():  # patches with no floor neighbours yield NaN, filled below
        warnings.simplefilter('ignore', RuntimeWarning)
        smooth = ndimage.generic_filter(grid, np.nanmedian, footprint=footprint, mode='constant', cval=np.nan)
    missing = np.isnan(smooth)
    if missing.all():
        smooth[:] = 0.0
    elif missing.any():
        _, (ri, ci) = ndimage.distance_transform_edt(missing, return_indices=True)
        smooth = smooth[ri, ci]
    gy, gx = np.mgrid[0:ny, 0:nx]
    surface = coef[0] * (x0 + (gx + 0.5) * cell) + coef[1] * (y0 + (gy + 0.5) * cell) + coef[2] + smooth

    def floor_at(px, py):
        jx = np.clip(np.floor((px - x0) / cell).astype(np.int64), 0, nx - 1)
        jy = np.clip(np.floor((py - y0) / cell).astype(np.int64), 0, ny - 1)
        return surface[jy, jx]

    stats = {
        'plane': coef, 'tilt_deg': math.degrees(math.atan(math.hypot(coef[0], coef[1]))),
        'patches': int(len(candidate)), 'floor_patches': int(floor_ok.sum()),
    }
    return floor_at, stats


def read_like(path):
    meta = yaml.safe_load(pathlib.Path(path).read_text(encoding='utf-8'))
    image = pathlib.Path(path).parent / meta['image']
    raw = image.read_bytes()
    tokens, idx = [], 0
    while len(tokens) < 4:
        while raw[idx:idx + 1].isspace():
            idx += 1
        if raw[idx:idx + 1] == b'#':
            idx = raw.index(b'\n', idx) + 1
            continue
        start = idx
        while not raw[idx:idx + 1].isspace():
            idx += 1
        tokens.append(raw[start:idx].decode())
    return float(meta['resolution']), meta['origin'], int(tokens[1]), int(tokens[2])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('pcd')
    parser.add_argument('out_base')
    parser.add_argument('--like', help='reuse resolution/origin/size of an existing map YAML')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--min-height', type=float, default=0.12,
                        help='lowest obstacle height above the local floor, m')
    parser.add_argument('--low-height', type=float, default=0.20,
                        help='below this height (inside the floor-noise layer) obstacles need dense evidence, m')
    parser.add_argument('--low-cell-points', type=int, default=4)
    parser.add_argument('--low-radius-points', type=int, default=12)
    parser.add_argument('--max-height', type=float, default=1.85,
                        help='highest point that still blocks the robot, m above the floor. Far walls are '
                             'often seen only near the top, so keep this as high as pcd2pgm used '
                             '(1.50 m above a LiDAR about 0.35 m over the floor)')
    parser.add_argument('--min-cell-points', type=int, default=2,
                        help='obstacle points needed in one cell')
    parser.add_argument('--radius', type=float, default=0.12, help='outlier rejection radius, m')
    parser.add_argument('--radius-points', type=int, default=5,
                        help='obstacle points needed within --radius')
    parser.add_argument('--floor-cell', type=float, default=0.25)
    parser.add_argument('--floor-tolerance', type=float, default=0.12,
                        help='max deviation of a patch from the floor plane to still count as floor, m')
    parser.add_argument('--report', action='store_true')
    args = parser.parse_args()

    xyz = load_pcd(args.pcd)
    if len(xyz) < 100:
        raise SystemExit(f'{args.pcd}: too few points ({len(xyz)})')
    floor_at, stats = estimate_floor(xyz, args.floor_cell, plane_tolerance=0.06,
                                     local_tolerance=args.floor_tolerance, smooth_radius=0.75, min_points=8)
    height = xyz[:, 2] - floor_at(xyz[:, 0], xyz[:, 1])
    tall = (height >= args.low_height) & (height <= args.max_height)
    low = (height >= args.min_height) & (height < args.low_height)

    if args.like:
        resolution, origin, width, rows = read_like(args.like)
        ox, oy = float(origin[0]), float(origin[1])
    else:
        resolution = args.resolution
        margin = 0.5
        ox = math.floor((xyz[:, 0].min() - margin) / resolution) * resolution
        oy = math.floor((xyz[:, 1].min() - margin) / resolution) * resolution
        width = int(math.ceil((xyz[:, 0].max() + margin - ox) / resolution))
        rows = int(math.ceil((xyz[:, 1].max() + margin - oy) / resolution))
        origin = [round(ox, 4), round(oy, 4), 0.0]

    radius = max(1, int(round(args.radius / resolution)))
    footprint = (np.hypot(*np.mgrid[-radius:radius + 1, -radius:radius + 1]) <= radius).astype(np.int32)

    def evidence(mask):
        px = np.floor((xyz[mask, 0] - ox) / resolution).astype(np.int64)
        py = np.floor((xyz[mask, 1] - oy) / resolution).astype(np.int64)
        inside = (px >= 0) & (px < width) & (py >= 0) & (py < rows)
        counts = np.zeros((rows, width), dtype=np.int32)
        np.add.at(counts, (py[inside], px[inside]), 1)
        return counts, ndimage.convolve(counts, footprint, mode='constant')

    tall_counts, tall_near = evidence(tall)
    low_counts, low_near = evidence(low)
    occupied = (((tall_counts >= args.min_cell_points) & (tall_near >= args.radius_points)) |
                ((low_counts + tall_counts >= args.low_cell_points) &
                 (low_near + tall_near >= args.low_radius_points)))

    # PGM rows run top-down; grid row 0 is the bottom (origin) row.
    pixels = np.where(occupied[::-1], 0, 254).astype(np.uint8)
    # Append suffixes: map names may contain dots ("test.v2"), which with_suffix would cut.
    pgm_path = pathlib.Path(args.out_base + '.pgm')
    yaml_path = pathlib.Path(args.out_base + '.yaml')
    pgm_path.write_bytes(f'P5\n{width} {rows}\n255\n'.encode() + pixels.tobytes())
    yaml_path.write_text(yaml.safe_dump({
        'image': pgm_path.name, 'mode': 'trinary', 'resolution': resolution,
        'origin': [float(v) for v in origin], 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25,
    }, sort_keys=False), encoding='utf-8')

    if args.report:
        print(f'points {len(xyz)}; floor plane tilt {stats["tilt_deg"]:.2f} deg; '
              f'floor patches {stats["floor_patches"]}/{stats["patches"]} accepted')
        floorish = np.abs(height) < 0.2
        print('height above floor of near-floor points, percentiles 50/90/99/99.9: ' +
              ' '.join(f'{v:+.3f}' for v in np.percentile(height[floorish], [50, 90, 99, 99.9])))
        print(f'grid {width}x{rows} @ {resolution} m, occupied {occupied.mean() * 100:.1f}%')


if __name__ == '__main__':
    sys.exit(main())
