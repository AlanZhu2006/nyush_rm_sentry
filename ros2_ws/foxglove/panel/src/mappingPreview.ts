import { rotate } from "./liveCloud";
import type { LiveTransforms, Transform } from "./liveCloud";

export type MappingPreviewGrid = {
  width: number;
  height: number;
  resolution: number;
  origin: { x: number; y: number; yaw: number };
  frame: string;
  cells: Int8Array;
};

export type LaserScan = {
  frame: string;
  stamp: number;
  angleMin: number;
  angleIncrement: number;
  rangeMin: number;
  rangeMax: number;
  ranges: ArrayLike<number>;
};

const frame = "camera_init";
const resolution = 0.10;
const size = 1024;
const maxRange = 30;
const minScanInterval = 0.22;
const maxPendingScans = 6;

function record(value: unknown): Record<string, unknown> | undefined {
  return value && typeof value === "object" ? value as Record<string, unknown> : undefined;
}

function finite(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

export function readLaserScan(value: unknown): LaserScan | undefined {
  const info = record(value);
  const header = record(info?.header);
  const stamp = record(header?.stamp);
  const sec = stamp?.sec;
  const nsec = stamp?.nanosec ?? stamp?.nsec;
  const sourceFrame = typeof header?.frame_id === "string" ? header.frame_id.replace(/^\/+/, "") : "";
  const angleMin = info?.angle_min;
  const angleIncrement = info?.angle_increment;
  const rangeMin = info?.range_min;
  const rangeMax = info?.range_max;
  const ranges = info?.ranges;
  if (!sourceFrame || !finite(sec) || !Number.isSafeInteger(sec) || sec < 0 ||
      !finite(nsec) || !Number.isSafeInteger(nsec) || nsec < 0 || nsec >= 1e9 ||
      (sec === 0 && nsec === 0) || !finite(angleMin) ||
      !finite(angleIncrement) || angleIncrement === 0 || !finite(rangeMin) ||
      !finite(rangeMax) || rangeMin < 0 || rangeMax <= rangeMin ||
      !(Array.isArray(ranges) || (ArrayBuffer.isView(ranges) && "length" in ranges))) {
    return undefined;
  }
  const samples = ranges as ArrayLike<number>;
  if (samples.length === 0 || samples.length > 4096) return undefined;
  return {
    frame: sourceFrame, stamp: sec + nsec / 1e9, angleMin, angleIncrement,
    rangeMin, rangeMax, ranges: samples,
  };
}

export function createMappingPreview() {
  const cells = new Int8Array(size * size).fill(-1);
  const pending: LaserScan[] = [];
  let ox = 0;
  let oy = 0;
  let minX = size;
  let minY = size;
  let maxX = -1;
  let maxY = -1;
  let anchored = false;
  let lastStamp = -Infinity;
  let grid: MappingPreviewGrid | undefined;

  function mark(x: number, y: number, occupancy: 0 | 100): void {
    if (x < 0 || x >= size || y < 0 || y >= size) return;
    const offset = y * size + x;
    if (cells[offset] === 100 || cells[offset] === occupancy) return;
    cells[offset] = occupancy;
    minX = Math.min(minX, x);
    minY = Math.min(minY, y);
    maxX = Math.max(maxX, x);
    maxY = Math.max(maxY, y);
    grid = undefined;
  }

  function ray(x: number, y: number, endX: number, endY: number): void {
    const dx = Math.abs(endX - x);
    const dy = -Math.abs(endY - y);
    const sx = x < endX ? 1 : -1;
    const sy = y < endY ? 1 : -1;
    let error = dx + dy;
    while (x !== endX || y !== endY) {
      mark(x, y, 0);
      const step = 2 * error;
      if (step >= dy) {
        error += dy;
        x += sx;
      }
      if (step <= dx) {
        error += dx;
        y += sy;
      }
    }
    mark(endX, endY, 100);
  }

  function integrate(scan: LaserScan, pose: Transform): void {
    const [px, py] = pose.translation;
    const x = Math.floor(px / resolution);
    const y = Math.floor(py / resolution);
    if (!Number.isSafeInteger(x) || !Number.isSafeInteger(y)) return;
    if (!anchored) {
      ox = x - size / 2;
      oy = y - size / 2;
      anchored = true;
    }
    const [xx, xy] = rotate(pose.rotation, [1, 0, 0]);
    const [yx, yy] = rotate(pose.rotation, [0, 1, 0]);
    const limit = Math.min(scan.rangeMax, maxRange);
    for (let bin = 0; bin < scan.ranges.length; bin++) {
      const length = scan.ranges[bin];
      if (!finite(length) || length < scan.rangeMin || length >= limit) continue;
      const angle = scan.angleMin + bin * scan.angleIncrement;
      const forward = length * Math.cos(angle);
      const left = length * Math.sin(angle);
      const endX = Math.floor((px + forward * xx + left * yx) / resolution);
      const endY = Math.floor((py + forward * xy + left * yy) / resolution);
      if (Number.isSafeInteger(endX) && Number.isSafeInteger(endY)) {
        ray(x - ox, y - oy, endX - ox, endY - oy);
      }
    }
  }

  function retry(transforms: LiveTransforms): void {
    for (let i = 0; i < pending.length;) {
      const scan = pending[i]!;
      if (scan.stamp - lastStamp < minScanInterval) {
        pending.splice(i, 1);
        continue;
      }
      const pose = transforms.lookup(scan.frame, frame, scan.stamp);
      if (!pose) {
        i += 1;
        continue;
      }
      pending.splice(i, 1);
      lastStamp = scan.stamp;
      integrate(scan, pose);
    }
  }

  return {
    ingest(message: unknown, transforms: LiveTransforms): void {
      const scan = readLaserScan(message);
      if (!scan) return;
      pending.push(scan);
      if (pending.length > maxPendingScans) pending.shift();
      retry(transforms);
    },
    retry,
    read(): MappingPreviewGrid | undefined {
      if (grid || maxX < minX || maxY < minY) return grid;
      const left = Math.max(0, minX - 3);
      const bottom = Math.max(0, minY - 3);
      const width = Math.min(size, maxX + 4) - left;
      const height = Math.min(size, maxY + 4) - bottom;
      const cropped = new Int8Array(width * height);
      for (let row = 0; row < height; row++) {
        const start = (bottom + row) * size + left;
        cropped.set(cells.subarray(start, start + width), row * width);
      }
      grid = { width, height, resolution, origin: { x: (ox + left) * resolution,
        y: (oy + bottom) * resolution, yaw: 0 }, frame, cells: cropped };
      return grid;
    },
    reset(): void {
      cells.fill(-1);
      pending.length = 0;
      minX = minY = size;
      maxX = maxY = -1;
      anchored = false;
      lastStamp = -Infinity;
      grid = undefined;
    },
  };
}
