type Mode = "navigation" | "mapping";
type Point = { x: number; y: number };
type Goal = Point & { yaw: number };
type Grid = {
  width: number;
  height: number;
  resolution: number;
  origin: Goal;
  frame: string;
  cells: Int8Array;
};
type Path = { frame: string; points: Point[] };
type MapOptions = {
  demoOnly?: boolean;
  onOpenNativeScene: (mode: Mode) => void;
  onDemoGoal: (goal: Goal | undefined) => void;
};

const style = `
  :host{display:block;min-width:0;height:100%;color:#142e37;font:inherit}
  *{box-sizing:border-box}
  [hidden]{display:none!important}
  .map-stage{display:grid;grid-template-rows:auto minmax(270px,1fr) auto;gap:0;min-height:366px;height:100%;overflow:hidden;background:#fff;border:1px solid #dbe5e6;border-radius:13px}
  .map-head,.map-footer{display:flex;align-items:center;gap:8px 16px;justify-content:space-between;flex-wrap:wrap;padding:10px 13px}
  .map-title{display:flex;align-items:baseline;gap:7px 12px;flex-wrap:wrap}
  .map-title strong{font-size:14px;font-weight:650}
  .map-title small,.map-footer,.map-note{font-size:11px;color:#42616a;font-variant-numeric:tabular-nums}
  .map-buttons,.replay-controls,.map-group,.cloud-settings{display:flex;align-items:center;gap:6px;flex-wrap:wrap}
  .map-buttons{gap:8px}
  .map-group+.map-group,.cloud-settings{padding-left:8px;border-left:1px solid #e0e8e8}
  .cloud-settings select{min-height:26px;border:1px solid #d8e3e4;border-radius:6px;background:white;color:#183740;padding:3px 5px;font:inherit;font-size:12px}
  button{border:1px solid #d8e3e4;background:white;color:#183740;padding:6px 9px;border-radius:6px;font:inherit;font-size:12px;line-height:1.1;white-space:nowrap;cursor:pointer}
  button:hover:not(:disabled){border-color:#84aaa8;background:#edf8f5}
  button[aria-pressed="true"]{background:#dff2ea;border-color:#a6d2c2;color:#13533e}
  button:disabled{color:#607980;cursor:default}
  button:focus-visible,input:focus-visible,canvas:focus-visible{outline:2px solid #30ac89;outline-offset:2px}
  .map-view{position:relative;isolation:isolate;background:#11242a;min-height:270px}
  canvas{display:block;position:absolute;inset:0;width:100%;height:100%;outline:none;touch-action:pan-y}
  canvas[data-picking="true"]{cursor:crosshair;touch-action:none}
  canvas[data-orbit="true"]{cursor:grab;touch-action:none}
  canvas[data-dragging="true"]{cursor:grabbing}
  .cloud-legend{position:absolute;bottom:12px;right:12px;padding:6px 9px;width:124px;border:1px solid #38565c;border-radius:5px;background:#183139e8;color:#dceeed;pointer-events:none;font-size:10px}
  .cloud-scale{height:3px;background:var(--cloud-colors);margin:4px 0;border-radius:2px}
  .cloud-range{display:flex;justify-content:space-between;gap:8px}
  .map-overlay,.map-empty{position:absolute;z-index:1;pointer-events:none}
  .map-overlay{top:12px;left:12px;display:flex;gap:7px;align-items:center;flex-wrap:wrap}
  .map-tag{color:#dceeed;background:#183139e8;border:1px solid #38565c;border-radius:5px;font-size:11px;padding:5px 7px}
  .map-empty{inset:0;display:grid;place-content:center;text-align:center;padding:26px;color:#dfedea;background:radial-gradient(ellipse at center,#11242aeb 12%,transparent 67%)}
  .map-empty strong{font-size:16px;font-weight:650}
  .map-empty small{color:#b2c9cb;font-size:12px;line-height:1.6;margin-top:5px;max-width:270px}
  .map-footer{min-height:42px}
  .map-note{color:#38565f}
  .map-note[data-state="warning"]{color:#975024}
  .replay-controls{flex:1;min-width:185px}
  .replay-controls input{flex:1;min-width:70px;height:17px;accent-color:#24836b}
  .map-meter{min-width:7.2em;text-align:right;white-space:nowrap}
  @media(max-width:580px){.map-head,.map-footer{padding:8px 9px}.map-title{margin-right:auto}.map-stage{border-radius:10px}.map-note{display:block;flex-basis:100%}}
`;

const number = (value: unknown): value is number => typeof value === "number" && Number.isFinite(value);
const asRecord = (value: unknown): Record<string, unknown> | undefined =>
  value !== null && typeof value === "object" ? value as Record<string, unknown> : undefined;
const frameName = (value: unknown): string => typeof value === "string" ? value.replace(/^\/+/, "") : "";
const clamp = (value: number, low: number, high: number): number => Math.min(high, Math.max(low, value));

function point(value: unknown): Point | undefined {
  const p = asRecord(value);
  return p && number(p.x) && number(p.y) ? { x: p.x, y: p.y } : undefined;
}

function yaw(value: unknown): number {
  const q = asRecord(value);
  if (!q || !number(q.x) || !number(q.y) || !number(q.z) || !number(q.w)) {
    return 0;
  }
  const norm = Math.hypot(q.x, q.y, q.z, q.w);
  if (norm === 0 || !Number.isFinite(norm)) {
    return 0;
  }
  const x = q.x / norm;
  const y = q.y / norm;
  const z = q.z / norm;
  const w = q.w / norm;
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y ** 2 + z ** 2));
}

function readGrid(value: unknown): Grid | undefined {
  const message = asRecord(value);
  const info = asRecord(message?.info);
  const pose = asRecord(info?.origin);
  const position = point(pose?.position);
  const width = info?.width;
  const height = info?.height;
  const resolution = info?.resolution;
  const data = message?.data;
  if (!number(width) || !number(height) || !number(resolution) || !position ||
      !Number.isInteger(width) || !Number.isInteger(height) || width <= 0 || height <= 0 ||
      width > 8192 || height > 8192 || width * height > 8_000_000 || resolution <= 0 ||
      !Number.isFinite(Math.max(width, height) * resolution)) {
    return undefined;
  }
  if (!(Array.isArray(data) || (ArrayBuffer.isView(data) && "length" in data))) {
    return undefined;
  }
  const source = data as ArrayLike<unknown>;
  if (source.length !== width * height) {
    return undefined;
  }
  const cells = new Int8Array(source.length);
  for (let i = 0; i < source.length; ++i) {
    const cell = source[i];
    cells[i] = number(cell) && cell >= 0 && cell <= 100 ? Math.round(cell) : -1;
  }
  return {
    width, height, resolution, origin: { ...position, yaw: yaw(pose?.orientation) },
    frame: frameName(asRecord(message?.header)?.frame_id), cells,
  };
}

function readPath(value: unknown): Path | undefined {
  const message = asRecord(value);
  const poses = message?.poses;
  const frame = frameName(asRecord(message?.header)?.frame_id);
  if (!frame || !Array.isArray(poses)) {
    return undefined;
  }
  const stride = Math.max(1, Math.ceil(poses.length / 2400));
  const points: Point[] = [];
  for (let i = 0; i < poses.length; i += stride) {
    const pose = asRecord(poses[i]);
    const poseFrame = frameName(asRecord(pose?.header)?.frame_id);
    if (poseFrame && poseFrame !== frame) {
      return undefined;
    }
    const position = point(asRecord(pose?.pose)?.position);
    if (position) {
      points.push(position);
    }
  }
  if (stride > 1) {
    const pose = asRecord(poses.at(-1));
    const poseFrame = frameName(asRecord(pose?.header)?.frame_id);
    if (poseFrame && poseFrame !== frame) {
      return undefined;
    }
    const last = point(asRecord(pose?.pose)?.position);
    if (last) {
      points.push(last);
    }
  }
  return { frame, points };
}

const demoCount = 72;
const replayHz = 7;
const demoResolution = 0.15;
const demoWidth = 107;
const demoHeight = 67;
const demoOrigin: Goal = { x: -8, y: -5, yaw: 0 };
type Segment = readonly [number, number, number, number];
const walls: Segment[] = [
  [-7.2, -4.2, 7.2, -4.2], [7.2, -4.2, 7.2, 4.2], [7.2, 4.2, -7.2, 4.2],
  [-7.2, 4.2, -7.2, -4.2], [-3.6, 0.8, -3.6, -2.3], [-3.6, 0.8, -1.15, 0.8],
  [3.7, -0.3, 0.65, -0.3], [3.7, -0.3, 3.7, 2.6], [-0.55, 2, 1.3, 2],
];
const traversal: Point[] = [
  { x: -6, y: -3.4 }, { x: -0.4, y: -3.4 }, { x: 5.95, y: -3.4 },
  { x: 5.95, y: 3.25 }, { x: 0, y: 3.25 }, { x: -6, y: 3.25 }, { x: -6, y: -3.4 },
];
const rayRange = 4.8;
type Voxel = { x: number; y: number; z: number; seen: number };
type DemoFrame = {
  grid: Grid;
  pose: Goal;
  raw: Float32Array;
  accumulatedPoints: number;
  explored: number;
};
type Replay = { frames: DemoFrame[]; voxels: Voxel[] };
type ReplayStats = { sweepReturns: number; observedCells: number; occupiedVoxels: number };
type ViewMode = "cloud" | "grid" | "voxels";
type ColorMode = "height" | "intensity" | "range";

const elevations = [-0.42, -0.33, -0.25, -0.18, -0.12, -0.063, -0.018, 0.028, 0.08, 0.142, 0.22, 0.33, 0.44];
const horizontalSamples = 552;
const pointStride = 5;

function demoPose(index: number): Goal {
  const place = index / (demoCount - 1) * (traversal.length - 1);
  const left = Math.min(Math.floor(place), traversal.length - 2);
  const [a, b] = [traversal[left]!, traversal[left + 1]!];
  const t = place - left;
  return { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t, yaw: Math.atan2(b.y - a.y, b.x - a.x) };
}

function hitDistance(x: number, y: number, dx: number, dy: number): number {
  let closest = Infinity;
  for (const [ax, ay, bx, by] of walls) {
    const ex = bx - ax;
    const ey = by - ay;
    const det = dx * ey - dy * ex;
    if (Math.abs(det) < 1e-9) {
      continue;
    }
    const gapX = ax - x;
    const gapY = ay - y;
    const t = (gapX * ey - gapY * ex) / det;
    const u = (gapX * dy - gapY * dx) / det;
    if (t >= 0 && u >= 0 && u <= 1) {
      closest = Math.min(closest, t);
    }
  }
  return closest;
}

function makeReplay(): Replay {
  const cells = new Int8Array(demoWidth * demoHeight).fill(-1);
  const frames: DemoFrame[] = [];
  const voxels = new Map<number, Voxel>();
  const scan = new Float32Array(horizontalSamples * elevations.length * pointStride);
  let explored = 0;
  let accumulatedPoints = 0;
  let seed = 0x813d76aa;
  const random = () => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  const gridIndex = (x: number, y: number): number | undefined => {
    const col = Math.floor((x - demoOrigin.x) / demoResolution);
    const row = Math.floor((y - demoOrigin.y) / demoResolution);
    return col >= 0 && row >= 0 && col < demoWidth && row < demoHeight ? row * demoWidth + col : undefined;
  };
  const mark = (x: number, y: number, occupied: boolean): void => {
    const index = gridIndex(x, y);
    if (index === undefined) return;
    if (cells[index] === -1) explored++;
    if (occupied || cells[index] !== 100) cells[index] = occupied ? 100 : 0;
  };

  for (let index = 0; index < demoCount; index++) {
    const pose = demoPose(index);
    const sensorHeight = 0.62 + 0.008 * Math.sin(index * 0.8);
    let used = 0;
    for (let ray = 0; ray < horizontalSamples; ray++) {
      const angle = ray * Math.PI * 2 / horizontalSamples + index * 0.017;
      const dx = Math.cos(angle);
      const dy = Math.sin(angle);
      const hit = hitDistance(pose.x, pose.y, dx, dy);

      // Use the horizontal scan for reliable floor-plan occupancy. Keep all elevation returns for inspection.
      if (ray % 6 === 0) {
        const reach = Math.min(rayRange, hit);
        for (let t = 0; t < reach - demoResolution * 0.52; t += demoResolution * 0.58) {
          mark(pose.x + dx * t, pose.y + dy * t, false);
        }
        if (hit <= rayRange) mark(pose.x + dx * hit, pose.y + dy * hit, true);
      }

      for (let beam = 0; beam < elevations.length; beam++) {
        const elevation = elevations[beam]! + (random() - 0.5) * 0.018;
        const slope = Math.tan(elevation);
        const floorDistance = slope < 0 ? -sensorHeight / slope : Infinity;
        const wallHeight = sensorHeight + slope * hit;
        const wallDistance = wallHeight > 0 && wallHeight < 2.06 ? hit : Infinity;
        const horizontal = Math.min(floorDistance, wallDistance);
        const floor = floorDistance < wallDistance;
        const range = horizontal / Math.cos(elevation);
        if (range < 0.18 || range > rayRange || random() < (floor ? 0.14 : 0.045)) continue;

        const radialNoise = (random() + random() - 1) * (0.018 + 0.009 * range);
        const sideNoise = (random() - 0.5) * (0.025 + 0.012 * range);
        const depart = horizontal + radialNoise;
        const x = pose.x + dx * depart - dy * sideNoise;
        const y = pose.y + dy * depart + dx * sideNoise;
        const z = sensorHeight + slope * depart + (random() - 0.5) * 0.032;
        const reflectance = (floor ? 0.47 : 0.84) * Math.exp(-range / 7.5);
        const strength = clamp(reflectance + (random() + random() - 1) * 0.28, 0.04, 1);
        scan[used++] = x;
        scan[used++] = y;
        scan[used++] = z;
        scan[used++] = strength;
        scan[used++] = range;

        if (!floor) {
          const cell = gridIndex(x, y);
          if (cell === undefined) continue;
          const layer = clamp(Math.floor(z / 0.23), 0, 9);
          const key = cell * 10 + layer;
          if (!voxels.has(key)) {
            voxels.set(key, {
              x: demoOrigin.x + (cell % demoWidth + 0.5) * demoResolution,
              y: demoOrigin.y + (Math.floor(cell / demoWidth) + 0.5) * demoResolution,
              z: (layer + 0.5) * 0.23,
              seen: index,
            });
          }
        }
      }
    }
    accumulatedPoints += used / pointStride;
    frames.push({
      grid: {
        width: demoWidth, height: demoHeight, resolution: demoResolution,
        origin: demoOrigin, frame: "demo_map", cells: cells.slice(),
      },
      pose,
      raw: scan.slice(0, used),
      accumulatedPoints,
      explored,
    });
  }
  return { frames, voxels: Array.from(voxels.values()).sort((a, b) => a.x + a.y - b.x - b.y || a.z - b.z) };
}

function demoRoute(grid: Grid, start: Point, goal: Point): Point[] | undefined {
  function cellIndex(position: Point): number | undefined {
    const col = Math.floor((position.x - grid.origin.x) / grid.resolution);
    const row = Math.floor((position.y - grid.origin.y) / grid.resolution);
    if (col < 0 || row < 0 || col >= grid.width || row >= grid.height) {
      return undefined;
    }
    const index = row * grid.width + col;
    return grid.cells[index] === 0 ? index : undefined;
  }
  const from = cellIndex(start);
  const to = cellIndex(goal);
  if (from === undefined || to === undefined) {
    return undefined;
  }
  if (from === to) {
    return [start, goal];
  }
  const parents = new Int32Array(grid.cells.length).fill(-1);
  const frontier = new Int32Array(grid.cells.length);
  parents[from] = from;
  frontier[0] = from;
  let tail = 1;
  for (let head = 0; head < tail && parents[to] === -1; head++) {
    const current = frontier[head]!;
    const col = current % grid.width;
    const neighbors = [current - grid.width, current + grid.width];
    if (col > 0) {
      neighbors.push(current - 1);
    }
    if (col < grid.width - 1) {
      neighbors.push(current + 1);
    }
    for (const next of neighbors) {
      if (grid.cells[next] === 0 && parents[next] === -1) {
        parents[next] = current;
        frontier[tail++] = next;
      }
    }
  }
  if (parents[to] === -1) {
    return undefined;
  }
  const centers: Point[] = [];
  for (let index = to; ; index = parents[index]!) {
    centers.push({
      x: grid.origin.x + (index % grid.width + 0.5) * grid.resolution,
      y: grid.origin.y + (Math.floor(index / grid.width) + 0.5) * grid.resolution,
    });
    if (index === from) {
      break;
    }
  }
  return [start, ...centers.reverse(), goal];
}

type View = {
  scale: number;
  toScreen: (value: Point) => Point;
  toWorld: (value: Point) => Point;
};

function fitGrid(grid: Grid, width: number, height: number): View {
  const { origin, resolution } = grid;
  const sin = Math.sin(origin.yaw);
  const cos = Math.cos(origin.yaw);
  const mapWidth = grid.width * resolution;
  const mapHeight = grid.height * resolution;
  const midX = origin.x + (cos * mapWidth - sin * mapHeight) * 0.5;
  const midY = origin.y + (sin * mapWidth + cos * mapHeight) * 0.5;
  const spanX = Math.abs(cos * mapWidth) + Math.abs(sin * mapHeight);
  const spanY = Math.abs(sin * mapWidth) + Math.abs(cos * mapHeight);
  const scale = Math.min(width * 0.84 / spanX, height * 0.78 / spanY);
  return {
    scale,
    toScreen: (p) => ({ x: width / 2 + (p.x - midX) * scale, y: height / 2 - (p.y - midY) * scale }),
    toWorld: (p) => ({ x: midX + (p.x - width / 2) / scale, y: midY - (p.y - height / 2) / scale }),
  };
}

function mapRaster(document: Document, grid: Grid): HTMLCanvasElement {
  const raster = document.createElement("canvas");
  raster.width = grid.width;
  raster.height = grid.height;
  const context = raster.getContext("2d");
  if (!context) {
    return raster;
  }
  const pixels = context.createImageData(grid.width, grid.height);
  for (let i = 0; i < grid.cells.length; i++) {
    const value = grid.cells[i]!;
    if (value < 0) {
      continue;
    }
    const weight = value / 100;
    pixels.data[i * 4] = Math.round(40 + 170 * weight);
    pixels.data[i * 4 + 1] = Math.round(70 + 156 * weight);
    pixels.data[i * 4 + 2] = Math.round(75 + 141 * weight);
    pixels.data[i * 4 + 3] = 255;
  }
  context.putImageData(pixels, 0, 0);
  return raster;
}

function drawLine(
  context: CanvasRenderingContext2D,
  points: readonly Point[],
  color: string,
  width: number,
): void {
  if (points.length < 2) {
    return;
  }
  context.beginPath();
  context.moveTo(points[0]!.x, points[0]!.y);
  for (const p of points.slice(1)) {
    context.lineTo(p.x, p.y);
  }
  context.strokeStyle = color;
  context.lineWidth = width;
  context.stroke();
}

function drawMarker(
  context: CanvasRenderingContext2D,
  anchor: Point,
  heading: number,
  color: string,
  radius: number,
): void {
  context.save();
  context.translate(anchor.x, anchor.y);
  context.rotate(-heading);
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = 2;
  context.beginPath();
  context.arc(0, 0, radius - 4, 0, Math.PI * 2);
  context.fill();
  context.globalAlpha = 0.55;
  context.beginPath();
  context.arc(0, 0, radius, 0, Math.PI * 2);
  context.stroke();
  context.globalAlpha = 1;
  context.beginPath();
  context.moveTo(radius + 1, 0);
  context.lineTo(radius + 13, 0);
  context.lineTo(radius + 8, -4);
  context.moveTo(radius + 13, 0);
  context.lineTo(radius + 8, 4);
  context.stroke();
  context.restore();
}

function drawBackground(context: CanvasRenderingContext2D, width: number, height: number): void {
  context.fillStyle = "#11242a";
  context.fillRect(0, 0, width, height);
  context.beginPath();
  for (let x = width / 2 % 28; x < width; x += 28) {
    context.moveTo(x + 0.5, 0);
    context.lineTo(x + 0.5, height);
  }
  for (let y = height / 2 % 28; y < height; y += 28) {
    context.moveTo(0, y + 0.5);
    context.lineTo(width, y + 0.5);
  }
  context.lineWidth = 1;
  context.strokeStyle = "#1b353c";
  context.stroke();
}

type Camera = { angle: number; zoom: number };

const liveRadarTopics = ["/lidar/points_fused", "/lidar/points_primary", "/lidar/points_secondary", "/scan"];

type RadarSample = { at: number; frame: string; count?: number };

function readRadarSample(topic: string, message: unknown, at: number): RadarSample {
  const raw = asRecord(message);
  const frame = frameName(asRecord(raw?.header)?.frame_id);
  if (topic === "/scan") {
    const ranges = raw?.ranges;
    const length = Array.isArray(ranges) || (ArrayBuffer.isView(ranges) && "length" in ranges)
      ? (ranges as ArrayLike<unknown>).length : undefined;
    return { at, frame, count: length };
  }
  const width = raw?.width;
  const height = raw?.height;
  const count = number(width) && number(height) && width >= 0 && height > 0 &&
    Number.isSafeInteger(width) && Number.isSafeInteger(height) && Number.isSafeInteger(width * height)
    ? width * height : undefined;
  return { at, frame, count };
}

const defaultCamera: Camera = { angle: Math.PI / 4, zoom: 1 };
const palettes: Record<ColorMode, readonly number[]> = {
  height: [0x598ac9, 0x5da5e2, 0x54c6db, 0x58d7c1, 0x8ce3ac, 0xb9eb98, 0xe3e591, 0xffd587],
  intensity: [0x516d91, 0x638bb3, 0x6eaabd, 0x80c3c5, 0x8ed6c5, 0xb0e6c9, 0xd4efc8, 0xfff0ad],
  range: [0xffd087, 0xf0dc8c, 0xd1e995, 0xa5e5a2, 0x70d4b8, 0x5dbfc9, 0x639ed5, 0x7f98d8],
};

function projection(width: number, height: number, camera: Camera) {
  const scale = Math.min(width / 21.8, height / 11.8) * camera.zoom;
  const sin = Math.sin(camera.angle) * scale;
  const cos = Math.cos(camera.angle) * scale;
  const centerX = width / 2;
  const centerY = height * 0.52;
  return {
    scale, sin, cos, centerX, centerY,
    point: (x: number, y: number, z: number): Point => ({
      x: centerX + x * cos - y * sin,
      y: centerY + (x * sin + y * cos) * 0.46 - z * scale,
    }),
  };
}

function drawCloudGround(
  context: CanvasRenderingContext2D, project: (x: number, y: number, z: number) => Point,
): void {
  const vertices = [project(-8, -5, 0), project(8, -5, 0), project(8, 5, 0), project(-8, 5, 0)];
  context.beginPath();
  context.moveTo(vertices[0]!.x, vertices[0]!.y);
  for (const p of vertices.slice(1)) context.lineTo(p.x, p.y);
  context.closePath();
  context.fillStyle = "#162b33";
  context.fill();
  context.beginPath();
  for (let x = -8; x <= 8; x++) {
    const [a, b] = [project(x, -5, 0), project(x, 5, 0)];
    context.moveTo(a.x, a.y);
    context.lineTo(b.x, b.y);
  }
  for (let y = -5; y <= 5; y++) {
    const [a, b] = [project(-8, y, 0), project(8, y, 0)];
    context.moveTo(a.x, a.y);
    context.lineTo(b.x, b.y);
  }
  context.strokeStyle = "#29424c";
  context.lineWidth = 1;
  context.stroke();
}

type PointSurface = {
  canvas: HTMLCanvasElement;
  context: CanvasRenderingContext2D;
  raster?: ImageData;
};

function drawRawCloud(
  context: CanvasRenderingContext2D, surface: PointSurface, scenes: readonly DemoFrame[], frame: number,
  first: number, field: ColorMode, camera: Camera, width: number, height: number, pixelRatio: number,
): void {
  const { scale, sin, cos, centerX, centerY, point: project } = projection(width, height, camera);
  drawCloudGround(context, project);

  const ratio = Math.min(pixelRatio, Math.sqrt(3_600_000 / (width * height)));
  const rasterWidth = Math.max(1, Math.ceil(width * ratio));
  const rasterHeight = Math.max(1, Math.ceil(height * ratio));
  if (surface.canvas.width !== rasterWidth || surface.canvas.height !== rasterHeight) {
    surface.canvas.width = rasterWidth;
    surface.canvas.height = rasterHeight;
    surface.raster = undefined;
  }
  const image = surface.raster ??= surface.context.createImageData(rasterWidth, rasterHeight);
  const pixels = image.data;
  pixels.fill(0);
  const palette = palettes[field];
  const markerSize = Math.max(1, Math.round(ratio * 1.18));
  const clipX = rasterWidth - markerSize;
  const clipY = rasterHeight - markerSize;
  for (let index = first; index <= frame; index++) {
    const raw = scenes[index]!.raw;
    const current = index === frame;
    for (let offset = 0; offset < raw.length; offset += pointStride) {
      const x = raw[offset]!;
      const y = raw[offset + 1]!;
      const z = raw[offset + 2]!;
      const strength = raw[offset + 3]!;
      const range = raw[offset + 4]!;
      const px = Math.round((centerX + x * cos - y * sin) * ratio);
      const py = Math.round((centerY + (x * sin + y * cos) * 0.46 - z * scale) * ratio);
      if (px < 0 || py < 0 || px > clipX || py > clipY) continue;
      const value = field === "height" ? z / 2 : field === "range" ? range / rayRange : strength;
      const color = palette[clamp(Math.floor(value * palette.length), 0, palette.length - 1)]!;
      const alpha = (current ? 127 : 63) + 116 * strength;
      for (let row = 0; row < markerSize; row++) {
        let pixel = ((py + row) * rasterWidth + px) * 4;
        for (let col = 0; col < markerSize; col++, pixel += 4) {
          if (pixels[pixel + 3]! > alpha) continue;
          pixels[pixel] = color >>> 16;
          pixels[pixel + 1] = (color >>> 8) & 255;
          pixels[pixel + 2] = color & 255;
          pixels[pixel + 3] = alpha;
        }
      }
    }
  }
  surface.context.putImageData(image, 0, 0);
  context.imageSmoothingEnabled = false;
  context.drawImage(surface.canvas, 0, 0, width, height);
  const robot = scenes[frame]!.pose;
  const location = project(robot.x, robot.y, 0.19);
  context.fillStyle = "#ffe5a5";
  context.beginPath();
  context.arc(location.x, location.y, 4.5, 0, Math.PI * 2);
  context.fill();
}

function drawVoxels(
  context: CanvasRenderingContext2D, replay: Replay, frameNumber: number, width: number, height: number,
  camera: Camera,
): void {
  const { scale, point: project } = projection(width, height, camera);
  drawCloudGround(context, project);
  const baseSize = clamp(scale * 0.14, 2, 10);
  for (const voxel of replay.voxels) {
    if (voxel.seen <= frameNumber) {
      const p = project(voxel.x, voxel.y, voxel.z);
      context.fillStyle = voxel.z > 1.15 ? "#9ee1bf" : voxel.z > 0.6 ? "#66c7a6" : "#3d9987";
      context.fillRect(p.x - baseSize * 0.5, p.y - baseSize * 0.5, baseSize, baseSize);
    }
  }
  const robot = replay.frames[frameNumber]!.pose;
  const p = project(robot.x, robot.y, 0.28);
  context.fillStyle = "#ffe8a5";
  context.beginPath();
  context.arc(p.x, p.y, 4.5, 0, Math.PI * 2);
  context.fill();
}

export function createMapWorkspace(host: HTMLElement, options: MapOptions): {
  ingest: (topic: string, message: unknown) => void;
  setActive: (active: boolean) => void;
  destroy: () => void;
  isDemo: () => boolean;
  previewGoal: () => number | undefined;
  replayStats: () => ReplayStats | undefined;
} {
  const document = host.ownerDocument;
  const window = document.defaultView!;
  const mount = host.shadowRoot ?? host.attachShadow({ mode: "open" });
  mount.innerHTML = `
    <style>${style}</style>
    <section class="map-stage" aria-label="LiDAR and map">
      <header class="map-head">
        <div class="map-title"><strong>LiDAR &amp; map</strong><small data-ui="summary"></small></div>
        <div class="map-buttons">
          <div class="map-group" role="group" aria-label="Data source">
            <button type="button" data-ui="live" aria-pressed="true">Live</button>
            <button type="button" data-ui="demo" aria-pressed="false">Replay</button>
          </div>
          <div class="map-group" data-ui="scene-modes" role="group" aria-label="Map layer" hidden>
            <button type="button" data-ui="cloud" aria-pressed="true">Raw cloud</button>
            <button type="button" data-ui="grid" aria-pressed="false">Occupancy</button>
            <button type="button" data-ui="voxels" aria-pressed="false">Voxels</button>
          </div>
          <div class="cloud-settings" data-ui="cloud-controls" role="group" aria-label="Point cloud display" hidden>
            <button type="button" data-ui="accumulate" aria-pressed="true">Accumulate</button>
            <select data-ui="color-mode" aria-label="Point color">
              <option value="height">Height</option>
              <option value="intensity">Intensity</option>
              <option value="range">Range</option>
            </select>
            <button type="button" data-ui="fit" hidden>Fit</button>
          </div>
          <div class="map-group" data-ui="goal-tools" role="group" aria-label="Goal tools" hidden>
            <button type="button" data-ui="scan-overlay" aria-pressed="false" hidden>Scan overlay</button>
            <button type="button" data-ui="pick" aria-pressed="false">Place goal</button>
            <button type="button" data-ui="clear-goal" hidden>Clear</button>
          </div>
          <button type="button" data-ui="native">Foxglove 3D</button>
          <button type="button" data-ui="native-goal">2D Pose goal</button>
        </div>
      </header>
      <div class="map-view">
        <canvas tabindex="0" aria-label="Map view. Drag to orbit in a 3D view. Use arrows and Enter to place a replay goal in occupancy mode."></canvas>
        <div class="map-overlay"><span class="map-tag" data-ui="scene"></span><span class="map-tag" data-ui="radar"></span></div>
        <div class="cloud-legend" data-ui="legend" hidden>
          <strong data-ui="legend-name"></strong><div class="cloud-scale"></div>
          <div class="cloud-range"><span data-ui="legend-min"></span><span data-ui="legend-max"></span></div>
        </div>
        <div class="map-empty" data-ui="empty" hidden>
          <strong>Waiting for a map</strong><small>The occupancy grid appears when /map publishes. Use Foxglove 3D to view live points in the correct TF frame.</small>
        </div>
      </div>
      <footer class="map-footer">
        <div class="replay-controls" data-ui="transport" hidden>
          <button type="button" data-ui="play">Play</button>
          <input type="range" min="0" max="71" value="0" aria-label="Scan timeline" />
          <span class="map-meter" data-ui="progress"></span>
          <button type="button" data-ui="finish">Jump to final</button>
        </div>
        <span class="map-note" data-ui="note"></span>
      </footer>
    </section>
  `;
  const get = <T extends HTMLElement>(name: string): T => mount.querySelector<T>('[data-ui="' + name + '"]')!;
  const canvas = mount.querySelector("canvas")!;
  const ctx = canvas.getContext("2d");
  const seek = mount.querySelector("input")!;
  const rawSurfaceCanvas = document.createElement("canvas");
  const rawSurfaceContext = rawSurfaceCanvas.getContext("2d");
  const rawSurface = rawSurfaceContext ? { canvas: rawSurfaceCanvas, context: rawSurfaceContext } : undefined;
  const sceneModes = get("scene-modes");
  const sourceGroup = get("live").parentElement!;
  const cloudControls = get("cloud-controls");
  const cloudButton = get<HTMLButtonElement>("cloud");
  const accumulateButton = get<HTMLButtonElement>("accumulate");
  const overlayButton = get<HTMLButtonElement>("scan-overlay");
  const color = get<HTMLSelectElement>("color-mode");
  const fit = get<HTMLButtonElement>("fit");
  const goalTools = get("goal-tools");
  const legend = get("legend");
  const legendName = get("legend-name");
  const legendMin = get("legend-min");
  const legendMax = get("legend-max");
  const summary = get("summary");
  const live = get<HTMLButtonElement>("live");
  const demo = get<HTMLButtonElement>("demo");
  const gridButton = get<HTMLButtonElement>("grid");
  const voxelsButton = get<HTMLButtonElement>("voxels");
  const pick = get<HTMLButtonElement>("pick");
  const clearGoal = get<HTMLButtonElement>("clear-goal");
  const finish = get<HTMLButtonElement>("finish");
  const native = get<HTMLButtonElement>("native");
  const nativeGoal = get<HTMLButtonElement>("native-goal");
  const play = get<HTMLButtonElement>("play");
  const transport = get("transport");
  const progress = get("progress");
  const empty = get("empty");
  const scene = get("scene");
  const radar = get("radar");
  const note = get("note");
  let demoMode = Boolean(options.demoOnly);
  let replay: Replay | undefined;
  let frameNumber = options.demoOnly ? demoCount - 1 : 0;
  let active = true;
  let running = false;
  let viewMode: ViewMode = "cloud";
  let colorMode: ColorMode = "height";
  let accumulate = true;
  let overlayScan = false;
  let camera = { ...defaultCamera };
  let orbit: { id: number; startX: number; angle: number } | undefined;
  let picking = false;
  let goal: Goal | undefined;
  let plannedRoute: { points: Point[]; length: number } | undefined;
  let draft: Goal | undefined;
  let pointer: { id: number; origin: Point; goal: Goal } | undefined;
  let warning: string | undefined;
  let liveGrid: Grid | undefined;
  const livePaths = new Map<string, Path>();
  const lastSamples = new Map<string, RadarSample>();
  let mapRasterSource: Grid | undefined;
  let raster: HTMLCanvasElement | undefined;
  let transform: View | undefined;
  let dirty = true;
  let paintId: number | undefined;
  let width = 1;
  let height = 1;
  let resumeAt = 0;

  const getReplay = () => replay ??= makeReplay();
  let statsFrame = -1;
  let stats: ReplayStats | undefined;
  function replayStats(): ReplayStats | undefined {
    if (!demoMode) return undefined;
    if (statsFrame !== frameNumber) {
      const scene = getReplay();
      const current = scene.frames[frameNumber]!;
      stats = {
        sweepReturns: current.raw.length / pointStride,
        observedCells: current.explored,
        occupiedVoxels: scene.voxels.reduce((count, voxel) => count + Number(voxel.seen <= frameNumber), 0),
      };
      statsFrame = frameNumber;
    }
    return stats;
  }
  const endFrame = demoCount - 1;
  const count = new Intl.NumberFormat("en-US");
  const legendLabels: Record<ColorMode, readonly [string, string, string]> = {
    height: ["Height", "0 m", "2 m"],
    intensity: ["Intensity", "Low", "High"],
    range: ["Range", "Near", "4.8 m"],
  };
  function updateLegend(): void {
    const [name, low, high] = legendLabels[colorMode];
    legendName.textContent = name;
    legendMin.textContent = low;
    legendMax.textContent = high;
    const colors = palettes[colorMode].map((rgb) => "#" + rgb.toString(16).padStart(6, "0"));
    legend.style.setProperty("--cloud-colors", "linear-gradient(90deg," + colors.join(",") + ")");
  }
  const isDone = () => frameNumber === endFrame;
  const press = (button: HTMLButtonElement, next: boolean) => button.setAttribute("aria-pressed", String(next));
  function renderLiveRadar(): void {
    const now = window.performance.now();
    const topic = liveRadarTopics.find((name) => {
      const entry = lastSamples.get(name);
      return entry !== undefined && now - entry.at < 3000;
    });
    const entry = topic ? lastSamples.get(topic) : undefined;
    const scan = topic === "/scan";
    const measured = entry?.count === undefined ? "" : " · " + count.format(entry.count) + (scan ? " bins" : " points");
    const label = topic ? (scan ? "Laser scan live" : "Point cloud live") + measured
      : lastSamples.size ? "LiDAR stream stale" : "Waiting for LiDAR";
    if (radar.textContent !== label) radar.textContent = label;
    radar.title = topic ? topic + (entry?.frame ? " · " + entry.frame : "") : "";
    const nativeLabel = !liveGrid && topic ? "View LiDAR in 3D" : "Foxglove 3D";
    if (native.textContent !== nativeLabel) native.textContent = nativeLabel;
  }

  function renderText(): void {
    const displayCloud = demoMode && viewMode === "cloud";
    const displayGrid = demoMode && viewMode === "grid";
    sourceGroup.hidden = Boolean(options.demoOnly);
    press(live, !demoMode);
    press(demo, demoMode);
    sceneModes.hidden = !demoMode;
    cloudControls.hidden = !demoMode || displayGrid;
    accumulateButton.hidden = color.hidden = !displayCloud;
    goalTools.hidden = !demoMode;
    overlayButton.hidden = !displayGrid;
    clearGoal.hidden = !demoMode || !goal || !isDone();
    native.hidden = nativeGoal.hidden = demoMode;
    transport.hidden = !demoMode;
    empty.hidden = demoMode || Boolean(liveGrid);
    legend.hidden = !displayCloud;
    fit.hidden = camera.angle === defaultCamera.angle && camera.zoom === defaultCamera.zoom;
    press(cloudButton, viewMode === "cloud");
    press(gridButton, viewMode === "grid");
    press(voxelsButton, viewMode === "voxels");
    press(overlayButton, overlayScan);
    press(accumulateButton, accumulate);
    press(pick, picking);
    canvas.dataset.picking = String(displayGrid && picking);
    canvas.dataset.orbit = String(demoMode && !displayGrid);
    canvas.dataset.dragging = String(Boolean(orbit));
    if (demoMode) {
      const current = getReplay().frames[frameNumber]!;
      const points = displayCloud && accumulate ? current.accumulatedPoints : current.raw.length / pointStride;
      const voxelsSeen = viewMode === "voxels" ? replayStats()!.occupiedVoxels : 0;
      scene.textContent = displayCloud ? (accumulate ? "Accumulated returns" : "Current sweep")
        : displayGrid ? "2D occupancy" : "Occupied voxels";
      radar.textContent = "Simulated LiDAR";
      radar.title = "";
      summary.textContent = displayCloud ? count.format(points) + " points"
        : displayGrid ? count.format(current.explored) + " observed cells"
        : count.format(voxelsSeen) + " voxels";
      progress.textContent = (frameNumber + 1) + " / " + demoCount + " scans";
      seek.value = String(frameNumber);
      seek.setAttribute("aria-valuetext", progress.textContent);
      pick.disabled = !isDone();
      finish.hidden = isDone();
      pick.textContent = picking ? "Done" : "Place goal";
      play.textContent = running ? "Pause" : isDone() ? "Replay" : "Play";
      note.textContent = warning ?? (
        picking ? "Drag on free space to set position and heading." :
        isDone() && plannedRoute ? "Route preview · " + plannedRoute.length.toFixed(2) + " m" :
        isDone() && goal ? "Goal staged · " + goal.x.toFixed(2) + ", " + goal.y.toFixed(2) + " m" :
        isDone() ? "Scan complete" :
        displayCloud ? count.format(current.raw.length / pointStride) + " returns in this sweep" :
        "Survey in progress"
      );
    } else {
      summary.textContent = liveGrid?.frame ? liveGrid.frame : "ROS 2";
      scene.textContent = "ROS occupancy grid";
      renderLiveRadar();
      note.textContent = "Live points and pose goals are available in Foxglove 3D.";
    }
    note.dataset.state = warning ? "warning" : "";
  }

  function paint(): void {
    if (!ctx) {
      return;
    }
    const bounds = canvas.getBoundingClientRect();
    width = Math.round(bounds.width);
    height = Math.round(bounds.height);
    if (!width || !height) {
      return;
    }
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    drawBackground(ctx, width, height);
    transform = undefined;
    if (demoMode && viewMode === "cloud" && rawSurface) {
      drawRawCloud(ctx, rawSurface, getReplay().frames, frameNumber, accumulate ? 0 : frameNumber,
        colorMode, camera, width, height, ratio);
      return;
    }
    if (demoMode && viewMode === "voxels") {
      drawVoxels(ctx, getReplay(), frameNumber, width, height, camera);
      return;
    }
    const demoFrame = demoMode ? getReplay().frames[frameNumber] : undefined;
    const grid = demoFrame?.grid ?? liveGrid;
    if (!grid) {
      return;
    }
    if (mapRasterSource !== grid) {
      raster = mapRaster(document, grid);
      mapRasterSource = grid;
    }
    const view = fitGrid(grid, width, height);
    transform = view;
    const origin = view.toScreen(grid.origin);
    const scale = view.scale * grid.resolution;
    const cos = Math.cos(grid.origin.yaw);
    const sin = Math.sin(grid.origin.yaw);
    ctx.save();
    ctx.transform(scale * cos, -scale * sin, -scale * sin, -scale * cos, origin.x, origin.y);
    ctx.imageSmoothingEnabled = false;
    if (raster) {
      ctx.drawImage(raster, 0, 0);
    }
    ctx.restore();

    if (demoFrame) {
      const robot = view.toScreen(demoFrame.pose);
      const history = getReplay().frames.slice(0, frameNumber + 1);
      drawLine(ctx, history.map((item) => view.toScreen(item.pose)), "#6dbfd2", 1.6);
      if (overlayScan) {
        ctx.fillStyle = "#85d8b8";
        for (let i = 0; i < demoFrame.raw.length; i += pointStride) {
          const p = view.toScreen({ x: demoFrame.raw[i]!, y: demoFrame.raw[i + 1]! });
          ctx.fillRect(p.x, p.y, 1, 1);
        }
      }
      drawMarker(ctx, robot, demoFrame.pose.yaw, "#ffe4a7", 8);
      if (isDone() && plannedRoute && !picking) {
        ctx.save();
        ctx.setLineDash([6, 5]);
        drawLine(ctx, plannedRoute.points.map(view.toScreen), "#b6f7a3", 2.5);
        ctx.restore();
      }
      const activeGoal = isDone() ? pointer?.goal ?? draft ?? goal : undefined;
      if (activeGoal) {
        drawMarker(ctx, view.toScreen(activeGoal), activeGoal.yaw, "#8cf0c6", 10);
      }
    } else {
      for (const [topic, path] of livePaths) {
        if (path.frame === grid.frame) {
          drawLine(ctx, path.points.map(view.toScreen), topic === "/plan" ? "#98f0c6" : "#f1dc9e", 2.3);
        }
      }
    }
    const barMeters = view.scale >= 36 ? 1 : view.scale >= 15 ? 2 : 5;
    const barLength = barMeters * view.scale;
    if (barLength * 1.4 < width) {
      const barY = height - 18;
      ctx.fillStyle = "#d1e4e3";
      ctx.fillRect(14, barY, barLength, 2);
      ctx.font = "11px system-ui";
      ctx.fillText(barMeters + " m", 14, barY - 6);
    }
  }

  function schedule(): void {
    dirty = true;
    if (!active || paintId !== undefined || typeof window.requestAnimationFrame !== "function") {
      return;
    }
    paintId = window.requestAnimationFrame(() => {
      paintId = undefined;
      if (active && dirty) {
        dirty = false;
        paint();
      }
    });
  }

  function refresh(): void {
    renderText();
    schedule();
  }

  function resetGoal(): void {
    plannedRoute = undefined;
    picking = false;
    pointer = undefined;
    draft = undefined;
    warning = undefined;
    if (goal) {
      goal = undefined;
      options.onDemoGoal(undefined);
    }
  }

  function goTo(value: number): void {
    const wasDone = isDone();
    frameNumber = clamp(Math.round(value), 0, endFrame);
    if (isDone()) {
      running = false;
    } else {
      picking = false;
      pointer = undefined;
      draft = undefined;
      warning = undefined;
    }
    if (goal && wasDone !== isDone()) {
      options.onDemoGoal(isDone() ? goal : undefined);
    }
    refresh();
  }

  function switchInput(next: boolean): void {
    if (demoMode === next) return;
    resetGoal();
    running = false;
    demoMode = next;
    viewMode = "cloud";
    orbit = undefined;
    refresh();
  }

  function switchView(next: ViewMode): void {
    viewMode = next;
    picking = false;
    pointer = undefined;
    orbit = undefined;
    draft = undefined;
    warning = undefined;
    refresh();
  }

  function resetCamera(): void {
    camera = { ...defaultCamera };
    refresh();
  }

  function selectGoal(next: Goal): void {
    const grid = getReplay().frames[endFrame]!.grid;
    const col = Math.floor((next.x - demoOrigin.x) / demoResolution);
    const row = Math.floor((next.y - demoOrigin.y) / demoResolution);
    if (col < 0 || col >= grid.width || row < 0 || row >= grid.height || grid.cells[row * grid.width + col] !== 0) {
      warning = "Choose a goal in observed free space.";
      refresh();
      return;
    }
    warning = undefined;
    pointer = undefined;
    draft = undefined;
    picking = false;
    plannedRoute = undefined;
    goal = next;
    options.onDemoGoal(next);
    refresh();
  }

  function previewGoal(): number | undefined {
    if (!demoMode || !isDone() || !goal) {
      return undefined;
    }
    const frame = getReplay().frames[endFrame]!;
    const points = demoRoute(frame.grid, frame.pose, goal);
    if (!points) {
      plannedRoute = undefined;
      warning = "No route through observed free space.";
      refresh();
      return undefined;
    }
    let length = 0;
    for (let i = 1; i < points.length; i++) {
      const [left, right] = [points[i - 1]!, points[i]!];
      length += Math.hypot(right.x - left.x, right.y - left.y);
    }
    plannedRoute = { points, length };
    switchView("grid");
    return length;
  }

  const pointerWorld = (event: PointerEvent): Point | undefined => {
    const rect = canvas.getBoundingClientRect();
    return transform?.toWorld({ x: event.clientX - rect.left, y: event.clientY - rect.top });
  };

  live.addEventListener("click", () => switchInput(false));
  demo.addEventListener("click", () => switchInput(true));
  cloudButton.addEventListener("click", () => switchView("cloud"));
  gridButton.addEventListener("click", () => switchView("grid"));
  voxelsButton.addEventListener("click", () => switchView("voxels"));
  accumulateButton.addEventListener("click", () => {
    accumulate = !accumulate;
    refresh();
  });
  overlayButton.addEventListener("click", () => {
    overlayScan = !overlayScan;
    refresh();
  });
  color.addEventListener("change", () => {
    colorMode = color.value as ColorMode;
    updateLegend();
    schedule();
  });
  fit.addEventListener("click", resetCamera);
  native.addEventListener("click", () => options.onOpenNativeScene(liveGrid ? "navigation" : "mapping"));
  nativeGoal.addEventListener("click", () => options.onOpenNativeScene("navigation"));
  pick.addEventListener("click", () => {
    if (!isDone()) return;
    if (viewMode !== "grid") switchView("grid");
    picking = !picking;
    draft = picking ? goal : undefined;
    pointer = undefined;
    warning = undefined;
    if (picking) canvas.focus();
    refresh();
  });
  clearGoal.addEventListener("click", () => {
    resetGoal();
    refresh();
  });
  finish.addEventListener("click", () => goTo(endFrame));
  play.addEventListener("click", () => {
    const resume = !running;
    if (resume && isDone()) {
      goTo(0);
    }
    running = resume;
    resumeAt = window.performance.now();
    renderText();
  });
  seek.addEventListener("input", () => {
    running = false;
    goTo(Number(seek.value));
  });

  canvas.addEventListener("pointerdown", (event) => {
    if (event.button !== 0 || !demoMode || pointer || orbit) return;
    if (viewMode !== "grid") {
      orbit = { id: event.pointerId, startX: event.clientX, angle: camera.angle };
      canvas.setPointerCapture(event.pointerId);
      refresh();
      return;
    }
    if (!picking) return;
    const p = pointerWorld(event);
    if (!p) return;
    pointer = { id: event.pointerId, origin: p, goal: { ...p, yaw: goal?.yaw ?? 0 } };
    canvas.setPointerCapture(event.pointerId);
    schedule();
  });
  canvas.addEventListener("pointermove", (event) => {
    if (orbit?.id === event.pointerId) {
      camera.angle = orbit.angle + (event.clientX - orbit.startX) * 0.009;
      schedule();
      return;
    }
    const p = pointerWorld(event);
    if (!p || pointer?.id !== event.pointerId) return;
    const dx = p.x - pointer.origin.x;
    const dy = p.y - pointer.origin.y;
    if (Math.hypot(dx, dy) > 0.08) pointer.goal.yaw = Math.atan2(dy, dx);
    schedule();
  });
  canvas.addEventListener("pointerup", (event) => {
    if (orbit?.id === event.pointerId) {
      orbit = undefined;
      refresh();
    } else if (pointer?.id === event.pointerId) {
      const next = pointer.goal;
      pointer = undefined;
      selectGoal(next);
    }
  });
  const cancelPointer = (event: PointerEvent) => {
    if (orbit?.id === event.pointerId) {
      orbit = undefined;
      refresh();
    } else if (pointer?.id === event.pointerId) {
      pointer = undefined;
      schedule();
    }
  };
  canvas.addEventListener("pointercancel", cancelPointer);
  canvas.addEventListener("lostpointercapture", cancelPointer);
  canvas.addEventListener("wheel", (event) => {
    if (!demoMode || viewMode === "grid") return;
    event.preventDefault();
    camera.zoom = clamp(camera.zoom * Math.exp(-event.deltaY * 0.0015), 0.58, 2.8);
    refresh();
  }, { passive: false });
  canvas.addEventListener("keydown", (event) => {
    if (!demoMode) return;
    if (viewMode !== "grid") {
      const keys = ["ArrowLeft", "ArrowRight", "+", "=", "-", "0"];
      if (!keys.includes(event.key)) return;
      event.preventDefault();
      if (event.key === "0") {
        resetCamera();
        return;
      }
      if (event.key.startsWith("Arrow")) {
        camera.angle += (event.key === "ArrowLeft" ? -1 : 1) * 0.12;
      } else {
        camera.zoom = clamp(camera.zoom * (event.key === "-" ? 0.9 : 1.1), 0.58, 2.8);
      }
      refresh();
      return;
    }
    if (!picking) return;
    if (event.key === "Escape") {
      event.preventDefault();
      picking = false;
      draft = undefined;
      refresh();
      return;
    }
    const moves: Record<string, Point> = {
      ArrowLeft: { x: -1, y: 0 }, ArrowRight: { x: 1, y: 0 },
      ArrowUp: { x: 0, y: 1 }, ArrowDown: { x: 0, y: -1 },
    };
    const move = moves[event.key];
    if (event.key !== "Enter" && !move) {
      return;
    }
    event.preventDefault();
    const base = draft ?? goal ?? { x: 1.7, y: -2.3, yaw: 0 };
    if (move) {
      draft = event.shiftKey
        ? { ...base, yaw: Math.atan2(move.y, move.x) }
        : { ...base, x: base.x + move.x * demoResolution * 2, y: base.y + move.y * demoResolution * 2 };
      schedule();
    } else {
      selectGoal(base);
    }
  });

  const observer = typeof window.ResizeObserver === "function" ? new window.ResizeObserver(schedule) : undefined;
  observer?.observe(canvas);
  const animation = window.setInterval(() => {
    if (!active) {
      return;
    }
    if (demoMode && running) {
      const now = window.performance.now();
      const elapsedFrames = Math.floor((now - resumeAt) * replayHz / 1000);
      if (elapsedFrames > 0) {
        resumeAt += elapsedFrames * 1000 / replayHz;
        goTo(frameNumber + elapsedFrames);
      }
    } else if (!demoMode) {
      renderLiveRadar();
    }
  }, 60);
  updateLegend();
  refresh();
  return {
    ingest(topic, message) {
      if (topic === "/map") {
        const grid = readGrid(message);
        if (grid) {
          liveGrid = grid;
          if (!demoMode) {
            refresh();
          }
        }
      } else if (topic === "/plan" || topic === "/local_plan") {
        const path = readPath(message);
        if (path) {
          livePaths.set(topic, path);
        } else {
          livePaths.delete(topic);
        }
        if (!demoMode) {
          schedule();
        }
      } else if (liveRadarTopics.includes(topic)) {
        lastSamples.set(topic, readRadarSample(topic, message, window.performance.now()));
        if (!demoMode && active) renderLiveRadar();
      }
    },
    setActive(next) {
      active = next;
      running = running && next;
      pointer = undefined;
      orbit = undefined;
      if (next) {
        refresh();
      }
    },
    destroy() {
      active = false;
      observer?.disconnect();
      window.clearInterval(animation);
      if (paintId !== undefined) {
        window.cancelAnimationFrame(paintId);
      }
      mount.replaceChildren();
    },
    isDemo: () => demoMode,
    previewGoal,
    replayStats,
  };
}
