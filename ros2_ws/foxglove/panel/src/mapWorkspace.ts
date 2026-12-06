import { cloudTopics, fusedTopic, identity, LiveTransforms, mountCloudRenderer, primaryRawTopic,
  readCloud, rotate, secondaryRawTopic, transformTopics } from "./liveCloud";
import type { CloudFrame, CloudSource, Transform } from "./liveCloud";
import { createMappingPreview, readLaserScan } from "./mappingPreview";
import type { LaserScan } from "./mappingPreview";

export { cloudTopics as liveCloudTopics, transformTopics as liveTransformTopics };
export const navigationGridTopic = "/map";
export const mappingScanTopic = "/scan";

type Point = { x: number; y: number };
type Goal = Point & { yaw: number };
export type LiveMapPose = Goal & { frameId: string };
export type LiveCloudLayer = "both" | "compare" | CloudSource;
type LiveViewMode = "cloud" | "grid";
export type MapDisplayPreferences = {
  cloudLayer?: LiveCloudLayer;
  colorMode?: ColorMode;
  otherView?: LiveViewMode;
  scanOverlay?: boolean;
};
type Grid = {
  width: number;
  height: number;
  resolution: number;
  origin: Goal;
  frame: string;
  cells: Int8Array;
};
type Path = { frame: string; points: Point[] };
type LiveMode = "idle" | "map" | "nav";
type ScanSample = { scan: LaserScan; at: number };
type AlignedScan = { frame: string; points: Point[]; stamp: number; at: number };
type MapOptions = {
  demoOnly?: boolean;
  displayPreferences?: MapDisplayPreferences;
  onDisplayPreferencesChange?: (preferences: MapDisplayPreferences) => void;
  onDemoGoal: (goal: Goal | undefined) => void;
  onStageLiveGoal?: (goal: LiveMapPose) => boolean | void;
  onSetInitialPose?: (pose: LiveMapPose) => boolean | void;
  onSourceChange?: (simulated: boolean) => void;
  onLiveLayerChange?: (layer: LiveCloudLayer) => void;
  onLiveViewChange?: () => void;
};

const style = `
  :host{display:block;min-width:0;height:100%;color:#142e37;font:inherit;container-type:inline-size}
  *{box-sizing:border-box}
  [hidden]{display:none!important}
  .map-deck{display:grid;grid-template-columns:minmax(0,1fr);gap:10px;height:100%}
  .map-deck[data-split]{grid-template-columns:minmax(0,1.15fr) minmax(0,1fr)}
  @container (max-width:680px){
    .map-deck[data-split]{grid-template-columns:minmax(0,1fr);height:auto}
  }
  .map-stage{display:grid;grid-template-rows:auto minmax(270px,1fr) auto;gap:0;min-height:366px;height:100%;overflow:hidden;background:#fff;border:1px solid #dbe5e6;border-radius:13px}
  .map-head,.map-footer{display:flex;align-items:center;gap:8px 16px;justify-content:space-between;flex-wrap:wrap;padding:10px 13px}
  .map-title{display:flex;align-items:baseline;gap:7px 12px;flex-wrap:wrap}
  .map-title strong{font-size:14px;font-weight:650}
  .map-title small,.map-footer,.map-note{font-size:11px;color:#42616a;font-variant-numeric:tabular-nums}
  .map-buttons,.replay-controls,.map-group,.cloud-settings{display:flex;align-items:center;gap:6px;flex-wrap:wrap}
  .map-buttons{gap:8px}
  .map-group+.map-group,.cloud-settings{padding-left:8px;border-left:1px solid #e0e8e8}
  .raw-head .cloud-settings{padding-left:0;border-left:0}
  .cloud-settings select{min-height:26px;border:1px solid #d8e3e4;border-radius:6px;background:white;color:#183740;padding:3px 5px;font:inherit;font-size:12px}
  button{border:1px solid #d8e3e4;background:white;color:#183740;padding:6px 9px;border-radius:6px;font:inherit;font-size:12px;line-height:1.1;white-space:nowrap;cursor:pointer}
  button:hover:not(:disabled){border-color:#84aaa8;background:#edf8f5}
  button[aria-pressed="true"]{background:#dff2ea;border-color:#a6d2c2;color:#13533e}
  button:disabled{color:#607980;cursor:default}
  button:focus-visible,input:focus-visible,canvas:focus-visible{outline:2px solid #30ac89;outline-offset:2px}
  .map-view{position:relative;isolation:isolate;background:#11242a;min-height:270px}
  .cloud-layer{position:absolute;inset:0;pointer-events:none}
  canvas{display:block;position:absolute;inset:0;width:100%;height:100%;outline:none;touch-action:pan-y}
  canvas.live-points{pointer-events:none}
  canvas[data-picking="true"]{cursor:crosshair;touch-action:none}
  canvas[data-orbit="true"]{cursor:grab;touch-action:none}
  canvas[data-dragging="true"]{cursor:grabbing}
  .cloud-legend{position:absolute;bottom:12px;right:12px;padding:6px 9px;width:124px;border:1px solid #38565c;border-radius:5px;background:#183139e8;color:#dceeed;pointer-events:none;font-size:10px}
  .cloud-scale{height:3px;background:var(--cloud-colors);margin:4px 0;border-radius:2px}
  .cloud-range{display:flex;justify-content:space-between;gap:8px}
  .map-overlay,.map-empty{position:absolute;z-index:1;pointer-events:none}
  .map-overlay{top:12px;left:12px;display:flex;gap:7px;align-items:center;flex-wrap:wrap}
  .map-tag{color:#dceeed;background:#183139e8;border:1px solid #38565c;border-radius:5px;font-size:11px;padding:5px 7px}
  .sensor-badges{display:flex;flex-wrap:wrap;gap:6px}
  .map-tag[data-status="ready"]{border-color:#4b8079}
  .map-tag[data-status="stale"]{color:#f2c18d}
  .map-tag[data-ui="robot-pose"][data-status="ready"]{color:#ffe4a7}
  .cloud-comparison{position:absolute;inset:0;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));z-index:1;pointer-events:none}
  .compare-tile{position:relative;min-width:0;padding:11px 9px}
  .compare-label{display:grid;gap:3px;width:max-content;max-width:100%;padding:6px 8px;border-radius:6px;border:1px solid #38565c;background:#183139e8;color:#dceeed;font-size:11px;font-variant-numeric:tabular-nums}
  .compare-label strong,.compare-frame,.compare-status{overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
  .compare-frame{color:#a9c7c9}
  .compare-tile[data-status="stale"] .compare-status{color:#f2c18d}
  .compare-empty{position:absolute;top:50%;left:50%;width:calc(100% - 16px);transform:translate(-50%,-50%);text-align:center;color:#a9c7c9;font-size:12px}
  .compare-tile[data-status="ready"] .compare-empty{display:none}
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
const scanStaleMs = 1200;
const robotPoseStaleMs = 1200;
const maxPendingScans = 6;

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

function drawPoseArrow(context: CanvasRenderingContext2D, anchor: Point, heading: number, color: string, length: number): void {
  context.save();
  context.translate(anchor.x, anchor.y);
  context.rotate(-heading);
  const tip = Math.max(27, length);
  const shoulder = tip - clamp(tip * 0.24, 9, 16);
  context.fillStyle = color;
  context.strokeStyle = "#11242a";
  context.lineWidth = 2.5;
  context.lineJoin = "round";
  context.beginPath();
  context.moveTo(0, -3);
  context.lineTo(shoulder, -3);
  context.lineTo(shoulder, -8);
  context.lineTo(tip, 0);
  context.lineTo(shoulder, 8);
  context.lineTo(shoulder, 3);
  context.lineTo(0, 3);
  context.closePath();
  context.stroke();
  context.fill();
  context.beginPath();
  context.arc(0, 0, 5, 0, Math.PI * 2);
  context.stroke();
  context.fill();
  context.restore();
}

function scanPoints(scan: LaserScan, pose: Transform): Point[] {
  const [tx, ty] = pose.translation;
  const [xx, xy] = rotate(pose.rotation, [1, 0, 0]);
  const [yx, yy] = rotate(pose.rotation, [0, 1, 0]);
  const points: Point[] = [];
  for (let bin = 0; bin < scan.ranges.length; bin++) {
    const range = scan.ranges[bin];
    if (!number(range) || range < scan.rangeMin || range >= scan.rangeMax) continue;
    const angle = scan.angleMin + bin * scan.angleIncrement;
    const x = range * Math.cos(angle);
    const y = range * Math.sin(angle);
    const worldX = tx + x * xx + y * yx;
    const worldY = ty + x * xy + y * yy;
    if (number(worldX) && number(worldY)) points.push({ x: worldX, y: worldY });
  }
  return points;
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

const staleCloudMs = 3000;
const cloudHistorySize = 4;
const cloudPairSkew = 0.06;
const sourceLabels: Record<CloudSource, string> = { primary: "Primary", secondary: "Secondary", fused: "Fused" };
const cloudSources = ["primary", "secondary", "fused"] as const;
const sourceTopics = {
  primary: [primaryRawTopic, "/lidar/points_primary"],
  secondary: [secondaryRawTopic, "/lidar/points_secondary"],
  fused: [fusedTopic],
};
const colorIndices: Record<ColorMode, number> = { height: 0, intensity: 1, range: 2 };
type LivePoseTool = "goal" | "initial";
type CloudView = { frame: CloudFrame; transform: Transform; levelFrame?: string; alignedFrame?: string };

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
  resetLive: () => void;
  setAvailableCloudTopics: (topics: readonly string[]) => void;
  setLiveGridSource: (mode: LiveMode, available: boolean, newSession: boolean) => void;
  setLiDARStarting: (starting: boolean) => void;
  setRobotPoseReady: (ready: boolean) => void;
  setLivePoseEnabled: (enabled: boolean) => void;
  clearLiveGoal: () => void;
  setActive: (active: boolean) => void;
  destroy: () => void;
  isDemo: () => boolean;
  isLiveCloudView: () => boolean;
  previewGoal: () => number | undefined;
  replayStats: () => ReplayStats | undefined;
} {
  const document = host.ownerDocument;
  const window = document.defaultView!;
  const mount = host.shadowRoot ?? host.attachShadow({ mode: "open" });
  mount.innerHTML = `
    <style>${style}</style>
    <div class="map-deck" data-ui="map-deck">
    <section class="map-stage" aria-label="LiDAR and map">
      <header class="map-head">
        <div class="map-title"><strong data-ui="map-title">LiDAR &amp; map</strong><small data-ui="summary"></small></div>
        <div class="map-buttons" data-ui="map-buttons">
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
            <select data-ui="cloud-source" aria-label="LiDAR source">
              <option value="both">Both LiDARs</option>
              <option value="primary">Primary LiDAR</option>
              <option value="secondary">Secondary LiDAR</option>
              <option value="fused">Fused LiDAR</option>
              <option value="compare">Compare three streams</option>
            </select>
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
            <button type="button" data-ui="initial-pose" aria-pressed="false">Set initial pose</button>
            <button type="button" data-ui="clear-goal" hidden>Clear</button>
          </div>
        </div>
      </header>
      <div class="map-view" data-ui="map-view">
        <canvas tabindex="0" aria-label="Map view. Drag to orbit in a 3D view. Set a pose by clicking and dragging on the occupancy grid."></canvas>
        <div class="map-overlay">
          <span class="map-tag" data-ui="grid-scene"></span><span class="map-tag" data-ui="radar"></span>
          <span class="map-tag" data-ui="navigation-scan" hidden></span>
          <span class="map-tag" data-ui="robot-pose" hidden></span>
        </div>
        <div class="cloud-layer" data-ui="cloud-layer">
          <canvas class="live-points" data-ui="live-points" aria-hidden="true" hidden></canvas>
          <div class="map-overlay">
            <span class="map-tag" data-ui="scene"></span>
          <div class="sensor-badges" data-ui="sensor-badges" aria-label="LiDAR streams">
            <span class="map-tag" data-ui="sensor-primary"></span>
            <span class="map-tag" data-ui="sensor-secondary"></span>
            <span class="map-tag" data-ui="sensor-fused"></span>
          </div>
          </div>
        <div class="cloud-comparison" data-ui="cloud-comparison" role="group" aria-label="Three LiDAR streams" hidden>
          ${cloudSources.map((source) => `
            <div class="compare-tile" data-ui="compare-${source}" aria-label="${sourceLabels[source]} LiDAR">
              <div class="compare-label"><strong>${sourceLabels[source]} LiDAR</strong><span class="compare-frame"></span><span class="compare-status"></span></div>
              <span class="compare-empty" aria-hidden="true"></span>
            </div>`).join("")}
        </div>
        <div class="cloud-legend" data-ui="legend" hidden>
          <strong data-ui="legend-name"></strong><div class="cloud-scale"></div>
          <div class="cloud-range"><span data-ui="legend-min"></span><span data-ui="legend-max"></span></div>
        </div>
        </div>
        <div class="map-empty" data-ui="empty" hidden>
          <strong data-ui="empty-title"></strong><small data-ui="empty-detail"></small>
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
    <section class="map-stage" data-ui="raw-stage" aria-label="Raw LiDAR" hidden>
      <header class="map-head raw-head">
        <div class="map-title"><strong>Raw LiDAR</strong><small data-ui="raw-summary"></small></div>
        <div class="map-buttons" data-ui="raw-buttons"></div>
      </header>
      <div class="map-view" data-ui="raw-view">
        <canvas data-ui="raw-canvas" tabindex="0" data-orbit="true" aria-label="Raw LiDAR. Drag to rotate or scroll to zoom."></canvas>
        <div class="map-empty" data-ui="raw-empty" hidden>
          <strong data-ui="raw-empty-title"></strong><small data-ui="raw-empty-detail"></small>
        </div>
      </div>
      <footer class="map-footer"><span class="map-note" data-ui="raw-note"></span></footer>
    </section>
    </div>
  `;
  const get = <T extends HTMLElement>(name: string): T => mount.querySelector<T>('[data-ui="' + name + '"]')!;
  const canvas = mount.querySelector("canvas")!;
  const ctx = canvas.getContext("2d");
  const rawCanvas = get<HTMLCanvasElement>("raw-canvas");
  const rawContext = rawCanvas.getContext("2d");
  const mapDeck = get("map-deck");
  const mapTitle = get("map-title");
  const mapView = get("map-view");
  const mapButtons = get("map-buttons");
  const rawStage = get("raw-stage");
  const rawView = get("raw-view");
  const rawButtons = get("raw-buttons");
  const rawSummary = get("raw-summary");
  const rawEmpty = get("raw-empty");
  const rawEmptyTitle = get("raw-empty-title");
  const rawEmptyDetail = get("raw-empty-detail");
  const rawNote = get("raw-note");
  const cloudDisplay = get("cloud-layer");
  const cloudCanvas = get<HTMLCanvasElement>("live-points");
  let cloudRenderer: ReturnType<typeof mountCloudRenderer>;
  let cloudRendererChecked = false;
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
  const cloudSource = get<HTMLSelectElement>("cloud-source");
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
  const initialPose = get<HTMLButtonElement>("initial-pose");
  const clearGoal = get<HTMLButtonElement>("clear-goal");
  const finish = get<HTMLButtonElement>("finish");
  const play = get<HTMLButtonElement>("play");
  const transport = get("transport");
  const progress = get("progress");
  const empty = get("empty");
  const emptyTitle = get("empty-title");
  const emptyDetail = get("empty-detail");
  const scene = get("scene");
  const gridScene = get("grid-scene");
  const radar = get("radar");
  const scanBadge = get("navigation-scan");
  const robotPoseBadge = get("robot-pose");
  const sensorBadges = get("sensor-badges");
  const sensorItems: Record<CloudSource, HTMLElement> = {
    primary: get("sensor-primary"), secondary: get("sensor-secondary"), fused: get("sensor-fused"),
  };
  const comparisonPane = get("cloud-comparison");
  const compareItems = cloudSources.map((source) => {
    const tile = get(`compare-${source}`);
    return { source, tile, frame: tile.querySelector<HTMLElement>(".compare-frame")!,
      status: tile.querySelector<HTMLElement>(".compare-status")!, empty: tile.querySelector<HTMLElement>(".compare-empty")! };
  });
  const note = get("note");
  const displayPreferences = { ...options.displayPreferences };
  let demoMode = Boolean(options.demoOnly);
  let replay: Replay | undefined;
  let frameNumber = options.demoOnly ? demoCount - 1 : 0;
  let active = true;
  let running = false;
  let liveViewMode: LiveViewMode = displayPreferences.otherView ?? "cloud";
  let nonNavigationView = liveViewMode;
  let viewMode: ViewMode = demoMode ? "cloud" : liveViewMode;
  let colorMode: ColorMode = displayPreferences.colorMode ?? "height";
  let accumulate = true;
  let overlayScan = false;
  let liveOverlayScan = displayPreferences.scanOverlay ?? true;
  let camera = { ...defaultCamera };
  let orbit: { id: number; startX: number; angle: number } | undefined;
  let picking = false;
  let goal: Goal | undefined;
  let plannedRoute: { points: Point[]; length: number } | undefined;
  let draft: Goal | undefined;
  let pointer: { id: number; origin: Point; goal: Goal } | undefined;
  let warning: string | undefined;
  let liveTool: LivePoseTool | undefined;
  let livePointer: { id: number; pose: LiveMapPose; length: number } | undefined;
  let liveDraft: LiveMapPose | undefined;
  const livePoses: Partial<Record<LivePoseTool, LiveMapPose>> = {};
  let liveMode: LiveMode = "idle";
  let liveGridAvailable = false;
  let mappingCloudFrame = false;
  let livePoseEnabled = false;
  let liveGrid: Grid | undefined;
  let robotPoseReady = false;
  let lastRobotPoseStamp = -Infinity;
  let robotPose: (Goal & { at: number }) | undefined;
  const mappingPreview = createMappingPreview();
  const pendingScans: ScanSample[] = [];
  let alignedScan: AlignedScan | undefined;
  let lastScanAt = -Infinity;
  const livePaths = new Map<string, Path>();
  const clouds = new Map<string, CloudFrame[]>();
  const transforms = new LiveTransforms();
  let cloudLayer: LiveCloudLayer = displayPreferences.cloudLayer ?? "both";
  let cloudLayerInitialized = displayPreferences.cloudLayer !== undefined;
  let lidarStarting = false;
  let advertisedClouds: Set<string> | undefined;
  let currentClouds: CloudView[] = [];
  let comparisonFrame: string | undefined;
  let lastCloudPresence = "";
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
    legendMin.textContent = !demoMode && colorMode === "height" ? "−1 m" : low;
    legendMax.textContent = !demoMode && colorMode === "height" ? "3 m"
      : !demoMode && colorMode === "range" ? "24 m" : high;
    const colors = palettes[colorMode].map((rgb) => "#" + rgb.toString(16).padStart(6, "0"));
    legend.style.setProperty("--cloud-colors", demoMode ? "linear-gradient(90deg," + colors.join(",") + ")"
      : "linear-gradient(90deg,#5999d9,#40d6b3,#ffd487)");
  }
  const isDone = () => frameNumber === endFrame;
  const press = (button: HTMLButtonElement, next: boolean) => button.setAttribute("aria-pressed", String(next));
  const navigationSplit = () => !demoMode && liveMode === "nav";
  const isLiveCloudView = () => !demoMode && (viewMode === "cloud" || navigationSplit());

  function updateNavigationLayout(split: boolean): void {
    if (split === !rawStage.hidden) return;
    rawStage.hidden = !split;
    mapDeck.toggleAttribute("data-split", split);
    mapTitle.textContent = split ? "Navigation map" : "LiDAR & map";
    if (split) {
      rawView.insertBefore(cloudDisplay, rawEmpty);
      rawButtons.append(cloudControls);
    } else {
      mapView.insertBefore(cloudDisplay, empty);
      mapButtons.insertBefore(cloudControls, goalTools);
    }
  }

  function selectCloudLayer(next: LiveCloudLayer): void {
    if (cloudLayer !== next) {
      cloudLayer = next;
      options.onLiveLayerChange?.(next);
    }
    cloudSource.value = next;
  }

  function frameFor(source: CloudSource, now: number): CloudFrame | undefined {
    let latest: CloudFrame | undefined;
    for (const topic of sourceTopics[source]) {
      if (advertisedClouds && !advertisedClouds.has(topic)) continue;
      const frame = clouds.get(topic)?.at(-1);
      if (!frame) continue;
      if (now - frame.at < staleCloudMs) return frame;
      if (!latest || latest.at < frame.at) latest = frame;
    }
    return latest;
  }

  function cloudReferenceFrame(): string {
    // The dedicated navigation cloud view is always robot-relative, including before localization.
    return mappingCloudFrame ? "camera_init" : "base_link";
  }

  function alignedCloudHistory(sample: CloudFrame, now: number): CloudView[] {
    const reference = cloudReferenceFrame();
    const levelFrame = reference !== "base_link" || navigationSplit() ? reference : undefined;
    const frames = clouds.get(sample.topic) ?? [];
    const views: CloudView[] = [];
    for (let index = frames.length - 1; index >= 0; index--) {
      const frame = frames[index]!;
      if (now - frame.at >= staleCloudMs) break;
      const transform = transforms.lookup(frame.frame, reference, frame.stamp);
      if (transform) {
        views.push({ frame, transform, alignedFrame: reference, levelFrame });
      } else if (reference === "base_link") {
        views.push({ frame, transform: identity });
      }
    }
    const previous = currentClouds.find(({ frame, alignedFrame }) =>
      frame.topic === sample.topic && alignedFrame === reference && now - frame.at < staleCloudMs);
    if (previous && !views.some(({ frame }) => frame === previous.frame)) views.push(previous);
    return views;
  }

  function shareLevelFrame(views: readonly CloudView[]): boolean {
    if (views.length !== 2) return false;
    const [first, second] = views as [CloudView, CloudView];
    return first.levelFrame !== undefined && first.levelFrame === second.levelFrame &&
      first.frame.stamp !== undefined && second.frame.stamp !== undefined &&
      Math.abs(first.frame.stamp - second.frame.stamp) <= cloudPairSkew;
  }

  function matchedClouds(histories: readonly CloudView[][]): CloudView[] | undefined {
    if (histories.length < 2) return undefined;
    const reference = cloudReferenceFrame();
    // A synchronized group fits in a single interval starting at one member's timestamp.
    const starts = histories.flatMap((history) => history.map((view) => view.frame.stamp))
      .filter((stamp): stamp is number => stamp !== undefined).sort((a, b) => b - a);
    for (const start of starts) {
      const match = histories.map((history) => history.find(({ frame, alignedFrame }) =>
        alignedFrame === reference && frame.stamp !== undefined &&
        frame.stamp >= start && frame.stamp - start <= cloudPairSkew));
      if (match.every((view): view is CloudView => view !== undefined)) return match;
    }
    return undefined;
  }

  function comparisonActive(): boolean {
    return active && isLiveCloudView() && cloudLayer === "compare";
  }

  function updateComparisonLabels(now: number): void {
    const reference = cloudReferenceFrame();
    for (const item of compareItems) {
      const fresh = currentClouds.find((view) => view.frame.source === item.source);
      const sample = fresh?.frame ?? frameFor(item.source, now);
      const advertised = sourceTopics[item.source].some((topic) => advertisedClouds?.has(topic));
      const waitingForTransform = !fresh && reference !== "base_link" && sample && now - sample.at < staleCloudMs;
      const state = fresh ? fresh.frame.count ? "ready" : "empty"
        : sample && !lidarStarting && !waitingForTransform ? "stale" : "idle";
      const frame = fresh?.alignedFrame ?? (reference !== "base_link" ? reference : sample?.frame ?? "No coordinate frame");
      const age = sample ? `${Math.max(0, (now - sample.at) / 1000).toFixed(1)} s` : undefined;
      const status = sample ? `${sample.kind} · ${count.format(sample.count)} pts · ${age}` :
        lidarStarting ? "Starting LiDAR" : advertised || !advertisedClouds ? "Waiting for frames" : "Topic unavailable";
      if (item.tile.dataset.status !== state) item.tile.dataset.status = state;
      if (item.frame.textContent !== frame) item.frame.textContent = frame;
      if (item.status.textContent !== status) item.status.textContent = status;
      const unavailable = state === "empty" ? "No points in latest frame"
        : lidarStarting ? "Starting LiDAR" : waitingForTransform ? `Waiting for ${reference} TF`
        : sample ? "Stream stale" : status;
      if (state !== "ready" && item.empty.textContent !== unavailable) item.empty.textContent = unavailable;
      item.tile.title = sample ? `${sample.topic} · source frame ${sample.headerFrame || "unspecified"}` : "";
    }
  }

  function renderLiveRadar(): void {
    const now = window.performance.now();
    const compare = comparisonActive();
    const split = navigationSplit();
    const cloudView = isLiveCloudView();
    const gridView = viewMode === "grid";
    const histories: CloudView[][] = [];
    let waitingForTransform = false;
    for (const source of cloudSources) {
      const badge = sensorItems[source];
      const frame = frameFor(source, now);
      const advertised = sourceTopics[source].some((topic) => advertisedClouds?.has(topic));
      const selected = cloudView &&
        (compare || cloudLayer === source || (cloudLayer === "both" && source !== "fused"));
      const isFresh = frame !== undefined && now - frame.at < staleCloudMs;
      if (selected && isFresh) {
        const history = alignedCloudHistory(frame, now);
        if (history.length) histories.push(history);
        else waitingForTransform = true;
      }
      const status = isFresh ? "ready" : frame && !lidarStarting ? "stale" : "idle";
      const label = frame ? `${frame.kind === "slice" ? "slice" : frame.kind} · ${count.format(frame.count)} pts` +
        ` · ${frame.frame || "unknown frame"} · ${Math.max(0, (now - frame.at) / 1000).toFixed(1)} s`
        : advertised ? (selected ? "waiting" : "available") : advertisedClouds ? "not advertised" : "awaiting source";
      const text = sourceLabels[source] + " · " + label;
      if (badge.textContent !== text) badge.textContent = text;
      if (badge.dataset.status !== status) badge.dataset.status = status;
      badge.title = frame ? `${frame.topic} · header ${frame.headerFrame || "unspecified"}` : "";
    }
    const matched = matchedClouds(histories);
    currentClouds = matched ?? histories.map((history) => history[0]!);
    comparisonFrame = compare && currentClouds.length > 0 &&
      currentClouds.every(({ alignedFrame }) => alignedFrame === cloudReferenceFrame()) ? cloudReferenceFrame() : undefined;
    if (compare) {
      updateComparisonLabels(now);
    }
    const combined = !compare && shareLevelFrame(currentClouds);
    const shown = currentClouds[0];
    const viewFrame = shown?.alignedFrame;
    const cloudSummary = compare ? `${currentClouds.length} of 3 streams live`
      : shown ? `${count.format(currentClouds.reduce((sum, item) => sum + item.frame.count, 0))} points` : "";
    summary.textContent = gridView ? liveGrid?.frame ?? "" : cloudSummary;
    rawSummary.textContent = split ? cloudSummary : "";
    scene.textContent = combined ? `Both LiDARs · ${viewFrame} frame`
      : currentClouds.length === 2 ? "Separate sensor views"
      : shown ? `${sourceLabels[shown.frame.source]} · ${viewFrame ?? (shown.frame.frame || "sensor coordinates")}`
      : "Live LiDAR";
    const presence = `${cloudLayer}:${currentClouds.map(({ frame, alignedFrame }) =>
      `${frame.topic}:${alignedFrame ?? "sensor"}`).join(",")}`;
    if (presence !== lastCloudPresence) {
      lastCloudPresence = presence;
      schedule();
    }
    comparisonPane.hidden = !compare;
    scene.hidden = !cloudView || compare;
    gridScene.hidden = !gridView || split;
    gridScene.textContent = liveMode === "map" ? "Mapping preview" : "Occupancy";
    sensorBadges.hidden = compare || !cloudView;
    robotPoseBadge.hidden = !gridView || liveMode !== "nav";
    if (robotPose && now - robotPose.at > robotPoseStaleMs) {
      robotPose = undefined;
      if (!robotPoseBadge.hidden) schedule();
    }
    if (!robotPoseBadge.hidden) {
      const stale = robotPoseReady && !robotPose && Number.isFinite(lastRobotPoseStamp);
      const label = robotPose ? "Robot pose" : stale ? "Robot pose · stale" : "Robot pose · waiting";
      robotPoseBadge.dataset.status = robotPose ? "ready" : stale ? "stale" : "idle";
      if (robotPoseBadge.textContent !== label) robotPoseBadge.textContent = label;
    }
    scanBadge.hidden = !gridView || liveMode !== "nav" || !liveOverlayScan;
    if (alignedScan && now - alignedScan.at > scanStaleMs) {
      alignedScan = undefined;
      if (!scanBadge.hidden) schedule();
    }
    if (!scanBadge.hidden) {
      const matched = alignedScan?.frame === liveGrid?.frame ? alignedScan : undefined;
      const stale = Number.isFinite(lastScanAt) && now - lastScanAt > scanStaleMs;
      const text = !liveGrid ? "Scan · waiting for map"
        : advertisedClouds && !advertisedClouds.has(mappingScanTopic) ? "Scan · no topic"
        : matched ? `Scan · ${count.format(matched.points.length)} ${matched.points.length === 1 ? "return" : "returns"}`
        : stale ? "Scan · stale" : pendingScans.length ? "Scan · waiting for TF" : "Scan · waiting for frames";
      scanBadge.dataset.status = matched ? "ready" : stale ? "stale" : "idle";
      if (scanBadge.textContent !== text) scanBadge.textContent = text;
    }
    const cloudHasDisplay = (compare || currentClouds.length > 0) && (!cloudRendererChecked || Boolean(cloudRenderer));
    empty.hidden = gridView ? liveGrid !== undefined : cloudHasDisplay;
    rawEmpty.hidden = !split || cloudHasDisplay;
    cloudCanvas.hidden = !cloudView || !currentClouds.length || !cloudRenderer;
    const cloudEmptyTitle = cloudRendererChecked && !cloudRenderer ? "WebGL unavailable"
      : lidarStarting ? "Starting LiDAR" : waitingForTransform ? `Waiting for ${cloudReferenceFrame()} TF` : "Waiting for point clouds";
    const cloudEmptyDetail = cloudRendererChecked && !cloudRenderer ? "Enable hardware acceleration to display dense returns."
      : waitingForTransform ? "Waiting for the transform at the scan timestamp."
      : "Clouds appear here when the selected stream is publishing.";
    emptyTitle.textContent = gridView ? liveMode === "map" ? "Waiting for mapping preview" : "Waiting for a navigation map"
      : cloudEmptyTitle;
    emptyDetail.textContent = gridView ? liveMode === "map"
      ? liveGridAvailable ? "Waiting for a LiDAR scan and its matching transform." : "Use Raw cloud to see live points while the preview is unavailable."
      : "Navigation loads its occupancy grid from the saved map."
      : cloudEmptyDetail;
    if (split) {
      rawEmptyTitle.textContent = cloudEmptyTitle;
      rawEmptyDetail.textContent = cloudEmptyDetail;
    }
    const cloudNote = compare ? comparisonFrame ? `Shared ${comparisonFrame} frame and scale.${
        !matched && currentClouds.length > 1 ? " Scans are from different times." : ""} Rotate or zoom any pane to adjust all three.`
        : "Independent coordinate frames. Rotate or zoom any pane to adjust all three."
      : split && (!shown || viewFrame) ? "Chassis frame · Drag to rotate or scroll to zoom."
      : combined ? "Latest returns in a shared level frame."
        : currentClouds.length === 2 ? "Clouds are shown independently until a shared, time-aligned level frame is available."
        : shown && !shown.levelFrame ? `${viewFrame ? "Chassis" : "Sensor"} coordinates. A valid level transform has not arrived.`
        : "Latest returns. Drag to rotate or scroll to zoom.";
    rawNote.textContent = split ? cloudNote : "";
    note.textContent = warning ?? (liveTool
      ? liveTool === "initial" ? "Drag on free space to place the initial pose and set its heading." : "Drag on free space to stage a goal and set its heading."
      : !gridView ? cloudNote
      : liveMode === "map" ? "Live preview since opening the panel. Goal tools are available in navigation."
      : livePoses.goal ? `Last staged goal · ${livePoses.goal.x.toFixed(2)}, ${livePoses.goal.y.toFixed(2)} m`
      : liveGrid?.frame === "map" ? "Place a goal or set the initial pose on the map."
      : "A map-frame occupancy grid is needed to place a pose.");
    note.dataset.state = warning ? "warning" : "";
  }

  function paintLiveCloud(context: CanvasRenderingContext2D, width: number, height: number, ratio: number): void {
    const compare = comparisonActive();
    const split = compare || (currentClouds.length === 2 && !shareLevelFrame(currentClouds));
    const tileCount = compare ? 3 : split ? 2 : 1;
    const span = width / tileCount;
    if (split) {
      context.fillStyle = "#34535a";
      for (let index = 1; index < tileCount; ++index) context.fillRect(index * span, 0, 1, height);
    }
    if (!currentClouds.length) return;
    if (!cloudRendererChecked) {
      cloudRenderer = mountCloudRenderer(cloudCanvas);
      cloudRendererChecked = true;
      if (!cloudRenderer) {
        renderLiveRadar();
        return;
      }
    }
    if (!cloudRenderer) return;
    cloudCanvas.hidden = false;
    const anchor = currentClouds[0]!;
    const chassisOrigin = anchor.alignedFrame &&
      transforms.lookup("base_link", anchor.alignedFrame, anchor.frame.stamp);
    const sharedOrigin = chassisOrigin ? chassisOrigin.translation : anchor.transform.translation;
    const view = projection(span, height, camera);
    const draws = currentClouds.map(({ frame, alignedFrame, transform: at }, order) => {
      const index = compare ? cloudSources.indexOf(frame.source) : order;
      const offset = split ? index * span : 0;
      const [originX, originY] = !split || comparisonFrame ? sharedOrigin : at.translation;
      if (split || order === 0) {
        context.save();
        context.beginPath();
        context.rect(offset, 0, span, height);
        context.clip();
        context.translate(offset, 0);
        drawCloudGround(context, view.point);
        if (split && !compare) {
          context.fillStyle = "#dceeed";
          context.font = "11px system-ui";
          context.fillText(`${sourceLabels[frame.source]} · ${alignedFrame ?? (frame.frame || "sensor coordinates")}`, 12, height - 14);
        }
        context.restore();
      }
      return { frame, at, config: { ...view, width, height,
        centerX: view.centerX + offset, origin: [originX, originY, 0] as const,
        colorMode: colorIndices[colorMode], clip: split ? [offset, span] as const : undefined } };
    });
    cloudRenderer.render(draws, width, height, ratio);
  }

  function renderText(): void {
    const displayCloud = demoMode && viewMode === "cloud";
    const displayGrid = demoMode && viewMode === "grid";
    const split = navigationSplit();
    const liveCloud = isLiveCloudView();
    updateNavigationLayout(split);
    sourceGroup.hidden = Boolean(options.demoOnly);
    press(live, !demoMode);
    press(demo, demoMode);
    sceneModes.hidden = split;
    voxelsButton.hidden = !demoMode;
    cloudControls.hidden = demoMode ? displayGrid : !liveCloud;
    accumulateButton.hidden = !displayCloud;
    cloudSource.hidden = demoMode;
    color.hidden = !displayCloud && !liveCloud;
    goalTools.hidden = !demoMode && liveMode === "map";
    const canvasLabel = !demoMode && liveMode === "map" && viewMode === "grid" ? "Live mapping preview"
      : split ? "2D navigation map. Drag to place a pose and set its heading."
      : "Map view. Drag to orbit in a 3D view. Set a pose by clicking and dragging on the occupancy grid.";
    if (canvas.getAttribute("aria-label") !== canvasLabel) canvas.setAttribute("aria-label", canvasLabel);
    overlayButton.hidden = !displayGrid && (demoMode || liveMode !== "nav" || viewMode !== "grid");
    initialPose.hidden = demoMode;
    clearGoal.hidden = demoMode ? !goal || !isDone() : !liveTool;
    clearGoal.textContent = demoMode ? "Clear" : "Cancel selection";
    transport.hidden = !demoMode;
    legend.hidden = !displayCloud && !liveCloud;
    cloudDisplay.hidden = !displayCloud && !liveCloud;
    sensorBadges.hidden = demoMode;
    radar.hidden = !demoMode;
    fit.hidden = camera.angle === defaultCamera.angle && camera.zoom === defaultCamera.zoom;
    press(cloudButton, viewMode === "cloud");
    press(gridButton, viewMode === "grid");
    press(voxelsButton, viewMode === "voxels");
    press(overlayButton, demoMode ? overlayScan : liveOverlayScan);
    press(accumulateButton, accumulate);
    press(pick, demoMode ? picking : liveTool === "goal");
    press(initialPose, liveTool === "initial");
    canvas.dataset.picking = String((displayGrid && picking) || Boolean(liveTool));
    canvas.dataset.orbit = String(viewMode !== "grid");
    canvas.dataset.dragging = String(!split && Boolean(orbit));
    rawCanvas.dataset.dragging = String(split && Boolean(orbit));
    if (demoMode) {
      empty.hidden = true;
      scanBadge.hidden = true;
      robotPoseBadge.hidden = true;
      comparisonPane.hidden = true;
      scene.hidden = !displayCloud;
      gridScene.hidden = displayCloud;
      cloudCanvas.hidden = true;
      const current = getReplay().frames[frameNumber]!;
      const points = displayCloud && accumulate ? current.accumulatedPoints : current.raw.length / pointStride;
      const voxelsSeen = viewMode === "voxels" ? replayStats()!.occupiedVoxels : 0;
      scene.textContent = accumulate ? "Accumulated returns" : "Current sweep";
      gridScene.textContent = displayGrid ? "2D occupancy" : "Occupied voxels";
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
      const canStage = Boolean(poseGrid());
      pick.disabled = !canStage || !options.onStageLiveGoal;
      initialPose.disabled = !canStage || !options.onSetInitialPose;
      pick.textContent = "Place goal";
      renderLiveRadar();
    }
    note.dataset.state = warning ? "warning" : "";
  }

  function paintNavigationRaw(ratio: number): void {
    if (!rawContext) return;
    const bounds = rawCanvas.getBoundingClientRect();
    const rawWidth = Math.round(bounds.width);
    const rawHeight = Math.round(bounds.height);
    if (!rawWidth || !rawHeight) return;
    const pixelsWide = Math.round(rawWidth * ratio);
    const pixelsHigh = Math.round(rawHeight * ratio);
    if (rawCanvas.width !== pixelsWide || rawCanvas.height !== pixelsHigh) {
      rawCanvas.width = pixelsWide;
      rawCanvas.height = pixelsHigh;
    }
    rawContext.setTransform(ratio, 0, 0, ratio, 0, 0);
    drawBackground(rawContext, rawWidth, rawHeight);
    paintLiveCloud(rawContext, rawWidth, rawHeight, ratio);
  }

  function paint(): void {
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    if (navigationSplit()) {
      renderLiveRadar();
      paintNavigationRaw(ratio);
    }
    if (!ctx) {
      return;
    }
    const bounds = canvas.getBoundingClientRect();
    width = Math.round(bounds.width);
    height = Math.round(bounds.height);
    if (!width || !height) {
      return;
    }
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
    if (!demoMode && viewMode === "cloud") {
      renderLiveRadar();
      paintLiveCloud(ctx, width, height, ratio);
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
    } else if (liveMode !== "map") {
      if (liveMode === "nav" && liveOverlayScan && alignedScan?.frame === grid.frame &&
          window.performance.now() - alignedScan.at <= scanStaleMs) {
        ctx.fillStyle = "#ff965f";
        for (const sample of alignedScan.points) {
          const p = view.toScreen(sample);
          ctx.fillRect(Math.round(p.x) - 1, Math.round(p.y) - 1, 3, 3);
        }
      }
      for (const [topic, path] of livePaths) {
        if (path.frame === grid.frame) {
          drawLine(ctx, path.points.map(view.toScreen), topic === "/plan" ? "#98f0c6" : "#f1dc9e", 2.3);
        }
      }
      for (const tool of ["goal", "initial"] as const) {
        const pose = tool === liveTool ? livePointer?.pose ?? liveDraft ?? livePoses[tool] : livePoses[tool];
        if (pose?.frameId === grid.frame) {
          drawPoseArrow(ctx, view.toScreen(pose), pose.yaw, tool === "goal" ? "#8cf0c6" : "#91cafa",
            tool === liveTool ? livePointer?.length ?? 32 : 32);
        }
      }
      if (liveMode === "nav" && grid.frame === "map" && robotPose &&
          window.performance.now() - robotPose.at <= robotPoseStaleMs) {
        drawMarker(ctx, view.toScreen(robotPose), robotPose.yaw, "#ffe4a7", 9);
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
    viewMode = next ? "cloud" : liveViewMode;
    orbit = undefined;
    liveTool = undefined;
    livePointer = undefined;
    liveDraft = undefined;
    updateLegend();
    options.onSourceChange?.(next);
    refresh();
  }

  function switchView(next: ViewMode, userInitiated = false): void {
    if (!demoMode && next === "voxels") return;
    const changed = viewMode !== next;
    viewMode = next;
    if (!demoMode && next !== "voxels") liveViewMode = next;
    picking = false;
    pointer = undefined;
    orbit = undefined;
    draft = undefined;
    warning = undefined;
    liveTool = undefined;
    livePointer = undefined;
    liveDraft = undefined;
    refresh();
    if (changed && !demoMode && userInitiated) options.onLiveViewChange?.();
  }

  function saveDisplayPreference<Key extends keyof MapDisplayPreferences>(key: Key, value: MapDisplayPreferences[Key]): void {
    if (options.demoOnly || displayPreferences[key] === value) return;
    displayPreferences[key] = value;
    options.onDisplayPreferencesChange?.({ ...displayPreferences });
  }

  function chooseLiveLayer(next: LiveViewMode): void {
    if (navigationSplit()) return;
    switchView(next, true);
    if (!demoMode) saveDisplayPreference("otherView", next);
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

  function updateLivePointer(event: PointerEvent): void {
    if (!livePointer || !transform) return;
    const p = pointerWorld(event);
    if (!p) return;
    const { pose } = livePointer;
    const dx = p.x - pose.x;
    const dy = p.y - pose.y;
    const length = Math.hypot(dx, dy) * transform.scale;
    if (!number(length)) return;
    livePointer.length = length;
    if (length >= 4) pose.yaw = Math.atan2(dy, dx);
  }

  function cancelLiveTool(): void {
    liveTool = undefined;
    livePointer = undefined;
    liveDraft = undefined;
  }

  function clearLiveGrid(): void {
    liveGrid = undefined;
    robotPose = undefined;
    lastRobotPoseStamp = -Infinity;
    mappingPreview.reset();
    clearNavigationScan();
    livePaths.clear();
    raster = undefined;
    mapRasterSource = undefined;
    transform = undefined;
    delete livePoses.goal;
    delete livePoses.initial;
    cancelLiveTool();
    if (!demoMode) warning = undefined;
  }

  function poseGrid(): Grid | undefined {
    return livePoseEnabled && liveMode === "nav" && liveGrid?.frame === "map" ? liveGrid : undefined;
  }

  function clearNavigationScan(): void {
    pendingScans.length = 0;
    alignedScan = undefined;
    lastScanAt = -Infinity;
  }

  function updateRobotPose(): void {
    if (!robotPoseReady || liveGrid?.frame !== "map") return;
    const latest = transforms.latestToAncestor("base_link", "map");
    if (!latest || latest.stamp <= lastRobotPoseStamp) return;
    const [x, y] = latest.transform.translation;
    const [forwardX, forwardY] = rotate(latest.transform.rotation, [1, 0, 0]);
    if (Math.hypot(forwardX, forwardY) < 1e-6) return;
    lastRobotPoseStamp = latest.stamp;
    robotPose = { x, y, yaw: Math.atan2(forwardY, forwardX), at: window.performance.now() };
    if (!demoMode && viewMode === "grid") schedule();
  }

  function alignNavigationScan(): void {
    const frame = liveGrid?.frame;
    if (!frame || !pendingScans.length) return;
    const now = window.performance.now();
    for (let i = pendingScans.length - 1; i >= 0; i--) {
      const { scan, at } = pendingScans[i]!;
      if (now - at > scanStaleMs || scan.stamp <= (alignedScan?.stamp ?? -Infinity)) {
        pendingScans.splice(i, 1);
        continue;
      }
      const pose = transforms.lookup(scan.frame, frame, scan.stamp);
      if (!pose) continue;
      pendingScans.splice(i, 1);
      alignedScan = { frame, stamp: scan.stamp, at, points: scanPoints(scan, pose) };
      if (viewMode === "grid" && liveOverlayScan) {
        renderLiveRadar();
        schedule();
      }
      return;
    }
  }

  function updateMappingPreview(): void {
    const grid = mappingPreview.read();
    if (grid !== liveGrid) {
      liveGrid = grid;
      if (!demoMode && viewMode === "grid") refresh();
    }
  }

  function beginLiveTool(tool: LivePoseTool): void {
    if (demoMode || !poseGrid()) return;
    warning = undefined;
    if (liveTool === tool) {
      cancelLiveTool();
    } else {
      if (viewMode !== "grid") switchView("grid", true);
      liveTool = tool;
      livePointer = undefined;
      liveDraft = undefined;
      canvas.focus();
    }
    refresh();
  }

  function selectLivePose(next: LiveMapPose): void {
    const tool = liveTool;
    const grid = poseGrid();
    if (!tool || !grid || next.frameId !== "map" || next.frameId !== grid.frame) return;
    const dx = next.x - grid.origin.x;
    const dy = next.y - grid.origin.y;
    const cos = Math.cos(grid.origin.yaw);
    const sin = Math.sin(grid.origin.yaw);
    const col = Math.floor((dx * cos + dy * sin) / grid.resolution);
    const row = Math.floor((-dx * sin + dy * cos) / grid.resolution);
    if (col < 0 || col >= grid.width || row < 0 || row >= grid.height || grid.cells[row * grid.width + col] !== 0) {
      warning = "Choose a pose in observed free space.";
      refresh();
      return;
    }
    const receive = tool === "goal" ? options.onStageLiveGoal : options.onSetInitialPose;
    if (!receive || receive(next) === false) {
      warning = tool === "goal" ? "Goal unavailable. Check navigation readiness." : "Initial pose unavailable. Check localization readiness.";
      refresh();
      return;
    }
    livePoses[tool] = next;
    warning = undefined;
    cancelLiveTool();
    refresh();
  }

  live.addEventListener("click", () => switchInput(false));
  demo.addEventListener("click", () => switchInput(true));
  cloudButton.addEventListener("click", () => chooseLiveLayer("cloud"));
  gridButton.addEventListener("click", () => chooseLiveLayer("grid"));
  voxelsButton.addEventListener("click", () => switchView("voxels", true));
  cloudSource.addEventListener("change", () => {
    cloudLayerInitialized = true;
    const layer = cloudSource.value as LiveCloudLayer;
    selectCloudLayer(layer);
    if (!demoMode) saveDisplayPreference("cloudLayer", layer);
    refresh();
  });
  accumulateButton.addEventListener("click", () => {
    accumulate = !accumulate;
    refresh();
  });
  overlayButton.addEventListener("click", () => {
    if (demoMode) overlayScan = !overlayScan;
    else if (liveMode === "nav") {
      liveOverlayScan = !liveOverlayScan;
      saveDisplayPreference("scanOverlay", liveOverlayScan);
    }
    refresh();
  });
  color.addEventListener("change", () => {
    colorMode = color.value as ColorMode;
    saveDisplayPreference("colorMode", colorMode);
    updateLegend();
    schedule();
  });
  fit.addEventListener("click", resetCamera);
  pick.addEventListener("click", () => {
    if (!demoMode) {
      beginLiveTool("goal");
      return;
    }
    if (!isDone()) return;
    if (viewMode !== "grid") switchView("grid");
    picking = !picking;
    draft = picking ? goal : undefined;
    pointer = undefined;
    warning = undefined;
    if (picking) canvas.focus();
    refresh();
  });
  initialPose.addEventListener("click", () => beginLiveTool("initial"));
  clearGoal.addEventListener("click", () => {
    if (demoMode) resetGoal();
    else {
      cancelLiveTool();
      warning = undefined;
    }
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

  function startOrbit(event: PointerEvent, target: HTMLCanvasElement): void {
    if (event.button !== 0 || pointer || orbit || livePointer) return;
    orbit = { id: event.pointerId, startX: event.clientX, angle: camera.angle };
    target.setPointerCapture(event.pointerId);
    refresh();
  }

  function moveOrbit(event: PointerEvent): boolean {
    if (orbit?.id !== event.pointerId) return false;
    camera.angle = orbit.angle + (event.clientX - orbit.startX) * 0.009;
    schedule();
    return true;
  }

  function endOrbit(event: PointerEvent): boolean {
    if (orbit?.id !== event.pointerId) return false;
    orbit = undefined;
    refresh();
    return true;
  }

  function zoomCloud(event: WheelEvent): void {
    event.preventDefault();
    camera.zoom = clamp(camera.zoom * Math.exp(-event.deltaY * 0.0015), 0.58, 2.8);
    refresh();
  }

  function cloudKeys(event: KeyboardEvent): void {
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
  }

  rawCanvas.addEventListener("pointerdown", (event) => startOrbit(event, rawCanvas));
  rawCanvas.addEventListener("pointermove", moveOrbit);
  rawCanvas.addEventListener("pointerup", endOrbit);
  rawCanvas.addEventListener("pointercancel", endOrbit);
  rawCanvas.addEventListener("lostpointercapture", endOrbit);
  rawCanvas.addEventListener("wheel", zoomCloud, { passive: false });
  rawCanvas.addEventListener("keydown", cloudKeys);

  canvas.addEventListener("pointerdown", (event) => {
    if (event.button !== 0 || pointer || orbit || livePointer) return;
    if (viewMode !== "grid") {
      startOrbit(event, canvas);
      return;
    }
    if (!demoMode) {
      const p = liveTool && poseGrid() ? pointerWorld(event) : undefined;
      if (!p) return;
      liveDraft = undefined;
      livePointer = { id: event.pointerId, pose: { ...p, yaw: 0, frameId: "map" }, length: 0 };
      canvas.setPointerCapture(event.pointerId);
      schedule();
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
    if (moveOrbit(event)) return;
    if (livePointer?.id === event.pointerId) {
      updateLivePointer(event);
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
    if (endOrbit(event)) return;
    if (livePointer?.id === event.pointerId) {
      updateLivePointer(event);
      const next = livePointer.pose;
      livePointer = undefined;
      selectLivePose(next);
    } else if (pointer?.id === event.pointerId) {
      const next = pointer.goal;
      pointer = undefined;
      selectGoal(next);
    }
  });
  const cancelPointer = (event: PointerEvent) => {
    if (endOrbit(event)) return;
    if (livePointer?.id === event.pointerId) {
      livePointer = undefined;
      schedule();
    } else if (pointer?.id === event.pointerId) {
      pointer = undefined;
      schedule();
    }
  };
  canvas.addEventListener("pointercancel", cancelPointer);
  canvas.addEventListener("lostpointercapture", cancelPointer);
  canvas.addEventListener("wheel", (event) => {
    if (viewMode !== "grid") zoomCloud(event);
  }, { passive: false });
  canvas.addEventListener("keydown", (event) => {
    if (viewMode !== "grid") {
      cloudKeys(event);
      return;
    }
    if (!demoMode) {
      const grid = poseGrid();
      if (!liveTool || !grid) return;
      if (event.key === "Escape") {
        event.preventDefault();
        cancelLiveTool();
        refresh();
        return;
      }
      const directions: Record<string, Point> = { ArrowLeft: { x: -1, y: 0 }, ArrowRight: { x: 1, y: 0 },
        ArrowUp: { x: 0, y: 1 }, ArrowDown: { x: 0, y: -1 } };
      const move = directions[event.key];
      if (!move && event.key !== "Enter") return;
      event.preventDefault();
      const col = grid.width * grid.resolution / 2;
      const row = grid.height * grid.resolution / 2;
      const cos = Math.cos(grid.origin.yaw);
      const sin = Math.sin(grid.origin.yaw);
      const pose = liveDraft ?? livePoses[liveTool] ?? { x: grid.origin.x + col * cos - row * sin,
        y: grid.origin.y + col * sin + row * cos, yaw: 0, frameId: "map" };
      if (move) {
        liveDraft = event.shiftKey ? { ...pose, yaw: Math.atan2(move.y, move.x) }
          : { ...pose, x: pose.x + move.x * grid.resolution * 2, y: pose.y + move.y * grid.resolution * 2 };
        schedule();
      } else selectLivePose(pose);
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
  observer?.observe(rawCanvas);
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
  cloudSource.value = cloudLayer;
  color.value = colorMode;
  updateLegend();
  refresh();
  return {
    ingest(topic, message) {
      if (topic === navigationGridTopic && liveMode !== "map" && liveGridAvailable) {
        const grid = readGrid(message);
        if (grid) {
          if (liveGrid && (liveGrid.frame !== grid.frame || liveGrid.width !== grid.width ||
            liveGrid.height !== grid.height || liveGrid.resolution !== grid.resolution ||
            liveGrid.origin.x !== grid.origin.x || liveGrid.origin.y !== grid.origin.y ||
            liveGrid.origin.yaw !== grid.origin.yaw)) {
            cancelLiveTool();
            delete livePoses.goal;
            delete livePoses.initial;
          }
          liveGrid = grid;
          if (liveMode === "nav") alignNavigationScan();
          if (!demoMode) {
            refresh();
          }
        }
      } else if (liveMode !== "map" && (topic === "/plan" || topic === "/local_plan")) {
        const path = readPath(message);
        if (path) {
          livePaths.set(topic, path);
        } else {
          livePaths.delete(topic);
        }
        if (!demoMode) {
          schedule();
        }
      } else if (topic === "/tf" || topic === "/tf_static") {
        transforms.ingest(message, topic === "/tf_static");
        if (liveMode === "map" && liveGridAvailable) {
          mappingPreview.retry(transforms);
          updateMappingPreview();
        }
        if (liveMode === "nav") {
          alignNavigationScan();
          updateRobotPose();
        }
        if (isLiveCloudView() && currentClouds.length) schedule();
      } else if (topic === mappingScanTopic) {
        if (liveMode === "map" && liveGridAvailable) {
          mappingPreview.ingest(message, transforms);
          updateMappingPreview();
        } else if (liveMode === "nav") {
          const scan = readLaserScan(message);
          if (!scan) return;
          lastScanAt = window.performance.now();
          pendingScans.push({ scan, at: lastScanAt });
          if (pendingScans.length > maxPendingScans) pendingScans.shift();
          alignNavigationScan();
        }
      } else if (cloudTopics.some((candidate) => candidate === topic)) {
        const frame = readCloud(topic, message, window.performance.now());
        const history = clouds.get(topic) ?? [];
        const previous = history.at(-1);
        if (frame && !(previous?.stamp !== undefined && frame.stamp !== undefined && frame.stamp < previous.stamp)) {
          if (previous?.stamp !== undefined && previous.stamp === frame.stamp) history.pop();
          history.push(frame);
          if (history.length > cloudHistorySize) history.shift();
          clouds.set(topic, history);
          if (isLiveCloudView()) schedule();
        }
      }
    },
    resetLive() {
      clouds.clear();
      transforms.clear();
      currentClouds = [];
      comparisonFrame = undefined;
      lastCloudPresence = "";
      clearLiveGrid();
      if (!demoMode) refresh();
    },
    setAvailableCloudTopics(topics) {
      advertisedClouds = new Set(topics);
      if (!advertisedClouds.has(mappingScanTopic)) clearNavigationScan();
      if (!cloudLayerInitialized) {
        const hasIndividual = [...sourceTopics.primary, ...sourceTopics.secondary].some((topic) =>
          advertisedClouds?.has(topic));
        const hasFused = advertisedClouds.has(fusedTopic);
        // Pick an initial view once. Discovery and reconnects only update stream availability.
        if (hasIndividual || hasFused) {
          cloudLayerInitialized = true;
          if (!hasIndividual) selectCloudLayer("fused");
        }
      }
      if (!demoMode) refresh();
    },
    setLiveGridSource(mode, available, newSession) {
      const modeChanged = mode !== liveMode;
      if (!modeChanged && available === liveGridAvailable && !newSession) return;
      if (modeChanged || newSession) {
        clouds.clear();
        currentClouds = [];
        transforms.clearDynamic();
        mappingCloudFrame = false;
      }
      if (modeChanged || !available || newSession) {
        // A grid delivered during the idle-to-navigation handoff may not be replayed.
        const earlyGrid = available && liveMode === "idle" && mode !== "map" ? liveGrid : undefined;
        clearLiveGrid();
        liveGrid = earlyGrid;
      }
      if (mode === "nav" && (modeChanged || newSession)) {
        if (modeChanged) nonNavigationView = liveViewMode;
        liveViewMode = "grid";
        liveOverlayScan = displayPreferences.scanOverlay ?? true;
      } else if (modeChanged && liveMode === "nav") {
        liveViewMode = nonNavigationView;
      }
      if (!demoMode) viewMode = liveViewMode;
      liveMode = mode;
      liveGridAvailable = available;
      if (mode === "map" && available) mappingCloudFrame = true;
      if (!demoMode) refresh();
    },
    setLiDARStarting(starting) {
      if (lidarStarting !== starting) {
        lidarStarting = starting;
        if (!demoMode && active) renderLiveRadar();
      }
    },
    setRobotPoseReady(ready) {
      if (robotPoseReady === ready) return;
      robotPoseReady = ready;
      if (!ready && robotPose) {
        robotPose = undefined;
        if (!demoMode && viewMode === "grid") schedule();
      }
    },
    setLivePoseEnabled(enabled) {
      if (livePoseEnabled === enabled) return;
      livePoseEnabled = enabled;
      if (!enabled) cancelLiveTool();
      if (!demoMode) refresh();
    },
    clearLiveGoal() {
      const hadGoal = livePoses.goal !== undefined || liveTool === "goal";
      delete livePoses.goal;
      if (liveTool === "goal") cancelLiveTool();
      if (hadGoal && !demoMode) refresh();
    },
    setActive(next) {
      active = next;
      running = running && next;
      pointer = undefined;
      orbit = undefined;
      cancelLiveTool();
      if (next) {
        refresh();
      } else {
        comparisonPane.hidden = true;
      }
    },
    destroy() {
      active = false;
      observer?.disconnect();
      window.clearInterval(animation);
      if (paintId !== undefined) {
        window.cancelAnimationFrame(paintId);
      }
      cloudRenderer?.destroy();
      mount.replaceChildren();
    },
    isDemo: () => demoMode,
    isLiveCloudView,
    previewGoal,
    replayStats,
  };
}
