type Vector = readonly [number, number, number];
type Quaternion = readonly [number, number, number, number];

export type Transform = { translation: Vector; rotation: Quaternion };
export type CloudSource = "primary" | "secondary" | "fused";
export type CloudFrame = {
  topic: string;
  source: CloudSource;
  frame: string;
  headerFrame: string;
  stamp: number | undefined;
  at: number;
  kind: "raw" | "slice" | "fused";
  count: number;
  decode: () => Float32Array;
};

export const primaryRawTopic = "/livox/lidar_192_168_1_182";
export const secondaryRawTopic = "/livox/lidar_192_168_1_3";
export const fusedTopic = "/lidar/points_fused";
export const cloudTopics = [primaryRawTopic, secondaryRawTopic, "/lidar/points_primary",
  "/lidar/points_secondary", fusedTopic] as const;
export const transformTopics = ["/tf", "/tf_static"] as const;

export const identity: Transform = { translation: [0, 0, 0], rotation: [0, 0, 0, 1] };
const maxPoints = 1_500_000;
const maxBytes = 48 * 1024 * 1024;
const maxTransforms = 384;
const maxHistory = 180;

function record(value: unknown): Record<string, unknown> | undefined {
  return value !== null && typeof value === "object" ? value as Record<string, unknown> : undefined;
}

function finite(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

function integer(value: unknown): value is number {
  return finite(value) && Number.isSafeInteger(value) && value >= 0;
}

function frameName(value: unknown): string {
  return typeof value === "string" ? value.replace(/^\/+/, "") : "";
}

function stamp(value: unknown): number | undefined {
  const time = record(value);
  const sec = time?.sec ?? time?.secs;
  const nsec = time?.nanosec ?? time?.nsec ?? time?.nsecs;
  if (!integer(sec) || !integer(nsec) || nsec >= 1e9 || (sec === 0 && nsec === 0)) return undefined;
  return sec + nsec / 1e9;
}

function vector(value: unknown): Vector | undefined {
  const p = record(value);
  return p && finite(p.x) && finite(p.y) && finite(p.z) ? [p.x, p.y, p.z] : undefined;
}

function normalized(values: Quaternion): Quaternion | undefined {
  const magnitude = Math.hypot(...values);
  if (!Number.isFinite(magnitude) || magnitude < 1e-8) return undefined;
  return [values[0] / magnitude, values[1] / magnitude, values[2] / magnitude, values[3] / magnitude];
}

function quaternion(value: unknown): Quaternion | undefined {
  const q = record(value);
  return q && finite(q.x) && finite(q.y) && finite(q.z) && finite(q.w)
    ? normalized([q.x, q.y, q.z, q.w]) : undefined;
}

export function rotate([qx, qy, qz, qw]: Quaternion, [x, y, z]: Vector): Vector {
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  return [x + qw * tx + qy * tz - qz * ty, y + qw * ty + qz * tx - qx * tz,
    z + qw * tz + qx * ty - qy * tx];
}

function compose(a: Transform, b: Transform): Transform {
  const [ax, ay, az, aw] = a.rotation;
  const [bx, by, bz, bw] = b.rotation;
  const [x, y, z] = rotate(a.rotation, b.translation);
  return {
    translation: [a.translation[0] + x, a.translation[1] + y, a.translation[2] + z],
    rotation: normalized([
      aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
      aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz,
    ])!,
  };
}

function inverse(value: Transform): Transform {
  const [x, y, z, w] = value.rotation;
  const q: Quaternion = [-x, -y, -z, w];
  const [tx, ty, tz] = value.translation;
  return { rotation: q, translation: rotate(q, [-tx, -ty, -tz]) };
}

type Edge = { parent: string; value: Transform };
type Sample = Edge & { at: number };

function interpolate(before: Sample, after: Sample, at: number): Edge | undefined {
  const duration = after.at - before.at;
  if (duration <= 0 || duration > 0.5 || before.parent !== after.parent) return undefined;
  const fraction = (at - before.at) / duration;
  const [ax, ay, az, aw] = before.value.rotation;
  const [bx, by, bz, bw] = after.value.rotation;
  const sign = ax * bx + ay * by + az * bz + aw * bw < 0 ? -1 : 1;
  const [x, y, z] = before.value.translation;
  const [tx, ty, tz] = after.value.translation;
  const blend = (a: number, b: number) => a + (b - a) * fraction;
  const rotation = normalized([blend(ax, sign * bx), blend(ay, sign * by),
    blend(az, sign * bz), blend(aw, sign * bw)]);
  return rotation ? {
    parent: before.parent,
    value: { translation: [blend(x, tx), blend(y, ty), blend(z, tz)], rotation },
  } : undefined;
}

function lowerBound(history: readonly Sample[], at: number): number {
  let left = 0;
  let right = history.length;
  while (left < right) {
    const middle = Math.floor((left + right) / 2);
    if (history[middle]!.at < at) left = middle + 1;
    else right = middle;
  }
  return left;
}

export class LiveTransforms {
  private readonly continuous = new Map<string, Sample[]>();
  private readonly fixed = new Map<string, Edge>();

  clear(): void {
    this.clearDynamic();
    this.fixed.clear();
  }

  clearDynamic(): void {
    this.continuous.clear();
  }

  ingest(message: unknown, staticMessage: boolean): void {
    const transforms = record(message)?.transforms;
    if (!Array.isArray(transforms)) return;
    for (const raw of transforms.slice(0, maxTransforms)) {
      const entry = record(raw);
      const header = record(entry?.header);
      const parent = frameName(header?.frame_id);
      const child = frameName(entry?.child_frame_id);
      const transform = record(entry?.transform);
      const translation = vector(transform?.translation);
      const rotation = quaternion(transform?.rotation);
      if (!parent || !child || parent === child || !translation || !rotation) continue;
      const edge: Edge = { parent, value: { translation, rotation } };
      if (staticMessage) {
        if (this.fixed.has(child) || this.fixed.size < maxTransforms) this.fixed.set(child, edge);
        continue;
      }
      const at = stamp(header?.stamp);
      if (at === undefined) continue;
      let history = this.continuous.get(child);
      if (!history) {
        if (this.continuous.size >= maxTransforms) continue;
        history = [];
        this.continuous.set(child, history);
      }
      const index = lowerBound(history, at);
      history.splice(index, history[index]?.at === at ? 1 : 0, { ...edge, at });
      if (history.length > maxHistory) history.splice(0, history.length - maxHistory);
    }
  }

  private edge(child: string, at: number | undefined): Edge | undefined {
    const history = this.continuous.get(child);
    if (!history) return this.fixed.get(child);
    if (at === undefined) return undefined;
    const index = lowerBound(history, at);
    const previous = history[index - 1];
    const next = history[index];
    if (next && next.at === at) return next;
    return previous && next ? interpolate(previous, next, at) : undefined;
  }

  lookup(source: string, target: string, at: number | undefined): Transform | undefined {
    if (!source || !target) return undefined;
    const ancestors = new Map<string, Transform>();
    let parent = source;
    let combined = identity;
    while (!ancestors.has(parent)) {
      ancestors.set(parent, combined);
      const edge = this.edge(parent, at);
      if (!edge) break;
      combined = compose(edge.value, combined);
      parent = edge.parent;
    }
    const visited = new Set<string>();
    parent = target;
    combined = identity;
    while (!visited.has(parent)) {
      const common = ancestors.get(parent);
      if (common) return compose(inverse(combined), common);
      visited.add(parent);
      const edge = this.edge(parent, at);
      if (!edge) break;
      combined = compose(edge.value, combined);
      parent = edge.parent;
    }
    return undefined;
  }

  latestToAncestor(source: string, ancestor: string): { stamp: number; transform: Transform } | undefined {
    const visited = new Set<string>();
    let frame = source;
    let at = Infinity;
    // Every dynamic edge must support the same timestamp.
    while (frame !== ancestor && !visited.has(frame)) {
      visited.add(frame);
      const latest = this.continuous.get(frame)?.at(-1);
      const edge = latest ?? this.fixed.get(frame);
      if (!edge) return undefined;
      if (latest) at = Math.min(at, latest.at);
      frame = edge.parent;
    }
    if (frame !== ancestor || !Number.isFinite(at)) return undefined;
    const transform = this.lookup(source, ancestor, at);
    return transform ? { stamp: at, transform } : undefined;
  }
}

function bytes(value: unknown): Uint8Array | undefined {
  if (value instanceof Uint8Array) return value.byteLength <= maxBytes ? value : undefined;
  if (ArrayBuffer.isView(value)) {
    return value.byteLength <= maxBytes ? new Uint8Array(value.buffer, value.byteOffset, value.byteLength) : undefined;
  }
  if (Array.isArray(value) && value.length <= maxBytes) return Uint8Array.from(value);
  return undefined;
}

type Field = { offset: number; size: number; read: (view: DataView, offset: number, little: boolean) => number };
const fields: Record<number, Omit<Field, "offset">> = {
  1: { size: 1, read: (view, offset) => view.getInt8(offset) },
  2: { size: 1, read: (view, offset) => view.getUint8(offset) },
  3: { size: 2, read: (view, offset, little) => view.getInt16(offset, little) },
  4: { size: 2, read: (view, offset, little) => view.getUint16(offset, little) },
  5: { size: 4, read: (view, offset, little) => view.getInt32(offset, little) },
  6: { size: 4, read: (view, offset, little) => view.getUint32(offset, little) },
  7: { size: 4, read: (view, offset, little) => view.getFloat32(offset, little) },
  8: { size: 8, read: (view, offset, little) => view.getFloat64(offset, little) },
};

function cloudField(value: unknown, pointStep: number): Field | undefined {
  const field = record(value);
  if (!field || !integer(field.offset) || !integer(field.datatype)) return undefined;
  const type = fields[field.datatype];
  return type && field.offset + type.size <= pointStep ? { ...type, offset: field.offset } : undefined;
}

function validPoint(x: number, y: number, z: number): boolean {
  return Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z) &&
    Math.max(Math.abs(x), Math.abs(y), Math.abs(z)) < 1e7;
}

function preparePointCloud(message: Record<string, unknown>): Pick<CloudFrame, "count" | "decode"> | undefined {
  const { width, height, point_step: pointStep, row_step: rowStep, fields: schema } = message;
  const data = bytes(message.data);
  if (!integer(width) || !integer(height) || !integer(pointStep) || !integer(rowStep) ||
      pointStep <= 0 || width * height > maxPoints || rowStep < width * pointStep ||
      rowStep * height > maxBytes || !Array.isArray(schema) || !data || data.byteLength !== rowStep * height) return undefined;
  const [x, y, z, intensity] = ["x", "y", "z", "intensity"].map((name) => cloudField(
    schema.find((item) => record(item)?.name === name), pointStep));
  if (!x || !y || !z) return undefined;
  const little = message.is_bigendian !== true;
  const view = new DataView(data.buffer, data.byteOffset, data.byteLength);
  return {
    count: width * height,
    decode() {
      const decoded = new Float32Array(width * height * 4);
      let index = 0;
      for (let row = 0; row < height; row++) {
        let offset = row * rowStep;
        for (let col = 0; col < width; col++, offset += pointStep) {
          const px = x.read(view, offset + x.offset, little);
          const py = y.read(view, offset + y.offset, little);
          const pz = z.read(view, offset + z.offset, little);
          if (!validPoint(px, py, pz)) continue;
          const strength = intensity?.read(view, offset + intensity.offset, little);
          decoded[index++] = px;
          decoded[index++] = py;
          decoded[index++] = pz;
          decoded[index++] = finite(strength) ? strength : -1;
        }
      }
      return decoded.subarray(0, index);
    },
  };
}

function prepareLivox(message: Record<string, unknown>): Pick<CloudFrame, "count" | "decode"> | undefined {
  const points = message.points;
  if (!Array.isArray(points) || points.length > maxPoints || message.point_num !== points.length) return undefined;
  return {
    count: points.length,
    decode() {
      const decoded = new Float32Array(points.length * 4);
      let index = 0;
      for (const raw of points) {
        const p = record(raw);
        const x = p?.x;
        const y = p?.y;
        const z = p?.z;
        if (!finite(x) || !finite(y) || !finite(z) || !validPoint(x, y, z)) continue;
        decoded[index++] = x;
        decoded[index++] = y;
        decoded[index++] = z;
        decoded[index++] = finite(p?.reflectivity) ? p.reflectivity : -1;
      }
      return decoded.subarray(0, index);
    },
  };
}

export function readCloud(topic: string, value: unknown, at: number): CloudFrame | undefined {
  const message = record(value);
  if (!message || !cloudTopics.some((name) => name === topic)) return undefined;
  const header = record(message.header);
  const headerFrame = frameName(header?.frame_id);
  const raw = topic === primaryRawTopic || topic === secondaryRawTopic;
  const source = topic === fusedTopic ? "fused" :
    topic === secondaryRawTopic || topic === "/lidar/points_secondary" ? "secondary" : "primary";
  const prepared = raw ? prepareLivox(message) ?? preparePointCloud(message) : preparePointCloud(message);
  if (!prepared) return undefined;
  // The ROS driver uses one header frame for its per-IP topics. The calibrated
  // second frame is named by the launch configuration, not inferred from points.
  const frame = topic === secondaryRawTopic && headerFrame === "livox_frame"
    ? "livox_secondary_frame" : headerFrame;
  return { topic, source, frame, headerFrame, stamp: stamp(header?.stamp), at,
    kind: raw ? "raw" : source === "fused" ? "fused" : "slice", ...prepared };
}

export type CloudProjection = {
  width: number;
  height: number;
  scale: number;
  sin: number;
  cos: number;
  centerX: number;
  centerY: number;
  origin: Vector;
  colorMode: number;
  clip?: readonly [x: number, width: number];
};

type Draw = { frame: CloudFrame; at: Transform; config: CloudProjection };

function shader(gl: WebGLRenderingContext, type: number, text: string): WebGLShader | undefined {
  const result = gl.createShader(type);
  if (!result) return undefined;
  gl.shaderSource(result, text);
  gl.compileShader(result);
  if (gl.getShaderParameter(result, gl.COMPILE_STATUS)) return result;
  gl.deleteShader(result);
  return undefined;
}

export function mountCloudRenderer(canvas: HTMLCanvasElement) {
  const gl = canvas.getContext("webgl", { alpha: true, antialias: false, premultipliedAlpha: false });
  if (!gl) return undefined;
  const program = gl.createProgram();
  const vertex = shader(gl, gl.VERTEX_SHADER, `
    attribute vec4 point;
    uniform vec4 rotation;
    uniform vec3 translation;
    uniform vec3 origin;
    uniform vec4 projection;
    uniform vec2 viewport;
    uniform float scale;
    uniform float size;
    uniform int field;
    varying vec3 color;
    void main() {
      vec3 offset = 2.0 * cross(rotation.xyz, point.xyz);
      vec3 world = point.xyz + rotation.w * offset + cross(rotation.xyz, offset) + translation - origin;
      vec2 screen = vec2(projection.z + dot(world.xy, vec2(projection.x, -projection.y)),
        projection.w + dot(world.xy, vec2(projection.y, projection.x)) * 0.46 - world.z * scale);
      gl_Position = vec4(2.0 * screen.x / viewport.x - 1.0, 1.0 - 2.0 * screen.y / viewport.y, 0.0, 1.0);
      gl_PointSize = size;
      float value = field == 2 ? clamp(length(point.xyz) / 24.0, 0.0, 1.0) :
        field == 1 && point.w >= 0.0 ? clamp(point.w / 255.0, 0.0, 1.0) :
        clamp((world.z + 1.0) / 4.0, 0.0, 1.0);
      vec3 low = vec3(0.35, 0.60, 0.85);
      vec3 middle = vec3(0.25, 0.84, 0.70);
      vec3 high = vec3(1.0, 0.83, 0.53);
      color = value < 0.5 ? mix(low, middle, value * 2.0) : mix(middle, high, value * 2.0 - 1.0);
    }
  `);
  const fragment = shader(gl, gl.FRAGMENT_SHADER, `
    precision mediump float;
    varying vec3 color;
    void main() {
      gl_FragColor = vec4(color, 0.83);
    }
  `);
  if (!program || !vertex || !fragment) {
    gl.deleteProgram(program);
    if (vertex) gl.deleteShader(vertex);
    if (fragment) gl.deleteShader(fragment);
    return undefined;
  }
  gl.attachShader(program, vertex);
  gl.attachShader(program, fragment);
  gl.linkProgram(program);
  gl.deleteShader(vertex);
  gl.deleteShader(fragment);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
    gl.deleteProgram(program);
    return undefined;
  }
  const point = gl.getAttribLocation(program, "point");
  const rotation = gl.getUniformLocation(program, "rotation");
  const translation = gl.getUniformLocation(program, "translation");
  const origin = gl.getUniformLocation(program, "origin");
  const projection = gl.getUniformLocation(program, "projection");
  const viewport = gl.getUniformLocation(program, "viewport");
  const scale = gl.getUniformLocation(program, "scale");
  const size = gl.getUniformLocation(program, "size");
  const field = gl.getUniformLocation(program, "field");
  const buffers = new Map<CloudSource, { buffer: WebGLBuffer; frame?: CloudFrame; count: number }>();

  return {
    render(draws: readonly Draw[], width: number, height: number, ratio: number) {
      const pixelWidth = Math.round(width * ratio);
      const pixelHeight = Math.round(height * ratio);
      if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
        canvas.width = pixelWidth;
        canvas.height = pixelHeight;
      }
      gl.viewport(0, 0, pixelWidth, pixelHeight);
      gl.disable(gl.SCISSOR_TEST);
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT);
      gl.useProgram(program);
      gl.uniform2f(viewport, width, height);
      gl.uniform1f(size, Math.max(1, 1.2 * ratio));
      for (const { frame, at, config } of draws) {
        let active = buffers.get(frame.source);
        if (!active) {
          const buffer = gl.createBuffer();
          if (!buffer) continue;
          active = { buffer, count: 0 };
          buffers.set(frame.source, active);
        }
        gl.bindBuffer(gl.ARRAY_BUFFER, active.buffer);
        if (active.frame !== frame) {
          const points = frame.decode();
          gl.bufferData(gl.ARRAY_BUFFER, points, gl.DYNAMIC_DRAW);
          active.frame = frame;
          active.count = points.length / 4;
        }
        if (config.clip) {
          const [left, span] = config.clip;
          gl.enable(gl.SCISSOR_TEST);
          gl.scissor(Math.round(left * ratio), 0, Math.round(span * ratio), pixelHeight);
        } else {
          gl.disable(gl.SCISSOR_TEST);
        }
        gl.enableVertexAttribArray(point);
        gl.vertexAttribPointer(point, 4, gl.FLOAT, false, 0, 0);
        gl.uniform4f(rotation, ...at.rotation);
        gl.uniform3f(translation, ...at.translation);
        gl.uniform3f(origin, ...config.origin);
        gl.uniform4f(projection, config.cos, config.sin, config.centerX, config.centerY);
        gl.uniform1f(scale, config.scale);
        gl.uniform1i(field, config.colorMode);
        gl.drawArrays(gl.POINTS, 0, active.count);
      }
    },
    destroy() {
      for (const { buffer } of buffers.values()) gl.deleteBuffer(buffer);
      gl.deleteProgram(program);
    },
  };
}
