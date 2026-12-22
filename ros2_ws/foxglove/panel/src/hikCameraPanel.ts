import type { PanelExtensionContext } from "@foxglove/extension";
import { ros2humble } from "@foxglove/rosmsg-msgs-common";

import { themeTokens } from "./theme";

const cameraTopics = {
  image: "/hik_camera/image_raw/compressed",
  status: "/hik_camera/status",
  operatorStatus: "/sentry/operator/status",
  command: "/sentry/operator/command",
};

const stringSchema = "std_msgs/msg/String";
const commandDatatypes = new Map(
  (["std_msgs/String"] as const).flatMap((name) => {
    const def = ros2humble[name];
    return [
      [name, def],
      [name.replace("/", "/msg/"), def],
    ] as const;
  }),
);

const cameraIcon = `<svg viewBox="0 0 24 24" width="15" height="15" fill="none" stroke="currentColor"
  stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round">
  <path d="M4 7.5A2.5 2.5 0 0 1 6.5 5h2l1.4-1.8h4.2L15.5 5h2A2.5 2.5 0 0 1 20 7.5v9A2.5 2.5 0 0 1 17.5 19h-11A2.5 2.5 0 0 1 4 16.5Z"/>
  <circle cx="12" cy="12" r="3.4"/>
</svg>`;

type CameraProfile = "low" | "smooth" | "hd";
type ExposureMode = "auto" | "armor" | "manual";

type CameraStatus = {
  state: string;
  backend: string | null;
  usbDetected: boolean;
  usbModel: string | null;
  usbSerial: string | null;
  usbVidPid: string | null;
  usbWritable: boolean;
  visionOwner: string | null;
  nativeWidth: number | null;
  nativeHeight: number | null;
  outputWidth: number | null;
  outputHeight: number | null;
  pixelFormat: string | null;
  fps: number;
  bitrateKbps: number;
  exposureMode: ExposureMode;
  exposureMs: number;
  gainDb: number;
  profile: CameraProfile;
  message: string;
  hint: string | null;
  setupCmd: string | null;
};

const hikCameraStyle = `
  ${themeTokens}

  .hik-camera-panel {
    height: 100%;
    width: 100%;
    display: flex;
    flex-direction: column;
    background: var(--bg);
    color: var(--ink);
    font: 500 12px/1.35 var(--font-ui);
    overflow: hidden;
    user-select: none;
    box-sizing: border-box;
  }
  .hik-camera-panel *, .hik-camera-panel *::before, .hik-camera-panel *::after {
    box-sizing: border-box;
  }

  .hik-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 7px 10px;
    background: var(--surface);
    border-bottom: 1px solid var(--stroke);
    flex: 0 0 auto;
    min-height: 38px;
  }
  .hik-head-left {
    display: flex;
    align-items: center;
    gap: 8px;
    min-width: 0;
  }
  .hik-title {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    font-weight: 700;
    font-size: 12.5px;
    letter-spacing: -0.01em;
    white-space: nowrap;
  }
  .hik-title svg { color: var(--info); flex: 0 0 auto; }

  .hik-pill {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    padding: 2px 8px;
    border-radius: 999px;
    font: 600 11px/1.25 var(--font-mono);
    background: var(--raised);
    border: 1px solid var(--stroke);
    color: var(--ink-2);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    max-width: 340px;
  }
  .hik-pill .led {
    width: 7px;
    height: 7px;
    border-radius: 50%;
    background: var(--muted);
    flex: 0 0 auto;
  }
  .hik-pill[data-level="ready"] {
    background: var(--ok-soft);
    border-color: var(--ok-line);
    color: var(--ok);
  }
  .hik-pill[data-level="ready"] .led { background: var(--ok); }
  .hik-pill[data-level="warning"] {
    background: var(--warn-soft);
    border-color: var(--warn-line);
    color: var(--warn);
  }
  .hik-pill[data-level="warning"] .led { background: var(--warn); }
  .hik-pill[data-level="offline"] {
    background: var(--danger-soft);
    border-color: var(--danger-line);
    color: var(--danger);
  }
  .hik-pill[data-level="offline"] .led { background: var(--danger); }

  .hik-head-actions {
    display: flex;
    align-items: center;
    gap: 6px;
    flex: 0 0 auto;
  }

  .hik-btn {
    appearance: none;
    border: 1px solid var(--stroke-strong);
    background: var(--raised);
    color: var(--ink);
    border-radius: var(--radius-sm);
    padding: 4px 10px;
    font: 600 11.5px/1.2 var(--font-ui);
    cursor: pointer;
    white-space: nowrap;
    transition: background .12s ease, border-color .12s ease, opacity .12s ease;
  }
  .hik-btn:hover:not(:disabled) { border-color: var(--accent-line); background: var(--surface); }
  .hik-btn:disabled { opacity: 0.45; cursor: not-allowed; }
  .hik-btn[data-primary="true"] {
    background: var(--accent);
    border-color: var(--accent);
    color: var(--accent-ink);
  }
  .hik-btn[data-primary="true"]:hover:not(:disabled) { background: var(--accent-strong); }
  .hik-btn[data-danger="true"] {
    background: var(--danger-soft);
    border-color: var(--danger-line);
    color: var(--danger);
  }
  .hik-btn[data-active="true"] {
    background: var(--accent-soft);
    border-color: var(--accent-line);
    color: var(--accent);
  }

  .hik-stage {
    position: relative;
    flex: 1 1 auto;
    min-height: 120px;
    background: #070a0f;
    overflow: hidden;
    display: flex;
    align-items: center;
    justify-content: center;
  }
  .hik-canvas {
    display: block;
    width: 100%;
    height: 100%;
  }

  .hik-hud {
    position: absolute;
    left: 10px;
    bottom: 8px;
    padding: 3px 8px;
    border-radius: 6px;
    background: rgba(9, 12, 17, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.12);
    color: #dbe4ee;
    font: 500 11px/1.3 var(--font-mono);
    pointer-events: none;
    backdrop-filter: blur(4px);
  }

  .hik-overlay {
    position: absolute;
    inset: 12px;
    display: flex;
    align-items: center;
    justify-content: center;
    pointer-events: none;
  }
  .hik-overlay[hidden] { display: none; }
  .hik-card {
    pointer-events: auto;
    max-width: 520px;
    width: 100%;
    padding: 14px 16px;
    border-radius: var(--radius);
    background: rgba(16, 21, 28, 0.92);
    border: 1px solid var(--stroke-strong);
    color: #e6ecf2;
    box-shadow: var(--elevation);
    display: flex;
    flex-direction: column;
    gap: 7px;
  }
  .hik-card strong { font-size: 13px; color: #f3f7fb; }
  .hik-card p { margin: 0; font-size: 11.5px; color: #b3bfcc; line-height: 1.45; }
  .hik-cmd-box {
    display: flex;
    align-items: center;
    gap: 6px;
    background: #0a0e14;
    border: 1px solid #263241;
    border-radius: 6px;
    padding: 6px 8px;
  }
  .hik-cmd-box code {
    flex: 1 1 auto;
    font: 500 10.5px/1.35 var(--font-mono);
    color: #9be7c4;
    word-break: break-all;
    user-select: text;
  }

  .hik-toolbar {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 6px 10px;
    padding: 6px 10px;
    background: var(--surface);
    border-top: 1px solid var(--stroke);
    flex: 0 0 auto;
  }
  .hik-group {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    flex-wrap: wrap;
  }
  .hik-label {
    font-size: 10.5px;
    font-weight: 600;
    color: var(--muted);
    text-transform: uppercase;
    letter-spacing: 0.04em;
  }
  .hik-seg {
    display: inline-flex;
    background: var(--sunken);
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    padding: 2px;
    gap: 2px;
  }
  .hik-seg button {
    appearance: none;
    border: 0;
    background: transparent;
    color: var(--ink-2);
    border-radius: 5px;
    padding: 3px 7px;
    font: 600 11px/1.2 var(--font-ui);
    cursor: pointer;
    white-space: nowrap;
  }
  .hik-seg button[aria-checked="true"] {
    background: var(--accent-soft);
    color: var(--accent);
    box-shadow: inset 0 0 0 1px var(--accent-line);
  }
  .hik-seg button:disabled { opacity: 0.45; cursor: not-allowed; }

  .hik-manual-bar {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 12px;
    padding: 5px 10px;
    background: var(--sunken);
    border-top: 1px solid var(--stroke);
    flex: 0 0 auto;
  }
  .hik-manual-bar[hidden] { display: none; }
  .hik-slider {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    font-size: 11px;
    color: var(--ink-2);
  }
  .hik-slider input[type="range"] {
    width: 110px;
    accent-color: var(--accent);
  }
  .hik-slider output {
    font: 600 11px/1 var(--font-mono);
    min-width: 52px;
    color: var(--ink);
  }

  .hik-toast {
    font-size: 11px;
    color: var(--warn);
    margin-left: auto;
  }
  .hik-toast[hidden] { display: none; }
`;

function asRecord(value: unknown): Record<string, unknown> | undefined {
  return typeof value === "object" && value !== null && !Array.isArray(value)
    ? (value as Record<string, unknown>)
    : undefined;
}

function asString(value: unknown): string | null {
  return typeof value === "string" && value.length > 0 ? value : null;
}

function asNum(value: unknown): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

function parseCameraStatus(raw: unknown): CameraStatus | undefined {
  const obj = asRecord(raw);
  if (!obj || typeof obj.state !== "string") return undefined;
  const profileRaw = obj.profile;
  const profile: CameraProfile =
    profileRaw === "low" || profileRaw === "smooth" || profileRaw === "hd" ? profileRaw : "smooth";
  const expRaw = obj.exposure_mode;
  const exposureMode: ExposureMode =
    expRaw === "auto" || expRaw === "armor" || expRaw === "manual" ? expRaw : "auto";
  return {
    state: obj.state,
    backend: asString(obj.backend),
    usbDetected: obj.usb_detected === true,
    usbModel: asString(obj.usb_model),
    usbSerial: asString(obj.usb_serial),
    usbVidPid: asString(obj.usb_vid_pid),
    usbWritable: obj.usb_writable === true,
    visionOwner: asString(obj.vision_owner),
    nativeWidth: asNum(obj.native_width),
    nativeHeight: asNum(obj.native_height),
    outputWidth: asNum(obj.output_width),
    outputHeight: asNum(obj.output_height),
    pixelFormat: asString(obj.pixel_format),
    fps: asNum(obj.fps) ?? 0,
    bitrateKbps: asNum(obj.bitrate_kbps) ?? 0,
    exposureMode,
    exposureMs: asNum(obj.exposure_ms) ?? 12,
    gainDb: asNum(obj.gain_db) ?? 8,
    profile,
    message: asString(obj.message) ?? "Waiting for camera status",
    hint: asString(obj.hint),
    setupCmd: asString(obj.setup_cmd),
  };
}

function extractBytes(data: unknown): Uint8Array | undefined {
  if (data instanceof Uint8Array) return data;
  if (ArrayBuffer.isView(data)) {
    return new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
  }
  if (Array.isArray(data)) {
    return Uint8Array.from(data as number[]);
  }
  return undefined;
}

function makeId(): string {
  return `cam_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 8)}`;
}

export function initHikCameraPanel(context: PanelExtensionContext): () => void {
  const root = document.createElement("section");
  root.className = "nyush-operator hik-camera-panel";
  const style = document.createElement("style");
  style.textContent = hikCameraStyle;

  root.innerHTML = `
    <header class="hik-head">
      <div class="hik-head-left">
        <span class="hik-title">${cameraIcon}<span>Hikrobot Camera</span></span>
        <span class="hik-pill" data-ref="pill" data-level="idle"><i class="led"></i><span data-ref="pill-text">Waiting…</span></span>
      </div>
      <div class="hik-head-actions">
        <button type="button" class="hik-btn" data-ref="toggle" data-primary="true" disabled>Start Camera</button>
      </div>
    </header>

    <div class="hik-stage" data-ref="stage">
      <canvas class="hik-canvas" data-ref="canvas"></canvas>
      <div class="hik-hud" data-ref="hud" hidden></div>
      <div class="hik-overlay" data-ref="overlay">
        <div class="hik-card">
          <strong data-ref="ov-title">Waiting for operator…</strong>
          <p data-ref="ov-body">Connect Foxglove to ws://127.0.0.1:8766 to view the Hikrobot USB3 Vision camera.</p>
          <div class="hik-cmd-box" data-ref="ov-cmd-box" hidden>
            <code data-ref="ov-cmd"></code>
            <button type="button" class="hik-btn" data-ref="ov-copy">Copy</button>
          </div>
        </div>
      </div>
    </div>

    <div class="hik-manual-bar" data-ref="manual-bar" hidden>
      <label class="hik-slider">
        <span>Exp</span>
        <input type="range" data-ref="exp-slider" min="0.5" max="40" step="0.5" value="12">
        <output data-ref="exp-out">12.0 ms</output>
      </label>
      <label class="hik-slider">
        <span>Gain</span>
        <input type="range" data-ref="gain-slider" min="0" max="20" step="0.5" value="8">
        <output data-ref="gain-out">8.0 dB</output>
      </label>
    </div>

    <footer class="hik-toolbar">
      <div class="hik-group">
        <span class="hik-label">Stream</span>
        <div class="hik-seg" role="radiogroup" aria-label="Stream profile">
          <button type="button" role="radio" data-profile="low" aria-checked="false">Low 480p</button>
          <button type="button" role="radio" data-profile="smooth" aria-checked="true">Smooth 640p</button>
          <button type="button" role="radio" data-profile="hd" aria-checked="false">HD 1280p</button>
        </div>
      </div>

      <div class="hik-group">
        <span class="hik-label">Exposure</span>
        <div class="hik-seg" role="radiogroup" aria-label="Exposure mode">
          <button type="button" role="radio" data-exp="auto" aria-checked="true">Auto</button>
          <button type="button" role="radio" data-exp="armor" aria-checked="false">Armor 3ms</button>
          <button type="button" role="radio" data-exp="manual" aria-checked="false">Manual</button>
        </div>
      </div>

      <div class="hik-group">
        <button type="button" class="hik-btn" data-ref="reticle" data-active="true" title="Toggle aiming crosshair">Reticle</button>
        <button type="button" class="hik-btn" data-ref="fit" data-active="false" title="Toggle Fit / Fill scaling">Fit</button>
        <button type="button" class="hik-btn" data-ref="snap" disabled title="Save current frame as PNG">Snap</button>
      </div>
      <span class="hik-toast" data-ref="toast" hidden></span>
    </footer>
  `;

  context.panelElement.append(style, root);
  context.setDefaultPanelTitle?.("Hikrobot Camera");

  const el = <T extends HTMLElement>(ref: string): T => root.querySelector<T>(`[data-ref="${ref}"]`)!;
  const pill = el("pill");
  const pillText = el("pill-text");
  const toggleBtn = el<HTMLButtonElement>("toggle");
  const stage = el("stage");
  const canvas = el<HTMLCanvasElement>("canvas");
  const ctx2d = canvas.getContext("2d");
  const hud = el("hud");
  const overlay = el("overlay");
  const ovTitle = el("ov-title");
  const ovBody = el("ov-body");
  const ovCmdBox = el("ov-cmd-box");
  const ovCmd = el("ov-cmd");
  const ovCopy = el<HTMLButtonElement>("ov-copy");
  const manualBar = el("manual-bar");
  const expSlider = el<HTMLInputElement>("exp-slider");
  const expOut = el("exp-out");
  const gainSlider = el<HTMLInputElement>("gain-slider");
  const gainOut = el("gain-out");
  const reticleBtn = el<HTMLButtonElement>("reticle");
  const fitBtn = el<HTMLButtonElement>("fit");
  const snapBtn = el<HTMLButtonElement>("snap");
  const toastEl = el("toast");
  const profileButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-profile]"));
  const expButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-exp]"));

  let hostScheme: "dark" | "light" | undefined;
  let advertised = false;
  let subscribedKey = "";
  let operatorSeenAt = -Infinity;
  let operatorCameraRunning = false;
  let operatorCameraStatus: CameraStatus | undefined;
  let directCameraStatus: CameraStatus | undefined;
  let directStatusAt = -Infinity;

  let localProfile: CameraProfile = "smooth";
  let localExpMode: ExposureMode = "auto";
  let localExpMs = 12.0;
  let localGainDb = 8.0;
  let userTouchedConfig = false;
  let configDebounceTimer: number | undefined;
  let pendingCommandId: string | null = null;
  let pendingCommandUntil = 0;

  let showReticle = true;
  let fillMode = false;
  let lastFrameAt = -Infinity;
  let rxFps = 0;
  let rxWindowCount = 0;
  let rxWindowStart = performance.now();
  let currentBitmap: ImageBitmap | null = null;
  let pendingBytes: Uint8Array | null = null;
  let pendingFormat = "image/jpeg";
  let decoding = false;
  let destroyed = false;

  const schemeQuery = window.matchMedia?.("(prefers-color-scheme: light)");
  const applyTheme = () => {
    root.dataset.theme = hostScheme ?? (schemeQuery?.matches ? "light" : "dark");
  };
  applyTheme();
  schemeQuery?.addEventListener?.("change", applyTheme);

  function canPublish(): boolean {
    return typeof context.advertise === "function" && typeof context.publish === "function";
  }

  function ensureAdvertised(): boolean {
    if (!canPublish()) return false;
    if (!advertised) {
      try {
        context.advertise!(cameraTopics.command, stringSchema, { datatypes: commandDatatypes });
        advertised = true;
      } catch {
        return false;
      }
    }
    return true;
  }

  function showToast(text: string): void {
    toastEl.textContent = text;
    toastEl.hidden = !text;
  }

  function sendCommand(payload: Record<string, unknown>): void {
    if (!ensureAdvertised()) {
      showToast("Read-only connection");
      return;
    }
    const id = makeId();
    pendingCommandId = id;
    pendingCommandUntil = performance.now() + 5000;
    try {
      context.publish!(cameraTopics.command, {
        data: JSON.stringify({ id, ...payload }),
      });
    } catch (error) {
      pendingCommandId = null;
      showToast(String(error));
    }
  }

  function sendConfigNow(): void {
    sendCommand({
      action: "camera_config",
      profile: localProfile,
      exposure_mode: localExpMode,
      exposure_ms: localExpMs,
      gain_db: localGainDb,
    });
  }

  function scheduleConfigSend(): void {
    if (configDebounceTimer !== undefined) window.clearTimeout(configDebounceTimer);
    configDebounceTimer = window.setTimeout(() => {
      configDebounceTimer = undefined;
      sendConfigNow();
    }, 120);
  }

  function activeCameraStatus(): CameraStatus | undefined {
    const now = performance.now();
    if (directCameraStatus && now - directStatusAt <= 3500) return directCameraStatus;
    if (operatorCameraStatus && now - operatorSeenAt <= 3000) return operatorCameraStatus;
    return undefined;
  }

  function renderCanvas(): void {
    if (!ctx2d) return;
    const rect = stage.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(rect.width * dpr));
    const h = Math.max(1, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    ctx2d.fillStyle = "#070a0f";
    ctx2d.fillRect(0, 0, w, h);

    const freshFrame = currentBitmap !== null && performance.now() - lastFrameAt <= 2500;
    if (!freshFrame || !currentBitmap) return;

    const iw = currentBitmap.width;
    const ih = currentBitmap.height;
    const scale = fillMode ? Math.max(w / iw, h / ih) : Math.min(w / iw, h / ih);
    const dw = iw * scale;
    const dh = ih * scale;
    const dx = (w - dw) * 0.5;
    const dy = (h - dh) * 0.5;
    ctx2d.imageSmoothingEnabled = true;
    ctx2d.imageSmoothingQuality = "high";
    ctx2d.drawImage(currentBitmap, dx, dy, dw, dh);

    if (showReticle) {
      const cx = dx + dw * 0.5;
      const cy = dy + dh * 0.5;
      const arm = Math.max(16 * dpr, Math.min(dw, dh) * 0.085);
      const gap = Math.max(6 * dpr, arm * 0.28);
      ctx2d.save();
      ctx2d.strokeStyle = "rgba(76, 201, 240, 0.82)";
      ctx2d.lineWidth = Math.max(1.2, 1.3 * dpr);
      ctx2d.beginPath();
      ctx2d.moveTo(cx - arm, cy);
      ctx2d.lineTo(cx - gap, cy);
      ctx2d.moveTo(cx + gap, cy);
      ctx2d.lineTo(cx + arm, cy);
      ctx2d.moveTo(cx, cy - arm);
      ctx2d.lineTo(cx, cy - gap);
      ctx2d.moveTo(cx, cy + gap);
      ctx2d.lineTo(cx, cy + arm);
      ctx2d.stroke();

      ctx2d.strokeStyle = "rgba(61, 220, 151, 0.5)";
      ctx2d.lineWidth = Math.max(1, dpr);
      ctx2d.beginPath();
      ctx2d.arc(cx, cy, gap * 1.15, 0, Math.PI * 2);
      ctx2d.stroke();

      ctx2d.fillStyle = "rgba(255, 90, 110, 0.9)";
      ctx2d.beginPath();
      ctx2d.arc(cx, cy, Math.max(1.6, 1.8 * dpr), 0, Math.PI * 2);
      ctx2d.fill();
      ctx2d.restore();
    }
  }

  async function drainDecode(): Promise<void> {
    if (decoding || destroyed) return;
    decoding = true;
    try {
      while (pendingBytes && !destroyed) {
        const bytes = pendingBytes;
        const mime = pendingFormat;
        pendingBytes = null;
        const copy = new Uint8Array(bytes.byteLength);
        copy.set(bytes);
        const blob = new Blob([copy], { type: mime });
        try {
          const bmp = await createImageBitmap(blob);
          if (destroyed) {
            bmp.close();
            return;
          }
          currentBitmap?.close();
          currentBitmap = bmp;
          lastFrameAt = performance.now();
          rxWindowCount += 1;
          const elapsed = lastFrameAt - rxWindowStart;
          if (elapsed >= 750) {
            rxFps = Math.round((rxWindowCount * 10000) / elapsed) / 10;
            rxWindowCount = 0;
            rxWindowStart = lastFrameAt;
          }
          renderCanvas();
        } catch {
          // Skip corrupt JPEG frames cleanly
        }
      }
    } finally {
      decoding = false;
    }
  }

  function drawUi(): void {
    const now = performance.now();
    const opOnline = now - operatorSeenAt <= 2500;
    const cam = activeCameraStatus();
    const frameFresh = currentBitmap !== null && now - lastFrameAt <= 2500;
    const streaming = frameFresh || cam?.state === "streaming";
    const running = operatorCameraRunning || cam?.state === "streaming" || cam?.state === "starting";

    if (pendingCommandId && now > pendingCommandUntil) {
      pendingCommandId = null;
    }

    // Sync local control selection from backend before user edits
    if (cam && !userTouchedConfig) {
      localProfile = cam.profile;
      localExpMode = cam.exposureMode;
      localExpMs = cam.exposureMs;
      localGainDb = cam.gainDb;
      expSlider.value = String(localExpMs);
      gainSlider.value = String(localGainDb);
    }

    // Status pill
    let level = "idle";
    let pillMsg = "Waiting for operator…";
    if (streaming) {
      level = "ready";
      const w = cam?.outputWidth ?? currentBitmap?.width;
      const h = cam?.outputHeight ?? currentBitmap?.height;
      const fps = cam && cam.fps > 0 ? cam.fps : rxFps;
      const kbps = cam && cam.bitrateKbps > 0 ? ` · ${Math.round(cam.bitrateKbps)} KB/s` : "";
      pillMsg = w && h ? `Live · ${w}×${h} · ${fps.toFixed(1)} fps${kbps}` : `Live · ${fps.toFixed(1)} fps`;
    } else if (!opOnline && !cam) {
      level = "idle";
      pillMsg = "Offline";
    } else if (cam?.state === "starting") {
      level = "warning";
      pillMsg = "Starting…";
    } else if (cam?.state === "permission_denied") {
      level = "warning";
      pillMsg = "USB permission needed";
    } else if (cam?.state === "missing_driver") {
      level = "warning";
      pillMsg = "Driver needed (Aravis / MVS)";
    } else if (cam?.state === "busy") {
      level = "warning";
      pillMsg = `Busy · ${cam.visionOwner ?? "vision"}`;
    } else if (cam?.state === "no_device") {
      level = "offline";
      pillMsg = "No Hikrobot camera";
    } else if (cam?.state === "error") {
      level = "offline";
      pillMsg = "Camera error";
    } else if (cam) {
      level = "idle";
      pillMsg = `Ready · ${cam.usbModel ?? "Hikrobot"}`;
    }
    pill.dataset.level = level;
    pillText.textContent = pillMsg;

    // Start / Stop button
    const blockedStart =
      !opOnline ||
      !canPublish() ||
      pendingCommandId !== null ||
      cam?.state === "no_device" ||
      cam?.state === "permission_denied" ||
      cam?.state === "missing_driver" ||
      cam?.state === "busy";
    if (running) {
      toggleBtn.textContent = "Stop Camera";
      toggleBtn.dataset.primary = "false";
      toggleBtn.dataset.danger = "true";
      toggleBtn.disabled = !opOnline || !canPublish() || pendingCommandId !== null;
    } else {
      toggleBtn.textContent = "Start Camera";
      toggleBtn.dataset.primary = "true";
      toggleBtn.dataset.danger = "false";
      toggleBtn.disabled = blockedStart;
    }

    // Corner HUD while streaming
    if (frameFresh) {
      const parts: string[] = [];
      if (cam?.usbModel) parts.push(cam.usbModel);
      if (cam?.backend) parts.push(cam.backend.toUpperCase());
      if (cam?.pixelFormat) parts.push(cam.pixelFormat);
      parts.push(
        cam?.exposureMode === "auto"
          ? `AE ${cam.exposureMs.toFixed(1)}ms`
          : `Exp ${cam ? cam.exposureMs.toFixed(1) : localExpMs.toFixed(1)}ms · Gain ${cam ? cam.gainDb.toFixed(1) : localGainDb.toFixed(1)}dB`,
      );
      hud.textContent = parts.join(" · ");
      hud.hidden = false;
    } else {
      hud.hidden = true;
    }

    // Center overlay when not displaying live frames
    overlay.hidden = frameFresh;
    if (!frameFresh) {
      if (!opOnline && !cam) {
        ovTitle.textContent = "Waiting for Foxglove operator…";
        ovBody.textContent = "Connect to ws://127.0.0.1:8766 (nyush-foxglove.service) to detect and control the Hikrobot camera.";
        ovCmdBox.hidden = true;
      } else if (cam) {
        const modelTag = cam.usbModel
          ? `${cam.usbModel}${cam.usbSerial ? ` (${cam.usbSerial})` : ""}`
          : "Hikrobot USB3 Vision Camera";
        ovTitle.textContent = cam.state === "stopped" ? `${modelTag} · Standby` : cam.message;
        ovBody.textContent =
          cam.hint ??
          (cam.state === "starting"
            ? "Opening USB3 Vision stream and negotiating GenICam buffers…"
            : "Click Start Camera to stream JPEG frames to Foxglove.");
        if (cam.setupCmd) {
          ovCmd.textContent = cam.setupCmd;
          ovCmdBox.hidden = false;
        } else {
          ovCmdBox.hidden = true;
        }
      }
    }

    // Toolbar sync
    const controlsDisabled = !opOnline || !canPublish();
    for (const btn of profileButtons) {
      const active = btn.dataset.profile === localProfile;
      btn.setAttribute("aria-checked", String(active));
      btn.disabled = controlsDisabled;
    }
    for (const btn of expButtons) {
      const active = btn.dataset.exp === localExpMode;
      btn.setAttribute("aria-checked", String(active));
      btn.disabled = controlsDisabled;
    }
    manualBar.hidden = localExpMode !== "manual";
    expOut.textContent = `${localExpMs.toFixed(1)} ms`;
    gainOut.textContent = `${localGainDb.toFixed(1)} dB`;
    reticleBtn.dataset.active = String(showReticle);
    fitBtn.textContent = fillMode ? "Fill" : "Fit";
    fitBtn.dataset.active = String(fillMode);
    snapBtn.disabled = !frameFresh;
  }

  toggleBtn.addEventListener("click", () => {
    if (toggleBtn.disabled) return;
    showToast("");
    const running =
      operatorCameraRunning ||
      activeCameraStatus()?.state === "streaming" ||
      activeCameraStatus()?.state === "starting";
    sendCommand({ action: running ? "camera_stop" : "camera_start" });
    drawUi();
  });

  for (const btn of profileButtons) {
    btn.addEventListener("click", () => {
      if (btn.disabled) return;
      userTouchedConfig = true;
      localProfile = btn.dataset.profile as CameraProfile;
      sendConfigNow();
      drawUi();
    });
  }

  for (const btn of expButtons) {
    btn.addEventListener("click", () => {
      if (btn.disabled) return;
      userTouchedConfig = true;
      localExpMode = btn.dataset.exp as ExposureMode;
      sendConfigNow();
      drawUi();
    });
  }

  expSlider.addEventListener("input", () => {
    userTouchedConfig = true;
    localExpMode = "manual";
    localExpMs = Number(expSlider.value);
    expOut.textContent = `${localExpMs.toFixed(1)} ms`;
    scheduleConfigSend();
  });

  gainSlider.addEventListener("input", () => {
    userTouchedConfig = true;
    localExpMode = "manual";
    localGainDb = Number(gainSlider.value);
    gainOut.textContent = `${localGainDb.toFixed(1)} dB`;
    scheduleConfigSend();
  });

  reticleBtn.addEventListener("click", () => {
    showReticle = !showReticle;
    renderCanvas();
    drawUi();
  });

  fitBtn.addEventListener("click", () => {
    fillMode = !fillMode;
    renderCanvas();
    drawUi();
  });

  snapBtn.addEventListener("click", () => {
    if (!currentBitmap) return;
    const off = document.createElement("canvas");
    off.width = currentBitmap.width;
    off.height = currentBitmap.height;
    const octx = off.getContext("2d");
    if (!octx) return;
    octx.drawImage(currentBitmap, 0, 0);
    off.toBlob((blob) => {
      if (!blob) return;
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      const stamp = new Date().toISOString().replace(/[:.]/g, "-").slice(0, 19);
      a.href = url;
      a.download = `hikrobot-${stamp}.png`;
      a.click();
      window.setTimeout(() => URL.revokeObjectURL(url), 1000);
    }, "image/png");
  });

  ovCopy.addEventListener("click", () => {
    const text = ovCmd.textContent?.trim();
    if (!text) return;
    navigator.clipboard?.writeText(text).then(
      () => {
        ovCopy.textContent = "Copied";
        window.setTimeout(() => {
          ovCopy.textContent = "Copy";
        }, 1500);
      },
      () => {},
    );
  });

  const ro = new ResizeObserver(() => renderCanvas());
  ro.observe(stage);

  function subscribeTopics(available: ReadonlyArray<{ name: string }>): void {
    const names = new Set(available.map((t) => t.name));
    const desired = [cameraTopics.operatorStatus];
    if (names.has(cameraTopics.status)) desired.push(cameraTopics.status);
    if (names.has(cameraTopics.image)) desired.push(cameraTopics.image);
    desired.sort();
    const key = desired.join("\n");
    if (key === subscribedKey) return;
    subscribedKey = key;
    context.subscribe(desired.map((topic) => ({ topic })));
  }

  context.watch("topics");
  context.watch("currentFrame");
  context.watch("colorScheme");
  context.watch("didSeek");

  context.onRender = (renderState, done) => {
    try {
      if (renderState.colorScheme && renderState.colorScheme !== hostScheme) {
        hostScheme = renderState.colorScheme;
        applyTheme();
      }
      if (renderState.didSeek) {
        currentBitmap?.close();
        currentBitmap = null;
        lastFrameAt = -Infinity;
        renderCanvas();
      }
      if (renderState.topics) {
        subscribeTopics(renderState.topics);
      }

      for (const event of renderState.currentFrame ?? []) {
        if (event.topic === cameraTopics.operatorStatus) {
          const dataStr = asRecord(event.message)?.data;
          if (typeof dataStr !== "string") continue;
          try {
            const parsed = asRecord(JSON.parse(dataStr));
            if (!parsed) continue;
            operatorSeenAt = performance.now();
            operatorCameraRunning = parsed.camera_running === true;
            const camParsed = parseCameraStatus(parsed.camera);
            if (camParsed) operatorCameraStatus = camParsed;
            if (pendingCommandId && Array.isArray(parsed.receipts)) {
              for (const r of parsed.receipts) {
                const rec = asRecord(r);
                if (rec?.id === pendingCommandId) {
                  pendingCommandId = null;
                  showToast(rec.ok === true ? "" : String(rec.message ?? "Camera command failed"));
                }
              }
            }
          } catch {
            // Ignore malformed JSON
          }
          continue;
        }

        if (event.topic === cameraTopics.status) {
          const dataStr = asRecord(event.message)?.data;
          if (typeof dataStr !== "string") continue;
          try {
            const camParsed = parseCameraStatus(JSON.parse(dataStr));
            if (camParsed) {
              directCameraStatus = camParsed;
              directStatusAt = performance.now();
            }
          } catch {
            // Ignore malformed JSON
          }
          continue;
        }

        if (event.topic === cameraTopics.image) {
          const msg = asRecord(event.message);
          const bytes = extractBytes(msg?.data);
          if (!bytes || bytes.byteLength < 16) continue;
          const fmt = typeof msg?.format === "string" ? msg.format.toLowerCase() : "jpeg";
          pendingFormat = fmt.includes("png") ? "image/png" : "image/jpeg";
          pendingBytes = bytes;
          void drainDecode();
        }
      }
      drawUi();
    } finally {
      done();
    }
  };

  const timer = window.setInterval(() => {
    renderCanvas();
    drawUi();
  }, 400);
  drawUi();

  return () => {
    destroyed = true;
    window.clearInterval(timer);
    if (configDebounceTimer !== undefined) window.clearTimeout(configDebounceTimer);
    ro.disconnect();
    schemeQuery?.removeEventListener?.("change", applyTheme);
    currentBitmap?.close();
    currentBitmap = null;
    context.onRender = undefined;
    context.unsubscribeAll();
    if (advertised) {
      try {
        context.unadvertise?.(cameraTopics.command);
      } catch {
        // Ignore
      }
    }
    root.remove();
    style.remove();
  };
}
