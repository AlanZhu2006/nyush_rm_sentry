import type { ExtensionContext, PanelExtensionContext } from "@foxglove/extension";
import { ros2humble } from "@foxglove/rosmsg-msgs-common";

import { panelStyle } from "./style";
import { createDemoTransport, type DemoScenario } from "./demoTransport";
import { detectLoggerSeverity, loggerWorkspaceMarkup, mountLoggerWorkspace } from "./loggerWorkspace";
import { createHeadYawView, headYawHealthTopics } from "./headYaw";
import { createHealthView, createPitchGauge, parseHealth, type Health } from "./health";
import { initHikCameraPanel } from "./hikCameraPanel";
import { createTelemetryView, rttTopics } from "./telemetry";

/* A hexagonal turret housing around a sighting reticle. */
const brandMark = `<svg viewBox="0 0 24 24" width="17" height="17" fill="none" stroke="currentColor"
  stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round"><path d="M12 2.6 20.2 7.3v9.4L12 21.4 3.8 16.7V7.3Z"/>
  <circle cx="12" cy="12" r="3"/><path d="M12 5.7v2.4M12 15.9v2.4M5.7 12h2.4M15.9 12h2.4"/></svg>`;

const operatorEndpoint = "ws://127.0.0.1:8766";

const topics = {
  command: "/sentry/operator/command",
  drive: "/sentry/operator/drive",
  status: "/sentry/operator/status",
  log: "/sentry/operator/log",
};
const stringSchema = "std_msgs/msg/String";
const messageNames = ["std_msgs/String"] as const satisfies readonly (keyof typeof ros2humble)[];
const datatypes = new Map(
  messageNames.flatMap((name) => {
    const definition = ros2humble[name];
    return [
      [name, definition],
      [name.replace("/", "/msg/"), definition],
    ] as const;
  }),
);

const staleAfterMs = 1500;
const keepaliveMs = 200;
const lidarStaleAfterMs = 2500;
const fallbackScanTopic = "/scan";
const fallbackLocalizedTopic = "/icp_probe/ready";

type OperatorTab = "console" | "logs";
type IdleTask = "navigation" | "mapping";
type Action =
  | "map_start"
  | "map_save"
  | "nav_start"
  | "goal_send"
  | "nav_cancel"
  | "robot_stop"
  | "robot_resume"
  | "sensors_start"
  | "sensors_stop"
  | "stop"
  | "discard"
  | "manual_start"
  | "manual_stop"
  | "logger_start"
  | "logger_stop"
  | "camera_start"
  | "camera_stop";

type MoveKey =
  | "KeyW"
  | "KeyA"
  | "KeyS"
  | "KeyD"
  | "KeyQ"
  | "KeyE"
  | "KeyI"
  | "KeyK"
  | "KeyJ"
  | "KeyL";

type Receipt = { id: string; ok: boolean; message: string };
type SensorsPhase = "idle" | "starting" | "ready" | "stopping" | "fault" | "external";
type GoalPose = { x: number; y: number; yawDeg: number };

type Status = {
  mode: "idle" | "map" | "nav";
  phase: string;
  map: string | null;
  maps: string[];
  goal: string | null;
  goalTarget: string | null;
  goalPose: GoalPose | undefined;
  goalStageToken: string | null | undefined;
  goalReason: string | null;
  health: Health | undefined;
  localized: boolean | undefined;
  lidarLive: boolean | undefined;
  lidarAgeMs: number | undefined;
  odomLive: boolean | undefined;
  manual: boolean;
  manualOwner: string | null;
  manualSpeedSupported: boolean;
  headPitchSupported: boolean;
  cameraPanSupported: boolean;
  cameraPanInhibited: boolean;
  feedControlSupported: boolean;
  cameraSupported: boolean;
  cameraRunning: boolean;
  cameraState: string | undefined;
  cameraUsbModel: string | null;
  logger: boolean;
  loggerAttached: boolean;
  sensorsSupported: boolean;
  standaloneParallelSupported: boolean;
  sensorsRunning: boolean;
  sensorsDiscovering: boolean;
  sensorsPhase: SensorsPhase | undefined;
  serial: boolean;
  motionStopSupported: boolean;
  motionStopActive: boolean;
  motionStopPublished: boolean;
  busy: boolean;
  message: string;
  receipts: Receipt[];
};

type Drive = { forward: number; left: number; turn: number; pitch: number };
type CameraDirection = -1 | 0 | 1;
type FeedHoldMode = "stop" | "fire" | "unjam";

const zeroDrive: Drive = { forward: 0, left: 0, turn: 0, pitch: 0 };
const driveSpeedScales = [0.2, 0.35, 0.5] as const;
type DriveSpeedScale = (typeof driveSpeedScales)[number];
const defaultDriveSpeedScale: DriveSpeedScale = 0.5;
const feedRollerPresets = [2500, 5000, 7000, 9000] as const;
const feedRollerRpmMin = 1000;
const feedRollerRpmMax = 9000;
const defaultFeedRollerRpm = 4500;
const feedFireHzPresets = [3, 8, 15, 25] as const;
const feedFireHzMin = 1;
const feedFireHzMax = 30;
const defaultFeedFireHz = 5; // 5 pieces/s = 30 output RPM (10 pieces per output rev)
const feedKeys = new Set<string>(["KeyR", "KeyF", "KeyG", "KeyV"]);
const moveKeys = new Set<string>([
  "KeyW",
  "KeyA",
  "KeyS",
  "KeyD",
  "KeyQ",
  "KeyE",
  "KeyI",
  "KeyK",
  "KeyJ",
  "KeyL",
]);

const actionLabels: Record<Action, string> = {
  map_start: "Start mapping",
  map_save: "Save map",
  nav_start: "Start navigation",
  goal_send: "Execute goal",
  nav_cancel: "Cancel goal",
  robot_stop: "Stop robot",
  robot_resume: "Resume robot",
  sensors_start: "Start LiDAR",
  sensors_stop: "Stop LiDAR",
  stop: "Stop session",
  discard: "Discard map",
  manual_start: "Acquire control",
  manual_stop: "Release control",
  logger_start: "Start RTT",
  logger_stop: "Stop RTT",
  camera_start: "Start camera",
  camera_stop: "Stop camera",
};

const sensorsPhaseSet = new Set<string>(["idle", "starting", "ready", "stopping", "fault", "external"]);
const goalLabels: Record<string, string> = {
  sending: "Sending goal…",
  active: "Driving to goal…",
  canceling: "Canceling goal…",
  succeeded: "Arrived at goal",
  aborted: "Goal failed",
  canceled: "Goal canceled",
  rejected: "Goal rejected",
};

function record(value: unknown): Record<string, unknown> | undefined {
  return typeof value === "object" && value !== null && !Array.isArray(value)
    ? (value as Record<string, unknown>)
    : undefined;
}

function jsonMessage(message: unknown): Record<string, unknown> | undefined {
  const data = record(message)?.data;
  if (typeof data !== "string") return undefined;
  try {
    return record(JSON.parse(data));
  } catch {
    return undefined;
  }
}

function asText(value: unknown): string | null {
  return typeof value === "string" && value.length > 0 ? value : null;
}

function asFinite(value: unknown): number | undefined {
  return typeof value === "number" && Number.isFinite(value) ? value : undefined;
}

function goalInFlight(goal: Status["goal"] | undefined): boolean {
  return goal === "sending" || goal === "active" || goal === "canceling";
}

function readGoalPose(value: unknown): GoalPose | undefined {
  const obj = record(value);
  const x = asFinite(obj?.x);
  const y = asFinite(obj?.y);
  const yawDeg = asFinite(obj?.yaw_deg);
  return x !== undefined && y !== undefined && yawDeg !== undefined ? { x, y, yawDeg } : undefined;
}

function readStatus(message: Record<string, unknown>): Status | undefined {
  const { mode, phase, maps, manual, logger, serial } = message;
  if (
    (mode !== "idle" && mode !== "map" && mode !== "nav") ||
    typeof phase !== "string" ||
    !Array.isArray(maps) ||
    typeof manual !== "boolean" ||
    typeof logger !== "boolean" ||
    typeof serial !== "boolean"
  ) {
    return undefined;
  }
  const rawSensorsPhase = message.sensors_phase;
  const sensorsPhase =
    typeof rawSensorsPhase === "string" && sensorsPhaseSet.has(rawSensorsPhase)
      ? (rawSensorsPhase as SensorsPhase)
      : undefined;
  const receipts: Receipt[] = [];
  for (const entry of Array.isArray(message.receipts) ? message.receipts : []) {
    const receipt = record(entry);
    if (
      typeof receipt?.id === "string" &&
      typeof receipt.ok === "boolean" &&
      typeof receipt.message === "string"
    ) {
      receipts.push({ id: receipt.id, ok: receipt.ok, message: receipt.message });
    }
  }
  return {
    mode,
    phase,
    map: asText(message.map),
    maps: maps.filter((name): name is string => typeof name === "string"),
    goal: asText(message.goal),
    goalTarget: asText(message.goal_target),
    goalPose: readGoalPose(message.goal_pose),
    goalStageToken: Object.hasOwn(message, "goal_stage_token")
      ? asText(message.goal_stage_token)
      : undefined,
    goalReason: asText(message.goal_reason),
    health: parseHealth(message.health),
    localized: typeof message.localized === "boolean" ? message.localized : undefined,
    lidarLive: typeof message.lidar_live === "boolean" ? message.lidar_live : undefined,
    lidarAgeMs: asFinite(message.lidar_age_ms),
    odomLive: typeof message.odom_live === "boolean" ? message.odom_live : undefined,
    manual,
    manualOwner: asText(message.manual_owner),
    manualSpeedSupported: message.manual_speed_supported === true,
    headPitchSupported: message.head_pitch_supported === true,
    cameraPanSupported: message.camera_pan_supported === true,
    cameraPanInhibited: message.camera_pan_inhibited === true,
    feedControlSupported: message.feed_control_supported === true,
    cameraSupported: message.camera_supported === true,
    cameraRunning: message.camera_running === true,
    cameraState: asText(record(message.camera)?.state) ?? undefined,
    cameraUsbModel: asText(record(message.camera)?.usb_model),
    logger,
    loggerAttached: message.logger_attached === true,
    sensorsSupported: message.sensors_supported === true,
    standaloneParallelSupported: message.standalone_parallel_supported === true,
    sensorsRunning: message.sensors_running === true,
    sensorsDiscovering: message.sensors_discovering === true,
    sensorsPhase,
    serial,
    motionStopSupported: message.motion_stop_supported === true,
    motionStopActive: message.motion_stop_active === true,
    motionStopPublished: message.motion_stop_published === true,
    busy: message.busy === true,
    message: asText(message.message) ?? "",
    receipts,
  };
}

function identifier(): string {
  return Array.from(globalThis.crypto.getRandomValues(new Uint8Array(16)))
    .map((byte) => byte.toString(16).padStart(2, "0"))
    .join("");
}

function initPanel(
  context: PanelExtensionContext,
  demoOnly = false,
  onDemoScenario?: (scenario: DemoScenario) => void,
): () => void {
  const owner = identifier();
  const root = document.createElement("main");
  root.className = "nyush-operator";
  const style = document.createElement("style");
  style.textContent = panelStyle;

  root.innerHTML = `
    <header class="ops-bar">
      <div class="ops-top">
        <div class="ops-brand">
          <span class="brand-mark" aria-hidden="true">${brandMark}</span>
          <div class="brand-text"><h1>NYUSH Sentry</h1><span class="brand-ver">0.3.3</span></div>
        </div>
        <div class="robot-stop-control">
          <span class="stop-feedback" data-ref="stop-feedback" role="status" hidden></span>
          <button data-ref="robot-resume" data-resume type="button" hidden
            title="Clear software motion stop without moving the robot.">Resume</button>
          <button data-ref="robot-stop" data-emergency type="button" disabled>Stop</button>
        </div>
      </div>
      <div class="status-rail" aria-label="System and hardware status">
        <span class="chip" data-level="idle"><i class="led"></i><span class="chip-name">Op</span><strong data-ref="health" role="status">Waiting</strong></span>
        <span class="chip" data-level="idle"><i class="led"></i><span class="chip-name">LiDAR</span><strong data-ref="lidar">—</strong></span>
        <span class="health-chips" data-ref="health-chips"></span>
      </div>
    </header>

    <section class="diagnostics" id="diag-${owner}" data-ref="diagnostics" aria-label="Hardware diagnostics" hidden></section>

    <div class="nav-row">
      <nav class="operator-tabs" role="tablist" aria-label="Operator workspaces">
        <button type="button" role="tab" data-tab="console" id="con-tab-${owner}" aria-controls="con-${owner}" aria-selected="true">
          <span class="tab-index" aria-hidden="true">01</span><strong>Console</strong>
        </button>
        <button type="button" role="tab" data-tab="logs" id="log-tab-${owner}" aria-controls="log-${owner}" aria-selected="false" tabindex="-1">
          <span class="tab-index" aria-hidden="true">02</span><strong>Logger &amp; RTT</strong>
        </button>
      </nav>
      <div class="demo-scenarios" data-ref="demo-scenarios" ${demoOnly ? "" : "hidden"}>
        <button type="button" data-scenario="idle" aria-pressed="true">Idle</button>
        <button type="button" data-scenario="nav_staged" aria-pressed="false">Nav + Goal</button>
        <button type="button" data-scenario="nav_failed" aria-pressed="false">Failed</button>
        <button type="button" data-scenario="stopped" aria-pressed="false">E-Stop</button>
        <button type="button" data-scenario="fault" aria-pressed="false">Motor Fault</button>
        <button type="button" data-scenario="mapping" aria-pressed="false">Mapping</button>
      </div>
    </div>

    <section class="workspace console-grid" id="con-${owner}" role="tabpanel" aria-labelledby="con-tab-${owner}">
      <article class="card mission-card" aria-label="Mission control">
        <header class="card-head">
          <div class="card-head-left">
            <h2 data-ref="mission-title">Mission</h2>
            <span class="state-chip" data-ref="mode">—</span>
          </div>
          <div class="card-head-right">
            <button type="button" class="lidar-toggle" data-ref="camera-toggle" hidden>
              <i class="led"></i><span data-ref="camera-toggle-label">Cam</span>
            </button>
            <button type="button" class="lidar-toggle" data-ref="lidar-toggle" hidden>
              <i class="led"></i><span data-ref="lidar-toggle-label">LiDAR</span>
            </button>
            <button type="button" class="ghost-btn" data-ref="stop-inline" data-stop hidden>Stop nav</button>
          </div>
        </header>

        <div class="card-body">
          <p class="session-banner" data-ref="session-banner" hidden></p>

          <!-- IDLE VIEW: Immediate launch for Navigation or Mapping -->
          <div data-ref="pane-idle">
            <div class="task-switch" role="group" aria-label="Choose session type">
              <button type="button" data-task="navigation" aria-pressed="true">Navigation</button>
              <button type="button" data-task="mapping" aria-pressed="false">Mapping</button>
            </div>

            <div class="launch-row" data-idle-pane="navigation" style="margin-top:9px">
              <label class="field">
                <span>Saved map</span>
                <select data-ref="maps"></select>
              </label>
              <button data-ref="nav-start" data-primary type="button">Start navigation</button>
            </div>

            <div class="launch-row" data-idle-pane="mapping" style="margin-top:9px" hidden>
              <label class="field">
                <span>New map name</span>
                <input data-ref="new-map" placeholder="e.g. arena_run" maxlength="64" autocomplete="off">
              </label>
              <button data-ref="map-start" data-primary type="button">Start mapping</button>
            </div>

            <p class="section-note" data-ref="idle-hint" style="margin-top:7px">
              Use the 3D panel on the left for live point clouds, occupancy map, 2D Pose, and 2D Pose Estimate.
            </p>
          </div>

          <!-- ACTIVE NAVIGATION VIEW: Readiness pipeline + Staged/Active Goal -->
          <div data-ref="pane-nav" hidden>
            <div class="pipeline" aria-label="Navigation readiness">
              <div class="pipe-step" data-ref="pipe-lidar" data-level="idle"><i class="led"></i><span>LiDAR</span></div>
              <div class="pipe-step" data-ref="pipe-icp" data-level="idle"><i class="led"></i><span>ICP Lock</span></div>
              <div class="pipe-step" data-ref="pipe-nav2" data-level="idle"><i class="led"></i><span>Nav2</span></div>
            </div>

            <div class="goal-box" data-ref="goal-box" data-state="idle" style="margin-top:8px">
              <div class="goal-head">
                <span class="micro">Goal</span>
                <span class="section-note" data-ref="goal-sub">3D panel → 2D Pose</span>
              </div>
              <strong class="goal-coordinate" data-ref="goal">No goal selected</strong>
              <div class="row">
                <button data-ref="goal-send" data-primary type="button">Execute goal</button>
                <button data-ref="nav-cancel" type="button">Cancel</button>
              </div>
              <p class="goal-reason" data-ref="goal-reason" role="alert" hidden></p>
              <p class="section-note" data-ref="goal-blocker"></p>
            </div>
          </div>

          <!-- ACTIVE MAPPING VIEW: Readiness pipeline + Save / Save & Stop / Discard -->
          <div data-ref="pane-map" hidden>
            <div class="pipeline" aria-label="Mapping readiness">
              <div class="pipe-step" data-ref="mpipe-lidar" data-level="idle"><i class="led"></i><span>LiDAR</span></div>
              <div class="pipe-step" data-ref="mpipe-odom" data-level="idle"><i class="led"></i><span>FAST-LIO</span></div>
              <div class="pipe-step" data-ref="mpipe-save" data-level="idle"><i class="led"></i><span>Saveable</span></div>
            </div>
            <div class="row" style="margin-top:8px">
              <button data-ref="map-save" data-primary type="button">Save snapshot</button>
              <button data-ref="map-save-stop" type="button">Save &amp; stop</button>
              <button data-ref="discard" data-stop type="button" aria-expanded="false">Discard</button>
            </div>
            <div class="confirm-bar" data-ref="discard-confirmation" style="margin-top:7px" hidden>
              <span>Discard unsaved map?</span>
              <div class="row">
                <button data-ref="discard-confirm" data-stop type="button">Discard</button>
                <button data-ref="discard-cancel" type="button">Keep</button>
              </div>
            </div>
          </div>

          <p class="receipt" data-ref="receipt" role="status" hidden></p>
        </div>
      </article>

      <!-- DRIVE & GIMBAL CONTROL CARD (open by default, fits above the fold) -->
      <details class="card drive-dock" data-ref="drive-dock" open>
        <summary>
          <span class="dock-title"><strong>Drive</strong><small>Chassis &amp; head</small></span>
          <span class="lease-badge" data-ref="drive-summary" data-level="idle">Waiting</span>
        </summary>
        <div class="drive-dock-body" aria-label="Manual chassis and gimbal control">
          <div class="drive-status" data-ref="manual-status-box" data-level="idle" role="status">
            <i class="led"></i>
            <strong data-ref="manual-status">Waiting for operator</strong>
            <p data-ref="manual-hint" hidden></p>
          </div>

          <div class="drive-toolbar">
            <div class="lease-actions">
              <button data-ref="manual-start" data-primary type="button">Acquire</button>
              <button data-ref="manual-stop" data-release type="button">Release</button>
            </div>
            <div class="segmented" role="radiogroup" aria-label="Manual drive speed">
              <button type="button" role="radio" data-speed="0.2" aria-checked="false">20%</button>
              <button type="button" role="radio" data-speed="0.35" aria-checked="false">35%</button>
              <button type="button" role="radio" data-speed="0.5" aria-checked="true">50%</button>
            </div>
          </div>

          <div class="keypad" data-ref="keypad">
            <div class="key-cluster chassis" role="group" aria-label="Hold to move chassis">
              <button class="keycap" data-key="KeyQ" type="button" aria-label="Spin CCW"><kbd>Q</kbd><small>↺ ccw</small></button>
              <button class="keycap" data-key="KeyW" type="button" aria-label="Forward"><kbd>W</kbd><small>↑ fwd</small></button>
              <button class="keycap" data-key="KeyE" type="button" aria-label="Spin CW"><kbd>E</kbd><small>↻ cw</small></button>
              <button class="keycap" data-key="KeyA" type="button" aria-label="Strafe left"><kbd>A</kbd><small>← left</small></button>
              <button class="keycap" data-key="KeyS" type="button" aria-label="Reverse"><kbd>S</kbd><small>↓ back</small></button>
              <button class="keycap" data-key="KeyD" type="button" aria-label="Strafe right"><kbd>D</kbd><small>→ right</small></button>
            </div>
            <div class="key-cluster head-grid" data-ref="head-keys" role="group" aria-label="Hold to pan or tilt head">
              <button class="keycap" data-key="KeyI" data-head="pitch" type="button" aria-label="Tilt up"><kbd>I</kbd><small>tilt ↑</small></button>
              <button class="keycap" data-key="KeyK" data-head="pitch" type="button" aria-label="Tilt down"><kbd>K</kbd><small>tilt ↓</small></button>
              <button class="keycap" data-key="KeyJ" data-head="pan" type="button" aria-label="Pan left"><kbd>J</kbd><small>← pan</small></button>
              <button class="keycap" data-key="KeyL" data-head="pan" type="button" aria-label="Pan right"><kbd>L</kbd><small>pan →</small></button>
            </div>
          </div>

          <div data-ref="pitch-gauge" hidden></div>

          <div class="feed-strip" data-ref="feed-strip" hidden>
            <div class="feed-head">
              <span class="feed-title">Feed <span class="feed-badge" data-ref="feed-badge" data-level="idle">Idle</span></span>
            </div>
            <div class="feed-sliders">
              <div class="feed-slider-row">
                <div class="feed-slider-meta">
                  <label class="feed-slider-label" for="feed-rpm-range-${owner}">射速 Roller</label>
                  <strong class="feed-slider-val" data-ref="feed-rpm-val">4500 rpm</strong>
                  <div class="segmented feed-rpm" role="radiogroup" aria-label="Roller speed presets">
                    <button type="button" role="radio" data-feed-rpm="2500" aria-checked="false">2.5k</button>
                    <button type="button" role="radio" data-feed-rpm="5000" aria-checked="false">5k</button>
                    <button type="button" role="radio" data-feed-rpm="7000" aria-checked="false">7k</button>
                    <button type="button" role="radio" data-feed-rpm="9000" aria-checked="false">9k</button>
                  </div>
                </div>
                <input id="feed-rpm-range-${owner}" class="feed-range" data-ref="feed-rpm-range"
                  type="range" min="1000" max="9000" step="100" value="4500" aria-label="Friction roller RPM">
              </div>
              <div class="feed-slider-row">
                <div class="feed-slider-meta">
                  <label class="feed-slider-label" for="feed-hz-range-${owner}">射频 Rate</label>
                  <strong class="feed-slider-val" data-ref="feed-hz-val">5 Hz · 30 rpm</strong>
                  <div class="segmented feed-rpm" role="radiogroup" aria-label="Fire rate presets">
                    <button type="button" role="radio" data-feed-hz="3" aria-checked="false">3Hz</button>
                    <button type="button" role="radio" data-feed-hz="8" aria-checked="false">8Hz</button>
                    <button type="button" role="radio" data-feed-hz="15" aria-checked="false">15Hz</button>
                    <button type="button" role="radio" data-feed-hz="25" aria-checked="false">25Hz</button>
                  </div>
                </div>
                <input id="feed-hz-range-${owner}" class="feed-range" data-ref="feed-hz-range"
                  type="range" min="1" max="30" step="1" value="5" aria-label="Fire rate Hz">
              </div>
            </div>
            <div class="feed-actions">
              <button class="feed-btn" data-ref="feed-rollers" data-active="false" type="button"
                title="Toggle friction rollers (shortcut R). Required before firing.">
                <strong data-ref="feed-rollers-label">Rollers OFF</strong><small>R · spin</small>
              </button>
              <button class="feed-btn" data-ref="feed-step" data-fire="true" type="button"
                title="Advance indexer one piece (shortcut F). Requires Rollers ON.">
                <strong>1× Shot</strong><small>F · step</small>
              </button>
              <button class="feed-btn" data-ref="feed-fire" data-fire="true" data-held="false" type="button"
                title="Hold to continuously feed indexer (shortcut G). Requires Rollers ON.">
                <strong>Hold Fire</strong><small>G · burst</small>
              </button>
              <button class="feed-btn" data-ref="feed-unjam" data-unjam="true" data-held="false" type="button"
                title="Hold to clear stall latch and reverse indexer (shortcut V).">
                <strong>↺ Unjam</strong><small>V · rev</small>
              </button>
            </div>
          </div>

          <button class="arm-keyboard" data-ref="keyboard" type="button">
            <i class="led"></i><span data-ref="keyboard-label">Click panel to arm keyboard</span>
          </button>

          <dl class="wheel-grid" aria-label="Actual wheel speeds">
            <div><dt>LF</dt><dd data-rtt="wheel-0">—</dd></div>
            <div><dt>RF</dt><dd data-rtt="wheel-1">—</dd></div>
            <div><dt>LR</dt><dd data-rtt="wheel-2">—</dd></div>
            <div><dt>RR</dt><dd data-rtt="wheel-3">—</dd></div>
          </dl>

          <details class="sub-details" data-ref="runtime-details">
            <summary>Head yaw &amp; stream diagnostics</summary>
            <div class="sub-details-body">
              <div data-ref="head-yaw"></div>
              <dl class="diag-kv">
                <div><dt>Source</dt><dd data-ref="diag-source">—</dd></div>
                <div><dt>Operator heartbeat</dt><dd data-ref="diag-heartbeat">—</dd></div>
                <div><dt>LiDAR freshness</dt><dd data-ref="diag-lidar">—</dd></div>
                <div><dt>Control owner</dt><dd data-ref="diag-lease">—</dd></div>
              </dl>
            </div>
          </details>
        </div>
      </details>
    </section>

    <section class="workspace logger-pane" data-ref="logger-workspace" id="log-${owner}" role="tabpanel" aria-labelledby="log-tab-${owner}" hidden>
      ${loggerWorkspaceMarkup}
    </section>
  `;

  context.panelElement.append(style, root);
  context.setDefaultPanelTitle?.("NYUSH Sentry Console");

  function element<T extends HTMLElement>(ref: string): T {
    return root.querySelector<T>(`[data-ref="${ref}"]`)!;
  }

  const healthElement = element("health");
  const lidarElement = element("lidar");
  const healthView = createHealthView(element("health-chips"), element("diagnostics"));
  const pitchGauge = createPitchGauge(element("pitch-gauge"));
  const robotStop = element<HTMLButtonElement>("robot-stop");
  const robotResume = element<HTMLButtonElement>("robot-resume");
  const stopFeedback = element("stop-feedback");

  const missionTitle = element("mission-title");
  const modeElement = element("mode");
  const lidarToggle = element<HTMLButtonElement>("lidar-toggle");
  const lidarToggleLabel = element("lidar-toggle-label");
  const cameraToggle = element<HTMLButtonElement>("camera-toggle");
  const cameraToggleLabel = element("camera-toggle-label");
  const stopInline = element<HTMLButtonElement>("stop-inline");
  const sessionBanner = element("session-banner");

  const paneIdle = element("pane-idle");
  const paneNav = element("pane-nav");
  const paneMap = element("pane-map");
  const idleHint = element("idle-hint");

  const pipeLidar = element("pipe-lidar");
  const pipeIcp = element("pipe-icp");
  const pipeNav2 = element("pipe-nav2");
  const mpipeLidar = element("mpipe-lidar");
  const mpipeOdom = element("mpipe-odom");
  const mpipeSave = element("mpipe-save");

  const goalBox = element("goal-box");
  const goalElement = element("goal");
  const goalSub = element("goal-sub");
  const goalSend = element<HTMLButtonElement>("goal-send");
  const navCancel = element<HTMLButtonElement>("nav-cancel");
  const goalReasonElement = element("goal-reason");
  const goalBlocker = element("goal-blocker");

  const mapInput = element<HTMLInputElement>("new-map");
  const mapSelect = element<HTMLSelectElement>("maps");
  const mapStart = element<HTMLButtonElement>("map-start");
  const navStart = element<HTMLButtonElement>("nav-start");
  const mapSave = element<HTMLButtonElement>("map-save");
  const mapSaveStop = element<HTMLButtonElement>("map-save-stop");
  const discard = element<HTMLButtonElement>("discard");
  const discardConfirmation = element("discard-confirmation");
  const discardConfirm = element<HTMLButtonElement>("discard-confirm");
  const discardCancel = element<HTMLButtonElement>("discard-cancel");
  const receiptElement = element("receipt");

  const driveDock = element<HTMLDetailsElement>("drive-dock");
  const driveSummary = element("drive-summary");
  const manualStatusBox = element("manual-status-box");
  const manualStatus = element("manual-status");
  const manualHint = element("manual-hint");
  const manualStart = element<HTMLButtonElement>("manual-start");
  const manualStop = element<HTMLButtonElement>("manual-stop");
  const keypad = element("keypad");
  const headKeys = element("head-keys");
  const keyboard = element<HTMLButtonElement>("keyboard");
  const keyboardLabel = element("keyboard-label");
  const speedButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-speed]"));
  const movement = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-key]"));
  const pitchButtons = Array.from(root.querySelectorAll<HTMLButtonElement>('[data-head="pitch"]'));
  const panButtons = Array.from(root.querySelectorAll<HTMLButtonElement>('[data-head="pan"]'));
  const feedStrip = element("feed-strip");
  const feedBadge = element("feed-badge");
  const feedRollersBtn = element<HTMLButtonElement>("feed-rollers");
  const feedRollersLabel = element("feed-rollers-label");
  const feedStepBtn = element<HTMLButtonElement>("feed-step");
  const feedFireBtn = element<HTMLButtonElement>("feed-fire");
  const feedUnjamBtn = element<HTMLButtonElement>("feed-unjam");
  const feedRpmRange = element<HTMLInputElement>("feed-rpm-range");
  const feedRpmVal = element("feed-rpm-val");
  const feedRpmButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-feed-rpm]"));
  const feedHzRange = element<HTMLInputElement>("feed-hz-range");
  const feedHzVal = element("feed-hz-val");
  const feedHzButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-feed-hz]"));

  const runtimeDetails = element<HTMLDetailsElement>("runtime-details");
  const diagSource = element("diag-source");
  const diagHeartbeat = element("diag-heartbeat");
  const diagLidar = element("diag-lidar");
  const diagLease = element("diag-lease");

  const logWorkspace = mountLoggerWorkspace(element("logger-workspace"), () => renderLogs());
  const logElement = element("logs");
  const logCount = element("log-count");
  const logSearch = element<HTMLInputElement>("log-search");
  const logSource = element<HTMLSelectElement>("log-source");
  const logFollow = element<HTMLInputElement>("log-follow");
  const loggerStart = element<HTMLButtonElement>("logger-start");
  const loggerStop = element<HTMLButtonElement>("logger-stop");
  const loggerStatus = element("logger-status");

  const taskButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-task]"));
  const idlePanes = Array.from(root.querySelectorAll<HTMLElement>("[data-idle-pane]"));
  const tabs = Array.from(root.querySelectorAll<HTMLButtonElement>(".operator-tabs > [role=tab]"));
  const tabContents = Array.from(root.querySelectorAll<HTMLElement>(":scope > [role=tabpanel]"));
  const demoScenarioButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-scenario]"));

  const telemetry = createTelemetryView(root);
  const headYaw = createHeadYawView(element("head-yaw"), { demoOnly });

  const keys = new Set<string>();
  const pointers = new Map<number, MoveKey>();
  const pending = new Map<string, { action: Action; deadline: number }>();
  const logLines: { time: string; source: string; message: string }[] = [];

  let logSourcesKey = "";
  let status: Status | undefined;
  let lastStatusAt = -Infinity;
  let operatorTopicAdvertised: boolean | undefined;
  let statusTopicListed: boolean | undefined;
  let transportWritable: boolean | undefined;
  let mapsKey = "";
  let advertised = false;
  let moving = false;
  let sequence = 0;
  let lastDriveAt = -Infinity;
  let manualRequested = false;
  let manualReleaseRequested = false;
  let stopRequested = false;
  let resumeRequested = false;
  let confirmDiscard = false;
  let activeTab: OperatorTab = "console";
  let fallbackScanAt = -Infinity;
  let fallbackLocalized: boolean | undefined;
  let knownTopics: ReadonlyArray<{ name: string }> = [];
  let subscribedKey = "";
  let subscribedTopics = new Set<string>();

  telemetry.setActive("navigation");
  headYaw.setActive(driveDock.open);

  const schemeQuery = root.ownerDocument.defaultView?.matchMedia?.("(prefers-color-scheme: light)");
  let hostScheme: "light" | "dark" | undefined;
  function applyTheme(): void {
    const theme = hostScheme ?? (schemeQuery?.matches ? "light" : "dark");
    if (root.dataset.theme !== theme) root.dataset.theme = theme;
  }
  schemeQuery?.addEventListener?.("change", applyTheme);
  applyTheme();

  const fresh = () => performance.now() - lastStatusAt <= staleAfterMs;
  const visible = () => document.visibilityState !== "hidden";
  const ownsManual = () => status?.manual === true && status.manualOwner === owner;
  const motionInhibited = () => status?.motionStopActive === true || stopRequested;
  const canPublish = () =>
    context.dataSourceProfile === "ros2" &&
    context.advertise !== undefined &&
    context.publish !== undefined;
  const manualDockActive = () => activeTab === "console" && driveDock.open;
  const keepaliveAllowed = () =>
    !motionInhibited() &&
    !manualReleaseRequested &&
    manualDockActive() &&
    fresh() &&
    canPublish() &&
    ownsManual() &&
    visible();

  function textIfChanged(target: HTMLElement, value: string): void {
    if (target.textContent !== value) target.textContent = value;
  }

  function hasPending(action: Action): boolean {
    return Array.from(pending.values()).some((entry) => entry.action === action);
  }

  function operationPending(): boolean {
    return Array.from(pending.values()).some(
      ({ action }) => action !== "robot_stop" && action !== "robot_resume" && action !== "nav_cancel",
    );
  }

  function report(message: string, error = false): void {
    textIfChanged(receiptElement, message);
    receiptElement.hidden = message === "";
    receiptElement.dataset.error = String(error);
  }

  function publishers(): boolean {
    if (!canPublish()) return false;
    if (!advertised) {
      const options = { datatypes };
      context.advertise?.(topics.command, stringSchema, options);
      context.advertise?.(topics.drive, stringSchema, options);
      advertised = true;
    }
    return true;
  }

  function write(topic: string, value: object): boolean {
    try {
      if (!publishers()) return false;
      context.publish?.(topic, { data: JSON.stringify(value) });
      return true;
    } catch (error) {
      report(`Send failed: ${String(error)}`, true);
      return false;
    }
  }

  function sendCommand(action: Action, name?: string): boolean {
    if (action !== "robot_stop" && action !== "robot_resume" && action !== "manual_stop" && !fresh()) {
      return false;
    }
    const id = identifier();
    const payload: Record<string, unknown> = { id, action };
    if (name !== undefined) payload.name = name;
    if (action === "manual_start" || action === "manual_stop") payload.owner = owner;
    if (action === "goal_send" && status?.goalStageToken) {
      payload.goal_stage_token = status.goalStageToken;
    }
    if (!write(topics.command, payload)) return false;
    const timeout =
      action === "robot_stop" || action === "robot_resume"
        ? 4000
        : action === "map_save" || action === "stop"
          ? 130_000
          : 35_000;
    pending.set(id, { action, deadline: performance.now() + timeout });
    if (action === "manual_start") manualRequested = true;
    if (action !== "robot_stop" && action !== "robot_resume") {
      report(`${actionLabels[action]} · Awaiting acknowledgement`);
    }
    return true;
  }

  let manualSpeedScale: DriveSpeedScale = defaultDriveSpeedScale;
  let feedRollers = false;
  let feedRollerRpm = defaultFeedRollerRpm;
  let feedFireHz = defaultFeedFireHz;
  let feedStepCounter = 0;
  const feedHoldPointers = new Map<number, "fire" | "unjam">();

  function activeFeedMode(): FeedHoldMode {
    const pointerModes = Array.from(feedHoldPointers.values());
    if (keys.has("KeyV") || pointerModes.includes("unjam")) return "unjam";
    if (feedRollers && (keys.has("KeyG") || pointerModes.includes("fire"))) return "fire";
    return "stop";
  }

  function sendDrive(drive: Drive, pan: CameraDirection = 0): boolean {
    const speed = status?.manualSpeedSupported === true ? { speed_scale: manualSpeedScale } : {};
    const body: Record<string, unknown> = {
      owner,
      seq: ++sequence,
      forward: drive.forward,
      left: drive.left,
      turn: drive.turn,
      ...speed,
    };
    if (status?.headPitchSupported === true) body.pitch = drive.pitch;
    if (status?.cameraPanSupported === true) body.camera_pan = pan;
    if (status?.feedControlSupported === true) {
      body.feed_rollers = feedRollers;
      body.feed_roller_rpm = feedRollerRpm;
      body.feed_indexer_rpm = feedFireHz * 6;
      body.feed_mode = activeFeedMode();
      body.feed_step = feedStepCounter;
    }
    if (write(topics.drive, body)) {
      lastDriveAt = performance.now();
      return true;
    }
    return false;
  }

  function clearInput(stopRollers = false): void {
    keys.clear();
    pointers.clear();
    feedHoldPointers.clear();
    if (stopRollers) feedRollers = false;
  }

  function release(stopRollers = true): void {
    clearInput(stopRollers);
    moving = false;
    if (ownsManual() && advertised) sendDrive(zeroDrive, 0);
  }

  function releaseManualControl(): void {
    if (manualRequested || ownsManual()) manualReleaseRequested = true;
    release();
    finishManualRelease();
  }

  function finishManualRelease(): void {
    if (!manualReleaseRequested || !fresh() || status?.busy || operationPending()) return;
    if (ownsManual()) sendCommand("manual_stop");
    else if (!manualRequested) manualReleaseRequested = false;
  }

  function held(key: MoveKey): boolean {
    return keys.has(key) || Array.from(pointers.values()).includes(key);
  }

  function panDirectionClear(pan: CameraDirection): boolean {
    if (pan === 0) return false;
    if (demoOnly) return status?.cameraPanSupported === true && !status.cameraPanInhibited;
    const { online, leftLimit, rightLimit } = headYaw.getHealth(500);
    return (
      status?.cameraPanSupported === true &&
      !status.cameraPanInhibited &&
      online === true &&
      leftLimit !== undefined &&
      rightLimit !== undefined &&
      (pan < 0 ? !leftLimit : !rightLimit)
    );
  }

  function panAllowed(pan: CameraDirection): boolean {
    return keepaliveAllowed() && document.hasFocus() && panDirectionClear(pan);
  }

  function driveAllowed(): boolean {
    return keepaliveAllowed() && status?.serial === true && document.hasFocus();
  }

  function sendCurrentDrive(): void {
    if (!driveAllowed()) {
      if (moving || keys.size > 0 || pointers.size > 0 || feedHoldPointers.size > 0 || feedRollers) {
        release(true);
      }
      if (keepaliveAllowed() && performance.now() - lastDriveAt >= keepaliveMs) {
        sendDrive(zeroDrive, 0);
      }
      return;
    }
    const forward = Number(held("KeyW")) - Number(held("KeyS"));
    const left = Number(held("KeyA")) - Number(held("KeyD"));
    const turn = Number(held("KeyQ")) - Number(held("KeyE"));
    const pitch = status?.headPitchSupported === true ? Number(held("KeyI")) - Number(held("KeyK")) : 0;
    const rawPan = (Number(held("KeyL")) - Number(held("KeyJ"))) as CameraDirection;
    const pan: CameraDirection =
      rawPan !== 0 && forward === 0 && left === 0 && turn === 0 && panAllowed(rawPan) ? rawPan : 0;
    const feedMode = activeFeedMode();
    const feedActive = status?.feedControlSupported === true && (feedRollers || feedMode !== "stop");

    if (forward === 0 && left === 0 && turn === 0 && pitch === 0 && pan === 0 && !feedActive) {
      if (moving || performance.now() - lastDriveAt >= keepaliveMs) {
        sendDrive(zeroDrive, 0);
        moving = false;
      }
      return;
    }
    if (sendDrive({ forward, left, turn, pitch }, pan)) {
      moving = true;
    } else {
      clearInput(true);
      moving = false;
    }
  }

  function ageLabel(ms: number | undefined): string {
    if (ms === undefined || !Number.isFinite(ms)) return "—";
    const clamped = Math.max(0, ms);
    return clamped < 1000 ? `${Math.round(clamped / 25) * 25} ms` : `${(clamped / 1000).toFixed(1)} s`;
  }

  function connectionHint(online: boolean, writable: boolean, noOperatorTopic: boolean): string {
    if (demoOnly) return "";
    if (noOperatorTopic) {
      return `No ${topics.status} topic on this connection. Connect Foxglove to ${operatorEndpoint}.`;
    }
    if (!online) {
      return status
        ? "Operator heartbeat stopped. Check SSH tunnel and nyush-foxglove.service."
        : `Waiting for operator at ${operatorEndpoint}.`;
    }
    if (!canPublish()) {
      return `Connection is read-only. Connect to ${operatorEndpoint}.`;
    }
    return writable ? "" : "Advertising operator command topics…";
  }

  function selectIdleTask(task: IdleTask): void {
    for (const button of taskButtons) {
      button.setAttribute("aria-pressed", String(button.dataset.task === task));
    }
    for (const pane of idlePanes) {
      pane.hidden = pane.dataset.idlePane !== task;
    }
  }

  function draw(): void {
    const now = performance.now();
    const online = fresh();
    const writable = online && canPublish() && advertised;
    const state = status;
    const mode = state?.mode ?? "idle";
    const phase = state?.phase ?? "idle";
    const idle = mode === "idle" && (phase === "idle" || phase === "ready" || phase === "fault");
    const mapping = mode === "map";
    const navigating = mode === "nav";
    const manual = state?.manual === true;
    const serial = state?.serial === true;
    const owned = ownsManual();
    const inhibited = motionInhibited();

    // Header: Operator connection & Stop/Resume
    const noOperatorTopic =
      !demoOnly && !online && (statusTopicListed === false || operatorTopicAdvertised === false);
    const healthText = demoOnly
      ? "Demo"
      : online
        ? writable
          ? "Live"
          : "Read-only"
        : noOperatorTopic
          ? "Not found"
          : state
            ? "Stale"
            : "Waiting";
    textIfChanged(healthElement, healthText);
    const healthChip = healthElement.parentElement!;
    healthChip.dataset.level = demoOnly
      ? "ready"
      : online
        ? writable
          ? "ready"
          : "warning"
        : noOperatorTopic
          ? "offline"
          : state
            ? "warning"
            : "idle";
    const connProblem = connectionHint(online, writable, noOperatorTopic);
    healthChip.title = connProblem || "Operator heartbeat live";

    // Hardware health chips & pitch gauge
    healthView.update({ online, demo: demoOnly, serial, health: state?.health });
    const chassisProblem = healthView.chassisProblem();
    pitchGauge.update(online && state?.health?.usb.fresh ? state.health.mcu?.pitch : undefined);

    // LiDAR freshness from operator status (zero PointCloud subscription in Console Mode!)
    const lidarLive =
      demoOnly
        ? true
        : state?.lidarLive !== undefined
          ? state.lidarLive
          : now - fallbackScanAt <= lidarStaleAfterMs;
    const lidarAge =
      state?.lidarAgeMs !== undefined
        ? state.lidarAgeMs
        : Number.isFinite(fallbackScanAt)
          ? now - fallbackScanAt
          : undefined;
    const sensorsPhase = state?.sensorsPhase;
    const sensorsRunning = state?.sensorsSupported === true && state.sensorsRunning;
    const sensorsStarting = sensorsPhase === "starting" || hasPending("sensors_start");
    const sensorsStopping = sensorsPhase === "stopping" || hasPending("sensors_stop");
    const stackStarting = (mapping || navigating) && phase === "starting";

    const lidarLabelText = demoOnly
      ? "Sim"
      : !online
        ? "—"
        : lidarLive
          ? "Live"
          : sensorsStarting || (stackStarting && !lidarLive)
            ? "Starting"
            : sensorsPhase === "fault"
              ? "Fault"
              : mode === "idle" && !sensorsRunning
                ? "Off"
                : "Waiting";
    textIfChanged(lidarElement, lidarLabelText);
    lidarElement.parentElement!.dataset.level = demoOnly
      ? "ready"
      : !online
        ? "idle"
        : lidarLive
          ? "ready"
          : sensorsPhase === "fault"
            ? "offline"
            : sensorsStarting || stackStarting
              ? "warning"
              : "idle";

    // Software E-Stop & Resume
    const stopActive = online && state?.motionStopActive === true;
    const stopPending = hasPending("robot_stop");
    const resumePending = hasPending("robot_resume") || resumeRequested;
    const stopSupported = !demoOnly && state?.motionStopSupported === true;
    robotStop.disabled = (!stopSupported && !demoOnly) || !canPublish() || stopPending || stopActive;
    robotResume.hidden = !stopActive;
    robotResume.disabled = !canPublish() || resumePending;
    const stopText = stopActive
      ? !state?.motionStopPublished
        ? "Stop retrying…"
        : serial
          ? "STOP HELD"
          : "STOP · No MCU"
      : stopPending
        ? "Stopping…"
        : inhibited
          ? "Stop unconfirmed"
          : "";
    textIfChanged(stopFeedback, stopText);
    stopFeedback.hidden = stopText === "";

    // Mission Card header & state-driven panes
    const processReady = writable && !state?.busy && !operationPending();
    textIfChanged(
      missionTitle,
      navigating ? `Nav · ${state?.map ?? ""}` : mapping ? `Map · ${state?.map ?? ""}` : "Mission",
    );
    textIfChanged(
      modeElement,
      !online ? "Offline" : phase === "external" ? "External" : navigating ? phase : mapping ? phase : "Idle",
    );
    modeElement.dataset.mode = online && (mapping || navigating) ? mode : "";
    modeElement.dataset.level = !online
      ? "idle"
      : phase === "fault"
        ? "offline"
        : phase === "ready"
          ? "ready"
          : phase === "starting" || phase === "saving" || phase === "stopping" || phase === "external"
            ? "warning"
            : "idle";

    // Inline LiDAR preview toggle (only when Idle and supported)
    const showLidarToggle = online && idle && state?.sensorsSupported === true && sensorsPhase !== "external";
    lidarToggle.hidden = !showLidarToggle;
    if (showLidarToggle) {
      const busyLidar = !processReady || sensorsStarting || sensorsStopping;
      const manualBlocks = manual && !state?.standaloneParallelSupported;
      lidarToggle.disabled = busyLidar || (!sensorsRunning && manualBlocks);
      lidarToggle.dataset.active = String(sensorsRunning);
      lidarToggle.dataset.level = sensorsRunning ? (lidarLive ? "ready" : "warning") : "idle";
      textIfChanged(
        lidarToggleLabel,
        sensorsStarting
          ? "Starting LiDAR…"
          : sensorsStopping
            ? "Stopping LiDAR…"
            : sensorsRunning
              ? "Stop LiDAR"
              : "LiDAR preview",
      );
    }

    const showCamToggle = online && state?.cameraSupported === true;
    cameraToggle.hidden = !showCamToggle;
    if (showCamToggle) {
      const camState = state?.cameraState;
      const camRunning = state?.cameraRunning === true || camState === "streaming" || camState === "starting";
      const camPending = hasPending("camera_start") || hasPending("camera_stop");
      const camNeedsSetup = camState === "permission_denied" || camState === "missing_driver";
      const camBusy = camState === "busy";
      const camNoDev = camState === "no_device";
      cameraToggle.disabled = !writable || camPending || (!camRunning && (camNeedsSetup || camBusy || camNoDev));
      cameraToggle.dataset.active = String(camRunning);
      cameraToggle.dataset.level =
        camState === "streaming"
          ? "ready"
          : camRunning || camNeedsSetup || camBusy
            ? "warning"
            : camNoDev || camState === "error"
              ? "offline"
              : "idle";
      textIfChanged(
        cameraToggleLabel,
        camPending
          ? camRunning
            ? "Stopping Cam…"
            : "Starting Cam…"
          : camState === "streaming"
            ? "Stop Cam"
            : camRunning
              ? "Cam starting…"
              : camNeedsSetup
                ? "Cam setup"
                : camBusy
                  ? "Cam busy"
                  : camNoDev
                    ? "No Cam"
                    : "Cam",
      );
      cameraToggle.title = state?.cameraUsbModel
        ? `${state.cameraUsbModel} (${camState ?? "idle"})`
        : "Hikrobot USB3 Vision camera";
    }

    // Inline Stop nav button in header during active nav
    const canEndSession = processReady && phase !== "external" && phase !== "stopping" && phase !== "saving";
    stopInline.hidden = !navigating;
    stopInline.disabled = !canEndSession;

    // Session status banner (only shown for warnings/faults/external/starting notes)
    let bannerText = "";
    let bannerLevel = "";
    if (!online && connProblem) {
      bannerText = connProblem;
      bannerLevel = noOperatorTopic ? "offline" : "warning";
    } else if (phase === "external") {
      bannerText = "A terminal session owns the ROS workspace. Stop it there before launching from Foxglove.";
      bannerLevel = "warning";
    } else if (phase === "fault") {
      bannerText = state?.message || "Active stack exited unexpectedly. Check Logger & RTT.";
      bannerLevel = "offline";
    } else if (state?.sensorsDiscovering) {
      bannerText = "Waiting for ROS LiDAR publishers to clear…";
      bannerLevel = "warning";
    }
    textIfChanged(sessionBanner, bannerText);
    sessionBanner.hidden = bannerText === "";
    sessionBanner.dataset.level = bannerLevel;

    // Show ONLY the active state's mission pane!
    paneIdle.hidden = mapping || navigating;
    paneNav.hidden = !navigating;
    paneMap.hidden = !mapping;

    // Maps dropdown sync
    const list = state?.maps ?? [];
    const newMapsKey = JSON.stringify(list);
    if (mapsKey !== newMapsKey) {
      const selected = mapSelect.value;
      mapsKey = newMapsKey;
      mapSelect.replaceChildren(
        ...list.map((name) => {
          const option = document.createElement("option");
          option.value = option.textContent = name;
          return option;
        }),
      );
      if (list.includes(selected)) mapSelect.value = selected;
    }

    const mapName = mapInput.value.trim();
    const validMap = /^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$/.test(mapName);
    navStart.disabled = !processReady || !idle || manual || !mapSelect.value || hasPending("nav_start");
    mapStart.disabled = !processReady || !idle || manual || !validMap || hasPending("map_start");
    idleHint.hidden = phase === "external";
    if (!idleHint.hidden) {
      textIfChanged(
        idleHint,
        !online
          ? `Waiting for NUC operator heartbeat at ${operatorEndpoint}.`
          : sensorsRunning && lidarLive
            ? "LiDAR preview live (10 Hz). In the 3D panel set display frame to base_link and enable /lidar/points_fused."
            : sensorsRunning || sensorsStarting
              ? "Starting dual MID-360 LiDAR drivers… waiting for fused frames."
              : "NUC connected (Idle). LiDAR & Nav are stopped — click LiDAR preview above or Start navigation to stream to the 3D panel.",
      );
    }

    // Active Navigation pane
    if (navigating) {
      const localized = state?.localized !== undefined ? state.localized : fallbackLocalized === true;
      const navReady = phase === "ready";
      pipeLidar.dataset.level = lidarLive ? "ready" : "warning";
      pipeIcp.dataset.level = localized ? "ready" : lidarLive ? "warning" : "idle";
      pipeNav2.dataset.level = navReady ? "ready" : localized ? "warning" : "idle";

      const goalState = state?.goal;
      const inFlight = goalInFlight(goalState);
      const goalFailed = goalState === "aborted" || goalState === "rejected";
      const stagedPoseText = state?.goalPose
        ? `${state.goalPose.x.toFixed(2)}, ${state.goalPose.y.toFixed(2)} m · ${Math.round(state.goalPose.yawDeg)}°`
        : state?.goalTarget;

      let goalDisplay = "No goal selected";
      let boxState = "idle";
      if (hasPending("nav_cancel") || goalState === "canceling") {
        goalDisplay = "Canceling goal…";
        boxState = "active";
      } else if (inFlight) {
        goalDisplay = `${goalLabels[goalState!] ?? goalState}${stagedPoseText ? ` · ${stagedPoseText}` : ""}`;
        boxState = "active";
      } else if (stagedPoseText) {
        goalDisplay = `Staged · ${stagedPoseText}`;
        boxState = "staged";
      } else if (goalState && goalState !== "idle") {
        goalDisplay = goalLabels[goalState] ?? goalState;
        boxState = goalFailed ? "failed" : goalState === "succeeded" ? "active" : "idle";
      }
      textIfChanged(goalElement, goalDisplay);
      goalBox.dataset.state = boxState;
      textIfChanged(
        goalSub,
        !localized ? "3D panel → 2D Pose Estimate" : "3D panel → 2D Pose",
      );

      const reasonParts: string[] = [];
      if (goalFailed && state?.goalReason) reasonParts.push(state.goalReason);
      if (goalFailed && chassisProblem) reasonParts.push(chassisProblem);
      const reasonText = reasonParts.join(" ");
      textIfChanged(goalReasonElement, reasonText);
      goalReasonElement.hidden = reasonText === "";

      const canExecute =
        processReady &&
        navReady &&
        serial &&
        !chassisProblem &&
        !manual &&
        !inhibited &&
        Boolean(state?.goalTarget) &&
        !inFlight;
      goalSend.disabled = !canExecute;
      navCancel.disabled = !writable || hasPending("nav_cancel") || (!inFlight && !state?.goalTarget);

      let blocker = "";
      if (inhibited) blocker = "Software motion stop is active. Press Resume in the top bar.";
      else if (chassisProblem) blocker = chassisProblem;
      else if (!serial) blocker = "Waiting for live chassis telemetry over USB.";
      else if (manual) blocker = "Release Drive control before executing an autonomous goal.";
      else if (!localized) blocker = "Waiting for ICP map lock. Use 2D Pose Estimate in the 3D panel if needed.";
      else if (!navReady) blocker = "Waiting for Nav2 action server to finish starting…";
      else if (!state?.goalTarget && !inFlight) blocker = "Click 2D Pose in the 3D panel to stage a destination.";
      textIfChanged(goalBlocker, blocker);
      goalBlocker.hidden = blocker === "";
    }

    // Active Mapping pane
    if (mapping) {
      const odomLive = state?.odomLive ?? phase === "ready";
      const saveReady = phase === "ready";
      mpipeLidar.dataset.level = lidarLive ? "ready" : "warning";
      mpipeOdom.dataset.level = odomLive ? "ready" : lidarLive ? "warning" : "idle";
      mpipeSave.dataset.level = saveReady ? "ready" : "idle";
      mapSave.disabled = !processReady || !saveReady;
      mapSaveStop.disabled = !canEndSession || !saveReady;
      discard.disabled = !canEndSession;
      if (discard.disabled) confirmDiscard = false;
      discard.setAttribute("aria-expanded", String(confirmDiscard));
      discardConfirmation.hidden = !confirmDiscard;
      discardConfirm.disabled = discard.disabled;
    }

    // Drive & Gimbal Card
    const sensorsBlockStandalone =
      state?.sensorsDiscovering === true ||
      (idle &&
        (sensorsStarting ||
          sensorsStopping ||
          (sensorsRunning && state?.standaloneParallelSupported !== true)));
    const manualAvailable = idle || (serial && (phase === "starting" || phase === "ready"));

    let manualMsg = "Ready to drive";
    let manualLevel = "ready";
    let manualDetail = "";
    if (!online) {
      manualMsg = noOperatorTopic ? "No operator on this endpoint" : state ? "Operator stale" : "Waiting for operator";
      manualLevel = noOperatorTopic ? "offline" : state ? "warning" : "idle";
      manualDetail = connProblem;
    } else if (!writable) {
      manualMsg = "Connection is read-only";
      manualLevel = "warning";
      manualDetail = connProblem;
    } else if (inhibited) {
      manualMsg = "Software motion stop active";
      manualLevel = "offline";
      manualDetail = "Press Resume in the top bar to re-enable motion.";
    } else if (chassisProblem && !idle) {
      manualMsg = "Chassis disabled";
      manualLevel = "offline";
      manualDetail = chassisProblem;
    } else if (manualReleaseRequested) {
      manualMsg = "Releasing control…";
      manualLevel = "pending";
    } else if (manualRequested && !owned) {
      manualMsg = "Acquiring control…";
      manualLevel = "pending";
      manualDetail = mode === "idle" ? "Starting chassis bridge…" : "Claiming direct teleop lease…";
    } else if (owned) {
      manualMsg = "Control held here";
      manualLevel = "active";
      manualDetail = "Hold W A S D / Q E (and J L / I K for head). Release keys to stop.";
    } else if (manual) {
      manualMsg = "Held by another console";
      manualLevel = "warning";
      manualDetail = "Expires 2.5 s after the other operator stops sending heartbeats.";
    } else if (sensorsBlockStandalone) {
      manualMsg = "Waiting for LiDAR transition";
      manualLevel = "warning";
    } else if (phase === "external") {
      manualMsg = "External session owns workspace";
      manualLevel = "warning";
    } else if (!manualAvailable) {
      manualMsg = !serial ? "Waiting for chassis telemetry" : "Session starting…";
      manualLevel = "warning";
    }

    textIfChanged(manualStatus, manualMsg);
    manualStatusBox.dataset.level = manualLevel;
    textIfChanged(manualHint, manualDetail);
    manualHint.hidden = manualDetail === "";

    const acquiring = manualRequested && !owned;
    const summaryText = owned
      ? "Held here"
      : acquiring
        ? "Acquiring"
        : manual
          ? "In use"
          : chassisProblem
            ? "Motor fault"
            : demoOnly
              ? "Sim"
              : !online
                ? "Offline"
                : serial
                  ? "Ready"
                  : "No MCU";
    textIfChanged(driveSummary, summaryText);
    driveSummary.dataset.level = owned
      ? "active"
      : acquiring
        ? "pending"
        : manual
          ? "warning"
          : chassisProblem
            ? "offline"
            : demoOnly || (online && serial)
              ? "ready"
              : online
                ? "offline"
                : "idle";

    manualStart.disabled =
      !manualDockActive() ||
      !processReady ||
      inhibited ||
      manualReleaseRequested ||
      manual ||
      !manualAvailable ||
      sensorsBlockStandalone;
    manualStop.disabled = !writable || !(owned || manualRequested) || manualReleaseRequested;

    const speedSupported = online && state?.manualSpeedSupported === true;
    const displayedSpeed = speedSupported ? manualSpeedScale : defaultDriveSpeedScale;
    const speedLocked = !manualDockActive() || !writable || !speedSupported;
    for (const button of speedButtons) {
      const checked = Number(button.dataset.speed) === displayedSpeed;
      button.setAttribute("aria-checked", String(checked));
      button.tabIndex = checked ? 0 : -1;
      button.disabled = speedLocked;
    }

    const showPitch = online && state?.headPitchSupported === true;
    const showPan = online && state?.cameraPanSupported === true;
    for (const b of pitchButtons) b.hidden = !showPitch;
    for (const b of panButtons) b.hidden = !showPan;
    headKeys.hidden = !showPitch && !showPan;
    keypad.dataset.noHead = String(headKeys.hidden);

    const allowChassis =
      manualDockActive() && writable && owned && serial && !inhibited && !manualReleaseRequested;
    for (const button of movement) {
      const key = button.dataset.key as MoveKey;
      const headType = button.dataset.head;
      if (headType === "pan") {
        const dir: CameraDirection = key === "KeyJ" ? -1 : 1;
        button.disabled = !allowChassis || !panDirectionClear(dir);
      } else {
        button.disabled = !allowChassis;
      }
      button.dataset.held = String(held(key));
    }

    const showFeed = online && state?.feedControlSupported === true;
    feedStrip.hidden = !showFeed;
    if (showFeed) {
      const mcu = state?.health?.usb.fresh ? state.health.mcu : undefined;
      const fs = mcu?.feedState;
      const healthKnown = mcu !== undefined && fs !== undefined;
      const feedOnline = mcu
        ? mcu.feed.indexer === true && mcu.feed.roller_left === true && mcu.feed.roller_right === true
        : false;
      const mcuUsbSupported = fs ? fs.usbSupported : false;
      const stalled = fs?.stalled === true;
      const inhibitedFeed = fs?.inhibited === true;
      const canFeed = allowChassis && healthKnown && mcuUsbSupported && feedOnline;
      if (!canFeed) {
        if (feedRollers) feedRollers = false;
        feedHoldPointers.clear();
        for (const k of feedKeys) keys.delete(k);
      }

      let badgeText = "Idle";
      let badgeLevel = "idle";
      if (!healthKnown) {
        badgeText = "No health";
        badgeLevel = "offline";
      } else if (!mcuUsbSupported) {
        badgeText = "Flash MCU";
        badgeLevel = "warning";
      } else if (!feedOnline) {
        badgeText = "Motor off";
        badgeLevel = "offline";
      } else if (stalled) {
        badgeText = "Stalled · Unjam";
        badgeLevel = "warning";
      } else if (activeFeedMode() === "unjam") {
        badgeText = "Unjamming";
        badgeLevel = "warning";
      } else if (inhibitedFeed) {
        badgeText = `Inhibited · ${fs?.rollerRpm ?? 0} rpm`;
        badgeLevel = "warning";
      } else if (activeFeedMode() === "fire" || (fs?.indexerOn && fs.mode === "speed")) {
        badgeText = `Firing ${feedFireHz}Hz · ${fs?.rollerRpm ?? feedRollerRpm} rpm`;
        badgeLevel = "active";
      } else if (fs?.rollersOn || feedRollers) {
        badgeText = `Rollers ${fs?.rollerRpm ?? feedRollerRpm} rpm`;
        badgeLevel = "ready";
      } else if (fs && fs.stepsDone > 0) {
        badgeText = `Idle · ${fs.stepsDone} steps`;
      }
      textIfChanged(feedBadge, badgeText);
      feedBadge.dataset.level = badgeLevel;

      const feedSlidersLocked = !manualDockActive() || !writable;
      if (feedRpmRange.value !== String(feedRollerRpm)) feedRpmRange.value = String(feedRollerRpm);
      feedRpmRange.disabled = feedSlidersLocked;
      textIfChanged(feedRpmVal, `${feedRollerRpm} rpm`);
      for (const button of feedRpmButtons) {
        const checked = Number(button.dataset.feedRpm) === feedRollerRpm;
        button.setAttribute("aria-checked", String(checked));
        button.tabIndex = checked ? 0 : -1;
        button.disabled = feedSlidersLocked;
      }

      if (feedHzRange.value !== String(feedFireHz)) feedHzRange.value = String(feedFireHz);
      feedHzRange.disabled = feedSlidersLocked;
      textIfChanged(feedHzVal, `${feedFireHz} Hz · ${feedFireHz * 6} rpm`);
      for (const button of feedHzButtons) {
        const checked = Number(button.dataset.feedHz) === feedFireHz;
        button.setAttribute("aria-checked", String(checked));
        button.tabIndex = checked ? 0 : -1;
        button.disabled = feedSlidersLocked;
      }

      feedRollersBtn.disabled = !canFeed;
      feedRollersBtn.dataset.active = String(feedRollers);
      textIfChanged(feedRollersLabel, feedRollers ? `Rollers ON` : "Rollers OFF");
      feedStepBtn.disabled = !canFeed || !feedRollers || stalled;
      feedFireBtn.disabled = !canFeed || !feedRollers || stalled;
      feedFireBtn.dataset.held = String(activeFeedMode() === "fire");
      feedUnjamBtn.disabled = !canFeed;
      feedUnjamBtn.dataset.held = String(activeFeedMode() === "unjam");
    }

    keyboard.disabled = !allowChassis;
    const armed = allowChassis && document.hasFocus() && root.contains(root.ownerDocument.activeElement);
    keyboard.dataset.armed = String(armed);
    textIfChanged(
      keyboardLabel,
      !allowChassis
        ? "Acquire control to arm keyboard"
        : armed
          ? showFeed
            ? "Keyboard armed · W A S D / Q E / J L / I K · R rollers · F shot · G fire"
            : "Keyboard armed · hold W A S D / Q E / J L / I K"
          : "Click panel to arm keyboard",
    );

    // Stream diagnostics inside collapsible details
    if (runtimeDetails.open) {
      textIfChanged(diagSource, context.dataSourceProfile?.toUpperCase() ?? "Disconnected");
      textIfChanged(diagHeartbeat, Number.isFinite(lastStatusAt) ? ageLabel(now - lastStatusAt) : "—");
      textIfChanged(diagLidar, lidarLive ? `Live (${ageLabel(lidarAge)})` : lidarLabelText);
      textIfChanged(diagLease, owned ? "This console" : manual ? "Another console" : "Free");
    }

    // Logger workspace
    loggerStart.disabled = !processReady || state?.logger === true || state?.loggerAttached === true;
    loggerStop.disabled = !processReady || state?.logger !== true;
    textIfChanged(loggerStatus, online && state?.loggerAttached ? "RTT connected" : "Waiting for RTT");
    if (activeTab === "logs") {
      logWorkspace.update({
        attached: online && state?.loggerAttached === true,
        mode: demoOnly ? "demo" : "live",
        logCount: logLines.length,
      });
    }
  }

  function tick(): void {
    observeTransport();
    sendCurrentDrive();
    const now = performance.now();
    for (const [id, command] of pending) {
      if (now > command.deadline) {
        pending.delete(id);
        if (command.action === "manual_start") manualRequested = false;
        if (command.action === "robot_resume") resumeRequested = false;
        if (command.action !== "robot_stop" && command.action !== "robot_resume") {
          report(`${actionLabels[command.action]} · Timed out`, true);
        }
      }
    }
    draw();
  }

  function invalidateOperator(): void {
    if (status?.motionStopActive) stopRequested = true;
    if (manualRequested || ownsManual()) manualReleaseRequested = true;
    status = undefined;
    lastStatusAt = -Infinity;
    fallbackScanAt = -Infinity;
    fallbackLocalized = undefined;
    resumeRequested = false;
    subscribedKey = "";
    if (advertised) {
      try {
        context.unadvertise?.(topics.drive);
        context.unadvertise?.(topics.command);
      } catch {
        // Ignore unadvertise errors on a closed socket
      }
      advertised = false;
    }
    for (const [id, { action }] of pending) {
      if (action !== "manual_start" && action !== "robot_stop" && action !== "robot_resume") {
        pending.delete(id);
      }
    }
    release();
    headYaw.reset();
    telemetry.reset();
    report("");
  }

  function observeTransport(): void {
    const writable = canPublish();
    if (transportWritable !== undefined && transportWritable !== writable) invalidateOperator();
    transportWritable = writable;
  }

  function acceptStatus(message: Status): void {
    const wasOwner = ownsManual();
    const wasStopped = status?.motionStopActive === true;
    const modeChanged = message.mode !== status?.mode;
    status = message;
    lastStatusAt = performance.now();

    if (message.motionStopActive) {
      stopRequested = false;
      if (!wasStopped) release();
    } else if (wasStopped) {
      resumeRequested = false;
    }

    if (!advertised && canPublish()) {
      try {
        publishers();
      } catch (error) {
        report(`Could not advertise operator topics: ${String(error)}`, true);
      }
    }

    if (wasOwner && !ownsManual()) {
      release();
      manualRequested = false;
    }

    for (const receipt of message.receipts) {
      const command = pending.get(receipt.id);
      if (command) {
        pending.delete(receipt.id);
        if (command.action === "manual_start" || (command.action === "manual_stop" && receipt.ok)) {
          manualRequested = false;
        }
        if (command.action === "robot_resume") resumeRequested = false;
        report(`${actionLabels[command.action]} · ${receipt.message}`, !receipt.ok);
      }
    }

    if (modeChanged) subscribeToInputs(knownTopics);
    finishManualRelease();
  }

  // Zero-storm deterministic subscription manager: NEVER subscribes to PointCloud2, CustomMsg, or TF!
  function subscribeToInputs(available: ReadonlyArray<{ name: string }>): void {
    knownTopics = available;
    const names = new Set(available.map((t) => t.name));
    const desired = new Set<string>([topics.status, topics.log]);

    // Subscribe to lightweight RTT + Head Yaw topics only when relevant
    if (activeTab === "logs" || driveDock.open) {
      for (const topic of rttTopics) {
        if (names.has(topic)) desired.add(topic);
      }
    }
    if (activeTab === "console" && driveDock.open) {
      for (const topic of headYawHealthTopics) {
        if (names.has(topic)) desired.add(topic);
      }
    }
    // Lightweight fallback ONLY when talking to an older operator without lidar_live/localized in status
    if (status === undefined || status.lidarLive === undefined) {
      if (names.has(fallbackScanTopic)) desired.add(fallbackScanTopic);
    }
    if (status?.mode === "nav" && status.localized === undefined) {
      if (names.has(fallbackLocalizedTopic)) desired.add(fallbackLocalizedTopic);
    }

    const sorted = Array.from(desired).sort();
    const key = sorted.join("\n");
    if (key === subscribedKey) return;
    subscribedKey = key;
    subscribedTopics = desired;
    context.subscribe(sorted.map((topic) => ({ topic })));
  }

  function selectTab(button: HTMLButtonElement): void {
    const next = button.dataset.tab as OperatorTab;
    if (activeTab === "console" && next !== activeTab && (manualRequested || ownsManual())) {
      releaseManualControl();
    }
    activeTab = next;
    for (const content of tabContents) {
      content.hidden = content.id !== button.getAttribute("aria-controls");
    }
    telemetry.setActive(next === "logs" ? "logs" : "navigation");
    headYaw.setActive(next === "console" && driveDock.open);
    subscribeToInputs(knownTopics);
    if (next === "logs") renderLogs();
    for (const tab of tabs) {
      const selected = tab === button;
      tab.setAttribute("aria-selected", String(selected));
      tab.tabIndex = selected ? 0 : -1;
    }
    draw();
  }

  function renderLogs(): void {
    const sources = Array.from(new Set(logLines.map((entry) => entry.source))).sort();
    const sourcesKey = JSON.stringify(sources);
    if (sourcesKey !== logSourcesKey) {
      logSourcesKey = sourcesKey;
      const selected = logSource.value;
      logSource.replaceChildren(
        new Option("All sources", ""),
        ...sources.map((source) => new Option(source, source)),
      );
      if (sources.includes(selected)) logSource.value = selected;
    }
    const query = logSearch.value.trim().toLowerCase();
    const sourceFilter = logSource.value;
    const severity = logWorkspace.severity();
    const lines = logLines.filter(
      ({ source, message }) =>
        (!sourceFilter || source === sourceFilter) &&
        (severity === "all" || detectLoggerSeverity(message) === severity) &&
        `${source} ${message}`.toLowerCase().includes(query),
    );
    textIfChanged(logCount, `${lines.length} ${lines.length === 1 ? "entry" : "entries"}`);

    const displayed = document.createDocumentFragment();
    if (lines.length === 0) {
      const message = document.createElement("p");
      message.className = "log-empty";
      message.textContent =
        query || sourceFilter || severity !== "all" ? "No matching log entries" : "Waiting for log entries";
      displayed.append(message);
    } else {
      for (const event of lines) {
        const row = document.createElement("div");
        row.className = "log-line";
        row.dataset.severity = detectLoggerSeverity(event.message);
        const time = document.createElement("span");
        time.className = "log-time";
        time.textContent = event.time;
        const source = document.createElement("span");
        source.className = "log-origin";
        source.textContent = event.source;
        const message = document.createElement("span");
        message.textContent = event.message;
        row.append(time, source, message);
        displayed.append(row);
      }
    }
    const scroll = logElement.scrollTop;
    logElement.replaceChildren(displayed);
    logElement.scrollTop = logFollow.checked ? logElement.scrollHeight : scroll;
  }

  // Event bindings
  for (const [index, tab] of tabs.entries()) {
    tab.addEventListener("click", () => selectTab(tab));
    tab.addEventListener("keydown", (event) => {
      let next: number;
      switch (event.key) {
        case "ArrowLeft":
          next = (index + tabs.length - 1) % tabs.length;
          break;
        case "ArrowRight":
          next = (index + 1) % tabs.length;
          break;
        case "Home":
          next = 0;
          break;
        case "End":
          next = tabs.length - 1;
          break;
        default:
          return;
      }
      event.preventDefault();
      selectTab(tabs[next]!);
      tabs[next]!.focus();
    });
  }

  for (const button of taskButtons) {
    button.addEventListener("click", () => selectIdleTask(button.dataset.task as IdleTask));
  }

  for (const button of demoScenarioButtons) {
    button.addEventListener("click", () => {
      const scenario = button.dataset.scenario as DemoScenario;
      for (const b of demoScenarioButtons) b.setAttribute("aria-pressed", String(b === button));
      onDemoScenario?.(scenario);
    });
  }

  logSearch.addEventListener("input", renderLogs);
  logSource.addEventListener("change", renderLogs);
  logFollow.addEventListener("change", () => {
    if (logFollow.checked) logElement.scrollTop = logElement.scrollHeight;
  });
  mapInput.addEventListener("input", draw);
  mapSelect.addEventListener("change", draw);
  runtimeDetails.addEventListener("toggle", draw);

  function bindCommand(button: HTMLButtonElement, action: Action, name?: () => string): void {
    button.addEventListener("click", () => {
      if (button.disabled) return;
      sendCommand(action, name?.());
      draw();
    });
  }

  bindCommand(mapStart, "map_start", () => mapInput.value.trim());
  bindCommand(mapSave, "map_save");
  bindCommand(navStart, "nav_start", () => mapSelect.value);
  bindCommand(goalSend, "goal_send");
  bindCommand(navCancel, "nav_cancel");
  bindCommand(manualStart, "manual_start");
  bindCommand(loggerStart, "logger_start");
  bindCommand(loggerStop, "logger_stop");

  lidarToggle.addEventListener("click", () => {
    if (lidarToggle.disabled) return;
    sendCommand(status?.sensorsRunning ? "sensors_stop" : "sensors_start");
    draw();
  });

  cameraToggle.addEventListener("click", () => {
    if (cameraToggle.disabled) return;
    sendCommand(status?.cameraRunning ? "camera_stop" : "camera_start");
    draw();
  });

  robotStop.addEventListener("click", () => {
    if (robotStop.disabled) return;
    stopRequested = true;
    sendCommand("robot_stop");
    release();
    draw();
  });

  robotResume.addEventListener("click", () => {
    if (robotResume.disabled) return;
    resumeRequested = true;
    sendCommand("robot_resume");
    draw();
  });

  stopInline.addEventListener("click", () => {
    if (stopInline.disabled) return;
    release();
    sendCommand("stop");
    draw();
  });

  mapSaveStop.addEventListener("click", () => {
    if (mapSaveStop.disabled) return;
    release();
    sendCommand("stop");
    draw();
  });

  discard.addEventListener("click", () => {
    if (discard.disabled) return;
    confirmDiscard = !confirmDiscard;
    draw();
    if (confirmDiscard) discardCancel.focus();
  });
  discardConfirm.addEventListener("click", () => {
    if (confirmDiscard && !discardConfirm.disabled) {
      confirmDiscard = false;
      release();
      sendCommand("discard");
      draw();
    }
  });
  discardCancel.addEventListener("click", () => {
    confirmDiscard = false;
    draw();
    discard.focus();
  });

  driveDock.addEventListener("toggle", () => {
    headYaw.setActive(activeTab === "console" && driveDock.open);
    if (!driveDock.open && activeTab === "console" && (manualRequested || ownsManual())) {
      releaseManualControl();
    }
    subscribeToInputs(knownTopics);
    draw();
  });

  manualStop.addEventListener("click", () => {
    if (manualStop.disabled) return;
    releaseManualControl();
    draw();
  });

  for (const [index, button] of speedButtons.entries()) {
    const choose = (target: HTMLButtonElement) => {
      const selection = driveSpeedScales.find((scale) => scale === Number(target.dataset.speed));
      if (!target.disabled && manualDockActive() && fresh() && status?.manualSpeedSupported && selection) {
        manualSpeedScale = selection;
      }
      draw();
    };
    button.addEventListener("click", () => choose(button));
    button.addEventListener("keydown", (event) => {
      const step =
        event.key === "ArrowRight" || event.key === "ArrowDown"
          ? 1
          : event.key === "ArrowLeft" || event.key === "ArrowUp"
            ? -1
            : 0;
      if (step === 0) return;
      event.preventDefault();
      const next = speedButtons[(index + step + speedButtons.length) % speedButtons.length]!;
      choose(next);
      next.focus();
    });
  }

  for (const button of movement) {
    button.addEventListener("pointerdown", (event) => {
      if (event.button !== 0 || button.disabled) return;
      event.preventDefault();
      root.focus({ preventScroll: true });
      try {
        button.setPointerCapture(event.pointerId);
      } catch {
        // Ignore capture rejection
      }
      pointers.set(event.pointerId, button.dataset.key as MoveKey);
      tick();
    });
    const endPointer = (event: PointerEvent) => {
      if (pointers.delete(event.pointerId)) tick();
    };
    button.addEventListener("pointerup", endPointer);
    button.addEventListener("pointercancel", endPointer);
    button.addEventListener("lostpointercapture", endPointer);
  }

  const setFeedRollerRpm = (next: number) => {
    const clamped = Math.max(feedRollerRpmMin, Math.min(feedRollerRpmMax, Math.round(next / 100) * 100));
    feedRollerRpm = clamped;
    if (feedRollers && driveAllowed()) sendDrive(zeroDrive, 0);
    draw();
  };
  const setFeedFireHz = (next: number) => {
    const clamped = Math.max(feedFireHzMin, Math.min(feedFireHzMax, Math.round(next)));
    feedFireHz = clamped;
    if (feedRollers && driveAllowed()) sendDrive(zeroDrive, 0);
    draw();
  };

  feedRpmRange.addEventListener("input", () => {
    if (!feedRpmRange.disabled) setFeedRollerRpm(Number(feedRpmRange.value));
  });
  feedHzRange.addEventListener("input", () => {
    if (!feedHzRange.disabled) setFeedFireHz(Number(feedHzRange.value));
  });

  for (const button of feedRpmButtons) {
    button.addEventListener("click", () => {
      const rpm = feedRollerPresets.find((value) => value === Number(button.dataset.feedRpm));
      if (!button.disabled && rpm) setFeedRollerRpm(rpm);
    });
  }
  for (const button of feedHzButtons) {
    button.addEventListener("click", () => {
      const hz = feedFireHzPresets.find((value) => value === Number(button.dataset.feedHz));
      if (!button.disabled && hz) setFeedFireHz(hz);
    });
  }

  feedRollersBtn.addEventListener("click", () => {
    if (feedRollersBtn.disabled || !driveAllowed()) return;
    root.focus({ preventScroll: true });
    feedRollers = !feedRollers;
    tick();
  });

  feedStepBtn.addEventListener("click", () => {
    if (feedStepBtn.disabled || !driveAllowed() || !feedRollers) return;
    root.focus({ preventScroll: true });
    feedStepCounter += 1;
    sendDrive(zeroDrive, 0);
    draw();
  });

  for (const [button, mode] of [
    [feedFireBtn, "fire"],
    [feedUnjamBtn, "unjam"],
  ] as const) {
    button.addEventListener("pointerdown", (event) => {
      if (event.button !== 0 || button.disabled) return;
      event.preventDefault();
      root.focus({ preventScroll: true });
      try {
        button.setPointerCapture(event.pointerId);
      } catch {
        return; // Do not arm dead-man hold if pointer capture was rejected
      }
      feedHoldPointers.set(event.pointerId, mode);
      tick();
    });
    const endFeedPointer = (event: PointerEvent) => {
      if (feedHoldPointers.delete(event.pointerId)) tick();
    };
    button.addEventListener("pointerup", endFeedPointer);
    button.addEventListener("pointercancel", endFeedPointer);
    button.addEventListener("lostpointercapture", endFeedPointer);
  }
  const endWindowFeedPointer = (event: PointerEvent) => {
    if (feedHoldPointers.delete(event.pointerId)) tick();
  };
  window.addEventListener("pointerup", endWindowFeedPointer);
  window.addEventListener("pointercancel", endWindowFeedPointer);

  keyboard.addEventListener("click", () => {
    root.focus({ preventScroll: true });
    draw();
  });

  root.tabIndex = -1;
  const typing = (target: EventTarget | null): boolean =>
    target instanceof HTMLElement &&
    (target.isContentEditable || ["INPUT", "SELECT", "TEXTAREA"].includes(target.tagName));

  root.addEventListener("keydown", (event) => {
    if (event.key === "Escape") {
      if (confirmDiscard) {
        confirmDiscard = false;
        draw();
      } else if (healthView.isOpen()) {
        healthView.close();
      }
      return;
    }
    if (
      (!moveKeys.has(event.code) && !feedKeys.has(event.code) && event.code !== "Space") ||
      typing(event.target) ||
      event.altKey ||
      event.ctrlKey ||
      event.metaKey
    ) {
      return;
    }
    event.preventDefault();
    event.stopPropagation();
    if (event.repeat || !driveAllowed()) return;
    if (event.code === "KeyR") {
      if (status?.feedControlSupported && !feedRollersBtn.disabled) {
        feedRollers = !feedRollers;
        tick();
      }
      return;
    }
    if (event.code === "KeyF") {
      if (status?.feedControlSupported && !feedStepBtn.disabled && feedRollers) {
        feedStepCounter += 1;
        sendDrive(zeroDrive, 0);
        draw();
      }
      return;
    }
    if (event.code !== "Space") keys.add(event.code);
    tick();
  });

  root.addEventListener("keyup", (event) => {
    // Always remove an already-held key even if focus moved to an editable control.
    if (keys.delete(event.code)) {
      tick();
      return;
    }
    if ((!moveKeys.has(event.code) && !feedKeys.has(event.code) && event.code !== "Space") || typing(event.target)) {
      return;
    }
    event.preventDefault();
    event.stopPropagation();
    if (event.code === "Space") release(true);
    tick();
  });

  root.addEventListener("focusin", draw);
  root.addEventListener("focusout", (event) => {
    if (!(event.relatedTarget instanceof Node && root.contains(event.relatedTarget))) {
      // Stop movement & hold-to-fire on panel blur; keep rollers while window/lease active.
      release(false);
      draw();
    }
  });
  const onBlur = () => release(true);
  window.addEventListener("blur", onBlur);
  const onVisibility = () => {
    if (!visible()) release(true);
  };
  document.addEventListener("visibilitychange", onVisibility);

  context.watch("currentFrame");
  context.watch("topics");
  context.watch("didSeek");
  context.watch("colorScheme");
  subscribeToInputs([]);

  context.onRender = (renderState, done) => {
    try {
      if (renderState.colorScheme && renderState.colorScheme !== hostScheme) {
        hostScheme = renderState.colorScheme;
        applyTheme();
      }
      observeTransport();
      let logged = false;
      if (renderState.didSeek) {
        invalidateOperator();
        logLines.length = 0;
        logged = true;
      }
      if (renderState.topics) {
        const statusAvailable = renderState.topics.some(({ name }) => name === topics.status);
        statusTopicListed = renderState.topics.length > 0 ? statusAvailable : undefined;
        if (operatorTopicAdvertised && !statusAvailable) invalidateOperator();
        if (operatorTopicAdvertised !== undefined || statusAvailable) {
          operatorTopicAdvertised = statusAvailable;
        }
        subscribeToInputs(renderState.topics);
      }

      const events = renderState.currentFrame ?? [];
      for (const event of events) {
        if (event.topic !== topics.status || operatorTopicAdvertised === false) continue;
        const message = jsonMessage(event.message);
        const incoming = message && readStatus(message);
        if (incoming) acceptStatus(incoming);
      }
      for (const event of events) {
        if (event.topic === topics.log) {
          const message = jsonMessage(event.message);
          if (typeof message?.text !== "string") continue;
          const time = new Date(
            event.receiveTime.sec * 1000 + event.receiveTime.nsec / 1e6,
          ).toLocaleTimeString("en-GB", { hour12: false });
          logLines.push({
            time,
            source: asText(message.source) ?? "operator",
            message: message.text.slice(0, 500),
          });
          if (logLines.length > 200) logLines.shift();
          logged = true;
          continue;
        }
        if (!subscribedTopics.has(event.topic)) continue;
        if (event.topic === fallbackScanTopic) {
          fallbackScanAt = performance.now();
          continue;
        }
        if (event.topic === fallbackLocalizedTopic) {
          const ready = record(event.message)?.data;
          if (typeof ready === "boolean") fallbackLocalized = ready;
          continue;
        }
        const demoTime = demoOnly
          ? performance.now() - (Date.now() - event.receiveTime.sec * 1000 - event.receiveTime.nsec / 1e6)
          : undefined;
        telemetry.ingest(event.topic, event.message, demoTime);
        headYaw.ingest(event.topic, event.message);
      }

      if (logged && activeTab === "logs") renderLogs();
      draw();
    } finally {
      done();
    }
  };

  const timer = window.setInterval(tick, 50);
  draw();

  return () => {
    window.clearInterval(timer);
    telemetry.destroy();
    logWorkspace.destroy();
    release();
    headYaw.destroy();
    if (manualRequested || ownsManual()) sendCommand("manual_stop");
    window.removeEventListener("blur", onBlur);
    document.removeEventListener("visibilitychange", onVisibility);
    schemeQuery?.removeEventListener?.("change", applyTheme);
    context.onRender = undefined;
    context.unsubscribeAll();
    if (advertised) {
      context.unadvertise?.(topics.drive);
      context.unadvertise?.(topics.command);
    }
    root.remove();
    style.remove();
  };
}

export function activate(context: ExtensionContext): void {
  context.registerPanel({ name: "NYUSH Sentry Console", initPanel });
  // Preserve the type ID used by existing layouts.
  context.registerPanel({ name: "NYUSH Sentry 操作台", initPanel });
  context.registerPanel({ name: "NYUSH Hikrobot Camera", initPanel: initHikCameraPanel });
}

export function mountOfflineDemo(panelElement: HTMLElement): () => void {
  const demo = createDemoTransport(panelElement);
  const cleanup = initPanel(demo.context, true, demo.setScenario);
  const timer = demo.start();
  return () => {
    window.clearInterval(timer);
    cleanup();
  };
}
