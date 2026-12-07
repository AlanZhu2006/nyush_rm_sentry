import type { ExtensionContext, PanelExtensionContext } from "@foxglove/extension";
import { ros2humble } from "@foxglove/rosmsg-msgs-common";

import { panelStyle } from "./style";
import { createDemoTransport } from "./demoTransport";
import { createMapWorkspace, liveCloudTopics, liveTransformTopics, mappingScanTopic, navigationGridTopic } from "./mapWorkspace";
import type { LiveCloudLayer, LiveMapPose, MapDisplayPreferences } from "./mapWorkspace";
import { fusedTopic, primaryRawTopic, secondaryRawTopic } from "./liveCloud";
import { detectLoggerSeverity, loggerWorkspaceMarkup, mountLoggerWorkspace } from "./loggerWorkspace";
import { createHeadYawView, headYawHealthTopics } from "./headYaw";
import { createCameraPanView } from "./cameraPan";
import { createHealthView, createPitchGauge, parseHealth, type Health } from "./health";
import { createTelemetryView, rttTopics } from "./telemetry";

const topics = {
  command: "/sentry/operator/command",
  drive: "/sentry/operator/drive",
  status: "/sentry/operator/status",
  log: "/sentry/operator/log",
  goal: "/sentry/operator/goal",
  initialPose: "/sentry/operator/initialpose",
};
const stringSchema = "std_msgs/msg/String";
const poseSchema = "geometry_msgs/msg/PoseStamped";
const estimateSchema = "geometry_msgs/msg/PoseWithCovarianceStamped";
const messageNames = [
  "std_msgs/String",
  "std_msgs/Header",
  "geometry_msgs/Pose",
  "geometry_msgs/Point",
  "geometry_msgs/Quaternion",
  "geometry_msgs/PoseStamped",
  "geometry_msgs/PoseWithCovariance",
  "geometry_msgs/PoseWithCovarianceStamped",
  "builtin_interfaces/Time",
] as const satisfies readonly (keyof typeof ros2humble)[];
const datatypes = new Map(messageNames.flatMap((name) => {
  const definition = ros2humble[name];
  return [[name, definition], [name.replace("/", "/msg/"), definition]] as const;
}));
const staleAfterMs = 1500;
const keepaliveMs = 250;
const lidarStaleAfterMs = 2500;
const lidarTopics = ["/scan", ...liveCloudTopics];
const scanAndTransforms = [mappingScanTopic, ...liveTransformTopics];
const localizationReadyTopic = "/icp_probe/ready";
const cloudRoutes = {
  primary: [primaryRawTopic, "/lidar/points_primary"],
  secondary: [secondaryRawTopic, "/lidar/points_secondary"],
  fused: [fusedTopic],
} as const;

type OperatorTab = "navigation" | "logs";
type DemoGoal = { x: number; y: number; yaw: number };
type SceneMode = "navigation" | "mapping";

type Action =
  | "map_start"
  | "map_save"
  | "nav_start"
  | "goal_send"
  | "nav_cancel"
  | "robot_stop"
  | "sensors_start"
  | "sensors_stop"
  | "stop"
  | "discard"
  | "manual_start"
  | "manual_stop"
  | "logger_start"
  | "logger_stop";
type MoveKey = "KeyW" | "KeyA" | "KeyS" | "KeyD" | "KeyQ" | "KeyE" | "KeyI" | "KeyK" | "KeyJ" | "KeyL";
type Receipt = { id: string; ok: boolean; message: string };
type Status = {
  mode: "idle" | "map" | "nav";
  phase: string;
  map: string | null;
  maps: string[];
  goal: string | null;
  goalTarget: string | null;
  goalStageToken: string | null | undefined;
  /* Plain-language reason the last goal failed (operator maps Nav2 warnings). */
  goalReason: string | null;
  health: Health | undefined;
  manual: boolean;
  manualOwner: string | null;
  manualSpeedSupported: boolean;
  headPitchSupported: boolean;
  cameraPanSupported: boolean;
  cameraPanInhibited: boolean;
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
type GoalAwaitingStatus = { token: string; x: number; y: number; previousTarget: string | null; deadline: number };
/* pitch: +1 tilts the head up. The MCU keeps it inside the calibrated stops. */
type Drive = { forward: number; left: number; turn: number; pitch: number };
type CameraDirection = -1 | 0 | 1;
const zeroDrive: Drive = { forward: 0, left: 0, turn: 0, pitch: 0 };
const driveSpeedScales = [0.20, 0.35, 0.50] as const;
type DriveSpeedScale = (typeof driveSpeedScales)[number];
const defaultDriveSpeedScale: DriveSpeedScale = 0.50;
const moveKeys = new Set<string>(["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "KeyI", "KeyK", "KeyJ", "KeyL"]);
const actionLabels: Record<Action, string> = {
  map_start: "Start mapping",
  map_save: "Save map",
  nav_start: "Start navigation",
  goal_send: "Execute goal",
  nav_cancel: "Cancel goal",
  robot_stop: "Stop robot",
  sensors_start: "Start LiDAR",
  sensors_stop: "Stop LiDAR",
  stop: "Stop session",
  discard: "Discard unsaved map",
  manual_start: "Acquire chassis control",
  manual_stop: "Release chassis control",
  logger_start: "Start RTT logging",
  logger_stop: "Stop RTT logging",
};
const sensorsPhaseLabels = {
  idle: "Stopped",
  starting: "Starting",
  ready: "Running",
  stopping: "Stopping",
  fault: "Fault",
  external: "Externally managed",
} as const;
type SensorsPhase = keyof typeof sensorsPhaseLabels;

const modeLabels = { idle: "Idle", map: "Mapping", nav: "Navigation" };
const goalLabels: Record<string, string> = {
  sending: "Sending goal…", active: "Driving to goal…", canceling: "Canceling goal…",
  succeeded: "Arrived at goal", aborted: "Goal failed", canceled: "Goal canceled", rejected: "Goal rejected",
};
const phaseLabels: Record<string, string> = {
  starting: "Starting", ready: "Ready", saving: "Saving", stopping: "Stopping",
  fault: "Fault", idle: "Idle", external: "Externally managed",
};

function record(value: unknown): Record<string, unknown> | undefined {
  return typeof value === "object" && value !== null
    ? (value as Record<string, unknown>)
    : undefined;
}

function readDisplayPreferences(value: unknown): MapDisplayPreferences {
  const state = record(value);
  const map = state?.version === 1 ? record(state.map) : undefined;
  if (!map) return {};
  const { cloudLayer, colorMode, otherView, scanOverlay } = map;
  const preferences: MapDisplayPreferences = {};
  if (cloudLayer === "both" || cloudLayer === "primary" || cloudLayer === "secondary" ||
      cloudLayer === "fused" || cloudLayer === "compare") preferences.cloudLayer = cloudLayer;
  if (colorMode === "height" || colorMode === "intensity" || colorMode === "range") preferences.colorMode = colorMode;
  if (otherView === "cloud" || otherView === "grid") preferences.otherView = otherView;
  if (typeof scanOverlay === "boolean") preferences.scanOverlay = scanOverlay;
  return preferences;
}

function jsonMessage(message: unknown): Record<string, unknown> | undefined {
  const data = record(message)?.data;
  if (typeof data !== "string") {
    return undefined;
  }
  try {
    return record(JSON.parse(data));
  } catch {
    return undefined;
  }
}

function asText(value: unknown): string | null {
  return typeof value === "string" && value.length > 0 ? value : null;
}

function goalInFlight(goal: Status["goal"] | undefined): boolean {
  return goal === "sending" || goal === "active" || goal === "canceling";
}

function goalConfirmed(goal: GoalAwaitingStatus, state: Status): boolean {
  if (!state.goalTarget) return false;
  if (state.goalStageToken !== undefined) return state.goalStageToken === goal.token;
  // Older operators acknowledge just the rounded coordinates. An unchanged target cannot confirm a new heading.
  if (state.goalTarget === goal.previousTarget) return false;
  const match = /^(-?\d+(?:\.\d+)?),\s*(-?\d+(?:\.\d+)?)\s*m$/.exec(state.goalTarget);
  return match !== null && Math.abs(Number(match[1]) - goal.x) <= 0.0050001 &&
    Math.abs(Number(match[2]) - goal.y) <= 0.0050001;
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
  const sensorsPhase = typeof rawSensorsPhase === "string" && Object.hasOwn(sensorsPhaseLabels, rawSensorsPhase)
    ? rawSensorsPhase as SensorsPhase : undefined;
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
    goalStageToken: Object.hasOwn(message, "goal_stage_token") ? asText(message.goal_stage_token) : undefined,
    goalReason: asText(message.goal_reason),
    health: parseHealth(message.health),
    manual,
    manualOwner: asText(message.manual_owner),
    manualSpeedSupported: message.manual_speed_supported === true,
    headPitchSupported: message.head_pitch_supported === true,
    cameraPanSupported: message.camera_pan_supported === true,
    cameraPanInhibited: message.camera_pan_inhibited === true,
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

function initPanel(context: PanelExtensionContext, demoOnly = false): () => void {
  const displayPreferences = demoOnly ? {} : readDisplayPreferences(context.initialState);
  const owner = identifier();
  const root = document.createElement("main");
  root.className = "nyush-operator";
  const style = document.createElement("style");
  style.textContent = panelStyle;
  root.innerHTML = `
    <header class="operator-header">
      <div class="operator-title">
        <span class="brand-mark" aria-hidden="true"></span>
        <h1>NYUSH Sentry</h1>
      </div>
      <div class="system-state" aria-label="Device status">
        <span class="health" data-ref="health" role="status">Waiting for operator</span>
        <span class="sensor"><span data-ref="lidar-label">LiDAR</span><strong data-ref="lidar">—</strong></span>
        <span class="health-chips" data-ref="health-chips"></span>
      </div>
      <div class="robot-stop-control">
        <span class="stop-feedback" data-ref="stop-feedback" role="status" hidden></span>
        <button data-ref="robot-stop" data-emergency type="button" disabled>Stop robot</button>
      </div>
    </header>
    <section class="diagnostics" id="diag-${owner}" data-ref="diagnostics" aria-label="Hardware diagnostics" hidden></section>
    <nav class="operator-tabs" role="tablist" aria-label="Operator workspaces">
      <button type="button" role="tab" data-tab="navigation" id="nav-tab-${owner}" aria-controls="nav-${owner}" aria-selected="true">
        <strong>Map & Navigation</strong>
      </button>
      <button type="button" role="tab" data-tab="logs" id="log-tab-${owner}" aria-controls="log-${owner}" aria-selected="false" tabindex="-1">
        <strong>Logger</strong>
      </button>
    </nav>
    <section class="workspace map-workspace" id="nav-${owner}" role="tabpanel" aria-labelledby="nav-tab-${owner}">
      <div class="workspace-canvas" data-ref="map-workspace"></div>
      <div class="map-rail">
      <aside class="inspector" aria-label="Mapping and navigation controls">
        <header class="inspector-header">
          <h2 data-ref="task-title">Navigation session</h2><span class="state-chip" data-ref="mode">—</span>
        </header>
        <div class="inspector-body">
          <p class="session-note" data-ref="state" hidden></p>
          <div data-ref="live-task">
            <div class="task-switch" role="group" aria-label="Choose a task">
              <button type="button" data-task="mapping" aria-pressed="false">Mapping</button>
              <button type="button" data-task="navigation" aria-pressed="true">Navigation</button>
            </div>
            <section class="inspector-section" data-ref="sensors-controls" aria-label="LiDAR control" hidden>
              <div class="row">
                <h3>LiDAR control</h3>
                <span class="state-chip" data-ref="sensors-phase" role="status">Waiting for operator</span>
              </div>
              <div class="row" data-ref="sensors-actions">
                <button data-ref="sensors-start" type="button" disabled>Start LiDAR</button>
                <button data-ref="sensors-stop" type="button" disabled>Stop LiDAR</button>
              </div>
            </section>
            <section class="inspector-section" data-task-pane="mapping" hidden>
              <h3>Mapping session</h3>
              <label>New map name <input data-ref="new-map" placeholder="e.g. arena_run" maxlength="64" autocomplete="off"></label>
              <div class="row">
                <button data-ref="map-start" data-primary type="button">Start mapping</button>
                <button data-ref="map-save" type="button">Save map</button>
              </div>
              <button data-ref="discard" data-stop type="button" aria-expanded="false" hidden>Discard map</button>
              <div class="row" data-ref="discard-confirmation" hidden>
                <span>Discard the unsaved map?</span>
                <button data-ref="discard-confirm" data-stop type="button">Discard map</button>
                <button data-ref="discard-cancel" type="button">Keep mapping</button>
              </div>
            </section>
            <section class="inspector-section" data-task-pane="navigation">
              <h3>Goal</h3>
              <strong class="goal-coordinate" data-ref="goal">No goal selected</strong>
              <div class="row">
                <button data-ref="goal-send" data-primary type="button">Execute goal</button>
                <button data-ref="nav-cancel" type="button">Cancel goal</button>
              </div>
              <p class="goal-reason" data-ref="goal-reason" role="alert" hidden></p>
              <p class="section-note goal-blocker" data-ref="goal-blocker">Choose Place goal, then drag an arrow from the destination toward its heading.</p>
            </section>
            <section class="inspector-section" data-task-pane="navigation">
              <h3>Map</h3>
              <label>Saved map <select data-ref="maps"></select></label>
              <button data-ref="nav-start" data-primary type="button">Start navigation</button>
            </section>
          </div>
          <section class="inspector-section" data-ref="demo-task" hidden>
            <h3>Scan replay</h3>
            <p class="section-note">Scrub the scan timeline. Open the completed grid to select a goal.</p>
            <dl class="replay-statline" aria-label="Current replay frame">
              <div><dt>Returns / scan</dt><dd data-ref="replay-returns">—</dd></div>
              <div><dt>Observed cells</dt><dd data-ref="replay-cells">—</dd></div>
              <div><dt>Occupied voxels</dt><dd data-ref="replay-voxels">—</dd></div>
            </dl>
            <h3>Simulated goal</h3>
            <strong class="goal-coordinate" data-ref="demo-goal">No goal selected</strong>
            <p class="section-note">Click to place the goal. Drag to set its heading.</p>
            <button data-ref="demo-preview-goal" data-primary type="button" disabled>Preview route</button>
            <p class="section-note" data-ref="demo-route" role="status" hidden></p>
          </section>
          <details class="runtime-details" data-ref="runtime-details">
            <summary>Stream diagnostics</summary>
            <dl>
              <div><dt>Source</dt><dd data-ref="diag-source">—</dd></div>
              <div><dt>Operator heartbeat</dt><dd data-ref="diag-heartbeat">—</dd></div>
              <div><dt>Lidar topic</dt><dd data-ref="diag-lidar">—</dd></div>
              <div><dt>Last scan age</dt><dd data-ref="diag-age">—</dd></div>
              <div><dt>Last scan samples</dt><dd data-ref="diag-samples">—</dd></div>
            </dl>
          </details>
        </div>
      </aside>
      <details class="drive-dock" data-ref="drive-dock">
        <summary><strong>WASD</strong><span data-ref="drive-summary">Waiting for chassis</span></summary>
        <div class="drive-dock-body" aria-label="WASD chassis debugging">
          <p class="section-note" data-ref="manual-status"></p>
          <div class="row">
            <button data-ref="manual-start" data-primary type="button">Acquire control</button>
            <button data-ref="manual-stop" data-release type="button">Stop &amp; release</button>
          </div>
          <label class="row">
            <span>Speed</span>
            <select data-ref="manual-speed" aria-describedby="speed-note-${owner}" disabled>
              <option value="0.2">Slow · 20%</option>
              <option value="0.35">Medium · 35%</option>
              <option value="0.5" selected>Standard · 50%</option>
            </select>
          </label>
          <p class="section-note" id="speed-note-${owner}" data-ref="manual-speed-note" hidden></p>
          <div class="pitch-host" data-ref="pitch-gauge" hidden></div>
          <div class="keys" role="group" aria-label="Hold a direction button to move">
            <button data-key="KeyQ" type="button" aria-label="Turn counterclockwise">Q ↶</button>
            <button data-key="KeyW" type="button" aria-label="Forward">W ↑</button>
            <button data-key="KeyE" type="button" aria-label="Turn clockwise">E ↷</button>
            <button data-key="KeyA" type="button" aria-label="Strafe left">A ←</button>
            <button data-key="KeyS" type="button" aria-label="Reverse">S ↓</button>
            <button data-key="KeyD" type="button" aria-label="Strafe right">D →</button>
          </div>
          <div class="keys" role="group" aria-label="Hold to tilt the head" data-ref="pitch-keys" hidden>
            <button data-key="KeyI" type="button" aria-label="Tilt the head up" title="Tilt the head up">I ▲ head</button>
            <button data-key="KeyK" type="button" aria-label="Tilt the head down" title="Tilt the head down">K ▼ head</button>
          </div>
          <button data-ref="keyboard" type="button" aria-describedby="key-hint-${owner}">Keyboard control</button>
          <p class="section-note key-legend" id="key-hint-${owner}">Click the panel, then hold: <kbd>WASD</kbd> move · <kbd>Q</kbd><kbd>E</kbd> spin · <kbd>J</kbd><kbd>L</kbd> head yaw · <kbd>I</kbd><kbd>K</kbd> pitch. Release to stop.</p>
          <dl class="dock-feedback" aria-label="Actual wheel speeds">
            <div><dt>LF</dt><dd data-rtt="wheel-0">—</dd></div>
            <div><dt>RF</dt><dd data-rtt="wheel-1">—</dd></div>
            <div><dt>LR</dt><dd data-rtt="wheel-2">—</dd></div>
            <div><dt>RR</dt><dd data-rtt="wheel-3">—</dd></div>
          </dl>
          <div class="head-yaw-host" data-ref="camera-pan"></div>
          <div class="head-yaw-host" data-ref="head-yaw" ${demoOnly ? "hidden" : ""}></div>
        </div>
      </details>
      </div>
    </section>
    <section class="workspace logger-pane" data-ref="logger-workspace" id="log-${owner}" role="tabpanel" aria-labelledby="log-tab-${owner}" hidden>
      ${loggerWorkspaceMarkup}
    </section>
    <footer class="operator-footer" data-ref="footer" hidden>
      <p class="receipt" data-ref="receipt" role="status" hidden></p>
      <button data-ref="stop" data-stop type="button" hidden>Stop session</button>
    </footer>
  `;
  context.panelElement.append(style, root);
  context.setDefaultPanelTitle?.("NYUSH Sentry Console");

  function element<T extends HTMLElement>(ref: string): T {
    return root.querySelector<T>(`[data-ref="${ref}"]`)!;
  }

  const stateElement = element("state");
  const taskTitle = element("task-title");
  const liveTask = element("live-task");
  const demoTask = element("demo-task");
  const demoGoalElement = element("demo-goal");
  const demoPreview = element<HTMLButtonElement>("demo-preview-goal");
  const demoRoute = element("demo-route");
  const logWorkspace = mountLoggerWorkspace(element("logger-workspace"), () => renderLogs());
  const logCount = element("log-count");
  const logSearch = element<HTMLInputElement>("log-search");
  const logSource = element<HTMLSelectElement>("log-source");
  const runtimeDetails = element<HTMLDetailsElement>("runtime-details");
  const diagSource = element("diag-source");
  const diagHeartbeat = element("diag-heartbeat");
  const diagLidar = element("diag-lidar");
  const diagAge = element("diag-age");
  const diagSamples = element("diag-samples");
  const replayReturns = element("replay-returns");
  const replayCells = element("replay-cells");
  const replayVoxels = element("replay-voxels");
  const formatCount = new Intl.NumberFormat("en-US");
  const logFollow = element<HTMLInputElement>("log-follow");
  const healthElement = element("health");
  const modeElement = element("mode");
  const lidarLabel = element("lidar-label");
  const lidarElement = element("lidar");
  const healthView = createHealthView(element("health-chips"), element("diagnostics"));
  const pitchGauge = createPitchGauge(element("pitch-gauge"));
  const goalReasonElement = element("goal-reason");
  const goalBlocker = element("goal-blocker");
  const robotStop = element<HTMLButtonElement>("robot-stop");
  const stopFeedback = element("stop-feedback");
  const receiptElement = element("receipt");
  const footerElement = element("footer");
  const goalElement = element("goal");
  const manualStatus = element("manual-status");
  const manualSpeed = element<HTMLSelectElement>("manual-speed");
  const pitchKeys = element<HTMLDivElement>("pitch-keys");
  const manualSpeedNote = element("manual-speed-note");
  const driveDock = element<HTMLDetailsElement>("drive-dock");
  const driveSummary = element("drive-summary");
  const logElement = element("logs");
  const mapInput = element<HTMLInputElement>("new-map");
  const mapSelect = element<HTMLSelectElement>("maps");
  const sensorControls = element("sensors-controls");
  const sensorActions = element("sensors-actions");
  const sensorsPhaseElement = element("sensors-phase");
  const sensorsStart = element<HTMLButtonElement>("sensors-start");
  const sensorsStop = element<HTMLButtonElement>("sensors-stop");
  const mapStart = element<HTMLButtonElement>("map-start");
  const mapSave = element<HTMLButtonElement>("map-save");
  const navStart = element<HTMLButtonElement>("nav-start");
  const stop = element<HTMLButtonElement>("stop");
  const discard = element<HTMLButtonElement>("discard");
  const discardConfirmation = element("discard-confirmation");
  const discardConfirm = element<HTMLButtonElement>("discard-confirm");
  const discardCancel = element<HTMLButtonElement>("discard-cancel");
  const goalSend = element<HTMLButtonElement>("goal-send");
  const navCancel = element<HTMLButtonElement>("nav-cancel");
  const manualStart = element<HTMLButtonElement>("manual-start");
  const manualStop = element<HTMLButtonElement>("manual-stop");
  const keyboard = element<HTMLButtonElement>("keyboard");
  const loggerStart = element<HTMLButtonElement>("logger-start");
  const loggerStop = element<HTMLButtonElement>("logger-stop");
  const loggerStatus = element("logger-status");
  const taskButtons = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-task]"));
  const taskPanes = Array.from(root.querySelectorAll<HTMLElement>("[data-task-pane]"));
  const tabs = Array.from(root.querySelectorAll<HTMLButtonElement>(".operator-tabs > [role=tab]"));
  const tabContents = Array.from(root.querySelectorAll<HTMLElement>(":scope > [role=tabpanel]"));
  const movement = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-key]"));
  const keys = new Set<string>();
  const pointers = new Map<number, MoveKey>();
  const pending = new Map<string, { action: Action; deadline: number }>();
  const logLines: { time: string; source: string; message: string }[] = [];
  let logSourcesKey = "";
  let status: Status | undefined;
  let lastStatusAt = -Infinity;
  let operatorTopicAdvertised: boolean | undefined;
  let transportWritable: boolean | undefined;
  let mapsKey = "";
  let advertised = false;
  const advertisedPoses = new Set<string>();
  let space = false;
  let moving = false;
  let sequence = 0;
  let lastDriveAt = -Infinity;
  let manualRequested = false;
  let manualReleaseRequested = false;
  let stopRequested = false;
  let goalCancelUnconfirmed = false;
  let goalAwaitingStatus: GoalAwaitingStatus | undefined;
  let manualSpeedScale: DriveSpeedScale = defaultDriveSpeedScale;
  let cameraDirection: CameraDirection = 0;
  let confirmDiscard = false;
  let activeTab: OperatorTab = "navigation";
  let lidarInputs = new Set<string>();
  let latestLidarInput: string | undefined;
  let lidarAt = -Infinity;
  let lidarSamples: number | undefined;
  let stackReachedReady = false;
  let localizationReady: boolean | undefined;
  let demoGoal: DemoGoal | undefined;
  let requestedTask: SceneMode = "navigation";
  let watchedInputs = new Set<string>();
  let knownTopics: ReadonlyArray<{ name: string }> = [];
  let liveGoalEnabled = false;
  let liveCloudLayer: LiveCloudLayer = displayPreferences.cloudLayer ?? "both";

  const telemetry = createTelemetryView(root);
  const headYaw = createHeadYawView(element("head-yaw"), { demoOnly });
  const cameraPan = createCameraPanView(element("camera-pan"), {
    demoOnly,
    onChange(direction) {
      if (direction === cameraDirection) return;
      cameraDirection = direction;
      clearInput();
      sendCurrentDrive();
    },
  });
  const mapWorkspace = createMapWorkspace(element("map-workspace"), {
    demoOnly,
    displayPreferences,
    onDisplayPreferencesChange: (preferences) => context.saveState?.({ version: 1, map: preferences }),
    onStageLiveGoal: (goal) => publishMapPose(goal, false),
    onSetInitialPose: (pose) => publishMapPose(pose, true),
    onSourceChange: (simulated) => {
      if (simulated && !demoOnly) {
        releaseManualControl();
        driveDock.open = false;
        headYaw.setActive(false);
      }
      subscribeToInputs(knownTopics);
      draw();
    },
    onLiveViewChange: () => subscribeToInputs(knownTopics),
    onLiveLayerChange: (layer) => {
      if (liveCloudLayer !== layer) {
        liveCloudLayer = layer;
        subscribeToInputs(knownTopics);
      }
    },
    onDemoGoal: (goal) => {
      demoGoal = goal;
      demoRoute.hidden = true;
      drawTask();
    },
  });
  telemetry.setActive(activeTab);
  mapWorkspace.setActive(true);

  const fresh = () => performance.now() - lastStatusAt <= staleAfterMs;
  const visible = () => document.visibilityState !== "hidden";
  const ownsManual = () => status?.manual === true && status.manualOwner === owner;
  const motionInhibited = () => status?.motionStopActive === true || stopRequested;
  const canPublish = () =>
    context.dataSourceProfile === "ros2" &&
    context.advertise !== undefined && context.publish !== undefined;
  const manualDockActive = () => activeTab === "navigation" && driveDock.open &&
    (demoOnly || !mapWorkspace.isDemo());
  const keepaliveAllowed = () => !motionInhibited() && !manualReleaseRequested &&
    manualDockActive() && fresh() && canPublish() && ownsManual() && visible();

  function hasPending(action: Action): boolean {
    return Array.from(pending.values()).some((entry) => entry.action === action);
  }

  function operationPending(): boolean {
    return Array.from(pending.values()).some(({ action }) => action !== "robot_stop" && action !== "nav_cancel");
  }

  function report(message: string, error = false): void {
    receiptElement.textContent = message;
    receiptElement.hidden = message === "";
    footerElement.hidden = receiptElement.hidden && stop.hidden;
    receiptElement.dataset.error = String(error);
  }

  function publishers(): boolean {
    if (!canPublish()) {
      return false;
    }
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
      if (!publishers()) {
        return false;
      }
      context.publish?.(topic, { data: JSON.stringify(value) });
      return true;
    } catch (error) {
      report(`Send failed: ${String(error)}`, true);
      return false;
    }
  }

  function sendCommand(action: Action, name?: string): boolean {
    if (action !== "robot_stop" && action !== "manual_stop" && !fresh()) return false;
    if (action === "nav_cancel") goalCancelUnconfirmed = true;
    const id = identifier();
    const payload = { id, action, name, owner: undefined as string | undefined };
    if (action === "manual_start" || action === "manual_stop") {
      payload.owner = owner;
    }
    const goalToken = action === "goal_send" ? status?.goalStageToken : undefined;
    if (!write(topics.command, goalToken ? { ...payload, goal_stage_token: goalToken } : payload)) return false;
    const timeout = action === "robot_stop" ? 4000 : action === "map_save" || action === "stop" ? 130_000 : 35_000;
    pending.set(id, { action, deadline: performance.now() + timeout });
    if (action === "manual_start") manualRequested = true;
    if (action !== "robot_stop") report(`${actionLabels[action]} · Awaiting acknowledgement`);
    return true;
  }

  function sendDrive(drive: Drive, pan: CameraDirection = 0): boolean {
    const speed = status?.manualSpeedSupported === true ? { speed_scale: manualSpeedScale } : {};
    if (status?.headPitchSupported !== true) {
      // An older operator rejects unknown fields; send pitch only when it is supported.
      const { pitch: _unused, ...chassis } = drive;
      void _unused;
      drive = chassis as Drive;
    }
    const camera = status?.cameraPanSupported === true ? { camera_pan: pan } : {};
    if (write(topics.drive, { owner, seq: ++sequence, ...drive, ...speed, ...camera })) {
      lastDriveAt = performance.now();
      return true;
    }
    return false;
  }

  function clearInput(): void {
    space = false;
    keys.clear();
    pointers.clear();
  }

  function release(): void {
    clearInput();
    cameraDirection = 0;
    moving = false;
    cameraPan.release();
    if (ownsManual() && advertised) {
      sendDrive(zeroDrive);
    }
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

  function cameraModeReady(): boolean {
    return status?.mode === "idle" && !status.busy && !status.cameraPanInhibited;
  }

  function cameraAllowed(pan: CameraDirection): boolean {
    const { online, leftLimit, rightLimit } = headYaw.getHealth(500);
    return keepaliveAllowed() && document.hasFocus() && status?.cameraPanSupported === true &&
      cameraModeReady() && online === true && leftLimit !== undefined && rightLimit !== undefined &&
      (pan < 0 ? !leftLimit : !rightLimit);
  }

  function driveAllowed(): boolean {
    return cameraDirection === 0 && keepaliveAllowed() && status?.serial === true && document.hasFocus();
  }

  function sendCurrentDrive(): void {
    if (cameraDirection !== 0) {
      if (cameraAllowed(cameraDirection) && sendDrive(zeroDrive, cameraDirection)) {
        moving = true;
      } else {
        release();
      }
      return;
    }
    if (!driveAllowed()) {
      if (moving || space || keys.size > 0 || pointers.size > 0) {
        release();
      }
      if (keepaliveAllowed() && performance.now() - lastDriveAt >= keepaliveMs) {
        sendDrive(zeroDrive);
      }
      return;
    }
    const forward = Number(held("KeyW")) - Number(held("KeyS"));
    const left = Number(held("KeyA")) - Number(held("KeyD"));
    const turn = Number(held("KeyQ")) - Number(held("KeyE"));
    const pitch = status?.headPitchSupported === true ? Number(held("KeyI")) - Number(held("KeyK")) : 0;
    const pan = (Number(held("KeyL")) - Number(held("KeyJ"))) as CameraDirection;
    if (pan !== 0 && forward === 0 && left === 0 && turn === 0) {
      // Head yaw (J/L) only while the chassis keys are released, as with the pan buttons.
      if (sendDrive({ ...zeroDrive, pitch }, cameraAllowed(pan) ? pan : 0)) {
        moving = true;
      }
      return;
    }
    if (forward === 0 && left === 0 && turn === 0 && pitch === 0) {
      if (moving || performance.now() - lastDriveAt >= keepaliveMs) {
        sendDrive(zeroDrive);
        moving = false;
      }
      return;
    }
    if (sendDrive({ forward, left, turn, pitch })) {
      moving = true;
    } else {
      clearInput();
      moving = false;
    }
  }

  function textIfChanged(target: HTMLElement, value: string): void {
    if (target.textContent !== value) target.textContent = value;
  }

  function ageLabel(timestamp: number, now: number): string {
    if (!Number.isFinite(timestamp)) return "—";
    const age = Math.max(0, now - timestamp);
    return age < 1000 ? `${Math.floor(age / 50) * 50} ms` : `${(age / 1000).toFixed(1)} s`;
  }

  function readScanSize(message: unknown): number | undefined {
    const scan = record(message);
    if (typeof scan?.point_num === "number" && Number.isSafeInteger(scan.point_num)) {
      return scan.point_num;
    }
    const width = scan?.width;
    const height = scan?.height;
    if (typeof width === "number" && typeof height === "number" &&
        Number.isSafeInteger(width * height) && width > 0 && height > 0) {
      return width * height;
    }
    const ranges = scan?.ranges;
    if (Array.isArray(ranges) || (ArrayBuffer.isView(ranges) && "length" in ranges)) {
      return (ranges as ArrayLike<unknown>).length;
    }
    return undefined;
  }

  function drawSensors(online: boolean, connected: boolean, lidarStarting: boolean): void {
    const state = status;
    textIfChanged(modeElement, online && state ? modeLabels[state.mode] : "—");
    healthView.update({ online, demo: demoOnly, serial: connected, health: state?.health });

    const hasSample = Number.isFinite(lidarAt);
    const receiving = performance.now() - lidarAt <= lidarStaleAfterMs;
    // A withdrawn publisher is also a lost feed once a session has been ready.
    const lostFeed = stackReachedReady && !mapWorkspace.isDemo() && lidarInputs.size === 0;
    lidarElement.parentElement!.dataset.level = lidarStarting ? "idle"
      : receiving ? "ready" : lidarInputs.size || lostFeed ? "warning" : "idle";
    lidarLabel.hidden = lidarStarting;
    textIfChanged(lidarElement, demoOnly ? "Simulated"
      : lidarStarting ? "Starting LiDAR"
      : lostFeed ? "Stale"
      : lidarInputs.size === 0 ? "No topic"
      : receiving ? "Online"
      : hasSample ? "Stale" : "Waiting for frames");
    lidarElement.title = latestLidarInput ?? Array.from(lidarInputs).join(", ");
    if (runtimeDetails.open && !runtimeDetails.hidden) {
      const now = performance.now();
      textIfChanged(diagSource, context.dataSourceProfile?.toUpperCase() ?? "Disconnected");
      textIfChanged(diagHeartbeat, ageLabel(lastStatusAt, now));
      textIfChanged(diagLidar, (latestLidarInput ?? Array.from(lidarInputs).join(", ")) || "—");
      textIfChanged(diagAge, ageLabel(lidarAt, now));
      textIfChanged(diagSamples, lidarSamples === undefined ? "—" : formatCount.format(lidarSamples));
    }
  }

  function drawTask(): void {
    const simulated = mapWorkspace.isDemo();
    liveTask.hidden = simulated;
    demoTask.hidden = !simulated;
    modeElement.hidden = simulated;
    runtimeDetails.hidden = simulated;
    const replayStats = mapWorkspace.replayStats();
    if (replayStats) {
      textIfChanged(replayReturns, formatCount.format(replayStats.sweepReturns));
      textIfChanged(replayCells, formatCount.format(replayStats.observedCells));
      textIfChanged(replayVoxels, formatCount.format(replayStats.occupiedVoxels));
    }
    const title = simulated ? "Replay inspector" : requestedTask === "mapping" ? "Mapping session" : "Navigation session";
    if (taskTitle.textContent !== title) taskTitle.textContent = title;
    const goalText = demoGoal
      ? `${demoGoal.x.toFixed(2)}, ${demoGoal.y.toFixed(2)} m · ${Math.round(demoGoal.yaw * 180 / Math.PI)}°`
      : "No goal selected";
    if (demoGoalElement.textContent !== goalText) demoGoalElement.textContent = goalText;
    demoPreview.disabled = demoGoal === undefined;
  }

  function selectTask(task: SceneMode): void {
    requestedTask = task;
    for (const button of taskButtons) {
      button.setAttribute("aria-pressed", String(button.dataset.task === task));
    }
    for (const pane of taskPanes) pane.hidden = pane.dataset.taskPane !== task;
    drawTask();
  }

  function draw(): void {
    drawTask();
    const online = fresh();
    const writable = online && canPublish() && advertised;
    const state = status;
    const phase = state?.phase;
    const idle = state?.mode === "idle" && (phase === "idle" || phase === "ready" || phase === "fault");
    const mapping = state?.mode === "map";
    const navigating = state?.mode === "nav";
    const manual = state?.manual === true;
    const serial = state?.serial === true;
    const owned = ownsManual();
    const inhibited = motionInhibited();
    const stopActive = online && state?.motionStopActive === true;
    const stopPending = hasPending("robot_stop");
    const stopSupported = !demoOnly && state?.motionStopSupported === true;
    robotStop.disabled = !stopSupported || !canPublish() || stopPending || stopActive;
    robotStop.title = demoOnly ? "Software motion stop is unavailable in the offline demo."
      : !stopSupported ? "Connect to an operator that supports software motion stop."
      : !canPublish() ? "The operator connection is read-only or disconnected."
      : "Assert the software motion stop for the chassis.";
    const stopText = stopActive ? !state?.motionStopPublished ? "Stop latched · Retrying signal"
      : serial ? "Software stop held" : "Stop held · No chassis feedback"
      : stopPending && stopSupported ? "Stopping…" : inhibited ? "Stop unconfirmed" : "";
    textIfChanged(stopFeedback, stopText);
    stopFeedback.hidden = stopText === "";
    const processReady = writable && !state?.busy && !operationPending();
    const liveMapTask = processReady && activeTab === "navigation" && !mapWorkspace.isDemo();
    const cancelPending = hasPending("nav_cancel");
    const legacyStagePending = goalAwaitingStatus !== undefined && state?.goalStageToken === undefined;
    liveGoalEnabled = liveMapTask && navigating && !manual && !inhibited && !goalCancelUnconfirmed && !legacyStagePending &&
      (phase === "starting" || phase === "ready");
    mapWorkspace.setLivePoseEnabled(liveGoalEnabled);
    const mapName = mapInput.value.trim();
    const validMap = /^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$/.test(mapName);
    healthElement.dataset.online = String(writable);
    const connectionText = demoOnly ? "Offline demo"
      : !online ? (state ? "Operator heartbeat stale" : "Waiting for operator")
      : writable ? "Operator connected" : "Read-only source";
    if (healthElement.textContent !== connectionText) healthElement.textContent = connectionText;
    const sensorsPhase = state?.sensorsPhase;
    const sensorsSupported = state?.sensorsSupported === true;
    const sensorsRunning = sensorsSupported && state.sensorsRunning;
    const standaloneParallelSupported = state?.standaloneParallelSupported === true;
    const sensorsDiscovering = sensorsSupported && state.sensorsDiscovering;
    const mapStartPending = hasPending("map_start");
    const navStartPending = hasPending("nav_start");
    const lockedTask = mapping ? "mapping" : navigating ? "navigation"
      : mapStartPending ? "mapping" : navStartPending ? "navigation" : undefined;
    for (const button of taskButtons) {
      button.disabled = lockedTask !== undefined && button.dataset.task !== lockedTask;
    }
    const stackStartPending = state?.mode === "idle" && (mapStartPending || navStartPending);
    const switchingLiDAR = stackStartPending && (sensorsRunning || sensorsDiscovering || sensorsPhase === "stopping");
    const startingStack = (mapping || navigating) && phase === "starting" && !stackReachedReady;
    const waitingForNavScan = navigating && performance.now() - lidarAt > lidarStaleAfterMs;
    const lidarStarting = !demoOnly && online && !mapWorkspace.isDemo() &&
      (startingStack && (mapping || waitingForNavScan) || stackStartPending);
    drawSensors(online, serial, lidarStarting);
    mapWorkspace.setLiDARStarting(lidarStarting);
    mapWorkspace.setRobotPoseReady(online && navigating && (phase === "ready" || localizationReady === true));
    const sensorStartPending = hasPending("sensors_start");
    const sensorStopPending = hasPending("sensors_stop");
    const sensorStarting = (sensorsSupported && sensorsPhase === "starting") || sensorStartPending;
    const sensorStopping = (sensorsSupported && sensorsPhase === "stopping") || sensorStopPending;
    const parallelSensorsReady = standaloneParallelSupported && sensorsPhase === "ready";
    const sensorsBlockStandalone = sensorsDiscovering || (idle &&
      (sensorStarting || sensorStopping || (sensorsRunning && !parallelSensorsReady)));
    sensorControls.hidden = activeTab !== "navigation" || mapWorkspace.isDemo() || !sensorsSupported;
    sensorActions.hidden = sensorsPhase === "external";
    const sensorControlsReady = liveMapTask && idle && !sensorControls.hidden && !sensorActions.hidden;
    textIfChanged(sensorsPhaseElement, !online ? "Waiting for operator"
      : switchingLiDAR ? "Switching LiDAR"
      : lidarStarting ? "Starting LiDAR"
      : mapping && phase !== "fault" ? "Managed by mapping"
      : navigating && phase !== "fault" ? "Managed by navigation"
      : sensorsDiscovering ? "Waiting for ROS LiDAR publishers to clear"
      : sensorsPhase ? sensorsPhaseLabels[sensorsPhase] : "Unknown");
    const manualBlocksSensors = manual && (!standaloneParallelSupported || sensorsDiscovering);
    sensorsStart.disabled = !sensorControlsReady || manualBlocksSensors || sensorsRunning ||
      sensorStartPending || sensorStopPending || (sensorsPhase !== "idle" && sensorsPhase !== "fault");
    sensorsStop.disabled = !sensorControlsReady || !sensorsRunning || sensorStopPending ||
      (sensorsPhase !== "starting" && sensorsPhase !== "ready" && sensorsPhase !== "fault");
    const localizing = navigating && startingStack && !waitingForNavScan;
    const recovering = navigating && stackReachedReady && phase === "starting";
    const startupMessage = navigating && state.message.startsWith("nav starting with ");
    textIfChanged(stateElement, online && state
      ? [switchingLiDAR ? "Switching LiDAR" : stackStartPending ? "Starting LiDAR"
        : recovering ? waitingForNavScan ? "Waiting for live scan" : "Navigation data unavailable"
        : localizing ? localizationReady === true ? "Waiting for Nav2" : "Localizing"
        : phaseLabels[state.phase] ?? state.phase, state.map,
        navigating && !serial ? "Waiting for chassis feedback" : "",
        state.message === "Ready" || startupMessage ? "" : state.message].filter(Boolean).join(" · ")
      : "");
    stateElement.hidden = mapWorkspace.isDemo() || stateElement.textContent === "";
    const list = state?.maps ?? [];
    const newKey = JSON.stringify(list);
    if (mapsKey !== newKey) {
      const selected = mapSelect.value;
      mapsKey = newKey;
      mapSelect.replaceChildren(...list.map((name) => {
        const option = document.createElement("option");
        option.value = option.textContent = name;
        return option;
      }));
      if (list.includes(selected)) {
        mapSelect.value = selected;
      }
    }
    textIfChanged(goalElement, !online ? "Waiting for operator"
      : cancelPending ? "Canceling goal…"
      : goalCancelUnconfirmed ? "Goal cancellation unconfirmed"
      : goalAwaitingStatus ? performance.now() > goalAwaitingStatus.deadline ? "Goal staging unconfirmed" : "Confirming goal…"
      : state?.goalTarget ? `Staged · ${state.goalTarget}`
      : state?.goal && state.goal !== "idle" ? goalLabels[state.goal] ?? state.goal : "No goal selected");
    const goalFailed = online && (state?.goal === "aborted" || state?.goal === "rejected") && !state?.goalTarget;
    const failureText = !goalFailed ? ""
      : [state?.goalReason ?? (state?.goal === "rejected"
          ? "Nav2 refused the goal. Wait until navigation reports Ready, then retry." : "Nav2 gave up on the goal."),
        healthView.chassisProblem()].filter(Boolean).join(" ");
    textIfChanged(goalReasonElement, failureText);
    goalReasonElement.hidden = failureText === "";
    goalElement.dataset.level = goalFailed ? "failed"
      : online && !goalCancelUnconfirmed && !goalAwaitingStatus && state?.goalTarget ? "ready"
      : online && goalInFlight(state?.goal) ? "active" : "idle";
    const manualAvailable = idle || (serial && (phase === "starting" || phase === "ready"));
    let manualMessage = "Control available";
    if (!demoOnly && mapWorkspace.isDemo()) {
      manualMessage = "Controls disabled in replay";
    } else if (!online) {
      manualMessage = state ? "Operator heartbeat stale" : "Waiting for operator";
    } else if (!writable) {
      manualMessage = "Operator connection is read-only";
    } else if (inhibited) {
      manualMessage = state?.motionStopActive ? "Software motion stop is active" : "Stop unconfirmed";
    } else if (manualReleaseRequested) {
      manualMessage = "Releasing control";
    } else if (manualRequested && !owned) {
      manualMessage = "Acquiring control";
    } else if (owned) {
      manualMessage = "Control held here";
    } else if (manual) {
      manualMessage = "Control held elsewhere";
    } else if (sensorsBlockStandalone) {
      manualMessage = sensorsDiscovering ? "Waiting for ROS LiDAR publishers to clear"
        : sensorStopping ? "Waiting for LiDAR to stop"
        : sensorsRunning ? "Stop LiDAR to acquire standalone control" : "Waiting for LiDAR to start";
    } else if (phase === "stopping" || phase === "saving") {
      manualMessage = "Waiting for the previous session to finish";
    } else if (state?.busy) {
      manualMessage = "Operator is busy";
    } else if (phase === "external") {
      manualMessage = "Another session owns the ROS workspace";
    } else if (!manualAvailable) {
      manualMessage = !serial ? "Waiting for live wheel feed" : "Current session is not ready";
    }
    textIfChanged(manualStatus, manualMessage);
    const speedSupported = online && state?.manualSpeedSupported === true;
    const displayedSpeed = String(speedSupported ? manualSpeedScale : defaultDriveSpeedScale);
    if (manualSpeed.value !== displayedSpeed) manualSpeed.value = displayedSpeed;
    manualSpeed.disabled = !manualDockActive() || !writable || !speedSupported;
    pitchKeys.hidden = !(online && state?.headPitchSupported === true);
    manualSpeedNote.hidden = !online || speedSupported || (!demoOnly && mapWorkspace.isDemo());
    textIfChanged(manualSpeedNote, manualSpeedNote.hidden ? "" : "This operator uses a fixed 50% speed.");
    const chassisProblem = online && !demoOnly ? healthView.chassisProblem() : undefined;
    textIfChanged(driveSummary, owned ? "Control held" : manual ? "In use" : demoOnly ? "Simulation" :
      !online ? "Waiting" : chassisProblem ? "Chassis disabled" : serial ? "Ready" : "Chassis offline");
    driveSummary.title = chassisProblem ?? "";
    pitchGauge.update(online && state?.headPitchSupported === true ? state.health?.mcu?.pitch : undefined);
    mapStart.disabled = !liveMapTask || !idle || manual || !validMap || mapStartPending;
    mapSave.disabled = !liveMapTask || !mapping || phase !== "ready";
    navStart.disabled = !liveMapTask || !idle || manual || !mapSelect.value || navStartPending;
    const canEndSession = liveMapTask && phase !== "external" && phase !== "stopping" &&
      phase !== "saving";
    stop.disabled = !canEndSession || !(navigating || (mapping && phase === "ready"));
    const taskStopText = mapping ? "Save & stop mapping" : "Stop navigation";
    textIfChanged(stop, taskStopText);
    stop.hidden = activeTab !== "navigation" || mapWorkspace.isDemo() || !(mapping || navigating);
    footerElement.hidden = stop.hidden && receiptElement.hidden;
    discard.hidden = !mapping;
    discard.disabled = !mapping || !canEndSession || mapWorkspace.isDemo();
    if (discard.disabled) {
      confirmDiscard = false;
    }
    discard.setAttribute("aria-expanded", String(confirmDiscard));
    discardConfirmation.hidden = !confirmDiscard;
    discardConfirm.disabled = discard.disabled;
    goalSend.disabled = !liveGoalEnabled || phase !== "ready" || !serial || !state?.goalTarget ||
      goalAwaitingStatus !== undefined || goalInFlight(state?.goal);
    textIfChanged(goalBlocker, !goalSend.disabled ? "Ready: the robot drives to the staged goal."
      : !online ? "Waiting for the operator."
      : !writable ? "This connection is read-only."
      : mapWorkspace.isDemo() ? "Goals are disabled in replay."
      : !navigating ? "Start navigation with a saved map first."
      : manual ? "Release WASD control first (Stop & release)."
      : inhibited ? "Software motion stop is active."
      : phase !== "ready" ? "Navigation is still starting (waiting for localization)."
      : !serial ? healthView.chassisProblem() ?? "No chassis feedback from the MCU."
      : goalInFlight(state?.goal) ? "A goal is running. Cancel it to send another."
      : goalAwaitingStatus ? "Confirming the staged goal…"
      : "Choose Place goal, then drag an arrow from the destination toward its heading.");
    goalBlocker.dataset.level = goalSend.disabled && navigating && online && phase === "ready" && !serial ? "offline" : "";
    navCancel.disabled = activeTab !== "navigation" || !writable || !navigating ||
      mapWorkspace.isDemo() || cancelPending;
    manualStart.disabled = !manualDockActive() || !processReady || inhibited || manualReleaseRequested ||
      manual || !manualAvailable || sensorsBlockStandalone;
    manualStop.disabled = !writable || !(owned || manualRequested) || manualReleaseRequested;
    cameraPan.update({
      active: manualDockActive() && (demoOnly || cameraModeReady()),
      supported: online && state?.cameraPanSupported === true,
      owned: writable && owned && !inhibited && !manualReleaseRequested,
      ...headYaw.getHealth(500),
    });
    const allowMovement = cameraDirection === 0 && manualDockActive() && writable && owned && serial &&
      !inhibited && !manualReleaseRequested;
    keyboard.disabled = !allowMovement;
    for (const button of movement) {
      button.disabled = !allowMovement;
      button.dataset.held = String(held(button.dataset.key as MoveKey));
    }
    loggerStart.disabled = !processReady || state?.logger === true || state?.loggerAttached === true;
    loggerStop.disabled = !processReady || state?.logger !== true;
    textIfChanged(loggerStatus, online && state?.loggerAttached ? "RTT connected" : "Waiting for RTT");
    if (activeTab === "logs") {
      logWorkspace.update({ attached: online && state?.loggerAttached === true, mode: demoOnly ? "demo" : "live", logCount: logLines.length });
    }
  }

  function tick(): void {
    observeTransport();
    sendCurrentDrive();
    for (const [id, command] of pending) {
      if (performance.now() > command.deadline) {
        pending.delete(id);
        if (command.action === "manual_start") manualRequested = false;
        if (command.action !== "robot_stop") report(`${actionLabels[command.action]} · No acknowledgement`, true);
      }
    }
    draw();
  }

  function invalidateOperator(): void {
    if (status?.motionStopActive) stopRequested = true;
    if (manualRequested || ownsManual()) manualReleaseRequested = true;
    status = undefined;
    lastStatusAt = -Infinity;
    stackReachedReady = false;
    localizationReady = undefined;
    goalCancelUnconfirmed = false;
    goalAwaitingStatus = undefined;
    for (const [id, { action }] of pending) {
      if (action !== "manual_start" && action !== "robot_stop") pending.delete(id);
    }
    // The old lease expires at its operator. Do not send drive traffic into a new source.
    release();
    mapWorkspace.resetLive();
    headYaw.reset();
    telemetry.reset();
    latestLidarInput = undefined;
    lidarAt = -Infinity;
    lidarSamples = undefined;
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
    const previous = status;
    const previousMode = previous?.mode;
    const newSession = message.mode !== previousMode || message.map !== status?.map;
    if (newSession) {
      stackReachedReady = false;
      localizationReady = undefined;
      goalCancelUnconfirmed = false;
      goalAwaitingStatus = undefined;
    }
    // The backend can return to "starting" if a previously live input drops.
    if (message.mode !== "idle" && message.phase === "ready") {
      stackReachedReady = true;
    }
    status = message;
    if (goalAwaitingStatus && goalConfirmed(goalAwaitingStatus, message)) {
      goalAwaitingStatus = undefined;
    } else if (!goalAwaitingStatus) {
      const cleared = !message.goalTarget && !goalInFlight(message.goal) &&
        (previous?.goalTarget || goalInFlight(previous?.goal));
      const replaced = previous?.goalTarget && message.goalTarget &&
        (previous.goalTarget !== message.goalTarget || previous.goalStageToken !== message.goalStageToken);
      if (cleared || replaced) mapWorkspace.clearLiveGoal();
    }
    if (message.motionStopActive) {
      stopRequested = false;
      if (!wasStopped) {
        goalCancelUnconfirmed = false;
        goalAwaitingStatus = undefined;
        mapWorkspace.clearLiveGoal();
        release();
      }
    }
    if (newSession) subscribeToInputs(knownTopics, true);
    if (previousMode !== status.mode && status.mode !== "idle") {
      selectTask(status.mode === "map" ? "mapping" : "navigation");
    }
    lastStatusAt = performance.now();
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
        if (command.action === "manual_start" || (command.action === "manual_stop" && receipt.ok)) manualRequested = false;
        if (command.action === "nav_cancel" && receipt.ok) {
          goalCancelUnconfirmed = false;
          goalAwaitingStatus = undefined;
          mapWorkspace.clearLiveGoal();
        }
        if (command.action !== "robot_stop") report(`${actionLabels[command.action]} · ${receipt.message}`, !receipt.ok);
      }
    }
    finishManualRelease();
  }

  function selectTab(button: HTMLButtonElement): void {
    const next = button.dataset.tab as OperatorTab;
    if (activeTab === "navigation" && next !== activeTab && driveDock.open) {
      releaseManualControl();
      driveDock.open = false;
    }
    activeTab = next;
    lidarElement.parentElement!.hidden = next === "logs";
    for (const content of tabContents) {
      content.hidden = content.id !== button.getAttribute("aria-controls");
    }
    telemetry.setActive(next);
    headYaw.setActive(next === "navigation" && driveDock.open);
    mapWorkspace.setActive(next === "navigation");
    subscribeToInputs(knownTopics);
    if (next === "logs") renderLogs();
    for (const tab of tabs) {
      const selected = tab === button;
      tab.setAttribute("aria-selected", String(selected));
      tab.tabIndex = selected ? 0 : -1;
    }
    draw();
  }

  for (const [index, tab] of tabs.entries()) {
    tab.addEventListener("click", () => selectTab(tab));
    tab.addEventListener("keydown", (event) => {
      let next: number;
      switch (event.key) {
        case "ArrowLeft": next = (index + tabs.length - 1) % tabs.length; break;
        case "ArrowRight": next = (index + 1) % tabs.length; break;
        case "Home": next = 0; break;
        case "End": next = tabs.length - 1; break;
        default: return;
      }
      event.preventDefault();
      selectTab(tabs[next]!);
      tabs[next]!.focus();
    });
  }

  function publishMapPose(point: LiveMapPose, isEstimate: boolean): boolean {
    if (!isEstimate && goalAwaitingStatus && status?.goalStageToken === undefined) return false;
    if (!fresh() || !liveGoalEnabled || activeTab !== "navigation" || mapWorkspace.isDemo() ||
        point.frameId !== "map" || ![point.x, point.y, point.yaw].every(Number.isFinite)) {
      report("Start a live navigation session before placing a pose.", true);
      return false;
    }
    const topic = isEstimate ? topics.initialPose : topics.goal;
    const schema = isEstimate ? estimateSchema : poseSchema;
    const pose = {
      position: { x: point.x, y: point.y, z: 0 },
      orientation: { x: 0, y: 0, z: Math.sin(point.yaw / 2), w: Math.cos(point.yaw / 2) },
    };
    // The operator replaces this stamp at execution. It echoes the original for staging acknowledgement.
    const now = isEstimate ? 0 : Date.now();
    const sec = Math.floor(now / 1000);
    const nanosec = isEstimate ? 0 : (now % 1000) * 1_000_000 + (crypto.getRandomValues(new Uint32Array(1))[0]! % 1_000_000);
    const header = { frame_id: "map", stamp: { sec, nsec: nanosec, nanosec } };
    try {
      if (!advertisedPoses.has(topic)) {
        context.advertise!(topic, schema, { datatypes });
        advertisedPoses.add(topic);
      }
      if (isEstimate) {
        const covariance = new Array<number>(36).fill(0);
        covariance[0] = 0.25;
        covariance[7] = 0.25;
        covariance[35] = (Math.PI / 12) ** 2;
        context.publish!(topic, { header, pose: { pose, covariance } });
      } else {
        context.publish!(topic, { header, pose });
        goalAwaitingStatus = { token: `${sec}:${nanosec}`, x: point.x, y: point.y,
          previousTarget: status?.goalTarget ?? null, deadline: performance.now() + 4000 };
        draw();
      }
      report(isEstimate ? "Initial pose sent" : "Goal sent for staging");
      return true;
    } catch (error) {
      report(`Could not send pose: ${String(error)}`, true);
      return false;
    }
  }

  demoPreview.addEventListener("click", () => {
    const length = mapWorkspace.previewGoal();
    demoRoute.textContent = length === undefined
      ? "No route. See the map note for details."
      : `Simulated route · ${length.toFixed(1)} m`;
    demoRoute.hidden = false;
  });

  for (const button of taskButtons) {
    button.addEventListener("click", () => {
      if (!button.disabled) selectTask(button.dataset.task as SceneMode);
    });
  }
  function renderLogs(): void {
    const sources = Array.from(new Set(logLines.map((entry) => entry.source))).sort();
    const sourcesKey = JSON.stringify(sources);
    if (sourcesKey !== logSourcesKey) {
      logSourcesKey = sourcesKey;
      const selected = logSource.value;
      logSource.replaceChildren(new Option("All sources", ""), ...sources.map((source) => new Option(source, source)));
      if (sources.includes(selected)) logSource.value = selected;
    }
    const query = logSearch.value.trim().toLowerCase();
    const sourceFilter = logSource.value;
    const severity = logWorkspace.severity();
    const lines = logLines.filter(({ source, message }) =>
      (!sourceFilter || source === sourceFilter) &&
      (severity === "all" || detectLoggerSeverity(message) === severity) &&
      `${source} ${message}`.toLowerCase().includes(query));
    textIfChanged(logCount, `${lines.length} ${lines.length === 1 ? "entry" : "entries"}`);

    const displayed = document.createDocumentFragment();
    if (lines.length === 0) {
      const message = document.createElement("p");
      message.className = "log-empty";
      message.textContent = query || sourceFilter || severity !== "all" ? "No matching log entries" : "Waiting for log entries";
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
  logSearch.addEventListener("input", renderLogs);
  logSource.addEventListener("change", renderLogs);
  logFollow.addEventListener("change", () => {
    if (logFollow.checked) logElement.scrollTop = logElement.scrollHeight;
  });
  mapInput.addEventListener("input", draw);
  mapSelect.addEventListener("change", draw);
  function bindCommand(button: HTMLButtonElement, action: Action, name?: () => string): void {
    button.addEventListener("click", () => {
      if (button.disabled) return;
      sendCommand(action, name?.());
      draw();
    });
  }

  bindCommand(sensorsStart, "sensors_start");
  bindCommand(sensorsStop, "sensors_stop");
  bindCommand(mapStart, "map_start", () => mapInput.value.trim());
  bindCommand(mapSave, "map_save");
  bindCommand(navStart, "nav_start", () => mapSelect.value);
  bindCommand(goalSend, "goal_send");
  bindCommand(navCancel, "nav_cancel");
  bindCommand(manualStart, "manual_start");
  bindCommand(loggerStart, "logger_start");
  bindCommand(loggerStop, "logger_stop");
  robotStop.addEventListener("click", () => {
    if (robotStop.disabled) return;
    stopRequested = true;
    sendCommand("robot_stop");
    release();
    draw();
  });
  stop.addEventListener("click", () => {
    if (stop.disabled || stop.hidden) return;
    release();
    sendCommand("stop");
    draw();
  });
  discard.addEventListener("click", () => {
    if (discard.disabled) return;
    confirmDiscard = !confirmDiscard;
    draw();
    if (confirmDiscard) {
      discardCancel.focus();
    }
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
    headYaw.setActive(activeTab === "navigation" && driveDock.open);
    if (!driveDock.open && activeTab === "navigation" && (manualRequested || ownsManual())) {
      releaseManualControl();
    }
    draw();
  });
  manualSpeed.addEventListener("change", () => {
    const selection = driveSpeedScales.find((scale) => scale === Number(manualSpeed.value));
    if (!manualSpeed.disabled && manualDockActive() && fresh() &&
        status?.manualSpeedSupported === true && selection !== undefined) {
      manualSpeedScale = selection;
    }
    draw();
  });
  manualStop.addEventListener("click", () => {
    if (manualStop.disabled) return;
    releaseManualControl();
    draw();
  });

  for (const button of movement) {
    button.addEventListener("pointerdown", (event) => {
      if (event.button !== 0 || !driveAllowed()) {
        return;
      }
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
      pointers.set(event.pointerId, button.dataset.key as MoveKey);
      tick();
    });
    const endPointer = (event: PointerEvent) => {
      if (pointers.delete(event.pointerId)) {
        tick();
      }
    };
    button.addEventListener("pointerup", endPointer);
    button.addEventListener("pointercancel", endPointer);
    button.addEventListener("lostpointercapture", endPointer);
  }

  // Keys work anywhere in the panel once it has focus (click it), not only on the
  // Keyboard control button. Text fields keep their keys.
  root.tabIndex = -1;
  const typing = (target: EventTarget | null): boolean =>
    target instanceof HTMLElement &&
    (target.isContentEditable || ["INPUT", "SELECT", "TEXTAREA"].includes(target.tagName));
  root.addEventListener("keydown", (event) => {
    if ((!moveKeys.has(event.code) && event.code !== "Space") || typing(event.target) ||
      event.altKey || event.ctrlKey || event.metaKey) {
      return;
    }
    event.preventDefault();
    event.stopPropagation();
    if (event.repeat || !driveAllowed()) {
      return;
    }
    if (event.code === "Space") {
      space = true;
    } else {
      keys.add(event.code);
    }
    tick();
  });
  root.addEventListener("keyup", (event) => {
    if ((!moveKeys.has(event.code) && event.code !== "Space") || typing(event.target)) {
      return;
    }
    event.preventDefault();
    event.stopPropagation();
    if (event.code === "Space") {
      release();
    } else {
      keys.delete(event.code);
    }
    tick();
  });
  root.addEventListener("focusout", (event) => {
    if (!(event.relatedTarget instanceof Node && root.contains(event.relatedTarget))) release();
  });
  window.addEventListener("blur", release);
  const onVisibility = () => {
    if (!visible()) {
      release();
    }
  };
  document.addEventListener("visibilitychange", onVisibility);

  function subscribeToInputs(available: ReadonlyArray<{ name: string }>, newSession = false): void {
    knownTopics = available;
    const names = new Set(available.map((topic) => topic.name));
    const liveMapVisible = activeTab === "navigation" && !mapWorkspace.isDemo();
    const mode = status?.mode ?? "idle";
    if (!liveMapVisible || mode !== "nav" || !names.has(localizationReadyTopic)) localizationReady = undefined;
    const mappingGrid = mode === "map" && names.has(mappingScanTopic) && names.has("/tf");
    // Nav2 can publish its single latched grid before the first navigation heartbeat.
    const navigationGrid = mode !== "map";
    mapWorkspace.setLiveGridSource(mode, mappingGrid || navigationGrid && names.has(navigationGridTopic), newSession);
    const channels = liveCloudLayer === "compare" ? ["primary", "secondary", "fused"] as const
      : liveCloudLayer === "both" ? ["primary", "secondary"] as const : [liveCloudLayer];
    const selectedClouds = !mapWorkspace.isLiveCloudView() ? [] : channels.flatMap((channel) => {
      const selected = cloudRoutes[channel].find((topic) => names.has(topic));
      return selected ? [selected] : [];
    });
    const navTopics = mode === "nav" ? [localizationReadyTopic] : [];
    const mapTopics = navigationGrid ? [navigationGridTopic, "/plan", ...scanAndTransforms, ...navTopics] : scanAndTransforms;
    const inputs = liveMapVisible ? [...mapTopics, ...selectedClouds, ...rttTopics, ...headYawHealthTopics] : rttTopics;
    const feeds = inputs.filter((topic) => names.has(topic));
    // Navigation health follows its 2D scan even if the operator switches the displayed cloud.
    lidarInputs = new Set(liveMapVisible && mode === "nav" ? feeds.filter((topic) => topic === mappingScanTopic)
      : liveMapVisible && selectedClouds.length ? selectedClouds : feeds.filter((topic) => lidarTopics.includes(topic)));
    if ((newSession && mode === "nav") || (latestLidarInput && !lidarInputs.has(latestLidarInput))) {
      latestLidarInput = undefined;
      lidarAt = -Infinity;
      lidarSamples = undefined;
    }
    if (feeds.length === watchedInputs.size && feeds.every((topic) => watchedInputs.has(topic))) return;
    watchedInputs = new Set(feeds);
    context.subscribe([
      { topic: topics.status },
      { topic: topics.log },
      ...feeds.map((topic) => ({ topic })),
    ]);
  }

  context.watch("currentFrame");
  context.watch("topics");
  context.watch("didSeek");
  context.subscribe([{ topic: topics.status }, { topic: topics.log }]);
  context.onRender = (renderState, done) => {
    try {
      observeTransport();
      let logged = false;
      if (renderState.didSeek) {
        invalidateOperator();
        logLines.length = 0;
        logged = true;
      }
      if (renderState.topics) {
        const statusAvailable = renderState.topics.some(({ name }) => name === topics.status);
        if (operatorTopicAdvertised && !statusAvailable) invalidateOperator();
        if (operatorTopicAdvertised !== undefined || statusAvailable) operatorTopicAdvertised = statusAvailable;
        knownTopics = renderState.topics;
        mapWorkspace.setAvailableCloudTopics(renderState.topics.map((topic) => topic.name));
        subscribeToInputs(renderState.topics);
      }
      const events = renderState.currentFrame ?? [];
      // A mode change selects the grid input for the entire render batch.
      for (const event of events) {
        if (event.topic !== topics.status || operatorTopicAdvertised === false) continue;
        const message = jsonMessage(event.message);
        const incoming = message && readStatus(message);
        if (incoming) acceptStatus(incoming);
      }
      for (const event of events) {
        if (watchedInputs.has(event.topic)) {
          if (event.topic === localizationReadyTopic) {
            const ready = record(event.message)?.data;
            if (typeof ready === "boolean") localizationReady = ready;
          }
          mapWorkspace.ingest(event.topic, event.message);
          const demoTime = demoOnly
            ? performance.now() - (Date.now() - event.receiveTime.sec * 1000 - event.receiveTime.nsec / 1e6)
            : undefined;
          telemetry.ingest(event.topic, event.message, demoTime);
          headYaw.ingest(event.topic, event.message);
          if (lidarInputs.has(event.topic)) {
            latestLidarInput = event.topic;
            lidarAt = performance.now();
            lidarSamples = readScanSize(event.message);
          }
          continue;
        }
        if (event.topic === topics.log) {
          const message = jsonMessage(event.message);
          if (typeof message?.text !== "string") continue;
          const time = new Date(event.receiveTime.sec * 1000 + event.receiveTime.nsec / 1e6)
            .toLocaleTimeString("en-GB", { hour12: false });
          logLines.push({ time, source: asText(message.source) ?? "operator", message: message.text.slice(0, 500) });
          if (logLines.length > 200) {
            logLines.shift();
          }
          logged = true;
        }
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
    mapWorkspace.destroy();
    telemetry.destroy();
    logWorkspace.destroy();
    release();
    cameraPan.destroy();
    headYaw.destroy();
    if (manualRequested || ownsManual()) {
      sendCommand("manual_stop");
    }
    window.removeEventListener("blur", release);
    document.removeEventListener("visibilitychange", onVisibility);
    context.onRender = undefined;
    context.unsubscribeAll();
    for (const topic of advertisedPoses) {
      context.unadvertise?.(topic);
    }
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
}

export function mountOfflineDemo(panelElement: HTMLElement): () => void {
  const demo = createDemoTransport(panelElement);
  const cleanup = initPanel(demo.context, true);
  const timer = demo.start();
  return () => {
    window.clearInterval(timer);
    cleanup();
  };
}
