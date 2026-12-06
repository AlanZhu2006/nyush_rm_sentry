import type { ExtensionContext, PanelExtensionContext } from "@foxglove/extension";
import { ros2humble } from "@foxglove/rosmsg-msgs-common";

import { panelStyle } from "./style";
import { createDemoTransport } from "./demoTransport";
import { createMapWorkspace } from "./mapWorkspace";
import { createHeadYawView } from "./headYaw";
import { createTelemetryView, rttTopics } from "./telemetry";

const topics = {
  command: "/sentry/operator/command",
  drive: "/sentry/operator/drive",
  status: "/sentry/operator/status",
  log: "/sentry/operator/log",
};
const stringSchema = "std_msgs/msg/String";
const stringDefinition = ros2humble["std_msgs/String"];
const datatypes = new Map([
  [stringSchema, stringDefinition],
  ["std_msgs/String", stringDefinition],
]);
const staleAfterMs = 1500;
const keepaliveMs = 250;
const lidarStaleAfterMs = 2500;
const scanTopic = "/scan";
const fusedCloudTopic = "/lidar/points_fused";
const perSensorClouds = ["/lidar/points_primary", "/lidar/points_secondary"];
const lidarTopics = [scanTopic, fusedCloudTopic, ...perSensorClouds];
const navigationLayers = ["/map", "/plan", "/local_plan"];
const allSceneLayers = new Set([...navigationLayers, ...lidarTopics]);

type OperatorTab = "navigation" | "manual" | "logs";
type DemoGoal = { x: number; y: number; yaw: number };
const workspaceTopics = ["/map", "/plan", ...lidarTopics, ...rttTopics];
type SceneMode = "navigation" | "mapping";

const scenePublish = {
  type: "pose",
  poseTopic: "/sentry/operator/goal",
  poseEstimateTopic: "/sentry/operator/initialpose",
  pointTopic: "/clicked_point",
  poseEstimateXDeviation: 0.5,
  poseEstimateYDeviation: 0.5,
  poseEstimateThetaDeviation: 0.261799,
};

type Action =
  | "map_start"
  | "map_save"
  | "nav_start"
  | "goal_send"
  | "nav_cancel"
  | "stop"
  | "discard"
  | "manual_start"
  | "manual_stop"
  | "logger_start"
  | "logger_stop";
type MoveKey = "KeyW" | "KeyA" | "KeyS" | "KeyD" | "KeyQ" | "KeyE";
type Receipt = { id: string; ok: boolean; message: string };
type Status = {
  mode: "idle" | "map" | "nav";
  phase: string;
  map: string | null;
  maps: string[];
  goal: string | null;
  goalTarget: string | null;
  manual: boolean;
  manualOwner: string | null;
  logger: boolean;
  loggerAttached: boolean;
  serial: boolean;
  busy: boolean;
  message: string;
  receipts: Receipt[];
};
type Drive = { forward: number; left: number; turn: number };
const zeroDrive: Drive = { forward: 0, left: 0, turn: 0 };
const moveKeys = new Set<string>(["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE"]);
const actionLabels: Record<Action, string> = {
  map_start: "Start mapping",
  map_save: "Save map",
  nav_start: "Start navigation",
  goal_send: "Execute goal",
  nav_cancel: "Cancel goal",
  stop: "Stop session",
  discard: "Discard unsaved map",
  manual_start: "Acquire chassis control",
  manual_stop: "Release chassis control",
  logger_start: "Start RTT logging",
  logger_stop: "Stop RTT logging",
};
const modeLabels = { idle: "Idle", map: "Mapping", nav: "Navigation" };
const phaseLabels: Record<string, string> = {
  starting: "Starting", ready: "Ready", saving: "Saving", stopping: "Stopping",
  fault: "Fault", idle: "Idle", external: "Externally managed",
};

function record(value: unknown): Record<string, unknown> | undefined {
  return typeof value === "object" && value !== null
    ? (value as Record<string, unknown>)
    : undefined;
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
    manual,
    manualOwner: asText(message.manual_owner),
    logger,
    loggerAttached: message.logger_attached === true,
    serial,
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

function scenePreset(
  mode: SceneMode,
  existing: unknown,
  available: ReadonlySet<string>,
  liveMode: Status["mode"] | undefined,
  useLiveScan: boolean,
): Record<string, unknown> {
  const previous = record(existing) ?? {};
  const sceneMode = liveMode ? (liveMode === "nav" ? "navigation" : "mapping") : mode;
  const frame = liveMode === "idle" ? "base_link" : sceneMode === "mapping" ? "camera_init" : "map";
  const sensorClouds = perSensorClouds.filter((topic) => available.has(topic));
  const lidarLayers = available.has(fusedCloudTopic) ? [useLiveScan ? scanTopic : fusedCloudTopic] : sensorClouds;
  if (lidarLayers.length === 0) {
    lidarLayers.push(available.has(scanTopic) ? scanTopic : fusedCloudTopic);
  }
  const layers = sceneMode === "navigation" ? [...navigationLayers, ...lidarLayers] : lidarLayers;
  const visibleTopics = record(previous.topics) ?? {};
  const topicSettings = { ...visibleTopics };
  for (const layer of allSceneLayers) {
    topicSettings[layer] = { ...record(visibleTopics[layer]), visible: layers.includes(layer) };
  }

  const sameFrame = previous.followTf === frame;
  return {
    ...previous,
    followTf: frame,
    fixedFrame: frame,
    followMode: "follow-none",
    cameraState: {
      distance: 20,
      target: [0, 0, 0],
      targetOffset: [0, 0, 0],
      targetOrientation: [0, 0, 0, 1],
      thetaOffset: 0,
      fovy: 45,
      near: 0.1,
      far: 5000,
      ...(sameFrame ? record(previous.cameraState) : undefined),
      perspective: sceneMode === "mapping",
      phi: sceneMode === "mapping" ? 40 : 0,
    },
    scene: { backgroundColor: "#15232e", ...record(previous.scene) },
    topics: topicSettings,
    publish: { ...record(previous.publish), ...scenePublish },
  };
}

function initPanel(context: PanelExtensionContext, demoOnly = false): () => void {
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
        <span class="sensor"><span>Lidar</span><strong data-ref="lidar">—</strong></span>
        <span class="sensor"><span>Chassis</span><strong data-ref="serial">—</strong></span>
      </div>
    </header>
    <nav class="operator-tabs" role="tablist" aria-label="Operator workspaces">
      <button type="button" role="tab" data-tab="navigation" id="nav-tab-${owner}" aria-controls="nav-${owner}" aria-selected="true">
        <strong>Map & Navigation</strong><span>Mapping, replay and goals</span>
      </button>
      <button type="button" role="tab" data-tab="logs" id="log-tab-${owner}" aria-controls="log-${owner}" aria-selected="false" tabindex="-1">
        <strong>Logs</strong><span>RTT and process output</span>
      </button>
      <button type="button" role="tab" data-tab="manual" id="drive-tab-${owner}" aria-controls="drive-${owner}" aria-selected="false" tabindex="-1">
        <strong>WASD</strong><span>Chassis control and feedback</span>
      </button>
    </nav>
    <section class="workspace" id="nav-${owner}" role="tabpanel" aria-labelledby="nav-tab-${owner}">
      <div class="workspace-canvas" data-ref="map-workspace"></div>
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
              <h3>Map</h3>
              <label>Saved map <select data-ref="maps"></select></label>
              <button data-ref="nav-start" data-primary type="button">Start navigation</button>
            </section>
            <section class="inspector-section" data-task-pane="navigation">
              <h3>Goal</h3>
              <strong class="goal-coordinate" data-ref="goal">No goal selected</strong>
              <p class="section-note">Use 2D Pose in Foxglove 3D to set position and heading.</p>
              <div class="row">
                <button data-ref="goal-send" data-primary type="button">Execute goal</button>
                <button data-ref="nav-cancel" type="button">Cancel goal</button>
              </div>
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
    </section>
    <section class="workspace" id="log-${owner}" role="tabpanel" aria-labelledby="log-tab-${owner}" hidden>
      <div class="logger-main">
        <section class="surface telemetry-surface">
          <header class="surface-header"><h2>Wheel feedback</h2><span data-rtt="wheel-state">Waiting for telemetry</span></header>
          <div class="wheel-chart"><canvas data-rtt="traces" role="img" aria-label="Actual and target speed for all four wheels"></canvas></div>
        </section>
        <section class="surface log-surface">
          <header class="surface-header">
            <h2>Process log</h2>
            <label class="follow-log"><input type="checkbox" data-ref="log-follow" checked> Follow latest</label>
          </header>
          <div class="log-tools">
            <input type="search" data-ref="log-search" aria-label="Search process log" placeholder="Search source or message">
            <select data-ref="log-source" aria-label="Log source"><option value="">All sources</option></select>
            <span data-ref="log-count">0 entries</span>
          </div>
          <div class="log-stream" data-ref="logs" aria-label="Recent process messages" tabindex="0">
            <p class="log-empty">Waiting for log entries</p>
          </div>
        </section>
      </div>
      <aside class="inspector" aria-label="Log controls">
        <header class="inspector-header"><h2>RTT session</h2></header>
        <div class="inspector-body">
          <section class="inspector-section">
            <h3>Connection</h3>
            <p class="section-note" data-ref="logger-status">Waiting for RTT</p>
            <div class="row">
              <button data-ref="logger-start" data-primary type="button">Start logging</button>
              <button data-ref="logger-stop" type="button">Stop logging</button>
            </div>
          </section>
          <section class="inspector-section">
            <h3>Power</h3>
            <dl class="readouts">
              <div><dt>Voltage</dt><dd data-rtt="voltage">—</dd></div>
              <div><dt>Power</dt><dd data-rtt="power">—</dd></div>
            </dl>
          </section>
        </div>
      </aside>
    </section>
    <section class="workspace" id="drive-${owner}" role="tabpanel" aria-labelledby="drive-tab-${owner}" hidden>
      <div class="drive-main">
        <section class="surface drive-surface">
        <header class="surface-header"><h2>Chassis feedback</h2><span>RPM</span></header>
        <div class="chassis-stage">
          <div class="chassis-board">
            <div class="front-label">↑ Front</div>
            <div class="chassis-illustration" aria-hidden="true"><i></i><i></i><i></i><i></i></div>
            <dl class="wheel-readouts">
              <div><dt>Front left</dt><dd data-rtt="wheel-0">—</dd></div>
              <div><dt>Front right</dt><dd data-rtt="wheel-1">—</dd></div>
              <div><dt>Rear left</dt><dd data-rtt="wheel-2">—</dd></div>
              <div><dt>Rear right</dt><dd data-rtt="wheel-3">—</dd></div>
            </dl>
          </div>
        </div>
        </section>
        <div class="head-yaw-host" data-ref="head-yaw"></div>
      </div>
      <aside class="inspector" aria-label="Chassis controls">
        <header class="inspector-header"><h2>Chassis control</h2></header>
        <div class="inspector-body">
          <section class="inspector-section">
            <h3>Control lease</h3>
            <p class="section-note" data-ref="manual-status"></p>
            <div class="row">
              <button data-ref="manual-start" data-primary type="button">Acquire control</button>
              <button data-ref="manual-stop" data-release type="button">Stop & release</button>
            </div>
          </section>
          <section class="inspector-section">
            <h3>Direction</h3>
            <div class="keys" role="group" aria-label="Hold a direction button to move">
              <button data-key="KeyQ" type="button" aria-label="Hold to spin counterclockwise in place">Q ↶</button>
              <button data-key="KeyW" type="button" aria-label="Forward">W ↑</button>
              <button data-key="KeyE" type="button" aria-label="Hold to spin counterclockwise in place">E ↶</button>
              <button data-key="KeyA" type="button" aria-label="Strafe left">A ←</button>
              <button data-key="KeyS" type="button" aria-label="Reverse">S ↓</button>
              <button data-key="KeyD" type="button" aria-label="Strafe right">D →</button>
            </div>
            <button data-ref="keyboard" type="button">Keyboard control</button>
            <p class="section-note">Hold Q or E to spin counterclockwise in place. Release both to stop turning. For keyboard control, focus the button and hold Space with your key.</p>
          </section>
        </div>
      </aside>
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
  const lidarElement = element("lidar");
  const serialElement = element("serial");
  const receiptElement = element("receipt");
  const footerElement = element("footer");
  const goalElement = element("goal");
  const manualStatus = element("manual-status");
  const logElement = element("logs");
  const mapInput = element<HTMLInputElement>("new-map");
  const mapSelect = element<HTMLSelectElement>("maps");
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
  const tabs = Array.from(root.querySelectorAll<HTMLButtonElement>("[role=tab]"));
  const tabContents = Array.from(root.querySelectorAll<HTMLElement>("[role=tabpanel]"));
  const movement = Array.from(root.querySelectorAll<HTMLButtonElement>("[data-key]"));
  const keys = new Set<string>();
  const pointers = new Map<number, MoveKey>();
  const pending = new Map<string, { action: Action; deadline: number }>();
  const logLines: { time: string; source: string; message: string }[] = [];
  let logSourcesKey = "";
  let status: Status | undefined;
  let lastStatusAt = -Infinity;
  let mapsKey = "";
  let advertised = false;
  let space = false;
  let moving = false;
  let sequence = 0;
  let lastDriveAt = -Infinity;
  let manualRequested = false;
  let confirmDiscard = false;
  let activeTab: OperatorTab = "navigation";
  let lidarInputs = new Set<string>();
  const lidarSampleTimes = new Map<string, number>();
  let latestLidarInput: string | undefined;
  let lidarAt = -Infinity;
  let lidarSamples: number | undefined;
  let demoGoal: DemoGoal | undefined;
  let requestedTask: SceneMode = "navigation";
  let watchedInputs = new Set<string>();
  let availableTopics = new Set<string>();

  const telemetry = createTelemetryView(root);
  const headYaw = createHeadYawView(element("head-yaw"), { demoOnly });
  const mapWorkspace = createMapWorkspace(element("map-workspace"), {
    demoOnly,
    onOpenNativeScene: (mode) => openScene(mode),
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
  const canPublish = () =>
    context.dataSourceProfile === "ros2" &&
    context.advertise !== undefined && context.publish !== undefined;
  const keepaliveAllowed = () => activeTab === "manual" && fresh() && canPublish() && ownsManual() && visible();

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

  function sendCommand(action: Action, name?: string, confirmHeartbeat = true): void {
    if (confirmHeartbeat && !fresh()) {
      return;
    }
    const id = identifier();
    const payload = { id, action, name, owner: undefined as string | undefined };
    if (action === "manual_start" || action === "manual_stop") {
      payload.owner = owner;
    }
    if (write(topics.command, payload)) {
      const timeout = action === "map_save" || action === "stop" ? 130_000 : 35_000;
      pending.set(id, { action, deadline: performance.now() + timeout });
      if (action === "manual_start") {
        manualRequested = true;
      }
      report(`${actionLabels[action]} · Awaiting acknowledgement`);
    }
  }

  function sendDrive(drive: Drive): boolean {
    if (write(topics.drive, { owner, seq: ++sequence, ...drive })) {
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
    if (ownsManual() && advertised) {
      sendDrive(zeroDrive);
    }
    moving = false;
  }

  function held(key: MoveKey): boolean {
    return (space && keys.has(key)) || Array.from(pointers.values()).includes(key);
  }

  function driveAllowed(): boolean {
    return keepaliveAllowed() && status?.serial === true && document.hasFocus();
  }

  function sendCurrentDrive(): void {
    if (!driveAllowed()) {
      if (moving || space || pointers.size > 0) {
        release();
      }
      if (keepaliveAllowed() && performance.now() - lastDriveAt >= keepaliveMs) {
        sendDrive(zeroDrive);
      }
      return;
    }
    const forward = Number(held("KeyW")) - Number(held("KeyS"));
    const left = Number(held("KeyA")) - Number(held("KeyD"));
    const turn = Number(held("KeyQ") || held("KeyE"));
    if (forward === 0 && left === 0 && turn === 0) {
      if (moving || performance.now() - lastDriveAt >= keepaliveMs) {
        sendDrive(zeroDrive);
        moving = false;
      }
      return;
    }
    if (sendDrive({ forward, left, turn })) {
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

  function drawSensors(online: boolean, connected: boolean): void {
    const state = status;
    modeElement.textContent = online && state ? modeLabels[state.mode] : "—";
    serialElement.parentElement!.dataset.level = !online ? "idle" : connected ? "ready" : "offline";
    serialElement.textContent = demoOnly ? "Simulated" : !online ? "Waiting" : connected ? "Online" : "Offline";

    const hasSample = Number.isFinite(lidarAt);
    const receiving = performance.now() - lidarAt <= lidarStaleAfterMs;
    lidarElement.parentElement!.dataset.level = !online ? "idle" : receiving ? "ready" : "warning";
    lidarElement.textContent = demoOnly ? "Simulated" : !online ? "Waiting"
      : lidarInputs.size === 0 ? "No topic"
      : receiving ? "Online"
      : hasSample ? "Stale" : "Waiting for frames";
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
    const processReady = writable && !state?.busy;
    const liveMapTask = processReady && !mapWorkspace.isDemo();
    const mapName = mapInput.value.trim();
    const validMap = /^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$/.test(mapName);
    healthElement.dataset.online = String(writable);
    const connectionText = demoOnly ? "Offline demo"
      : !online ? (state ? "Operator heartbeat stale" : "Waiting for operator")
      : writable ? "Operator connected" : "Read-only source";
    if (healthElement.textContent !== connectionText) healthElement.textContent = connectionText;
    drawSensors(online, serial);
    stateElement.textContent = online && state
      ? [phaseLabels[state.phase] ?? state.phase, state.map,
        state.message === "Ready" ? "" : state.message].filter(Boolean).join(" · ")
      : "";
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
    goalElement.textContent = !online ? "Waiting for operator"
      : state?.goalTarget ? `Staged · ${state.goalTarget}`
      : state?.goal ?? "No goal selected";
    goalElement.dataset.level = online && state?.goalTarget ? "ready" : "idle";
    manualStatus.textContent = owned ? "Control held here" : (manual ? "Control held elsewhere" : "Control available");
    mapStart.disabled = !liveMapTask || !idle || manual || !validMap;
    mapSave.disabled = !liveMapTask || !mapping || phase !== "ready";
    navStart.disabled = !liveMapTask || !idle || manual || !mapSelect.value;
    const canEndSession = processReady && phase !== "external" && phase !== "stopping" &&
      phase !== "saving";
    stop.disabled = !canEndSession || !(navigating || (mapping && phase === "ready"));
    const taskStopText = mapping ? "Save & stop mapping" : "Stop navigation";
    stop.textContent = !demoOnly && mapWorkspace.isDemo() ? `Live robot · ${taskStopText}` : taskStopText;
    stop.hidden = !(mapping || navigating);
    footerElement.hidden = stop.hidden && receiptElement.hidden;
    discard.hidden = !mapping;
    discard.disabled = !mapping || !canEndSession || mapWorkspace.isDemo();
    if (discard.disabled) {
      confirmDiscard = false;
    }
    discard.setAttribute("aria-expanded", String(confirmDiscard));
    discardConfirmation.hidden = !confirmDiscard;
    discardConfirm.disabled = discard.disabled;
    goalSend.disabled = mapWorkspace.isDemo() || !processReady || !navigating || phase !== "ready" ||
      !serial || manual || !state?.goalTarget;
    navCancel.disabled = !writable || !navigating || mapWorkspace.isDemo();
    const manualAvailable = idle || (serial && (phase === "starting" || phase === "ready"));
    manualStart.disabled = !processReady || manual || !manualAvailable;
    manualStop.disabled = !writable || !owned;
    const allowMovement = writable && owned && serial;
    keyboard.disabled = !allowMovement;
    for (const button of movement) {
      button.disabled = !allowMovement;
      button.dataset.held = String(held(button.dataset.key as MoveKey));
    }
    loggerStart.disabled = !processReady || state?.logger === true || state?.loggerAttached === true;
    loggerStop.disabled = !processReady || state?.logger !== true;
    loggerStatus.textContent = state?.loggerAttached ? "RTT connected" : "Waiting for RTT";
  }

  function tick(): void {
    sendCurrentDrive();
    for (const [id, command] of pending) {
      if (performance.now() > command.deadline) {
        pending.delete(id);
        report(`${actionLabels[command.action]} · No acknowledgement`, true);
      }
    }
    draw();
  }

  function acceptStatus(message: Status): void {
    const wasOwner = ownsManual();
    const previousMode = status?.mode;
    status = message;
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
      clearInput();
      moving = false;
      manualRequested = false;
    }
    for (const receipt of message.receipts) {
      const command = pending.get(receipt.id);
      if (command) {
        pending.delete(receipt.id);
        if ((command.action === "manual_start" && !receipt.ok) ||
          (command.action === "manual_stop" && receipt.ok)) {
          manualRequested = false;
        }
        report(`${actionLabels[command.action]} · ${receipt.message}`, !receipt.ok);
      }
    }
  }

  function selectTab(button: HTMLButtonElement): void {
    const next = button.dataset.tab as OperatorTab;
    if (activeTab === "manual" && next !== activeTab) {
      release();
      if (manualRequested || ownsManual()) sendCommand("manual_stop");
    }
    activeTab = next;
    telemetry.setActive(next);
    headYaw.setActive(next === "manual");
    mapWorkspace.setActive(next === "navigation");
    for (const tab of tabs) {
      const selected = tab === button;
      tab.setAttribute("aria-selected", String(selected));
      tab.tabIndex = selected ? 0 : -1;
    }
    for (const content of tabContents) {
      content.hidden = content.id !== button.getAttribute("aria-controls");
    }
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

  function openScene(mode: SceneMode): void {
    const now = performance.now();
    const hasFreshSample = (topic: string) => availableTopics.has(topic) &&
      now - (lidarSampleTimes.get(topic) ?? -Infinity) <= lidarStaleAfterMs;
    const useLiveScan = hasFreshSample(scanTopic) && !hasFreshSample(fusedCloudTopic);
    context.layout.addPanel({
      position: "sibling",
      type: "3D",
      updateIfExists: true,
      getState: (existing) => scenePreset(mode, existing, availableTopics, fresh() ? status?.mode : undefined, useLiveScan),
    });
  }

  demoPreview.addEventListener("click", () => {
    const length = mapWorkspace.previewGoal();
    demoRoute.textContent = length === undefined
      ? "No route. See the map note for details."
      : `Simulated route · ${length.toFixed(1)} m`;
    demoRoute.hidden = false;
  });

  for (const button of taskButtons) {
    button.addEventListener("click", () => selectTask(button.dataset.task as SceneMode));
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
    const lines = logLines.filter(({ source, message }) =>
      (!sourceFilter || source === sourceFilter) && `${source} ${message}`.toLowerCase().includes(query));
    textIfChanged(logCount, `${lines.length} ${lines.length === 1 ? "entry" : "entries"}`);

    const displayed = document.createDocumentFragment();
    if (lines.length === 0) {
      const message = document.createElement("p");
      message.className = "log-empty";
      message.textContent = query || sourceFilter ? "No matching log entries" : "Waiting for log entries";
      displayed.append(message);
    } else {
      for (const event of lines) {
        const row = document.createElement("div");
        row.className = "log-line";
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
  mapStart.addEventListener("click", () => sendCommand("map_start", mapInput.value.trim()));
  mapSave.addEventListener("click", () => sendCommand("map_save"));
  navStart.addEventListener("click", () => sendCommand("nav_start", mapSelect.value));
  stop.addEventListener("click", () => {
    release();
    sendCommand("stop");
  });
  discard.addEventListener("click", () => {
    confirmDiscard = !confirmDiscard;
    draw();
    if (confirmDiscard) {
      discardCancel.focus();
    }
  });
  discardConfirm.addEventListener("click", () => {
    if (confirmDiscard) {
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
  goalSend.addEventListener("click", () => sendCommand("goal_send"));
  navCancel.addEventListener("click", () => sendCommand("nav_cancel"));
  manualStart.addEventListener("click", () => sendCommand("manual_start"));
  manualStop.addEventListener("click", () => {
    release();
    sendCommand("manual_stop");
  });
  loggerStart.addEventListener("click", () => sendCommand("logger_start"));
  loggerStop.addEventListener("click", () => sendCommand("logger_stop"));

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

  keyboard.addEventListener("keydown", (event) => {
    if ((!moveKeys.has(event.code) && event.code !== "Space") ||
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
  keyboard.addEventListener("keyup", (event) => {
    if (!moveKeys.has(event.code) && event.code !== "Space") {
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
  keyboard.addEventListener("blur", release);
  window.addEventListener("blur", release);
  const onVisibility = () => {
    if (!visible()) {
      release();
    }
  };
  document.addEventListener("visibilitychange", onVisibility);

  function subscribeToInputs(available: ReadonlyArray<{ name: string }>): void {
    const names = new Set(available.map((topic) => topic.name));
    availableTopics = names;
    const preferred = lidarTopics.slice(0, 2).filter((topic) => names.has(topic));
    const next = preferred.length ? preferred : lidarTopics.slice(2).filter((topic) => names.has(topic));
    const feeds = [...new Set([...workspaceTopics.filter((topic) => names.has(topic) && !lidarTopics.includes(topic)), ...next])];
    if (feeds.length === watchedInputs.size && feeds.every((topic) => watchedInputs.has(topic))) return;
    watchedInputs = new Set(feeds);
    lidarInputs = new Set(next);
    if (latestLidarInput && !lidarInputs.has(latestLidarInput)) {
      latestLidarInput = undefined;
      lidarAt = -Infinity;
      lidarSamples = undefined;
    }
    context.subscribe([
      { topic: topics.status },
      { topic: topics.log },
      ...feeds.map((topic) => ({ topic })),
    ]);
  }

  context.watch("currentFrame");
  context.watch("topics");
  context.subscribe([{ topic: topics.status }, { topic: topics.log }]);
  context.onRender = (renderState, done) => {
    try {
      if (renderState.topics) {
        subscribeToInputs(renderState.topics);
      }
      let logged = false;
      for (const event of renderState.currentFrame ?? []) {
        if (watchedInputs.has(event.topic)) {
          mapWorkspace.ingest(event.topic, event.message);
          const demoTime = demoOnly
            ? performance.now() - (Date.now() - event.receiveTime.sec * 1000 - event.receiveTime.nsec / 1e6)
            : undefined;
          telemetry.ingest(event.topic, event.message, demoTime);
          if (lidarInputs.has(event.topic)) {
            latestLidarInput = event.topic;
            lidarAt = performance.now();
            lidarSamples = readScanSize(event.message);
            if (lidarSamples !== undefined && lidarSamples > 0) {
              lidarSampleTimes.set(event.topic, lidarAt);
            }
          }
          continue;
        }
        const message = jsonMessage(event.message);
        if (!message) {
          continue;
        }
        if (event.topic === topics.status) {
          const incoming = readStatus(message);
          if (incoming) {
            acceptStatus(incoming);
          }
        } else if (event.topic === topics.log && typeof message.text === "string") {
          const time = new Date(event.receiveTime.sec * 1000 + event.receiveTime.nsec / 1e6)
            .toLocaleTimeString("en-GB", { hour12: false });
          logLines.push({ time, source: asText(message.source) ?? "operator", message: message.text.slice(0, 500) });
          if (logLines.length > 200) {
            logLines.shift();
          }
          logged = true;
        }
      }
      if (logged) renderLogs();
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
    headYaw.destroy();
    release();
    if (manualRequested || ownsManual()) {
      sendCommand("manual_stop", undefined, false);
    }
    window.removeEventListener("blur", release);
    document.removeEventListener("visibilitychange", onVisibility);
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
