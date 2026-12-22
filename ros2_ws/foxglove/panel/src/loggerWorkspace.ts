import { rttTopics } from "./telemetry";
import { loggerWorkspaceStyle } from "./loggerWorkspaceStyle";

const views = [
  ["motors", "Motors"], ["swerve", "Swerve"], ["imu", "IMU &amp; Gimbal"],
  ["vision", "Vision"], ["referee", "Referee"], ["logs", "Logs"], ["all", "All Fields"],
] as const;

const levels = [
  ["all", "All"], ["info", "Info"], ["warn", "Warn"], ["error", "Error"], ["other", "Other"],
] as const;

export type LoggerSeverity = typeof levels[number][0];

export function detectLoggerSeverity(message: string): LoggerSeverity {
  const line = message.replace(/\x1b\[[0-9;]*m/g, "").replace(/^\[[0-9;]*m/, "").trimStart();
  if (/^(?:E:|\[ERROR\])/i.test(line)) return "error";
  if (/^(?:W:|\[WARN\])/i.test(line)) return "warn";
  if (/^(?:I:|\[INFO\])/i.test(line)) return "info";
  return "other";
}

const wheelLabels = ["Front left", "Front right", "Rear left", "Rear right"];

const statusFields = [
  ["Native frame count", "Frames"], ["CAN1 state", "CAN1"], ["CAN2 state", "CAN2"],
  ["Sequence gaps", "Seq gap"], ["CRC errors", "CRC"], ["Sync drops", "Sync drop"],
] as const;

function snapshot(title: string, fields: readonly string[], note: string): string {
  return `<section class="logger-panel">
    <h2>${title}</h2>
    <p class="logger-muted">${note}</p>
    <dl class="logger-kv">${fields.map((field) =>
      `<div><dt>${field}</dt><dd>—</dd></div>`).join("")}</dl>
  </section>`;
}

function wheelSnapshot(): string {
  return `<dl class="logger-kv">${wheelLabels.map((name, index) =>
    `<div><dt>${name}</dt><dd data-logger-mirror="wheel-${index}">—</dd></div>`).join("")}</dl>`;
}

export const loggerWorkspaceMarkup = `
  <div class="logger-workspace" data-logger-workspace>
    <div class="logger-wrap">
      <header class="logger-top">
        <div>
          <h2>RTT Telemetry Dashboard</h2>
          <p class="logger-muted" data-logger-feed>Foxglove RTT relay</p>
        </div>
        <div class="logger-actions">
          <button data-ref="logger-start" data-primary type="button">Start logging</button>
          <button data-ref="logger-stop" type="button">Stop logging</button>
        </div>
      </header>

      <div class="logger-status" aria-label="RTT diagnostics">
        <span class="logger-pill" data-logger-attachment data-ref="logger-status">Waiting for RTT</span>
        <span class="logger-pill">Window <strong>12 s</strong></span>
        <span class="logger-pill">Voltage <strong data-rtt="voltage">—</strong></span>
        <span class="logger-pill">Power <strong data-rtt="power">—</strong></span>
        <span class="logger-pill" title="Log lines retained in the console">Logs <strong data-logger-count>—</strong></span>
        ${statusFields.map(([long, short]) =>
          `<span class="logger-pill" title="${long} is unavailable from the Foxglove relay">${short} <strong>—</strong></span>`).join("")}
      </div>

      <nav class="logger-tabs logger-panel" role="tablist" aria-label="RTT dashboards">
        ${views.map(([name, label]) => {
          const selected = name === "motors";
          return `<button type="button" role="tab" data-logger-tab="${name}" aria-selected="${selected}" tabindex="${selected ? 0 : -1}">${label}</button>`;
        }).join("")}
      </nav>

      <div class="logger-pages">
        <section class="logger-panel" data-logger-page="motors" role="tabpanel">
          <header class="logger-panel-head"><h2>Wheel speed</h2><span data-rtt="wheel-state">Waiting for wheel feedback</span></header>
          <canvas class="logger-wheel-chart" data-rtt="traces" role="img" aria-label="Actual and target speed for the four drive motors"></canvas>
        </section>

        <div data-logger-page="swerve" role="tabpanel" hidden>
          <div class="logger-two-up">
            <section class="logger-panel">
              <h2>Swerve snapshot</h2>
              <p class="logger-muted">Latest drive motor feedback</p>
              ${wheelSnapshot()}
            </section>
            ${snapshot("Steering feedback", ["Actual angle", "Target angle", "Alignment scale", "Steer current"], "The Foxglove RTT relay does not expose these fields.")}
          </div>
        </div>

        <div data-logger-page="imu" role="tabpanel" hidden>
          <div class="logger-two-up">
            ${snapshot("IMU", ["Orientation", "Angular velocity", "Linear acceleration"], "The Foxglove RTT relay does not expose these fields.")}
            ${snapshot("Gimbal feedback", ["Orientation feedback", "Angular velocity"], "The Foxglove RTT relay does not expose these fields.")}
          </div>
        </div>

        <div data-logger-page="vision" role="tabpanel" hidden>
          ${snapshot("Vision", ["Link state", "Frame age"], "The Foxglove RTT relay does not expose these fields.")}
        </div>

        <div data-logger-page="referee" role="tabpanel" hidden>
          ${snapshot("Referee", ["Link state", "System status"], "The Foxglove RTT relay does not expose these fields.")}
        </div>

        <section class="logger-panel logger-log-panel" data-logger-page="logs" role="tabpanel" hidden>
          <header class="logger-panel-head">
            <h2>Process and RTT log</h2>
            <label class="follow-log"><input type="checkbox" data-ref="log-follow" checked> Follow latest</label>
          </header>
          <div class="logger-levels" role="group" aria-label="Log severity">
            ${levels.map(([level, label]) =>
              `<button data-logger-level="${level}" type="button" aria-pressed="${level === "all"}">${label}</button>`).join("")}
          </div>
          <div class="log-tools logger-log-tools">
            <input type="search" data-ref="log-search" aria-label="Search process log" placeholder="Search source or message">
            <select data-ref="log-source" aria-label="Log source"><option value="">All sources</option></select>
            <span data-ref="log-count">0 entries</span>
          </div>
          <div class="log-stream" data-ref="logs" aria-label="Recent process messages" tabindex="0">
            <p class="log-empty">Waiting for log entries</p>
          </div>
        </section>

        <div data-logger-page="all" role="tabpanel" hidden>
          <div class="logger-two-up">
            <section class="logger-panel">
              <h2>Power</h2>
              <dl class="logger-kv">
                <div><dt>Chassis voltage</dt><dd data-logger-mirror="voltage">—</dd></div>
                <div><dt>Chassis power</dt><dd data-logger-mirror="power">—</dd></div>
              </dl>
            </section>
            <section class="logger-panel">
              <h2>Latest wheel feedback</h2>
              ${wheelSnapshot()}
            </section>
            <section class="logger-panel">
              <h2>RTT relay topics</h2>
              <ul class="logger-topics">${rttTopics.map((topic) => `<li><code>${topic}</code></li>`).join("")}</ul>
            </section>
            ${snapshot("Frame and link diagnostics", statusFields.map(([label]) => label), "These counters are available in the standalone RTT dashboard.")}
          </div>
        </div>
      </div>
    </div>
  </div>
`;

type LoggerState = { attached: boolean; mode?: "live" | "demo"; logCount?: number };
let instances = 0;

export function mountLoggerWorkspace(root: HTMLElement, onSeverityChange?: () => void): {
  update: (input: LoggerState) => void;
  severity: () => LoggerSeverity;
  destroy: () => void;
} {
  const shell = root.matches("[data-logger-workspace]") ? root : root.querySelector<HTMLElement>("[data-logger-workspace]");
  if (!shell) throw new Error("Missing RTT logger workspace");

  const doc = shell.ownerDocument;
  const style = doc.createElement("style");
  style.textContent = loggerWorkspaceStyle;
  shell.prepend(style);

  const namespace = `rtt-logger-${++instances}`;
  const tabs = Array.from(shell.querySelectorAll<HTMLButtonElement>("[data-logger-tab]"));
  const panes = Array.from(shell.querySelectorAll<HTMLElement>("[data-logger-page]"));
  const levelButtons = Array.from(shell.querySelectorAll<HTMLButtonElement>("[data-logger-level]"));
  const attached = shell.querySelector<HTMLElement>("[data-logger-attachment]")!;
  const feed = shell.querySelector<HTMLElement>("[data-logger-feed]")!;
  const counter = shell.querySelector<HTMLElement>("[data-logger-count]")!;
  const dashboard = shell.closest(".nyush-operator") ?? root;
  const mirrors = Array.from(shell.querySelectorAll<HTMLElement>("[data-logger-mirror]"), (mirror) => ({
    mirror,
    source: dashboard.querySelector<HTMLElement>(`[data-rtt="${mirror.dataset.loggerMirror}"]`),
  }));
  const controls = new AbortController();
  let selectedSeverity: LoggerSeverity = "all";

  function selectView(tab: HTMLButtonElement): void {
    for (const candidate of tabs) {
      const selected = tab === candidate;
      candidate.setAttribute("aria-selected", String(selected));
      candidate.tabIndex = selected ? 0 : -1;
    }
    for (const pane of panes) {
      pane.hidden = pane.id !== tab.getAttribute("aria-controls");
    }
  }

  for (const [index, tab] of tabs.entries()) {
    const view = tab.dataset.loggerTab;
    const pane = panes.find((candidate) => candidate.dataset.loggerPage === view);
    if (!pane) continue;
    tab.id = `${namespace}-tab-${view}`;
    pane.id = `${namespace}-panel-${view}`;
    tab.setAttribute("aria-controls", pane.id);
    pane.setAttribute("aria-labelledby", tab.id);
    tab.addEventListener("click", () => selectView(tab), { signal: controls.signal });
    tab.addEventListener("keydown", (event) => {
      let next: number;
      switch (event.key) {
        case "ArrowLeft": next = (index + tabs.length - 1) % tabs.length; break;
        case "ArrowRight": next = (index + 1) % tabs.length; break;
        case "Home": next = 0; break;
        case "End": next = tabs.length - 1; break;
        default: return;
      }
      const destination = tabs[next]!;
      event.preventDefault();
      selectView(destination);
      destination.focus();
    }, { signal: controls.signal });
  }

  for (const button of levelButtons) {
    button.addEventListener("click", () => {
      const next = button.dataset.loggerLevel as LoggerSeverity;
      if (selectedSeverity === next) return;
      selectedSeverity = next;
      for (const candidate of levelButtons) {
        candidate.setAttribute("aria-pressed", String(candidate === button));
      }
      onSeverityChange?.();
    }, { signal: controls.signal });
  }

  return {
    update(input) {
      const tone = input.attached ? "attached" : "idle";
      if (attached.dataset.tone !== tone) attached.dataset.tone = tone;
      const source = input.mode === "demo" ? "Simulated RTT feed" : "Foxglove RTT relay";
      if (feed.textContent !== source) feed.textContent = source;
      const count = input.logCount?.toLocaleString("en-US") ?? "—";
      if (counter.textContent !== count) counter.textContent = count;
      for (const { mirror, source: readout } of mirrors) {
        const value = readout?.textContent?.trim() || "—";
        if (mirror.textContent !== value) mirror.textContent = value;
      }
    },
    severity: () => selectedSeverity,
    destroy() {
      controls.abort();
      style.remove();
    },
  };
}
