/* Hardware health from /sentry/health (bridge) as relayed in the operator status.
   The header shows clickable subsystem chips; clicking any chip toggles the inline diagnostics drawer. */

const wheels = ["LF", "RF", "LB", "RB"] as const;
type Wheel = (typeof wheels)[number];
type Level = "ready" | "warning" | "offline" | "idle";

export type PitchHealth = {
  state: string;
  fault: string;
  online: boolean;
  upperLimit: boolean;
  lowerLimit: boolean;
  /* DaMiao frame: upward is decreasing, so softUpper < softLower. */
  position: number;
  target: number;
  softUpper: number;
  softLower: number;
};

export type FeedRuntimeHealth = {
  usbSupported: boolean;
  active: boolean;
  rollersOn: boolean;
  indexerOn: boolean;
  stalled: boolean;
  inhibited: boolean;
  mode: string;
  stepsDone: number;
  rollerRpm: number;
};

export type Health = {
  usb: {
    connected: boolean;
    port: string | null;
    fresh: boolean;
    disconnects: number;
    lastDisconnect: string;
  };
  mcu?: {
    steer: Record<Wheel, boolean>;
    drive: Record<Wheel, boolean>;
    chassisState: string;
    feed: Record<"indexer" | "roller_left" | "roller_right", boolean | null>;
    feedState?: FeedRuntimeHealth;
    pitch: PitchHealth;
    can: { bus: number; tec: number; busOff: boolean; errorPassive: boolean }[];
  };
};

function obj(value: unknown): Record<string, unknown> | undefined {
  return typeof value === "object" && value !== null && !Array.isArray(value)
    ? (value as Record<string, unknown>)
    : undefined;
}

const num = (value: unknown): number =>
  typeof value === "number" && Number.isFinite(value) ? value : 0;

const wheelMap = (value: unknown): Record<Wheel, boolean> => {
  const source = obj(value) ?? {};
  return Object.fromEntries(wheels.map((w) => [w, source[w] === true])) as Record<Wheel, boolean>;
};

export function parseHealth(value: unknown): Health | undefined {
  const root = obj(value);
  const usb = obj(root?.usb);
  if (!root || !usb) return undefined;
  const health: Health = {
    usb: {
      connected: usb.connected === true,
      port: typeof usb.port === "string" ? usb.port : null,
      fresh: usb.telemetry_fresh === true,
      disconnects: num(usb.disconnects),
      lastDisconnect: typeof usb.last_disconnect === "string" ? usb.last_disconnect : "",
    },
  };
  const mcu = obj(root.mcu);
  const pitch = obj(mcu?.pitch);
  if (mcu && pitch) {
    const feed = obj(mcu.feed) ?? {};
    const feedState = obj(mcu.feed_state);
    const feedBit = (key: string) =>
      typeof feed[key] === "boolean" ? (feed[key] as boolean) : null;
    health.mcu = {
      steer: wheelMap(mcu.steer_online),
      drive: wheelMap(mcu.drive_online),
      chassisState: typeof mcu.chassis_state === "string" ? mcu.chassis_state : "unknown",
      feed: {
        indexer: feedBit("indexer"),
        roller_left: feedBit("roller_left"),
        roller_right: feedBit("roller_right"),
      },
      feedState: feedState
        ? {
            usbSupported: feedState.usb_supported === true,
            active: feedState.active === true,
            rollersOn: feedState.rollers_on === true,
            indexerOn: feedState.indexer_on === true,
            stalled: feedState.stalled === true,
            inhibited: feedState.inhibited === true,
            mode: String(feedState.mode ?? "stop"),
            stepsDone: num(feedState.steps_done),
            rollerRpm: num(feedState.roller_rpm),
          }
        : undefined,
      pitch: {
        state: String(pitch.state ?? "unknown"),
        fault: String(pitch.fault ?? "none"),
        online: pitch.online === true,
        upperLimit: pitch.upper_limit === true,
        lowerLimit: pitch.lower_limit === true,
        position: num(pitch.position_rad),
        target: num(pitch.target_rad),
        softUpper: num(pitch.soft_upper_rad),
        softLower: num(pitch.soft_lower_rad),
      },
      can: (Array.isArray(mcu.can) ? mcu.can : []).map((entry) => {
        const bus = obj(entry) ?? {};
        return {
          bus: num(bus.bus),
          tec: num(bus.tec),
          busOff: bus.bus_off === true,
          errorPassive: bus.error_passive === true,
        };
      }),
    };
  }
  return health;
}

type Summary = { level: Level; text: string; detail: string };

const deg = (rad: number) => Math.round((rad * 180) / Math.PI);

export function offlineMotors(mcu: NonNullable<Health["mcu"]>): string[] {
  const missing: string[] = [];
  for (const w of wheels) {
    if (!mcu.steer[w]) missing.push(`${w} steer`);
    if (!mcu.drive[w]) missing.push(`${w} drive`);
  }
  return missing;
}

function chassisSummary(health: Health | undefined, serial: boolean): Summary {
  if (!health) {
    return serial
      ? { level: "ready", text: "Online", detail: "Wheel feed is live (bridge does not publish /sentry/health)." }
      : { level: "offline", text: "Offline", detail: "No wheel feed from the MCU." };
  }
  if (!health.usb.connected) {
    return {
      level: "offline",
      text: "USB lost",
      detail: "Bridge has no USB link to the MCU. Check the cable and MCU power.",
    };
  }
  if (!health.usb.fresh) {
    return {
      level: "offline",
      text: "MCU silent",
      detail: "USB port is open but the MCU sends no frames. Power-cycle or check firmware.",
    };
  }
  const mcu = health.mcu;
  if (!mcu) {
    return {
      level: "warning",
      text: "No health",
      detail: "MCU firmware does not send health frames (0x83).",
    };
  }
  const missing = offlineMotors(mcu);
  if (missing.length > 0) {
    return {
      level: "offline",
      text: `${missing.length} motor${missing.length > 1 ? "s" : ""} off`,
      detail: `Chassis disabled: ${missing.join(", ")} offline. Check motor power and CAN bus.`,
    };
  }
  switch (mcu.chassisState) {
    case "stabilizing":
      return { level: "warning", text: "Enabling", detail: "All 8 motors online; stabilizing for 200 ms." };
    case "moving":
      return { level: "ready", text: "Moving", detail: "Chassis is following velocity commands." };
    case "holding":
      return { level: "ready", text: "Holding", detail: "Chassis is enabled and holding position." };
    case "no_command":
      return { level: "ready", text: "Ready", detail: "All 8 motors online; waiting for commands." };
    default:
      return { level: "warning", text: mcu.chassisState, detail: "" };
  }
}

const pitchFaults: Record<string, string> = {
  no_feedback: "pitch motor never answered (power or CAN3 cable)",
  out_of_range: "pitch reading is outside calibrated stops",
  feedback_lost: "pitch motor stopped answering (power or CAN3 cable)",
  can_id_conflict: "two devices answer on the pitch CAN ID",
  register: "pitch motor rejected its configuration",
};

function pitchSummary(mcu: Health["mcu"]): Summary {
  if (!mcu) return { level: "idle", text: "—", detail: "" };
  const p = mcu.pitch;
  if (p.state === "fault") {
    return { level: "offline", text: "Fault", detail: `Pitch stopped: ${pitchFaults[p.fault] ?? p.fault}.` };
  }
  if (p.state === "off" || p.state === "idle") {
    return { level: "idle", text: "Idle", detail: "Pitch is idle; enables when Drive control is acquired." };
  }
  if (!p.online) {
    return { level: "offline", text: "Offline", detail: "Pitch motor is not answering on CAN3." };
  }
  const span = p.softLower - p.softUpper;
  const up = span > 0 ? Math.round(((p.softLower - p.position) / span) * 100) : 0;
  const stop = p.upperLimit ? " · top" : p.lowerLimit ? " · bot" : "";
  return {
    level: p.state === "active" ? "ready" : "warning",
    text: `${Math.max(0, Math.min(100, up))}%${stop}`,
    detail: `Pitch ${p.state}, ${deg(p.softLower - p.position)}° of ${deg(span)}° travel.`,
  };
}

function feedSummary(mcu: Health["mcu"]): Summary | undefined {
  if (!mcu) return undefined;
  const fs = mcu.feedState;
  const entries = Object.entries(mcu.feed) as [string, boolean | null][];
  const expected = fs?.usbSupported ? entries : entries.filter(([, v]) => v !== null);
  if (expected.length === 0) return undefined;
  const off = expected.filter(([, v]) => v !== true).map(([k]) => k.replace("_", " "));
  if (off.length > 0) {
    return { level: "offline", text: `${off.length} off`, detail: `Feed offline or unregistered: ${off.join(", ")}.` };
  }
  if (fs?.stalled) {
    return { level: "warning", text: "Stalled", detail: "Indexer hard-jam latched. Hold Unjam to clear." };
  }
  if (fs?.inhibited) {
    return {
      level: "warning",
      text: "Inhibited",
      detail: `Forward feed inhibited (rollers warming up, heat limit, or PMM power off; ${fs.rollerRpm} rpm).`,
    };
  }
  if (fs?.rollersOn) {
    return {
      level: "ready",
      text: `${fs.rollerRpm} rpm`,
      detail: `Rollers active (${fs.rollerRpm} rpm), indexer ${fs.indexerOn ? fs.mode : "idle"}.`,
    };
  }
  return { level: "ready", text: `${expected.length}/${expected.length}`, detail: "Indexer and feed rollers online." };
}

function canSummary(mcu: Health["mcu"]): Summary {
  if (!mcu || mcu.can.length === 0) return { level: "idle", text: "—", detail: "" };
  const off = mcu.can.filter((c) => c.busOff).map((c) => `CAN${c.bus}`);
  if (off.length) {
    return {
      level: "offline",
      text: `${off.join(" ")} off`,
      detail: `${off.join(", ")} bus-off: check wiring and termination.`,
    };
  }
  const passive = mcu.can.filter((c) => c.errorPassive || c.tec >= 96).map((c) => `CAN${c.bus}`);
  if (passive.length) {
    return {
      level: "warning",
      text: `${passive.join(" ")} err`,
      detail: `${passive.join(", ")} transmit errors elevated.`,
    };
  }
  return { level: "ready", text: "OK", detail: "All CAN buses error-free." };
}

export type HealthInput = {
  online: boolean;
  demo: boolean;
  serial: boolean;
  health: Health | undefined;
};

export type HealthView = {
  update(input: HealthInput): void;
  close(): void;
  isOpen(): boolean;
  chassisProblem(): string | undefined;
};

const esc = (text: string) =>
  text.replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]!);

const written = new WeakMap<HTMLElement, string>();
const setHTML = (target: HTMLElement, html: string) => {
  if (written.get(target) === html) return;
  written.set(target, html);
  target.innerHTML = html;
};

const dot = (ok: boolean | null) => (ok === null ? "—" : ok ? "●" : "✕");

export function createHealthView(chips: HTMLElement, drawer: HTMLElement): HealthView {
  const names = ["chassis", "pitch", "feed", "can"] as const;
  const labels = { chassis: "Chassis", pitch: "Pitch", feed: "Feed", can: "CAN" };
  const chip: Record<(typeof names)[number], { root: HTMLButtonElement; value: HTMLElement }> = {} as never;

  for (const name of names) {
    const root = document.createElement("button");
    root.type = "button";
    root.className = "chip health-chip";
    root.dataset.level = "idle";
    root.setAttribute("aria-controls", drawer.id);
    root.setAttribute("aria-expanded", "false");
    root.innerHTML = `<i class="led"></i><span class="chip-name">${labels[name]}</span><strong>—</strong>`;
    root.addEventListener("click", () => {
      drawer.hidden = !drawer.hidden;
      sync();
      if (!drawer.hidden && lastInput) renderDetails(lastInput);
    });
    chips.append(root);
    chip[name] = { root, value: root.querySelector("strong")! };
  }

  drawer.innerHTML = `
    <div class="diag-head">
      <h2>Hardware diagnostics</h2>
      <button type="button" class="ghost-btn" data-close>Close</button>
    </div>
    <p class="diag-problem" data-problem role="status"></p>
    <div class="diag-grid">
      <section class="diag-card">
        <h3>Chassis motors</h3>
        <table data-motors></table>
        <p class="section-note" data-chassis></p>
      </section>
      <section class="diag-card">
        <h3>Pitch</h3>
        <dl data-pitch></dl>
      </section>
      <section class="diag-card">
        <h3>Feed</h3>
        <dl data-feed></dl>
      </section>
      <section class="diag-card">
        <h3>CAN buses</h3>
        <table data-can></table>
      </section>
      <section class="diag-card">
        <h3>USB link</h3>
        <dl data-usb></dl>
      </section>
    </div>`;

  const q = <T extends HTMLElement>(sel: string) => drawer.querySelector<T>(sel)!;
  q("[data-close]").addEventListener("click", () => {
    drawer.hidden = true;
    sync();
  });

  let problem: string | undefined;
  let lastInput: HealthInput | undefined;

  function sync(): void {
    for (const name of names) {
      chip[name].root.setAttribute("aria-expanded", String(!drawer.hidden));
    }
  }

  function set(name: (typeof names)[number], summary: Summary | undefined): void {
    const { root, value } = chip[name];
    root.hidden = summary === undefined;
    if (!summary) return;
    if (root.dataset.level !== summary.level) root.dataset.level = summary.level;
    if (value.textContent !== summary.text) value.textContent = summary.text;
    if (root.title !== summary.detail) root.title = summary.detail;
  }

  function dl(target: HTMLElement, rows: [string, string, boolean?][]): void {
    setHTML(
      target,
      rows
        .map(([k, v, bad]) => `<div><dt>${esc(k)}</dt><dd${bad ? " data-bad" : ""}>${esc(v)}</dd></div>`)
        .join(""),
    );
  }

  function renderDetails({ serial, health }: HealthInput): void {
    const mcu = health?.usb.fresh ? health.mcu : undefined;
    const chassis = chassisSummary(health, serial);
    setHTML(
      q("[data-motors]"),
      `<tr><th></th>${wheels.map((w) => `<th>${w}</th>`).join("")}</tr>` +
        (["steer", "drive"] as const)
          .map(
            (kind) =>
              `<tr><th>${kind === "steer" ? "Steer" : "Drive"}</th>${wheels
                .map((w) => {
                  const ok = mcu ? mcu[kind][w] : null;
                  return `<td${ok === false ? " data-bad" : ok === true ? " data-ok" : ""}>${dot(ok)}</td>`;
                })
                .join("")}</tr>`,
          )
          .join(""),
    );
    q("[data-chassis]").textContent = chassis.detail;
    if (mcu) {
      const p = mcu.pitch;
      dl(q("[data-pitch]"), [
        ["State", p.state, p.state === "fault"],
        ["Fault", p.fault, p.fault !== "none"],
        [
          "Motor",
          p.online ? "online" : p.state === "idle" || p.state === "off" ? "idle" : "offline",
          !p.online && p.state !== "idle" && p.state !== "off",
        ],
        ["Angle", `${deg(p.softLower - p.position)}° / ${deg(p.softLower - p.softUpper)}°`],
        ["Target", `${deg(p.softLower - p.target)}°`],
        ["Stops", p.upperLimit ? "top" : p.lowerLimit ? "bottom" : "clear"],
      ]);
      const feedRows: [string, string, boolean?][] = Object.entries(mcu.feed).map(([k, v]) => [
        k.replace("_", " "),
        v === null ? "not built" : v ? "online" : "offline",
        v === false,
      ]);
      if (mcu.feedState) {
        const fs = mcu.feedState;
        feedRows.push(
          ["USB ctrl", fs.usbSupported ? "ready" : "old firmware", !fs.usbSupported],
          ["Rollers", fs.rollersOn ? `on (${fs.rollerRpm} rpm)` : `off (${fs.rollerRpm} rpm)`],
          ["Indexer", fs.stalled ? "STALLED" : fs.indexerOn ? fs.mode : "idle", fs.stalled],
          ["Steps", String(fs.stepsDone)],
        );
      }
      dl(q("[data-feed]"), feedRows);
      setHTML(
        q("[data-can]"),
        `<tr><th>Bus</th><th>TEC</th><th>State</th></tr>` +
          mcu.can
            .map(
              (c) =>
                `<tr><th>CAN${c.bus}</th><td${c.tec >= 96 ? " data-bad" : ""}>${c.tec}</td><td${
                  c.busOff || c.errorPassive ? " data-bad" : " data-ok"
                }>${c.busOff ? "bus-off" : c.errorPassive ? "err-passive" : "ok"}</td></tr>`,
            )
            .join(""),
      );
    } else {
      for (const sel of ["[data-pitch]", "[data-feed]"]) {
        setHTML(q(sel), `<p class="section-note">No MCU health frame.</p>`);
      }
      setHTML(q("[data-can]"), "");
    }
    const usb = health?.usb;
    dl(
      q("[data-usb]"),
      usb
        ? [
            [
              "Link",
              usb.connected ? (usb.fresh ? "live" : "open, silent") : "disconnected",
              !usb.connected || !usb.fresh,
            ],
            ["Port", usb.port ?? "—"],
            ["Reconnects", String(usb.disconnects), usb.disconnects > 0],
            ["Last cause", usb.lastDisconnect || "—"],
          ]
        : [["Link", serial ? "wheel feed live" : "no data", !serial]],
    );
  }

  return {
    chassisProblem: () => problem,
    isOpen: () => !drawer.hidden,
    close() {
      if (!drawer.hidden) {
        drawer.hidden = true;
        sync();
      }
    },
    update(input) {
      lastInput = input;
      const { online, demo, serial, health } = input;
      if (!online && !demo) {
        for (const name of names) {
          set(name, name === "chassis" ? { level: "idle", text: "Waiting", detail: "Waiting for operator." } : undefined);
        }
        problem = undefined;
        return;
      }
      const mcu = health?.usb.fresh ? health.mcu : undefined;
      const chassis = chassisSummary(health, serial);
      const summaries = [chassis, pitchSummary(mcu), feedSummary(mcu), canSummary(mcu)];
      set("chassis", chassis);
      set("pitch", mcu ? summaries[1] : undefined);
      set("feed", summaries[2]);
      set("can", mcu ? summaries[3] : undefined);
      problem = chassis.level === "offline" ? chassis.detail : undefined;
      const worst = summaries.filter(
        (s): s is Summary => !!s && (s.level === "offline" || s.level === "warning"),
      );
      const problemEl = q("[data-problem]");
      const problemText =
        worst
          .map((s) => s.detail)
          .filter(Boolean)
          .join(" ") || "All reported hardware healthy.";
      if (problemEl.textContent !== problemText) problemEl.textContent = problemText;
      const level = worst.some((s) => s.level === "offline")
        ? "offline"
        : worst.length
          ? "warning"
          : "ready";
      if (problemEl.dataset.level !== level) problemEl.dataset.level = level;
      if (!drawer.hidden) renderDetails(input);
    },
  };
}

export function createPitchGauge(host: HTMLElement) {
  host.innerHTML = `
    <div class="pitch-gauge" role="meter" aria-label="Head pitch" aria-valuemin="0" aria-valuemax="100">
      <div class="pitch-head">
        <span class="micro">Head pitch</span>
        <span class="pitch-text" data-text>—</span>
      </div>
      <div class="pitch-track">
        <span class="pitch-fill" data-fill></span>
        <span class="pitch-target" data-target></span>
      </div>
    </div>`;
  const meter = host.querySelector<HTMLElement>(".pitch-gauge")!;
  const fill = host.querySelector<HTMLElement>("[data-fill]")!;
  const target = host.querySelector<HTMLElement>("[data-target]")!;
  const text = host.querySelector<HTMLElement>("[data-text]")!;

  return {
    update(pitch: PitchHealth | undefined): void {
      host.hidden = pitch === undefined;
      if (!pitch) return;
      const span = pitch.softLower - pitch.softUpper;
      const frac = (v: number) =>
        span > 0 ? Math.max(0, Math.min(1, (pitch.softLower - v) / span)) : 0;
      const pct = Math.round(frac(pitch.position) * 100);
      fill.style.width = `${pct}%`;
      target.style.left = `${Math.round(frac(pitch.target) * 100)}%`;
      meter.setAttribute("aria-valuenow", String(pct));
      const idle = pitch.state === "idle" || pitch.state === "off";
      const level =
        pitch.state === "fault" || (!idle && !pitch.online)
          ? "offline"
          : pitch.state === "active"
            ? "ready"
            : "warning";
      if (meter.dataset.level !== level) meter.dataset.level = level;
      const nextText =
        pitch.state === "fault"
          ? `Fault: ${pitch.fault}`
          : idle
            ? `Idle · ${deg(pitch.softLower - pitch.position)}° / ${deg(span)}°`
            : !pitch.online
              ? "Offline"
              : `${deg(pitch.softLower - pitch.position)}° / ${deg(span)}°${
                  pitch.upperLimit ? " · top stop" : pitch.lowerLimit ? " · bot stop" : ""
                }`;
      if (text.textContent !== nextText) text.textContent = nextText;
    },
  };
}
