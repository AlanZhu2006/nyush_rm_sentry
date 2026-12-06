import type { MessageEvent, PanelExtensionContext, Topic } from "@foxglove/extension";

import { rttTopics } from "./telemetry";

const statusTopic = "/sentry/operator/status";
const logTopic = "/sentry/operator/log";
const commandTopic = "/sentry/operator/command";
const driveTopic = "/sentry/operator/drive";
const scanTopic = "/scan";
const string = "std_msgs/msg/String";
const float = "std_msgs/msg/Float32";
const array = "std_msgs/msg/Float32MultiArray";

const schemas = new Map([
  [statusTopic, string],
  [logTopic, string],
  [scanTopic, "sensor_msgs/msg/LaserScan"],
  ...rttTopics.map((topic, index): [string, string] => [topic, index < 2 ? float : array]),
]);
const topics: Topic[] = Array.from(schemas, ([name, schemaName]) => ({
  name,
  schemaName,
  datatype: schemaName,
}));

type Move = { forward: number; left: number; turn: number };
const idleMove: Move = { forward: 0, left: 0, turn: 0 };

function sample(topic: string, message: unknown, ms = Date.now()): MessageEvent {
  return {
    topic,
    message,
    schemaName: schemas.get(topic) ?? string,
    receiveTime: { sec: Math.floor(ms / 1000), nsec: Math.round((ms % 1000) * 1e6) },
    sizeInBytes: 0,
  };
}

function jsonSample(topic: string, message: object, ms = Date.now()): MessageEvent {
  return sample(topic, { data: JSON.stringify(message) }, ms);
}

export function createDemoTransport(panelElement: HTMLElement) {
  let logger = true;
  let manualOwner: string | null = null;
  let drive = idleMove;
  let speedScale = 0.50;
  const notes: MessageEvent[] = [];
  const receipts: { id: string; ok: boolean; message: string }[] = [];

  function log(source: string, text: string, ms = Date.now()): void {
    notes.push(jsonSample(logTopic, { source, text }, ms));
  }

  const demoContext = {
    panelElement,
    dataSourceProfile: "ros2",
    onRender: undefined as PanelExtensionContext["onRender"],
    watch() {},
    subscribe() {},
    unsubscribeAll() {},
    advertise() {},
    unadvertise() {},
    layout: { addPanel() {} },
    publish(topic: string, message: { data: string }): void {
      const request = JSON.parse(message.data);
      if (topic === driveTopic) {
        if (manualOwner !== null && request.owner === manualOwner) {
          drive = { forward: request.forward, left: request.left, turn: request.turn };
          speedScale = [0.20, 0.35, 0.50].includes(request.speed_scale) ? request.speed_scale : 0.50;
        }
        return;
      }
      if (topic !== commandTopic || typeof request.id !== "string") return;
      switch (request.action) {
        case "logger_start":
        case "logger_stop":
          logger = request.action === "logger_start";
          log("RTT", logger ? "Simulated RTT sampling started" : "Simulated RTT sampling paused");
          break;
        case "manual_start":
          manualOwner = typeof request.owner === "string" ? request.owner : null;
          log("WASD", "Simulated manual control granted");
          break;
        case "manual_stop":
          manualOwner = null;
          drive = idleMove;
          log("WASD", "Simulated manual control released");
          break;
        default:
          return;
      }
      receipts.push({ id: request.id, ok: true, message: "Simulation state updated" });
      if (receipts.length > 10) receipts.shift();
    },
  };

  const context = demoContext as unknown as PanelExtensionContext;

  function readings(ms: number, target: number[]): MessageEvent[] {
    const time = ms / 700;
    const measured = target.map((rpm, i) => Math.round(rpm * 0.93 + Math.sin(time * 1.7 + i) * 4));
    const watts = measured.reduce((sum, rpm) => sum + Math.abs(rpm), 0) * 0.053 + 12;
    return [
      sample(rttTopics[0]!, { data: 24.5 - watts / 160 }, ms),
      sample(rttTopics[1]!, { data: watts }, ms),
      sample(rttTopics[2]!, { data: measured }, ms),
      sample(rttTopics[3]!, { data: target }, ms),
    ];
  }

  function demoSetpoint(ms: number): number[] {
    return Array.from({ length: 4 }, (_, wheel) =>
      Math.round((Math.sin(ms / 1250 + wheel * 0.46) * 78 + 108) / 22) * 22);
  }

  function emit(seed = false): void {
    const now = Date.now();
    const liveStatus = jsonSample(statusTopic, {
      mode: "idle",
      phase: "ready",
      maps: ["arena"],
      manual: manualOwner !== null,
      manual_owner: manualOwner,
      manual_speed_supported: true,
      logger,
      logger_attached: logger,
      serial: true,
      message: "Ready",
      receipts,
    });
    const frame = [liveStatus, sample(scanTopic, {}, now), ...notes.splice(0)];
    if (seed) {
      for (let index = 40; index > 0; --index) {
        const ms = now - index * 230;
        frame.push(...readings(ms, demoSetpoint(ms)));
      }
    }
    if (logger) {
      const { forward, left, turn } = drive;
      const setpoint = [
        forward - left - turn, forward + left + turn,
        forward + left - turn, forward - left + turn,
      ].map((axis) => axis * 90 * (speedScale / 0.50));
      frame.push(...readings(now, manualOwner ? setpoint : demoSetpoint(now)));
    }
    demoContext.onRender?.({ topics, currentFrame: frame }, () => {});
  }

  function start(): number {
    const now = Date.now();
    log("Replay", "Simulated scan sequence loaded", now - 9800);
    log("Map", "Scan observations feed the 2D occupancy grid and 3D voxels", now - 8100);
    log("RTT", "I: Sample wheel feedback and chassis power available", now - 5400);
    log("WASD", "Waiting for simulated manual control", now - 2300);
    emit(true);
    return window.setInterval(emit, 240);
  }

  return { context, start };
}
