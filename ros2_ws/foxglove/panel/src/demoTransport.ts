import type { MessageEvent, PanelExtensionContext, Topic } from "@foxglove/extension";

import { headYawHealthTopics } from "./headYaw";
import { rttTopics } from "./telemetry";

export type DemoScenario = "idle" | "nav_staged" | "nav_failed" | "stopped" | "fault" | "mapping";

const statusTopic = "/sentry/operator/status";
const logTopic = "/sentry/operator/log";
const commandTopic = "/sentry/operator/command";
const driveTopic = "/sentry/operator/drive";
const string = "std_msgs/msg/String";
const bool = "std_msgs/msg/Bool";
const float = "std_msgs/msg/Float64";
const array = "std_msgs/msg/Float64MultiArray";

const schemas = new Map<string, string>([
  [statusTopic, string],
  [logTopic, string],
  ...headYawHealthTopics.map((topic): [string, string] => [topic, bool]),
  ...rttTopics.map((topic, index): [string, string] => [topic, index < 2 ? float : array]),
]);

const topics: Topic[] = Array.from(schemas, ([name, schemaName]) => ({
  name,
  schemaName,
  datatype: schemaName,
}));

type Move = { forward: number; left: number; turn: number; pitch: number };
const idleMove: Move = { forward: 0, left: 0, turn: 0, pitch: 0 };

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
  let scenario: DemoScenario = "idle";
  let mode: "idle" | "map" | "nav" = "idle";
  let phase = "idle";
  let activeMap: string | null = null;
  let sensorsRunning = false;
  let motionStopActive = false;
  let goal: string | null = "idle";
  let goalTarget: string | null = null;
  let goalPose: { x: number; y: number; yaw_deg: number } | null = null;
  let goalReason: string | null = null;
  let motorFault = false;
  let logger = true;
  let cameraRunning = false;
  let manualOwner: string | null = null;
  let drive = idleMove;
  let speedScale = 0.5;
  let pitchRad = -0.18;
  let feedRollers = false;
  let feedRollerRpm = 1500;
  let feedMode = "stop";
  let feedStepSeen = 0;
  let feedStepsDone = 0;
  const notes: MessageEvent[] = [];
  const receipts: { id: string; ok: boolean; message: string }[] = [];

  function log(source: string, text: string, ms = Date.now()): void {
    notes.push(jsonSample(logTopic, { source, text }, ms));
  }

  function applyScenario(next: DemoScenario): void {
    scenario = next;
    motionStopActive = false;
    motorFault = false;
    goalReason = null;
    if (next === "idle") {
      mode = "idle";
      phase = "idle";
      activeMap = null;
      goal = "idle";
      goalTarget = null;
      goalPose = null;
    } else if (next === "nav_staged") {
      mode = "nav";
      phase = "ready";
      activeMap = "arena";
      goal = "idle";
      goalTarget = "2.45, -1.10 m";
      goalPose = { x: 2.45, y: -1.1, yaw_deg: 90 };
    } else if (next === "nav_failed") {
      mode = "nav";
      phase = "ready";
      activeMap = "arena";
      goal = "aborted";
      goalTarget = null;
      goalPose = null;
      goalReason =
        "No path to the goal. The map has no gap wide enough for the robot between it and the goal.";
    } else if (next === "stopped") {
      mode = "nav";
      phase = "ready";
      activeMap = "arena";
      motionStopActive = true;
      manualOwner = null;
      goal = "canceled";
      goalTarget = null;
      goalPose = null;
    } else if (next === "fault") {
      mode = "nav";
      phase = "ready";
      activeMap = "arena";
      motorFault = true;
      goal = "aborted";
      goalTarget = null;
      goalPose = null;
      goalReason = "The robot stopped making progress: it is stuck or blocked.";
    } else if (next === "mapping") {
      mode = "map";
      phase = "ready";
      activeMap = "arena_run";
      goal = "idle";
      goalTarget = null;
      goalPose = null;
    }
    emit(false);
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
          drive = {
            forward: request.forward ?? 0,
            left: request.left ?? 0,
            turn: request.turn ?? 0,
            pitch: request.pitch ?? 0,
          };
          speedScale = [0.2, 0.35, 0.5].includes(request.speed_scale) ? request.speed_scale : 0.5;
          if (drive.pitch !== 0) {
            pitchRad = Math.max(-0.42, Math.min(0.05, pitchRad - drive.pitch * 0.015));
          }
          feedRollers = request.feed_rollers === true;
          feedRollerRpm = typeof request.feed_roller_rpm === "number" ? request.feed_roller_rpm : 1500;
          feedMode = typeof request.feed_mode === "string" ? request.feed_mode : "stop";
          if (typeof request.feed_step === "number" && request.feed_step > feedStepSeen) {
            if (feedRollers) feedStepsDone += request.feed_step - feedStepSeen;
            feedStepSeen = request.feed_step;
          }
        }
        return;
      }
      if (topic !== commandTopic || typeof request.id !== "string") return;
      let reply = "OK";
      switch (request.action) {
        case "sensors_start":
          sensorsRunning = true;
          reply = "LiDAR preview running";
          break;
        case "sensors_stop":
          sensorsRunning = false;
          reply = "LiDAR preview stopped";
          break;
        case "nav_start":
          mode = "nav";
          phase = "ready";
          activeMap = request.name || "arena";
          goal = "idle";
          goalTarget = "2.45, -1.10 m";
          goalPose = { x: 2.45, y: -1.1, yaw_deg: 90 };
          reply = `Navigation ready on ${activeMap}`;
          break;
        case "map_start":
          mode = "map";
          phase = "ready";
          activeMap = request.name || "arena_run";
          reply = `Mapping started (${activeMap})`;
          break;
        case "map_save":
          reply = `Saved ${activeMap ?? "map"} (PCD, PGM, YAML)`;
          break;
        case "stop":
        case "discard":
          mode = "idle";
          phase = "idle";
          activeMap = null;
          goal = "idle";
          goalTarget = null;
          goalPose = null;
          reply = "Stack stopped";
          break;
        case "goal_send":
          goal = "active";
          goalReason = null;
          reply = "Goal sent to Nav2";
          break;
        case "nav_cancel":
          goal = "canceled";
          goalTarget = null;
          goalPose = null;
          reply = "Goal canceled";
          break;
        case "robot_stop":
          motionStopActive = true;
          manualOwner = null;
          drive = idleMove;
          feedRollers = false;
          feedMode = "stop";
          reply = "Software motion stop asserted";
          break;
        case "robot_resume":
          motionStopActive = false;
          reply = "Software motion stop cleared";
          break;
        case "manual_start":
          manualOwner = typeof request.owner === "string" ? request.owner : null;
          reply = "Direct teleop lease granted";
          break;
        case "manual_stop":
          manualOwner = null;
          drive = idleMove;
          feedRollers = false;
          feedMode = "stop";
          reply = "Manual control released";
          break;
        case "logger_start":
        case "logger_stop":
          logger = request.action === "logger_start";
          reply = logger ? "RTT started" : "RTT stopped";
          break;
        case "camera_start":
        case "camera_stop":
          cameraRunning = request.action === "camera_start";
          reply = cameraRunning ? "Hikrobot camera started" : "Hikrobot camera stopped";
          break;
        default:
          return;
      }
      receipts.push({ id: request.id, ok: true, message: reply });
      if (receipts.length > 12) receipts.shift();
      log("operator", reply);
      emit(false);
    },
  };

  const context = demoContext as unknown as PanelExtensionContext;

  function readings(ms: number, target: number[]): MessageEvent[] {
    const time = ms / 700;
    const measured = target.map((rpm, i) => Math.round(rpm * 0.94 + Math.sin(time * 1.7 + i) * 3));
    const watts = measured.reduce((sum, rpm) => sum + Math.abs(rpm), 0) * 0.05 + 14;
    return [
      sample(rttTopics[0]!, { data: 24.6 - watts / 160 }, ms),
      sample(rttTopics[1]!, { data: watts }, ms),
      sample(rttTopics[2]!, { data: measured }, ms),
      sample(rttTopics[3]!, { data: target }, ms),
    ];
  }

  function demoHealth() {
    return {
      usb: {
        connected: true,
        port: "/dev/sentry-controller",
        telemetry_fresh: true,
        disconnects: motorFault ? 1 : 0,
        last_disconnect: motorFault ? "transient timeout" : "",
      },
      mcu: {
        steer_online: { LF: !motorFault, RF: true, LB: true, RB: true },
        drive_online: { LF: true, RF: true, LB: true, RB: true },
        chassis_state: motorFault ? "motor_offline" : manualOwner ? "moving" : "holding",
        feed: { indexer: true, roller_left: true, roller_right: true },
        feed_state: {
          usb_supported: true,
          active: feedRollers || feedMode !== "stop",
          rollers_on: feedRollers,
          indexer_on: feedMode !== "stop",
          stalled: false,
          mode: feedMode === "fire" || feedMode === "unjam" ? "speed" : "stop",
          steps_done: feedStepsDone,
          roller_rpm: feedRollers ? feedRollerRpm : 0,
        },
        pitch: {
          state: manualOwner ? "active" : "idle",
          fault: "none",
          online: true,
          upper_limit: false,
          lower_limit: false,
          position_rad: pitchRad,
          target_rad: pitchRad,
          soft_upper_rad: -0.45,
          soft_lower_rad: 0.08,
        },
        can: [
          { bus: 1, tec: 0, bus_off: false, error_passive: false },
          { bus: 2, tec: motorFault ? 112 : 0, bus_off: false, error_passive: motorFault },
          { bus: 3, tec: 0, bus_off: false, error_passive: false },
        ],
      },
    };
  }

  function emit(seed = false): void {
    const now = Date.now();
    const liveStatus = jsonSample(statusTopic, {
      mode,
      phase,
      map: activeMap,
      maps: ["arena", "test1", "test2"],
      goal,
      goal_target: goalTarget,
      goal_pose: goalPose,
      goal_stage_token: goalTarget ? "1797888000:123456" : null,
      goal_reason: goalReason,
      localized: mode === "nav",
      lidar_live: mode !== "idle" || sensorsRunning,
      lidar_age_ms: mode !== "idle" || sensorsRunning ? 45 : null,
      odom_live: mode !== "idle",
      health: demoHealth(),
      manual: manualOwner !== null,
      manual_owner: manualOwner,
      manual_speed_supported: true,
      head_pitch_supported: true,
      camera_pan_supported: true,
      camera_pan_inhibited: false,
      feed_control_supported: true,
      camera_supported: true,
      camera_running: cameraRunning,
      camera: {
        state: cameraRunning ? "streaming" : "stopped",
        backend: "aravis",
        usb_detected: true,
        usb_model: "Hikrobot MV-CA013-A0UC",
        usb_serial: "DEMO001",
        usb_vid_pid: "2bdf:0001",
        usb_writable: true,
        vision_owner: null,
        output_width: 640,
        output_height: 512,
        fps: cameraRunning ? 20.0 : 0.0,
        bitrate_kbps: cameraRunning ? 740.0 : 0.0,
        exposure_mode: "auto",
        exposure_ms: 12.0,
        gain_db: 8.0,
        profile: "smooth",
        message: cameraRunning ? "Streaming 640×512 @ 20.0 fps" : "Hikrobot MV-CA013-A0UC ready (ARAVIS)",
        hint: null,
        setup_cmd: null,
      },
      sensors_supported: true,
      standalone_parallel_supported: true,
      sensors_running: sensorsRunning,
      sensors_discovering: false,
      sensors_phase: sensorsRunning ? "ready" : "idle",
      motion_stop_supported: true,
      motion_stop_active: motionStopActive,
      motion_stop_published: motionStopActive,
      logger,
      logger_attached: logger,
      serial: true,
      busy: false,
      message: scenario === "nav_failed" ? `Goal failed: ${goalReason}` : "Ready",
      receipts,
    });
    const frame: MessageEvent[] = [
      liveStatus,
      sample(headYawHealthTopics[0], { data: true }, now),
      sample(headYawHealthTopics[1], { data: false }, now),
      sample(headYawHealthTopics[2], { data: false }, now),
      ...notes.splice(0),
    ];
    if (seed) {
      for (let i = 36; i > 0; --i) {
        const ms = now - i * 240;
        const t = [0, 1, 2, 3].map((w) => Math.round(Math.sin(ms / 1100 + w * 0.5) * 85));
        frame.push(...readings(ms, t));
      }
    }
    if (logger) {
      const { forward, left, turn } = drive;
      const setpoint = [
        forward - left - turn,
        forward + left + turn,
        forward + left - turn,
        forward - left + turn,
      ].map((axis) => axis * 120 * (speedScale / 0.5));
      frame.push(...readings(now, manualOwner ? setpoint : [0, 0, 0, 0]));
    }
    demoContext.onRender?.({ topics, currentFrame: frame }, () => {});
  }

  function start(): number {
    const now = Date.now();
    log("operator", "Console 0.3.0 direct-bridge offline simulation ready", now - 4200);
    log("RTT", "I: All 8 swerve motors and CAN1-3 reporting healthy", now - 2100);
    emit(true);
    return window.setInterval(() => emit(false), 240);
  }

  return { context, start, setScenario: applyScenario };
}
