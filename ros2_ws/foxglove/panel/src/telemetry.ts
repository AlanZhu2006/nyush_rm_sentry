import { token } from "./theme";

const topics = {
  voltage: "/sentry/operator/rtt/chassis_voltage_v",
  power: "/sentry/operator/rtt/chassis_power_w",
  actual: "/sentry/operator/rtt/wheel_rpm",
  target: "/sentry/operator/rtt/wheel_target_rpm",
};

export const rttTopics = Object.values(topics);

type Workspace = "navigation" | "logs" | "manual";
type Reading<T> = { time: number; value: T };
type WheelValues = (number | undefined)[];

const wheelNames = ["LF · Front left", "RF · Front right", "LB · Rear left", "RB · Rear right"];
const windowMs = 12_000;
const staleMs = 1_800;
const sampleLimit = 300;
const chartFont = "11px system-ui, sans-serif";
const monoFont = "500 10.5px ui-monospace, monospace";
const valueFont = "600 11px ui-monospace, monospace";
const formatRpm = (value: number | undefined): string =>
  value === undefined ? "—" : String(Math.round(value));

function finite(value: unknown): number | undefined {
  return typeof value === "number" && Number.isFinite(value) ? value : undefined;
}

function wheelValues(data: unknown): WheelValues | undefined {
  if (!Array.isArray(data) && !(ArrayBuffer.isView(data) && "length" in data)) {
    return undefined;
  }
  const values = data as ArrayLike<unknown>;
  return wheelNames.map((_, index) => finite(values[index]));
}

function setText(element: HTMLElement | null, text: string): void {
  if (element && element.textContent !== text) {
    element.textContent = text;
  }
}

function appendSample(samples: Reading<WheelValues>[], sample: Reading<WheelValues>): void {
  samples.push(sample);
  const cutoff = sample.time - windowMs;
  let first = Math.max(0, samples.length - sampleLimit);
  while (first < samples.length && samples[first]!.time < cutoff) {
    first++;
  }
  if (first > 0) {
    samples.splice(0, first);
  }
}

export function createTelemetryView(root: HTMLElement): {
  ingest: (topic: string, message: unknown, time?: number) => void;
  reset: () => void;
  setActive: (mode: Workspace) => void;
  destroy: () => void;
} {
  const voltageElement = root.querySelector<HTMLElement>('[data-rtt="voltage"]');
  const powerElement = root.querySelector<HTMLElement>('[data-rtt="power"]');
  const wheelState = root.querySelector<HTMLElement>('[data-rtt="wheel-state"]');
  const wheelElements = wheelNames.map((_, index) =>
    root.querySelector<HTMLElement>(`[data-rtt="wheel-${index}"]`));
  const canvas = root.querySelector<HTMLCanvasElement>('[data-rtt="traces"]');
  const actualSamples: Reading<WheelValues>[] = [];
  const targetSamples: Reading<WheelValues>[] = [];
  let voltage: Reading<number> | undefined;
  let power: Reading<number> | undefined;
  let lastActual: Reading<WheelValues> | undefined;
  let active: Workspace = "navigation";
  let frame: number | undefined;
  let lastDrawAt = -Infinity;

  function refreshReadouts(): void {
    const now = performance.now();
    const isFresh = (sample: Reading<unknown> | undefined): boolean =>
      sample !== undefined && now - sample.time <= staleMs;
    setText(voltageElement, isFresh(voltage) ? `${voltage!.value.toFixed(1)} V` : "—");
    setText(powerElement, isFresh(power) ? `${power!.value.toFixed(1)} W` : "—");

    const values = isFresh(lastActual) ? lastActual!.value : [];
    const reported = values.filter((value) => value !== undefined).length;
    const wheelStatus = !lastActual ? "Waiting for wheel feedback"
      : isFresh(lastActual) ? `${reported}/4 wheels reporting`
      : "Wheel feedback stale";
    setText(wheelState, wheelStatus);
    wheelElements.forEach((element, index) => {
      const rpm = values[index];
      setText(element, rpm === undefined ? "—" : `${Math.round(rpm)} rpm`);
    });
  }

  function drawTraces(): void {
    frame = undefined;
    if (!canvas || active !== "logs") {
      return;
    }
    const { width, height } = canvas.getBoundingClientRect();
    if (width <= 0 || height <= 0) {
      return;
    }
    const context = canvas.getContext("2d");
    if (!context) {
      return;
    }
    const scale = Math.min(window.devicePixelRatio || 1, 3);
    const pixelsWide = Math.round(width * scale);
    const pixelsHigh = Math.round(height * scale);
    if (canvas.width !== pixelsWide || canvas.height !== pixelsHigh) {
      canvas.width = pixelsWide;
      canvas.height = pixelsHigh;
    }

    // Read the theme each frame so the chart follows a light/dark switch.
    const actualColor = token(canvas, "--chart-actual", "#3ddc97");
    const targetColor = token(canvas, "--chart-target", "#8c9aab");
    const labelColor = token(canvas, "--chart-label", "#8c9aab");
    const inkColor = token(canvas, "--chart-ink", "#c9d3de");
    const tileColor = token(canvas, "--chart-tile", "#0d1218");
    const gridColor = token(canvas, "--chart-grid", "#1d2732");
    const now = performance.now();
    lastDrawAt = now;
    const firstTime = now - windowMs;
    const actual = actualSamples.filter((sample) => sample.time >= firstTime);
    const target = targetSamples.filter((sample) => sample.time >= firstTime);
    const lastTarget = target.at(-1);
    let ceiling = 100;
    for (const sample of [...actual, ...target]) {
      for (const rpm of sample.value) {
        ceiling = Math.max(ceiling, Math.abs(rpm ?? 0));
      }
    }
    ceiling = Math.ceil(ceiling / 100) * 100;

    context.setTransform(scale, 0, 0, scale, 0, 0);
    context.clearRect(0, 0, width, height);
    context.textBaseline = "middle";
    const gap = 9;
    const headerHeight = 20;
    const columns = width >= 475 || height < 255 ? 2 : 1;
    const rows = Math.ceil(wheelNames.length / columns);
    const tileWidth = (width - gap * (columns - 1)) / columns;
    const tileHeight = (height - headerHeight - gap * (rows - 1)) / rows;
    if (tileWidth < 70 || tileHeight < 32) {
      return;
    }

    context.font = monoFont;
    context.fillStyle = labelColor;
    const chartLabel = width >= 300 ? `Last 12 s · ±${ceiling} rpm` : "Last 12 s · rpm";
    context.fillText(chartLabel, 1, 7);
    if (width >= 282) {
      const legend = (text: string, color: string, x: number, dash: number[]): void => {
        context.strokeStyle = color;
        context.lineWidth = 1.5;
        context.setLineDash(dash);
        context.beginPath();
        context.moveTo(x, 7);
        context.lineTo(x + 15, 7);
        context.stroke();
        context.setLineDash([]);
        context.fillStyle = labelColor;
        context.fillText(text, x + 19, 7);
      };
      legend("Actual", actualColor, width - 125, []);
      legend("Target", targetColor, width - 64, [4, 3]);
    }

    wheelNames.forEach((name, index) => {
      const x = (index % columns) * (tileWidth + gap);
      const y = headerHeight + Math.floor(index / columns) * (tileHeight + gap);
      const left = x + 9;
      const right = x + tileWidth - 9;
      const top = y + 24;
      const bottom = y + tileHeight - 6;
      const hasTrace = actual.some((sample) => sample.value[index] !== undefined) ||
        target.some((sample) => sample.value[index] !== undefined);

      context.fillStyle = tileColor;
      context.strokeStyle = gridColor;
      context.lineWidth = 1;
      context.beginPath();
      context.roundRect(x + 0.5, y + 0.5, tileWidth - 1, tileHeight - 1, 7);
      context.fill();
      context.stroke();
      const rpm = lastActual && now - lastActual.time <= staleMs
        ? lastActual.value[index]
        : undefined;
      const targetRpm = lastTarget && now - lastTarget.time <= staleMs
        ? lastTarget.value[index]
        : undefined;
      const readout = tileWidth >= 180
        ? `${formatRpm(rpm)} / ${formatRpm(targetRpm)}`
        : formatRpm(rpm);
      context.font = valueFont;
      const labelSpace = right - left - context.measureText(readout).width - 8;
      context.fillStyle = rpm === undefined ? labelColor : actualColor;
      context.textAlign = "right";
      context.fillText(readout, right, y + 12);
      context.textAlign = "left";
      context.font = chartFont;
      context.fillStyle = inkColor;
      context.fillText(labelSpace >= context.measureText(name).width ? name : name.slice(0, 2), left, y + 12);

      if (bottom - top < 12) {
        return;
      }
      if (!hasTrace) {
        context.font = chartFont;
        context.fillStyle = labelColor;
        context.fillText("No wheel data", left, (top + bottom) / 2);
        return;
      }
      context.strokeStyle = gridColor;
      context.lineWidth = 1;
      context.beginPath();
      for (let step = 0; step <= 4; step++) {
        const tick = left + (step / 4) * (right - left);
        context.moveTo(tick, top);
        context.lineTo(tick, bottom);
      }
      const midpoint = (top + bottom) / 2;
      context.moveTo(left, midpoint);
      context.lineTo(right, midpoint);
      context.stroke();

      const drawSeries = (samples: Reading<WheelValues>[], color: string, dash: number[]): void => {
        context.strokeStyle = color;
        context.fillStyle = color;
        context.lineWidth = dash.length ? 1.25 : 1.7;
        context.setLineDash(dash);
        context.beginPath();
        let previousTime: number | undefined;
        let lastPoint: [number, number] | undefined;
        for (const sample of samples) {
          const value = sample.value[index];
          if (value === undefined) {
            previousTime = undefined;
            continue;
          }
          const px = left + ((sample.time - firstTime) / windowMs) * (right - left);
          const py = midpoint - (value / ceiling) * ((bottom - top) / 2);
          if (previousTime === undefined || sample.time - previousTime > staleMs) {
            context.moveTo(px, py);
          } else {
            context.lineTo(px, py);
          }
          lastPoint = [px, py];
          previousTime = sample.time;
        }
        context.stroke();
        context.setLineDash([]);
        if (lastPoint && dash.length === 0) {
          context.beginPath();
          context.arc(lastPoint[0], lastPoint[1], 1.8, 0, Math.PI * 2);
          context.fill();
        }
      };
      drawSeries(target, targetColor, [4, 3]);
      drawSeries(actual, actualColor, []);
    });
  }

  function scheduleDraw(force = false): void {
    if (canvas && active === "logs" && frame === undefined &&
      (force || performance.now() - lastDrawAt >= 85)) {
      frame = window.requestAnimationFrame(drawTraces);
    }
  }

  function ingest(topic: string, message: unknown, time = performance.now()): void {
    if (!rttTopics.includes(topic)) {
      return;
    }
    const value = typeof message === "object" && message !== null && "data" in message
      ? message.data
      : message;
    if (topic === topics.voltage || topic === topics.power) {
      const number = finite(value);
      const reading = number === undefined ? undefined : { time, value: number };
      if (topic === topics.voltage) {
        voltage = reading;
      } else {
        power = reading;
      }
    } else {
      const wheels = wheelValues(value);
      if (!wheels) {
        return;
      }
      const sample = { time, value: wheels };
      if (topic === topics.actual) {
        lastActual = sample;
        appendSample(actualSamples, sample);
      } else {
        appendSample(targetSamples, sample);
      }
      scheduleDraw();
    }
    refreshReadouts();
  }

  const resize = () => scheduleDraw(true);
  const observer = canvas && typeof ResizeObserver !== "undefined" ? new ResizeObserver(resize) : undefined;
  if (canvas) {
    observer?.observe(canvas);
    window.addEventListener("resize", resize);
  }
  const timer = window.setInterval(() => {
    refreshReadouts();
    scheduleDraw();
  }, 250);
  refreshReadouts();

  return {
    ingest,
    reset() {
      actualSamples.length = 0;
      targetSamples.length = 0;
      voltage = undefined;
      power = undefined;
      lastActual = undefined;
      refreshReadouts();
      scheduleDraw(true);
    },
    setActive(mode) {
      if (active !== mode) {
        active = mode;
        refreshReadouts();
        scheduleDraw(true);
      }
    },
    destroy() {
      window.clearInterval(timer);
      observer?.disconnect();
      window.removeEventListener("resize", resize);
      if (frame !== undefined) {
        window.cancelAnimationFrame(frame);
      }
    },
  };
}
