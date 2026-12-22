export const headYawHealthTopics = [
  "/sentry/head_yaw_online",
  "/sentry/head_yaw_right_limit",
  "/sentry/head_yaw_left_limit",
] as const;

const [onlineTopic, rightLimitTopic, leftLimitTopic] = headYawHealthTopics;
const healthTopics = new Set<string>(headYawHealthTopics);
const staleAfterMs = 2500;

type HeadYawHealth = { online?: boolean; leftLimit?: boolean; rightLimit?: boolean };

const style = `
  :host { display: block; color: var(--ink, #233743); font: inherit; min-width: 0; }
  * { box-sizing: border-box; }
  article { display: grid; gap: 9px; }
  header { display: flex; align-items: center; justify-content: space-between; gap: 5px; }
  h3, p, dl, dd { margin: 0; }
  h3 { color: inherit; font: inherit; font-size: 13px; font-weight: 650; }
  .source {
    border: 1px solid var(--stroke, #d5e1e8); border-radius: 999px; padding: 2px 7px;
    background: var(--field, #f5f8fa); color: var(--muted, #516778);
    font-size: 11px; line-height: 1.35; white-space: nowrap;
  }
  .source[data-demo] {
    border-color: #b7decf; background: var(--teal-soft, #e6f5ef); color: var(--teal, #14735e);
  }
  .source[data-health="current"] {
    border-color: #b7decf; background: var(--teal-soft, #e6f5ef); color: var(--teal, #14735e);
  }
  .source:is([data-health="partial"], [data-health="stale"]), dd[data-warning] {
    color: var(--amber, #845615);
  }
  p { color: var(--muted, #516778); font-size: 12px; }
  dl { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 8px; }
  dt { color: var(--muted, #516778); font-size: 11px; }
  dd { font-weight: 640; font-variant-numeric: tabular-nums; }
  .preview { display: flex; align-items: center; justify-content: space-between; gap: 4px; }
  figure { display: grid; place-items: center; flex: 0 0 64px; width: 64px; height: 64px; margin: 0; }
  .dial {
    position: relative; width: 54px; height: 54px; border: 1px solid #aac6d0; border-radius: 100%;
    background:
      linear-gradient(90deg, transparent 49%, #dde7eb 49% 51%, transparent 51%),
      linear-gradient(transparent 49%, #dde7eb 49% 51%, transparent 51%), #f4f9fa;
  }
  .dial::before {
    content: ""; position: absolute; top: 4px; left: calc(50% - 2px); width: 4px; height: 4px;
    border-radius: 50%; background: #658793;
  }
  .dial::after {
    content: ""; position: absolute; inset: calc(50% - 2px); border-radius: 50%; background: #14735e;
  }
  .needle {
    position: absolute; left: calc(50% - 1px); bottom: 50%; width: 3px; height: 19px;
    border-radius: 9px; background: #14735e; transform: rotate(var(--angle, 0deg));
    transform-origin: center bottom;
  }
  .steppers { display: flex; align-items: center; gap: 5px; }
  button {
    min-width: 38px; min-height: 32px; padding: 4px 6px; border: 1px solid var(--stroke, #d5e1e8);
    border-radius: 6px; background: var(--surface, #fff); color: inherit;
    font: inherit; font-size: 12px; font-weight: 630; cursor: pointer;
  }
  button:hover:not(:disabled) { background: var(--teal-soft, #e6f5ef); }
  button:focus-visible { outline: 2px solid var(--focus, #196cac); outline-offset: 2px; }
  button:disabled { color: var(--muted, #516778); cursor: default; opacity: .75; }
  output { min-width: 47px; text-align: center; font-weight: 650; font-variant-numeric: tabular-nums; }
  [hidden] { display: none !important; }
`;

export function createHeadYawView(host: HTMLElement, { demoOnly }: { demoOnly: boolean }): {
  setActive(active: boolean): void;
  ingest(topic: string, message: unknown): void;
  getHealth(maxAgeMs?: number): HeadYawHealth;
  reset(): void;
  destroy(): void;
} {
  const panelWindow = host.ownerDocument.defaultView ?? window;
  const mount = host.shadowRoot ?? host.attachShadow({ mode: "open" });
  mount.innerHTML = `
    <style>${style}</style>
    <article aria-label="Head Yaw diagnostics">
      <header>
        <h3>Head Yaw</h3>
        <span class="source" ${demoOnly ? "data-demo" : ""}>${demoOnly ? "Simulated" : "Waiting for health"}</span>
      </header>
      <div class="preview" ${demoOnly ? "" : "hidden"}>
        <figure aria-hidden="true"><div class="dial"><i class="needle"></i></div></figure>
        <div class="steppers" role="group" aria-label="Simulated yaw angle">
          <button data-step="-5" type="button" aria-label="Decrease simulated yaw by 5 degrees">−5°</button>
          <output aria-label="Simulated yaw angle" aria-live="polite"></output>
          <button data-step="5" type="button" aria-label="Increase simulated yaw by 5 degrees">+5°</button>
        </div>
      </div>
      <dl ${demoOnly ? "hidden" : ""}>
        <div><dt>Controller</dt><dd data-health-field="controller">—</dd></div>
        <div><dt>Left limit</dt><dd data-health-field="left">—</dd></div>
        <div><dt>Right limit</dt><dd data-health-field="right">—</dd></div>
      </dl>
      <p data-health-age>${demoOnly ? "Local angle preview." : "Waiting for controller health and limit reports."}</p>
    </article>
  `;

  const dial = mount.querySelector<HTMLElement>(".dial")!;
  const value = mount.querySelector<HTMLOutputElement>("output")!;
  const buttons = Array.from(mount.querySelectorAll<HTMLButtonElement>("[data-step]"));
  const source = mount.querySelector<HTMLElement>(".source")!;
  const age = mount.querySelector<HTMLElement>("[data-health-age]")!;
  const fields = [
    { topic: onlineTopic, node: mount.querySelector<HTMLElement>('[data-health-field="controller"]')!,
      match: "Online", other: "Offline", warnOn: false },
    { topic: leftLimitTopic, node: mount.querySelector<HTMLElement>('[data-health-field="left"]')!,
      match: "Reached", other: "Clear", warnOn: true },
    { topic: rightLimitTopic, node: mount.querySelector<HTMLElement>('[data-health-field="right"]')!,
      match: "Reached", other: "Clear", warnOn: true },
  ];
  const readings = new Map<string, { value: boolean; time: number }>();
  let active = false;
  let angle = 0;
  let ageTimer: number | undefined;

  function draw(): void {
    dial.style.setProperty("--angle", `${angle}deg`);
    value.value = `${angle > 0 ? "+" : ""}${angle}°`;
    for (const button of buttons) button.disabled = !demoOnly || !active;
  }

  function freshValue(topic: string, now: number, maxAgeMs = staleAfterMs): boolean | undefined {
    const reading = readings.get(topic);
    return reading && now - reading.time <= maxAgeMs ? reading.value : undefined;
  }

  function drawHealth(): void {
    const now = panelWindow.performance.now();
    let fresh = 0;
    let latest = -Infinity;
    for (const { topic, node, match, other, warnOn } of fields) {
      const reading = readings.get(topic);
      const value = freshValue(topic, now);
      if (reading) latest = Math.max(latest, reading.time);
      if (value !== undefined) fresh++;
      const text = value === undefined ? "—" : value ? match : other;
      if (node.textContent !== text) node.textContent = text;
      node.toggleAttribute("data-warning", value === warnOn);
    }

    const status = fresh === fields.length ? "current" : fresh > 0 ? "partial" : readings.size ? "stale" : "waiting";
    const statusText = {
      current: "Health current", partial: "Partial health", stale: "Health stale", waiting: "Waiting for health",
    }[status];
    if (source.textContent !== statusText) source.textContent = statusText;
    if (source.dataset.health !== status) source.dataset.health = status;
    const timing = Number.isFinite(latest)
      ? `Last report ${((now - latest) / 1000).toFixed(1)} s ago`
      : "Waiting for controller health and limit reports.";
    if (age.textContent !== timing) age.textContent = timing;
  }

  function stopAgeTimer(): void {
    if (ageTimer !== undefined) {
      panelWindow.clearInterval(ageTimer);
      ageTimer = undefined;
    }
  }

  for (const button of buttons) {
    button.addEventListener("click", () => {
      if (!demoOnly || !active) return;
      const step = Number(button.dataset.step);
      angle = ((angle + step + 540) % 360) - 180;
      draw();
    });
  }
  draw();

  return {
    setActive(next) {
      if (active !== next) {
        active = next;
        if (demoOnly) draw();
        else if (next) {
          drawHealth();
          ageTimer = panelWindow.setInterval(drawHealth, 250);
        } else {
          stopAgeTimer();
        }
      }
    },
    ingest(topic, message) {
      if (demoOnly || !healthTopics.has(topic)) return;
      const sample = typeof message === "object" && message !== null && "data" in message
        ? message.data : message;
      if (typeof sample !== "boolean") return;
      readings.set(topic, { value: sample, time: panelWindow.performance.now() });
      if (active) drawHealth();
    },
    getHealth(maxAgeMs = staleAfterMs) {
      const now = panelWindow.performance.now();
      const online = freshValue(onlineTopic, now, maxAgeMs);
      const leftLimit = freshValue(leftLimitTopic, now, maxAgeMs);
      const rightLimit = freshValue(rightLimitTopic, now, maxAgeMs);
      return {
        ...(online === undefined ? {} : { online }),
        ...(leftLimit === undefined ? {} : { leftLimit }),
        ...(rightLimit === undefined ? {} : { rightLimit }),
      };
    },
    reset() {
      readings.clear();
      if (!demoOnly && active) drawHealth();
    },
    destroy() {
      active = false;
      stopAgeTimer();
      readings.clear();
      mount.replaceChildren();
    },
  };
}
