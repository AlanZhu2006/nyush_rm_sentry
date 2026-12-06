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
  p { color: var(--muted, #516778); font-size: 12px; }
  dl { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 8px; }
  dt { color: var(--muted, #516778); font-size: 11px; }
  dd { font-weight: 640; font-variant-numeric: tabular-nums; }
  .preview { display: flex; align-items: center; justify-content: space-between; gap: 4px; }
  figure { display: grid; place-items: center; flex: 0 0 64px; width: 64px; height: 64px; margin: 0; }
  .gauge {
    position: relative; width: 54px; height: 54px; border: 1px solid #aac6d0; border-radius: 100%;
    background:
      linear-gradient(90deg, transparent 49%, #dde7eb 49% 51%, transparent 51%),
      linear-gradient(transparent 49%, #dde7eb 49% 51%, transparent 51%), #f4f9fa;
  }
  .gauge::before {
    content: ""; position: absolute; top: 4px; left: calc(50% - 2px); width: 4px; height: 4px;
    border-radius: 50%; background: #658793;
  }
  .gauge::after {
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
  destroy(): void;
} {
  const mount = host.shadowRoot ?? host.attachShadow({ mode: "open" });
  mount.innerHTML = `
    <style>${style}</style>
    <article aria-label="Head Yaw diagnostics">
      <header>
        <h3>Head Yaw</h3>
        <span class="source" ${demoOnly ? "data-demo" : ""}>${demoOnly ? "Simulated" : "No telemetry"}</span>
      </header>
      <div class="preview" ${demoOnly ? "" : "hidden"}>
        <figure aria-hidden="true"><div class="gauge"><i class="needle"></i></div></figure>
        <div class="steppers" role="group" aria-label="Simulated yaw angle">
          <button data-step="-5" type="button" aria-label="Decrease simulated yaw by 5 degrees">−5°</button>
          <output aria-label="Simulated yaw angle" aria-live="polite"></output>
          <button data-step="5" type="button" aria-label="Increase simulated yaw by 5 degrees">+5°</button>
        </div>
      </div>
      <dl ${demoOnly ? "hidden" : ""}>
        <div><dt>Angle</dt><dd>—</dd></div>
        <div><dt>Encoder</dt><dd>—</dd></div>
        <div><dt>Tracking error</dt><dd>—</dd></div>
      </dl>
      <p>${demoOnly ? "Local angle preview." : "The current ROS feed has no yaw feedback."}</p>
    </article>
  `;

  const gauge = mount.querySelector<HTMLElement>(".gauge")!;
  const value = mount.querySelector<HTMLOutputElement>("output")!;
  const buttons = Array.from(mount.querySelectorAll<HTMLButtonElement>("[data-step]"));
  let active = false;
  let angle = 0;

  function draw(): void {
    gauge.style.setProperty("--angle", `${angle}deg`);
    value.value = `${angle > 0 ? "+" : ""}${angle}°`;
    for (const button of buttons) button.disabled = !demoOnly || !active;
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
        draw();
      }
    },
    destroy() {
      active = false;
      mount.replaceChildren();
    },
  };
}
