type PanDirection = -1 | 0 | 1;

type CameraPanState = {
  active: boolean;
  supported: boolean;
  owned: boolean;
  online?: boolean;
  leftLimit?: boolean;
  rightLimit?: boolean;
};

type CameraPanOptions = {
  demoOnly: boolean;
  onChange: (direction: PanDirection) => void;
};

const statusExpiryMs = 500;
const holdIntervalMs = 50;
const demoRate = 20;
const demoLimit = 90;

export function createCameraPanView(host: HTMLElement, options: CameraPanOptions): {
  update: (state: CameraPanState) => void;
  release: () => void;
  destroy: () => void;
} {
  const document = host.ownerDocument;
  const window = document.defaultView!;
  const section = document.createElement("section");
  section.setAttribute("aria-label", "Camera pan");
  section.style.display = "grid";
  section.style.gap = "5px";
  section.innerHTML = `
    <div class="row">
      <strong>Camera pan</strong>
      <span class="section-note" data-camera-ref="status" role="status"></span>
      <output class="section-note" data-camera-ref="angle" aria-label="Simulated camera angle" hidden></output>
    </div>
    <div class="keys" role="group" aria-label="Hold to pan the camera" style="grid-template-columns: repeat(2, minmax(0, 1fr))">
      <button type="button" data-camera-ref="left" disabled>Hold left</button>
      <button type="button" data-camera-ref="right" disabled>Hold right</button>
    </div>
  `;
  host.replaceChildren(section);

  const left = section.querySelector<HTMLButtonElement>('[data-camera-ref="left"]')!;
  const right = section.querySelector<HTMLButtonElement>('[data-camera-ref="right"]')!;
  const status = section.querySelector<HTMLElement>('[data-camera-ref="status"]')!;
  const angle = section.querySelector<HTMLOutputElement>('[data-camera-ref="angle"]')!;
  let state: CameraPanState = { active: false, supported: false, owned: false };
  let updatedAt = -Infinity;
  let held: { button: HTMLButtonElement; direction: -1 | 1; pointerId?: number; key?: string } | undefined;
  let timer: number | undefined;
  let demoAngle = 0;
  let demoTimestamp = 0;
  let destroyed = false;

  function limitsKnown(): boolean {
    return typeof state.leftLimit === "boolean" && typeof state.rightLimit === "boolean";
  }

  function statusFresh(): boolean {
    return window.performance.now() - updatedAt <= statusExpiryMs;
  }

  function mayHold(direction: -1 | 1): boolean {
    if (destroyed || state.active !== true || document.visibilityState === "hidden" || !document.hasFocus()) {
      return false;
    }
    if (options.demoOnly) {
      return direction === -1 ? demoAngle > -demoLimit : demoAngle < demoLimit;
    }
    return statusFresh() && state.supported === true && state.owned === true && state.online === true && limitsKnown() &&
      (direction === -1 ? state.leftLimit === false : state.rightLimit === false);
  }

  function caption(): string {
    if (options.demoOnly) return "Simulation";
    if (!state.active) return "Controls inactive";
    if (!state.owned) return "Acquire control to pan";
    if (!statusFresh() || state.online === undefined) return "Waiting for camera status";
    if (!state.online) return "Camera offline";
    if (!limitsKnown()) return "Waiting for limit status";
    if (state.leftLimit && state.rightLimit) return "Both limits reached";
    if (state.leftLimit) return "Left limit reached";
    if (state.rightLimit) return "Right limit reached";
    if (held) return held.direction === -1 ? "Panning left" : "Panning right";
    return "Ready";
  }

  function render(): void {
    section.hidden = state.supported !== true && !options.demoOnly;
    left.disabled = !mayHold(-1);
    right.disabled = !mayHold(1);
    left.dataset.held = String(held?.direction === -1);
    right.dataset.held = String(held?.direction === 1);
    const message = caption();
    if (status.textContent !== message) status.textContent = message;
    angle.hidden = !options.demoOnly;
    if (options.demoOnly) {
      const value = Math.round(demoAngle) + "°";
      if (angle.textContent !== value) angle.textContent = value;
    }
  }

  function release(): void {
    const gesture = held;
    if (!gesture) return;
    held = undefined;
    if (timer !== undefined) {
      window.clearInterval(timer);
      timer = undefined;
    }
    try {
      if (gesture.pointerId !== undefined && gesture.button.hasPointerCapture(gesture.pointerId)) {
        gesture.button.releasePointerCapture(gesture.pointerId);
      }
    } catch {
      // Pointer capture may already have been revoked by the browser.
    }
    render();
    if (!options.demoOnly) options.onChange(0);
  }

  function updateHold(): void {
    if (!held) return;
    if (!mayHold(held.direction)) {
      release();
      return;
    }
    if (!options.demoOnly) return;
    const now = window.performance.now();
    const duration = Math.min(0.10, Math.max(0, (now - demoTimestamp) / 1000));
    demoTimestamp = now;
    demoAngle = Math.max(-demoLimit, Math.min(demoLimit, demoAngle + duration * demoRate * held.direction));
    if (!mayHold(held.direction)) {
      release();
    } else {
      render();
    }
  }

  function press(event: PointerEvent, button: HTMLButtonElement, direction: -1 | 1): void {
    if (event.button !== 0 || held || !mayHold(direction)) return;
    event.preventDefault();
    button.focus({ preventScroll: true });
    try {
      button.setPointerCapture(event.pointerId);
    } catch {
      return;
    }
    start({ button, pointerId: event.pointerId, direction });
  }

  function start(gesture: NonNullable<typeof held>): void {
    held = gesture;
    demoTimestamp = window.performance.now();
    timer = window.setInterval(updateHold, holdIntervalMs);
    render();
    if (!options.demoOnly) options.onChange(gesture.direction);
  }

  function end(event: PointerEvent): void {
    if (held?.pointerId === event.pointerId) release();
  }

  function onVisibility(): void {
    if (document.visibilityState === "hidden") release();
    render();
  }

  for (const [button, direction] of [[left, -1], [right, 1]] as const) {
    button.addEventListener("pointerdown", (event) => press(event, button, direction));
    button.addEventListener("keydown", (event) => {
      if (event.key !== " " && event.key !== "Enter") return;
      event.preventDefault();
      if (!event.repeat && !held && mayHold(direction)) start({ button, direction, key: event.key });
    });
    button.addEventListener("keyup", (event) => {
      if (held?.key === event.key && held.button === button) {
        event.preventDefault();
        release();
      }
    });
    button.addEventListener("pointerup", end);
    button.addEventListener("pointercancel", end);
    button.addEventListener("lostpointercapture", end);
    button.addEventListener("blur", release);
  }
  window.addEventListener("blur", release);
  window.addEventListener("focus", render);
  document.addEventListener("visibilitychange", onVisibility);

  render();
  return {
    update(next) {
      if (destroyed) return;
      const expired = !options.demoOnly && !statusFresh();
      state = next;
      updatedAt = window.performance.now();
      if (held && (expired || !mayHold(held.direction))) release();
      else render();
    },
    release,
    destroy() {
      if (destroyed) return;
      destroyed = true;
      release();
      window.removeEventListener("blur", release);
      window.removeEventListener("focus", render);
      document.removeEventListener("visibilitychange", onVisibility);
      section.remove();
    },
  };
}
