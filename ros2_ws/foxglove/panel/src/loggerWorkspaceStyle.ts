export const loggerWorkspaceStyle = `
  .nyush-operator .logger-workspace {
    grid-column: 1 / -1;
    min-width: 0;
    min-height: 0;
    overflow: auto;
    color: var(--ink);
  }
  .nyush-operator .logger-wrap {
    width: 100%;
    max-width: 1480px;
    min-width: 0;
    display: grid;
    grid-template-columns: minmax(0, 1fr);
    gap: 10px;
  }
  .nyush-operator .logger-top {
    display: flex;
    align-items: center;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 10px 16px;
    padding: 12px 14px;
    border: 1px solid var(--stroke);
    border-radius: var(--radius);
    background: var(--surface);
    box-shadow: var(--elevation);
  }
  .nyush-operator .logger-top h2 { font-size: 15px; line-height: 1.2; font-weight: 650; }
  .nyush-operator .logger-muted { margin: 3px 0 0; color: var(--muted); font-size: 12px; }
  .nyush-operator .logger-actions, .nyush-operator .logger-status, .nyush-operator .logger-tabs, .nyush-operator .logger-levels {
    display: flex;
    align-items: center;
    flex-wrap: wrap;
    gap: 6px;
  }
  .nyush-operator .logger-status {
    gap: 0;
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    background: var(--sunken);
    overflow: hidden;
  }
  .nyush-operator .logger-pill {
    display: inline-flex;
    align-items: baseline;
    gap: 6px;
    padding: 6px 11px;
    border-right: 1px solid var(--stroke);
    color: var(--muted);
    font-size: 10.5px;
    font-weight: 650;
    letter-spacing: .07em;
    text-transform: uppercase;
    white-space: nowrap;
  }
  .nyush-operator .logger-pill strong {
    color: var(--ink);
    font: 600 12px var(--font-mono);
    letter-spacing: 0;
    text-transform: none;
  }
  .nyush-operator .logger-pill[data-logger-attachment] { font: 600 11.5px var(--font-mono); letter-spacing: 0; text-transform: none; color: var(--muted); }
  .nyush-operator .logger-pill[data-tone="attached"] { color: var(--ok); background: var(--ok-soft); }
  .nyush-operator .logger-pill[data-tone="idle"] { color: var(--muted); }
  .nyush-operator .logger-panel {
    min-width: 0;
    padding: 12px 14px;
    border: 1px solid var(--stroke);
    border-radius: var(--radius);
    background: var(--surface);
    box-shadow: var(--elevation);
  }
  .nyush-operator .logger-panel h2 { font-size: 13.5px; line-height: 1.35; }
  .nyush-operator .logger-panel-head { display: flex; align-items: center; justify-content: space-between; flex-wrap: wrap; gap: 6px 8px; }
  .nyush-operator .logger-panel-head > span { color: var(--muted); font: 500 11.5px var(--font-mono); }
  .nyush-operator .logger-tabs.logger-panel { width: 100%; max-width: 100%; padding: 3px; gap: 2px; border-radius: 9px; box-shadow: none; }
  .nyush-operator .logger-tabs button, .nyush-operator .logger-levels button {
    min-height: 28px;
    padding: 4px 11px;
    border: 1px solid transparent;
    border-radius: 6px;
    background: transparent;
    color: var(--muted);
    font-size: 12px;
  }
  .nyush-operator .logger-tabs button:not(:disabled):hover, .nyush-operator .logger-levels button:not(:disabled):hover { color: var(--ink); border-color: transparent; }
  .nyush-operator .logger-tabs button[aria-selected="true"], .nyush-operator .logger-levels button[aria-pressed="true"] {
    border-color: var(--stroke-strong);
    background: var(--raised);
    color: var(--ink);
  }
  .nyush-operator .logger-levels { padding: 3px; gap: 2px; width: max-content; border: 1px solid var(--stroke); border-radius: 8px; background: var(--sunken); }
  .nyush-operator .logger-two-up { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 10px; }
  .nyush-operator .logger-wheel-chart { display: block; margin-top: 10px; width: 100%; height: clamp(320px, 60vh, 520px); }
  .nyush-operator .logger-kv { margin: 10px 0 0; display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 6px; }
  .nyush-operator .logger-kv div { min-width: 0; padding: 7px 9px; border: 1px solid var(--stroke); border-radius: var(--radius-sm); background: var(--sunken); }
  .nyush-operator .logger-kv dt { font-size: 10.5px; letter-spacing: .06em; text-transform: uppercase; color: var(--muted); }
  .nyush-operator .logger-kv dd { margin: 2px 0 0; font: 600 13px var(--font-mono); overflow-wrap: anywhere; }
  .nyush-operator .logger-topics { margin: 10px 0 0; padding-left: 17px; color: var(--muted); }
  .nyush-operator .logger-topics code { font: 500 11.5px var(--font-mono); color: var(--ink-2); overflow-wrap: anywhere; }
  .nyush-operator .logger-log-panel { display: grid; gap: 10px; }
  .nyush-operator .logger-log-tools { flex-wrap: wrap; padding: 0; }
  .nyush-operator .logger-log-panel .log-stream { min-height: 240px; max-height: min(57vh, 520px); margin: 0; }
  @container (max-width: 590px) {
    .nyush-operator .logger-top h2 { font-size: 14px; }
    .nyush-operator .logger-two-up { grid-template-columns: 1fr; }
  }
`;
