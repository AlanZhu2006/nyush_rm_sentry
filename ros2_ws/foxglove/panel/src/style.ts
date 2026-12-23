import { themeTokens } from "./theme";

export const panelStyle = `
  ${themeTokens}
  .nyush-operator {
    container-type: inline-size;
    box-sizing: border-box;
    display: flex;
    flex-direction: column;
    gap: 8px;
    padding: 0 10px 10px;
    height: 100%;
    min-height: 100%;
    overflow: auto;
    color: var(--ink);
    background: var(--bg);
    font: 12.5px/1.45 var(--font-ui);
    -webkit-font-smoothing: antialiased;
    outline: none;
  }

  .nyush-operator *, .nyush-operator *::before, .nyush-operator *::after { box-sizing: border-box; }
  .nyush-operator [hidden] { display: none !important; }
  .nyush-operator :is(h1, h2, h3, p, dl, dd) { margin: 0; }
  .nyush-operator h1 { font-size: 14.5px; line-height: 1.15; font-weight: 700; letter-spacing: -.015em; white-space: nowrap; }
  .nyush-operator h2 { font-size: 13px; line-height: 1.3; font-weight: 650; }
  .nyush-operator h3, .nyush-operator .micro {
    color: var(--muted);
    font-size: 10px;
    font-weight: 650;
    line-height: 1.35;
    letter-spacing: .09em;
    text-transform: uppercase;
  }
  .nyush-operator label { min-width: 0; }
  .nyush-operator kbd { font: inherit; }

  .nyush-operator button, .nyush-operator input, .nyush-operator select {
    min-width: 0;
    min-height: 31px;
    max-width: 100%;
    padding: 4px 10px;
    border: 1px solid var(--stroke-strong);
    border-radius: var(--radius-sm);
    color: var(--ink);
    background: var(--raised);
    font: inherit;
  }
  .nyush-operator :is(input, select) { background: var(--sunken); border-color: var(--stroke); }
  .nyush-operator input::placeholder { color: var(--muted); }
  .nyush-operator button {
    cursor: pointer;
    font-weight: 600;
    transition: background-color .12s, border-color .12s, color .12s, box-shadow .12s, transform .08s;
  }
  .nyush-operator button:not(:disabled):hover { border-color: var(--muted); }
  .nyush-operator button[data-primary] {
    color: var(--accent-ink);
    background: var(--accent);
    border-color: var(--accent);
  }
  .nyush-operator button[data-primary]:not(:disabled):hover {
    background: var(--accent-strong);
    border-color: var(--accent-strong);
  }
  .nyush-operator button[data-resume] {
    color: #062115;
    background: var(--ok);
    border-color: var(--ok);
    font-weight: 700;
  }
  .nyush-operator button[data-resume]:not(:disabled):hover { filter: brightness(1.06); }
  .nyush-operator button:is([data-stop], [data-release]) {
    color: var(--danger);
    background: var(--danger-soft);
    border-color: var(--danger-line);
  }
  .nyush-operator button:is([data-stop], [data-release]):not(:disabled):hover { border-color: var(--danger); }
  .nyush-operator button.ghost-btn {
    min-height: 24px;
    padding: 2px 8px;
    background: transparent;
    border-color: var(--stroke);
    color: var(--ink-2);
    font-size: 11.5px;
  }
  .nyush-operator button:disabled {
    color: var(--muted);
    background: transparent;
    border-color: var(--stroke);
    border-style: dashed;
    cursor: not-allowed;
    opacity: .72;
  }
  .nyush-operator :focus-visible { outline: 2px solid var(--focus); outline-offset: 2px; }

  /* Semantic LEDs */
  .nyush-operator .led {
    flex: none;
    width: 6.5px;
    height: 6.5px;
    border-radius: 50%;
    background: var(--muted);
    opacity: .55;
  }
  .nyush-operator [data-level="ready"] > .led, .nyush-operator .led[data-level="ready"] {
    background: var(--ok);
    opacity: 1;
    box-shadow: 0 0 0 2.5px var(--ok-soft);
  }
  .nyush-operator [data-level="warning"] > .led {
    background: var(--warn);
    opacity: 1;
    box-shadow: 0 0 0 2.5px var(--warn-soft);
  }
  .nyush-operator [data-level="offline"] > .led {
    background: var(--danger);
    opacity: 1;
    box-shadow: 0 0 0 2.5px var(--danger-soft);
  }
  .nyush-operator [data-level="active"] > .led {
    background: var(--accent);
    opacity: 1;
    box-shadow: 0 0 0 2.5px var(--accent-soft);
  }
  .nyush-operator [data-level="pending"] > .led {
    background: var(--accent);
    opacity: 1;
    animation: nyush-pulse 1s ease-in-out infinite;
  }
  @keyframes nyush-pulse { 50% { opacity: .25; } }
  @media (prefers-reduced-motion: reduce) {
    .nyush-operator [data-level="pending"] > .led { animation: none; }
    .nyush-operator button { transition: none; }
  }

  /* Sticky Top Operator Bar */
  .nyush-operator .ops-bar {
    position: sticky;
    top: 0;
    z-index: 4;
    display: grid;
    gap: 7px;
    margin: 0 -10px;
    padding: 8px 10px 8px;
    border-bottom: 1px solid var(--stroke);
    background: var(--surface);
  }
  .nyush-operator .ops-top {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
  }
  .nyush-operator .ops-brand { display: flex; align-items: center; gap: 8px; min-width: 0; }
  .nyush-operator .brand-mark {
    display: grid;
    place-items: center;
    width: 28px;
    height: 28px;
    flex: none;
    border: 1px solid var(--accent-line);
    border-radius: 8px;
    color: var(--accent);
    background: var(--accent-soft);
  }
  .nyush-operator .brand-text { display: flex; align-items: baseline; gap: 6px; min-width: 0; }
  .nyush-operator .brand-ver {
    color: var(--muted);
    font: 600 10px/1 var(--font-mono);
    padding: 2px 5px;
    border: 1px solid var(--stroke);
    border-radius: 4px;
    background: var(--sunken);
  }

  .nyush-operator .robot-stop-control { display: flex; align-items: center; gap: 6px; flex: none; }
  .nyush-operator .stop-feedback {
    max-width: 17ch;
    color: var(--danger);
    font: 600 10.5px/1.2 var(--font-mono);
    text-align: end;
  }
  .nyush-operator button[data-emergency] {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    min-height: 31px;
    padding: 4px 11px;
    border: 1px solid var(--danger-fill);
    border-radius: 7px;
    color: #fff;
    background: var(--danger-fill);
    font-size: 11.5px;
    font-weight: 750;
    letter-spacing: .05em;
    text-transform: uppercase;
    white-space: nowrap;
    box-shadow: 0 0 0 2.5px var(--danger-soft);
  }
  .nyush-operator button[data-emergency]::before {
    content: "";
    width: 8px;
    height: 8px;
    border-radius: 1.5px;
    background: currentColor;
  }
  .nyush-operator button[data-emergency]:not(:disabled):hover {
    background: var(--danger-fill-hover);
    border-color: var(--danger-fill-hover);
  }
  .nyush-operator button[data-emergency]:disabled {
    color: var(--danger);
    background: transparent;
    border: 1px dashed var(--danger-line);
    box-shadow: none;
    opacity: .75;
  }

  /* Unified Status & Hardware Health Strip */
  .nyush-operator .status-rail {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 4px;
  }
  .nyush-operator .chip, .nyush-operator .health-chips { display: inline-flex; align-items: center; gap: 4px; flex-wrap: wrap; }
  .nyush-operator .chip {
    min-height: 24px;
    padding: 2px 7px;
    border: 1px solid var(--stroke);
    border-radius: 6px;
    background: var(--sunken);
    color: var(--ink-2);
    font-size: 11px;
    font-weight: 500;
    gap: 5px;
    white-space: nowrap;
  }
  .nyush-operator button.health-chip { cursor: pointer; }
  .nyush-operator button.health-chip:hover { border-color: var(--stroke-strong); background: var(--raised); }
  .nyush-operator button.health-chip[aria-expanded="true"] {
    border-color: var(--accent-line);
    background: var(--accent-soft);
  }
  .nyush-operator .chip-name {
    color: var(--muted);
    font-size: 10px;
    font-weight: 650;
    letter-spacing: .04em;
    text-transform: uppercase;
  }
  .nyush-operator .chip strong { font: 600 11px/1.2 var(--font-mono); color: var(--ink); }
  .nyush-operator .chip[data-level="ready"] strong { color: var(--ok); }
  .nyush-operator .chip[data-level="warning"] { border-color: var(--warn-line); background: var(--warn-soft); }
  .nyush-operator .chip[data-level="warning"] strong { color: var(--warn); }
  .nyush-operator .chip[data-level="offline"] { border-color: var(--danger-line); background: var(--danger-soft); }
  .nyush-operator .chip[data-level="offline"] strong { color: var(--danger); }
  .nyush-operator .chip[data-level="active"] strong,
  .nyush-operator .chip[data-level="pending"] strong { color: var(--accent); }

  /* Inline Hardware Diagnostics Drawer */
  .nyush-operator .diagnostics {
    display: grid;
    gap: 8px;
    padding: 10px;
    border: 1px solid var(--stroke-strong);
    border-radius: var(--radius);
    background: var(--surface);
    box-shadow: var(--elevation);
  }
  .nyush-operator .diag-head { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .nyush-operator .diag-problem {
    padding: 6px 9px;
    border: 1px solid var(--ok-line);
    border-radius: var(--radius-sm);
    background: var(--ok-soft);
    color: var(--ok);
    font: 500 11.5px/1.4 var(--font-ui);
  }
  .nyush-operator .diag-problem[data-level="warning"] { border-color: var(--warn-line); background: var(--warn-soft); color: var(--warn); }
  .nyush-operator .diag-problem[data-level="offline"] { border-color: var(--danger-line); background: var(--danger-soft); color: var(--danger); }
  .nyush-operator .diag-grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
    gap: 7px;
  }
  .nyush-operator .diag-card {
    display: grid;
    align-content: start;
    gap: 5px;
    padding: 8px;
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    background: var(--sunken);
  }
  .nyush-operator .diag-card table {
    width: 100%;
    border-collapse: collapse;
    font: 500 11px/1.5 var(--font-mono);
    font-variant-numeric: tabular-nums;
  }
  .nyush-operator .diag-card :is(th, td) {
    padding: 2px 4px;
    text-align: center;
    border-bottom: 1px solid var(--stroke);
  }
  .nyush-operator .diag-card th { color: var(--muted); font-weight: 600; text-align: left; }
  .nyush-operator .diag-card tr:first-child th { text-align: center; }
  .nyush-operator .diag-card tr:last-child :is(th, td) { border-bottom: 0; }
  .nyush-operator .diag-card dl { display: grid; gap: 3px; font-size: 11px; }
  .nyush-operator .diag-card dl div { display: flex; justify-content: space-between; gap: 6px; }
  .nyush-operator .diag-card dt { color: var(--muted); }
  .nyush-operator .diag-card dd { font: 600 11px var(--font-mono); color: var(--ink); text-align: right; overflow-wrap: anywhere; }
  .nyush-operator .diag-card [data-ok] { color: var(--ok); }
  .nyush-operator .diag-card [data-bad] { color: var(--danger); font-weight: 700; }

  /* Workspace Tabs + Optional Demo Scenario Strip */
  .nyush-operator .nav-row {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    flex-wrap: wrap;
  }
  .nyush-operator .operator-tabs {
    display: inline-flex;
    gap: 2px;
    padding: 2px;
    border: 1px solid var(--stroke);
    border-radius: 8px;
    background: var(--surface);
  }
  .nyush-operator .operator-tabs [role="tab"] {
    display: inline-flex;
    align-items: baseline;
    gap: 6px;
    min-height: 26px;
    padding: 3px 10px;
    border: 1px solid transparent;
    border-radius: 6px;
    color: var(--muted);
    background: transparent;
    font-size: 12px;
  }
  .nyush-operator .operator-tabs [role="tab"]:not(:disabled):hover { color: var(--ink); }
  .nyush-operator .tab-index { font: 600 10px var(--font-mono); opacity: .7; }
  .nyush-operator .operator-tabs [aria-selected="true"] {
    color: var(--ink);
    background: var(--raised);
    border-color: var(--stroke-strong);
  }
  .nyush-operator .operator-tabs [aria-selected="true"] .tab-index { color: var(--accent); opacity: 1; }

  .nyush-operator .demo-scenarios {
    display: inline-flex;
    flex-wrap: wrap;
    gap: 3px;
    align-items: center;
  }
  .nyush-operator .demo-scenarios button {
    min-height: 24px;
    padding: 2px 7px;
    font-size: 10.5px;
    border-color: var(--stroke);
    background: var(--sunken);
    color: var(--muted);
  }
  .nyush-operator .demo-scenarios button[aria-pressed="true"] {
    color: var(--accent);
    border-color: var(--accent-line);
    background: var(--accent-soft);
  }

  /* Main Console Grid: 1-col zero-scroll sidebar, 2-col if panel widened >= 760px */
  .nyush-operator .workspace { flex: 0 0 auto; min-width: 0; }
  .nyush-operator .diagnostics { flex: 0 0 auto; }
  .nyush-operator .logger-pane { flex: 1 0 auto; min-height: 460px; display: grid; }
  .nyush-operator .console-grid {
    display: grid;
    grid-template-columns: minmax(0, 1fr);
    align-content: start;
    gap: 8px;
  }
  @container (min-width: 760px) {
    .nyush-operator .console-grid {
      grid-template-columns: minmax(0, 1.05fr) minmax(0, 1fr);
      align-items: start;
    }
  }

  .nyush-operator .card {
    display: flex;
    flex-direction: column;
    overflow: hidden;
    border: 1px solid var(--stroke);
    border-radius: var(--radius);
    background: var(--surface);
    box-shadow: var(--elevation);
  }
  .nyush-operator .card-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    min-height: 38px;
    padding: 7px 11px;
    border-bottom: 1px solid var(--stroke);
  }
  .nyush-operator .card-head-left { display: flex; align-items: center; gap: 7px; min-width: 0; }
  .nyush-operator .card-head-right { display: flex; align-items: center; gap: 6px; flex: none; }
  .nyush-operator .card-body { display: grid; gap: 9px; padding: 10px 11px; }

  .nyush-operator .state-chip {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    min-height: 22px;
    padding: 1px 8px;
    border: 1px solid var(--stroke-strong);
    border-radius: 999px;
    color: var(--ink-2);
    background: var(--sunken);
    font: 600 10.5px/1.3 var(--font-mono);
    letter-spacing: .04em;
    text-transform: uppercase;
    white-space: nowrap;
  }
  .nyush-operator .state-chip[data-mode="map"],
  .nyush-operator .state-chip[data-mode="nav"] {
    color: var(--accent);
    border-color: var(--accent-line);
    background: var(--accent-soft);
  }
  .nyush-operator .state-chip[data-level="ready"] { color: var(--ok); border-color: var(--ok-line); background: var(--ok-soft); }
  .nyush-operator .state-chip[data-level="warning"] { color: var(--warn); border-color: var(--warn-line); background: var(--warn-soft); }
  .nyush-operator .state-chip[data-level="offline"] { color: var(--danger); border-color: var(--danger-line); background: var(--danger-soft); }

  /* Inline LiDAR preview toggle pill */
  .nyush-operator .lidar-toggle {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    min-height: 24px;
    padding: 2px 8px;
    border-radius: 6px;
    font-size: 11px;
    border-color: var(--stroke-strong);
    background: var(--raised);
  }
  .nyush-operator .lidar-toggle[data-active="true"] {
    color: var(--ok);
    border-color: var(--ok-line);
    background: var(--ok-soft);
  }

  /* Idle Task Switch & Launch Form */
  .nyush-operator .task-switch {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 2px;
    padding: 2px;
    border: 1px solid var(--stroke);
    border-radius: 8px;
    background: var(--sunken);
  }
  .nyush-operator .task-switch button {
    min-height: 27px;
    padding: 3px 8px;
    border-color: transparent;
    background: transparent;
    color: var(--muted);
    font-size: 12px;
  }
  .nyush-operator .task-switch [aria-pressed="true"] {
    color: var(--ink);
    background: var(--raised);
    border-color: var(--stroke-strong);
    border-style: solid;
  }

  .nyush-operator .launch-row {
    display: grid;
    grid-template-columns: minmax(0, 1fr) auto;
    gap: 7px;
    align-items: end;
  }
  .nyush-operator .field { display: grid; gap: 4px; min-width: 0; }
  .nyush-operator .field > span { color: var(--muted); font-size: 11px; font-weight: 600; }
  .nyush-operator .row { display: flex; align-items: center; flex-wrap: wrap; gap: 6px; }
  .nyush-operator .row > button { flex: 1 1 auto; }
  .nyush-operator .section-note { color: var(--muted); font-size: 11.5px; line-height: 1.45; overflow-wrap: anywhere; }

  /* 3-Step Readiness Pipeline (LiDAR -> ICP -> Nav2) */
  .nyush-operator .pipeline {
    display: grid;
    grid-template-columns: repeat(3, minmax(0, 1fr));
    gap: 5px;
  }
  .nyush-operator .pipe-step {
    display: flex;
    align-items: center;
    gap: 6px;
    padding: 5px 8px;
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    background: var(--sunken);
    font: 600 11px/1.2 var(--font-mono);
    color: var(--muted);
  }
  .nyush-operator .pipe-step[data-level="ready"] {
    border-color: var(--ok-line);
    background: var(--ok-soft);
    color: var(--ok);
  }
  .nyush-operator .pipe-step[data-level="warning"] {
    border-color: var(--warn-line);
    background: var(--warn-soft);
    color: var(--warn);
  }
  .nyush-operator .pipe-step[data-level="offline"] {
    border-color: var(--danger-line);
    background: var(--danger-soft);
    color: var(--danger);
  }

  /* Goal Execution Block */
  .nyush-operator .goal-box {
    display: grid;
    gap: 7px;
    padding: 9px 10px;
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    background: var(--sunken);
  }
  .nyush-operator .goal-box[data-state="staged"] { border-color: var(--accent-line); background: var(--accent-soft); }
  .nyush-operator .goal-box[data-state="active"] { border-color: var(--ok-line); background: var(--ok-soft); }
  .nyush-operator .goal-box[data-state="failed"] { border-color: var(--danger-line); background: var(--danger-soft); }
  .nyush-operator .goal-head { display: flex; align-items: baseline; justify-content: space-between; gap: 8px; }
  .nyush-operator .goal-coordinate {
    font: 650 12.5px/1.35 var(--font-mono);
    font-variant-numeric: tabular-nums;
    color: var(--ink);
  }
  .nyush-operator .goal-box[data-state="staged"] .goal-coordinate { color: var(--accent); }
  .nyush-operator .goal-box[data-state="active"] .goal-coordinate { color: var(--ok); }
  .nyush-operator .goal-box[data-state="failed"] .goal-coordinate { color: var(--danger); }
  .nyush-operator .goal-reason {
    padding: 6px 8px;
    border-left: 2.5px solid var(--danger);
    border-radius: 4px;
    background: var(--danger-soft);
    color: var(--danger);
    font-size: 11.5px;
    font-weight: 500;
    line-height: 1.45;
  }

  .nyush-operator .session-banner {
    padding: 6px 9px;
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    background: var(--sunken);
    color: var(--ink-2);
    font: 500 11px/1.45 var(--font-mono);
  }
  .nyush-operator .session-banner[data-level="warning"] { border-color: var(--warn-line); background: var(--warn-soft); color: var(--warn); }
  .nyush-operator .session-banner[data-level="offline"] { border-color: var(--danger-line); background: var(--danger-soft); color: var(--danger); }

  .nyush-operator .confirm-bar {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    flex-wrap: wrap;
    padding: 7px 9px;
    border: 1px solid var(--danger-line);
    border-radius: var(--radius-sm);
    background: var(--danger-soft);
    font-size: 11.5px;
  }

  /* Drive & Gimbal Card */
  .nyush-operator .drive-dock > summary {
    display: flex;
    align-items: center;
    gap: 8px;
    min-height: 38px;
    padding: 7px 11px;
    list-style: none;
    cursor: pointer;
  }
  .nyush-operator .drive-dock > summary::-webkit-details-marker { display: none; }
  .nyush-operator .drive-dock > summary::after {
    width: 6px;
    height: 6px;
    margin: 0 2px 2px 2px;
    border-right: 1.5px solid var(--muted);
    border-bottom: 1.5px solid var(--muted);
    content: "";
    transform: rotate(45deg);
  }
  .nyush-operator .drive-dock[open] > summary { border-bottom: 1px solid var(--stroke); }
  .nyush-operator .drive-dock[open] > summary::after { margin: 2px 2px 0 2px; transform: rotate(225deg); }
  .nyush-operator .dock-title { display: flex; align-items: baseline; gap: 7px; margin-right: auto; min-width: 0; }
  .nyush-operator .dock-title strong { font-size: 13px; }
  .nyush-operator .dock-title small { color: var(--muted); font-size: 11px; white-space: nowrap; }

  .nyush-operator .lease-badge {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    padding: 1px 8px;
    border: 1px solid var(--stroke-strong);
    border-radius: 999px;
    color: var(--ink-2);
    font: 600 10.5px/1.5 var(--font-mono);
    white-space: nowrap;
  }
  .nyush-operator .lease-badge[data-level="ready"] { color: var(--ok); border-color: var(--ok-line); background: var(--ok-soft); }
  .nyush-operator .lease-badge:is([data-level="active"], [data-level="pending"]) { color: var(--accent); border-color: var(--accent-line); background: var(--accent-soft); }
  .nyush-operator .lease-badge[data-level="warning"] { color: var(--warn); border-color: var(--warn-line); background: var(--warn-soft); }
  .nyush-operator .lease-badge[data-level="offline"] { color: var(--danger); border-color: var(--danger-line); background: var(--danger-soft); }

  .nyush-operator .drive-dock-body { display: grid; gap: 8px; padding: 9px 11px 10px; }
  .nyush-operator .drive-status {
    display: grid;
    grid-template-columns: auto minmax(0, 1fr);
    align-items: start;
    gap: 2px 8px;
    padding: 6px 9px;
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    background: var(--sunken);
  }
  .nyush-operator .drive-status > .led { margin-top: 5px; }
  .nyush-operator .drive-status strong { font-size: 12px; font-weight: 600; }
  .nyush-operator .drive-status p { grid-column: 2; color: var(--ink-2); font-size: 11.5px; overflow-wrap: anywhere; }
  .nyush-operator .drive-status[data-level="ready"] { border-color: var(--ok-line); background: var(--ok-soft); }
  .nyush-operator .drive-status:is([data-level="active"], [data-level="pending"]) { border-color: var(--accent-line); background: var(--accent-soft); }
  .nyush-operator .drive-status[data-level="warning"] { border-color: var(--warn-line); background: var(--warn-soft); }
  .nyush-operator .drive-status[data-level="offline"] { border-color: var(--danger-line); background: var(--danger-soft); }

  .nyush-operator .drive-toolbar {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 7px;
    flex-wrap: wrap;
  }
  .nyush-operator .lease-actions { display: flex; gap: 6px; flex: 1 1 160px; }
  .nyush-operator .lease-actions button { flex: 1 1 auto; min-height: 32px; }

  .nyush-operator .segmented {
    display: inline-grid;
    grid-auto-flow: column;
    grid-auto-columns: minmax(42px, 1fr);
    gap: 2px;
    padding: 2px;
    border: 1px solid var(--stroke);
    border-radius: 7px;
    background: var(--sunken);
  }
  .nyush-operator .segmented button {
    min-height: 26px;
    padding: 2px 7px;
    border-color: transparent;
    background: transparent;
    color: var(--muted);
    font: 600 11px var(--font-mono);
  }
  .nyush-operator .segmented button[aria-checked="true"] {
    color: var(--ink);
    background: var(--raised);
    border: 1px solid var(--stroke-strong);
  }
  .nyush-operator .segmented button:disabled { border-color: transparent; background: transparent; }
  .nyush-operator .segmented button[aria-checked="true"]:disabled { border: 1px solid var(--stroke); color: var(--ink-2); }

  /* Keypad: Chassis + Head side-by-side */
  .nyush-operator .keypad { display: grid; grid-template-columns: minmax(0, 1.55fr) auto; gap: 8px; align-items: start; }
  .nyush-operator .keypad[data-no-head="true"] { grid-template-columns: minmax(0, 1fr); }
  .nyush-operator .key-cluster { display: grid; gap: 4px; }
  .nyush-operator .key-cluster.chassis { grid-template-columns: repeat(3, minmax(0, 1fr)); }
  .nyush-operator .key-cluster.head-grid { grid-template-columns: repeat(2, minmax(48px, 1fr)); }
  .nyush-operator .keycap {
    display: grid;
    place-items: center;
    align-content: center;
    min-height: 40px;
    padding: 3px 2px 5px;
    border: 1px solid var(--stroke-strong);
    border-radius: 7px;
    color: var(--ink);
    background: var(--keycap);
    box-shadow: 0 2px 0 var(--keycap-edge);
    touch-action: none;
    user-select: none;
    -webkit-user-select: none;
  }
  .nyush-operator .keycap kbd { font: 700 13px/1.1 var(--font-mono); }
  .nyush-operator .keycap small { color: var(--muted); font-size: 9.5px; line-height: 1.15; white-space: nowrap; }
  .nyush-operator .keycap:not(:disabled):hover { border-color: var(--accent-line); }
  .nyush-operator .keycap[data-held="true"] {
    color: var(--accent-ink);
    background: var(--accent);
    border-color: var(--accent);
    box-shadow: 0 0 0 2.5px var(--accent-soft);
    transform: translateY(2px);
  }
  .nyush-operator .keycap[data-held="true"] small { color: inherit; opacity: .85; }
  .nyush-operator .keycap:disabled { border-style: solid; background: transparent; box-shadow: none; opacity: .45; }

  /* Feed / Fire launcher strip */
  .nyush-operator .feed-strip {
    display: grid;
    gap: 6px;
    padding: 7px 8px;
    border: 1px solid var(--stroke);
    border-radius: 8px;
    background: var(--sunken);
  }
  .nyush-operator .feed-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    flex-wrap: wrap;
  }
  .nyush-operator .feed-title {
    display: flex;
    align-items: center;
    gap: 6px;
    font-size: 11px;
    font-weight: 700;
    color: var(--ink-2);
    letter-spacing: .02em;
    text-transform: uppercase;
  }
  .nyush-operator .feed-badge {
    font: 600 10.5px var(--font-mono);
    padding: 1px 6px;
    border-radius: 999px;
    border: 1px solid var(--stroke);
    color: var(--muted);
    background: var(--surface);
    text-transform: none;
    letter-spacing: 0;
  }
  .nyush-operator .feed-badge[data-level="ready"] { color: var(--ok); border-color: var(--ok-line); background: var(--ok-soft); }
  .nyush-operator .feed-badge[data-level="active"] { color: var(--danger); border-color: var(--danger-line); background: var(--danger-soft); }
  .nyush-operator .feed-badge[data-level="warning"] { color: var(--warn); border-color: var(--warn-line); background: var(--warn-soft); }
  .nyush-operator .feed-badge[data-level="offline"] { color: var(--danger); border-color: var(--danger-line); background: var(--danger-soft); }
  .nyush-operator .feed-sliders {
    display: grid;
    gap: 6px;
  }
  .nyush-operator .feed-slider-row {
    display: grid;
    gap: 3px;
  }
  .nyush-operator .feed-slider-meta {
    display: flex;
    align-items: center;
    gap: 6px;
  }
  .nyush-operator .feed-slider-label {
    font: 700 10.5px var(--font-sans);
    color: var(--muted);
    white-space: nowrap;
  }
  .nyush-operator .feed-slider-val {
    font: 600 11px var(--font-mono);
    color: var(--ink);
    white-space: nowrap;
    margin-right: auto;
  }
  .nyush-operator .feed-range {
    width: 100%;
    height: 16px;
    margin: 0;
    accent-color: var(--accent);
    cursor: pointer;
  }
  .nyush-operator .feed-range:disabled { opacity: .45; cursor: default; }
  .nyush-operator .feed-rpm {
    grid-auto-columns: minmax(32px, 1fr);
  }
  .nyush-operator .feed-rpm button { min-height: 20px; padding: 1px 4px; font-size: 9.5px; }
  .nyush-operator .feed-actions {
    display: grid;
    grid-template-columns: repeat(4, minmax(0, 1fr));
    gap: 5px;
  }
  .nyush-operator .feed-btn {
    display: grid;
    place-items: center;
    align-content: center;
    min-height: 36px;
    padding: 3px 4px;
    border: 1px solid var(--stroke-strong);
    border-radius: 7px;
    background: var(--keycap);
    color: var(--ink);
    box-shadow: 0 2px 0 var(--keycap-edge);
    touch-action: none;
    user-select: none;
    -webkit-user-select: none;
  }
  .nyush-operator .feed-btn strong { font: 700 11px/1.15 var(--font-sans); white-space: nowrap; }
  .nyush-operator .feed-btn small { font: 600 9.5px/1.15 var(--font-mono); color: var(--muted); white-space: nowrap; }
  .nyush-operator .feed-btn:not(:disabled):hover { border-color: var(--accent-line); }
  .nyush-operator .feed-btn[data-active="true"] {
    color: var(--ok);
    background: var(--ok-soft);
    border-color: var(--ok-line);
    box-shadow: none;
    transform: translateY(1px);
  }
  .nyush-operator .feed-btn[data-fire="true"][data-held="true"],
  .nyush-operator .feed-btn[data-fire="true"]:not(:disabled):active {
    color: #fff;
    background: var(--danger);
    border-color: var(--danger);
    box-shadow: 0 0 0 2.5px var(--danger-soft);
    transform: translateY(2px);
  }
  .nyush-operator .feed-btn[data-fire="true"][data-held="true"] small { color: inherit; opacity: .88; }
  .nyush-operator .feed-btn[data-unjam="true"][data-held="true"] {
    color: var(--warn);
    background: var(--warn-soft);
    border-color: var(--warn-line);
    box-shadow: none;
    transform: translateY(2px);
  }
  .nyush-operator .feed-btn:disabled { background: transparent; box-shadow: none; opacity: .45; }

  /* Pitch travel gauge */
  .nyush-operator .pitch-gauge { display: grid; gap: 4px; }
  .nyush-operator .pitch-head { display: flex; justify-content: space-between; align-items: baseline; gap: 6px; }
  .nyush-operator .pitch-text { font: 600 11px var(--font-mono); color: var(--ink-2); }
  .nyush-operator .pitch-gauge[data-level="ready"] .pitch-text { color: var(--ok); }
  .nyush-operator .pitch-gauge[data-level="offline"] .pitch-text { color: var(--danger); }
  .nyush-operator .pitch-track {
    position: relative;
    height: 6px;
    border-radius: 999px;
    background: var(--sunken);
    border: 1px solid var(--stroke);
    overflow: hidden;
  }
  .nyush-operator .pitch-fill {
    display: block;
    height: 100%;
    background: var(--accent);
    border-radius: 999px;
    transition: width .08s linear;
  }
  .nyush-operator .pitch-gauge[data-level="ready"] .pitch-fill { background: var(--ok); }
  .nyush-operator .pitch-gauge[data-level="offline"] .pitch-fill { background: var(--danger); }
  .nyush-operator .pitch-target {
    position: absolute;
    top: -1px;
    bottom: -1px;
    width: 2px;
    background: var(--ink);
    transform: translateX(-50%);
  }

  .nyush-operator .arm-keyboard {
    display: flex;
    align-items: center;
    justify-content: center;
    gap: 7px;
    min-height: 28px;
    padding: 3px 9px;
    border-style: dashed;
    color: var(--ink-2);
    background: transparent;
    font-size: 11.5px;
    font-weight: 600;
  }
  .nyush-operator .arm-keyboard[data-armed="true"] {
    border-style: solid;
    border-color: var(--ok-line);
    color: var(--ok);
    background: var(--ok-soft);
  }
  .nyush-operator .arm-keyboard[data-armed="true"] .led {
    background: var(--ok);
    opacity: 1;
    animation: nyush-pulse 1.4s ease-in-out infinite;
  }

  .nyush-operator .wheel-grid {
    display: grid;
    grid-template-columns: repeat(4, minmax(0, 1fr));
    gap: 4px;
  }
  .nyush-operator .wheel-grid > div {
    display: grid;
    gap: 1px;
    padding: 4px 6px;
    border: 1px solid var(--stroke);
    border-radius: 6px;
    background: var(--sunken);
    min-width: 0;
  }
  .nyush-operator .wheel-grid dt { color: var(--muted); font-size: 9.5px; font-weight: 650; letter-spacing: .05em; }
  .nyush-operator .wheel-grid dd { font: 600 11.5px/1.2 var(--font-mono); font-variant-numeric: tabular-nums; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }

  .nyush-operator .sub-details {
    border-top: 1px solid var(--stroke);
    padding-top: 7px;
    font-size: 11.5px;
    color: var(--muted);
  }
  .nyush-operator .sub-details summary { cursor: pointer; font-weight: 600; color: var(--ink-2); }
  .nyush-operator .sub-details-body { display: grid; gap: 8px; margin-top: 7px; }
  .nyush-operator .diag-kv { display: grid; gap: 3px; }
  .nyush-operator .diag-kv div { display: flex; justify-content: space-between; align-items: baseline; gap: 8px; }
  .nyush-operator .diag-kv dd { color: var(--ink); font: 500 11px var(--font-mono); text-align: right; font-variant-numeric: tabular-nums; }

  /* Command Receipt Footer */
  .nyush-operator .receipt {
    display: flex;
    align-items: center;
    gap: 8px;
    min-height: 29px;
    padding: 5px 9px;
    border: 1px solid var(--ok-line);
    border-radius: var(--radius-sm);
    background: var(--ok-soft);
    color: var(--ink);
    font: 500 11.5px/1.35 var(--font-mono);
    overflow-wrap: anywhere;
  }
  .nyush-operator .receipt::before { content: ""; flex: none; width: 6.5px; height: 6.5px; border-radius: 50%; background: var(--ok); }
  .nyush-operator .receipt[data-error="true"] { border-color: var(--danger-line); background: var(--danger-soft); }
  .nyush-operator .receipt[data-error="true"]::before { background: var(--danger); }

  /* Process log (shared by Logger workspace) */
  .nyush-operator .log-tools { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  .nyush-operator .log-tools input { flex: 1 1 180px; }
  .nyush-operator .log-tools > span { color: var(--muted); font: 500 11px var(--font-mono); }
  .nyush-operator .follow-log { display: inline-flex; align-items: center; gap: 6px; font-size: 11.5px; color: var(--muted); }
  .nyush-operator .follow-log input { accent-color: var(--accent); min-height: 0; }
  .nyush-operator .log-tools select { flex: 0 1 140px; }
  .nyush-operator .log-stream {
    min-height: 0;
    overflow: auto;
    border: 1px solid var(--stroke);
    border-radius: var(--radius-sm);
    color: var(--ink-2);
    background: var(--sunken);
    font: 11px/1.5 var(--font-mono);
  }
  .nyush-operator .log-line {
    display: grid;
    grid-template-columns: 8ch minmax(7ch, 12ch) minmax(0, 1fr);
    align-items: start;
    gap: 8px;
    padding: 4px 8px;
    border-bottom: 1px solid var(--stroke);
    border-left: 2px solid transparent;
    overflow-wrap: anywhere;
  }
  .nyush-operator .log-line > :last-child { white-space: pre-wrap; }
  .nyush-operator .log-line[data-severity="warn"] { border-left-color: var(--warn); }
  .nyush-operator .log-line[data-severity="warn"] > :last-child { color: var(--warn); }
  .nyush-operator .log-line[data-severity="error"] { border-left-color: var(--danger); background: var(--danger-soft); }
  .nyush-operator .log-line[data-severity="error"] > :last-child { color: var(--danger); }
  .nyush-operator .log-origin { font-weight: 600; color: var(--info); }
  .nyush-operator :is(.log-empty, .log-time) { color: var(--muted); }
  .nyush-operator .log-empty { padding: 10px; }
  .nyush-operator .log-time { font-variant-numeric: tabular-nums; }

  @container (max-width: 390px) {
    .nyush-operator .keypad { grid-template-columns: minmax(0, 1fr); }
    .nyush-operator .wheel-grid { grid-template-columns: repeat(2, minmax(0, 1fr)); }
    .nyush-operator .launch-row { grid-template-columns: minmax(0, 1fr); }
    .nyush-operator .stop-feedback { display: none; }
  }
`;
