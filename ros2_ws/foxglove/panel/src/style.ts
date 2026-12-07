export const panelStyle = `
  .nyush-operator {
    --surface: #ffffff;
    --canvas: #edf2f5;
    --field: #f5f8fa;
    --stroke: #d7e1e8;
    --ink: #1f303f;
    --muted: #516778;
    --teal: #14735e;
    --teal-hover: #105a49;
    --teal-soft: #e6f5ef;
    --amber: #845615;
    --amber-soft: #fff4df;
    --red: #9f3547;
    --red-soft: #fbedef;
    --focus: #196cac;
    container-type: inline-size;
    box-sizing: border-box;
    display: flex;
    flex-direction: column;
    gap: 12px;
    padding: 14px;
    height: 100%;
    min-height: 100%;
    overflow: auto;
    color: var(--ink);
    background: var(--canvas);
    color-scheme: light;
    font: 14px/1.5 "Instrument Sans", system-ui, -apple-system, "PingFang SC", sans-serif;
  }

  .nyush-operator *, .nyush-operator *::before, .nyush-operator *::after { box-sizing: border-box; }
  .nyush-operator [hidden] { display: none !important; }
  .nyush-operator :is(h1, h2, h3, p, dl, dd) { margin: 0; }
  .nyush-operator h1 { font-size: 23px; line-height: 1.14; letter-spacing: -.035em; }
  .nyush-operator h2 { font-size: 15px; line-height: 1.35; }
  .nyush-operator h3 { font-size: 13px; line-height: 1.4; }
  .nyush-operator label { min-width: 0; }
  .nyush-operator button, .nyush-operator input, .nyush-operator select {
    min-width: 0;
    min-height: 33px;
    max-width: 100%;
    padding: 5px 10px;
    border: 1px solid var(--stroke);
    border-radius: 7px;
    color: var(--ink);
    background: var(--surface);
    font: inherit;
  }
  .nyush-operator :is(input, select) { background: var(--field); }
  .nyush-operator button { cursor: pointer; font-weight: 650; }
  .nyush-operator button:not(:disabled):hover { background: #edf3f6; }
  .nyush-operator button[data-primary] { color: white; background: var(--teal); border-color: var(--teal); }
  .nyush-operator button[data-primary]:not(:disabled):hover { background: var(--teal-hover); border-color: var(--teal-hover); }
  .nyush-operator button:is([data-stop], [data-release]) { color: var(--red); background: var(--red-soft); border-color: #e6c3cb; }
  .nyush-operator button:is([data-stop], [data-release]):not(:disabled):hover { background: #f7dfe4; }
  .nyush-operator button:disabled, .nyush-operator button[data-primary]:disabled,
  .nyush-operator button[data-stop]:disabled, .nyush-operator button[data-release]:disabled {
    color: #657889;
    background: #eff3f6;
    border-color: var(--stroke);
    cursor: default;
  }
  .nyush-operator :focus-visible { outline: 2px solid var(--focus); outline-offset: 2px; }

  .nyush-operator .operator-header {
    position: sticky;
    top: 0;
    z-index: 2;
    display: grid;
    grid-template-columns: auto minmax(0, 1fr) auto;
    align-items: center;
    gap: 10px 14px;
    padding: 2px 1px 3px;
    background: var(--canvas);
  }
  .nyush-operator .operator-title, .nyush-operator .system-state {
    display: flex;
    align-items: center;
    gap: 9px;
    min-width: 0;
  }
  .nyush-operator .system-state { justify-content: flex-end; flex-wrap: wrap; }
  .nyush-operator .robot-stop-control { display: flex; align-items: center; justify-content: flex-end; gap: 8px; }
  .nyush-operator .stop-feedback { max-width: 18ch; color: var(--red); font-size: 12px; line-height: 1.2; text-align: end; }
  .nyush-operator button[data-emergency] {
    min-height: 37px;
    padding-inline: 14px;
    background: #a62037;
    border-color: #a62037;
    color: #fff;
    white-space: nowrap;
  }
  .nyush-operator button[data-emergency]:not(:disabled):hover { background: #801426; border-color: #801426; }
  .nyush-operator button[data-emergency]:disabled { background: #f5e5e9; color: #7a4650; border-color: #e6c3cb; }
  .nyush-operator .brand-mark {
    display: grid;
    place-items: center;
    width: 35px;
    height: 35px;
    flex: none;
    border: 1px solid #b6dbce;
    border-radius: 10px;
    color: var(--teal);
    background: var(--teal-soft);
  }
  .nyush-operator .brand-mark::before {
    content: "";
    width: 13px;
    height: 13px;
    border: 2px solid currentColor;
    outline: 1px solid currentColor;
    outline-offset: 3px;
    border-radius: 2px;
    transform: rotate(45deg);
  }
  .nyush-operator .health, .nyush-operator .sensor, .nyush-operator .state-chip {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    min-height: 27px;
    padding: 3px 9px;
    border: 1px solid var(--stroke);
    border-radius: 999px;
    background: var(--surface);
    color: var(--muted);
    font-size: 12px;
    line-height: 1.3;
    white-space: nowrap;
  }
  .nyush-operator .health { color: var(--amber); background: var(--amber-soft); border-color: #ead3a9; }
  .nyush-operator .health::before { content: ""; width: 6px; height: 6px; border-radius: 50%; background: currentColor; }
  .nyush-operator .health[data-online="true"], .nyush-operator .sensor[data-level="ready"] {
    color: var(--teal);
    background: var(--teal-soft);
    border-color: #bdded2;
  }
  .nyush-operator .sensor[data-level="warning"] { color: var(--amber); background: var(--amber-soft); border-color: #ead3a9; }
  .nyush-operator .sensor[data-level="offline"] { color: var(--red); background: var(--red-soft); border-color: #e6c3cb; }

  .nyush-operator .operator-tabs {
    display: flex;
    gap: 20px;
    align-items: center;
    padding: 0 2px;
    border-bottom: 1px solid var(--stroke);
  }
  .nyush-operator .operator-tabs [role="tab"] {
    min-height: 42px;
    margin-bottom: -1px;
    padding: 5px 11px;
    border: 0;
    border-bottom: 2px solid transparent;
    border-radius: 6px 6px 0 0;
    color: var(--muted);
    background: transparent;
    text-align: left;
  }
  .nyush-operator .operator-tabs [aria-selected="true"] {
    color: var(--teal-hover);
    border-bottom-color: var(--teal);
    background: var(--teal-soft);
  }
  .nyush-operator .operator-tabs [aria-selected="true"]:hover { background: var(--teal-soft); }

  .nyush-operator .workspace {
    flex: 1;
    min-height: 0;
    min-width: 0;
  }
  .nyush-operator .logger-pane { display: grid; }
  .nyush-operator .map-workspace {
    display: grid;
    grid-template-columns: minmax(0, 1fr) clamp(272px, 25%, 360px);
    align-items: stretch;
    gap: 10px;
    min-height: 0;
  }
  .nyush-operator :is(.workspace-canvas, .map-rail, .inspector) { min-height: 0; min-width: 0; }
  .nyush-operator .map-rail { display: grid; grid-template-rows: minmax(0, 1fr) auto; gap: 10px; }
  .nyush-operator .map-rail > .inspector { align-self: start; max-height: 100%; }
  .nyush-operator .workspace-canvas { height: 100%; }
  .nyush-operator .inspector {
    overflow: hidden;
    border: 1px solid var(--stroke);
    border-radius: 10px;
    background: var(--surface);
  }
  .nyush-operator .inspector { display: flex; flex-direction: column; }
  .nyush-operator .inspector-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 7px;
    min-height: 43px;
    padding: 8px 12px;
    border-bottom: 1px solid var(--stroke);
  }
  .nyush-operator .log-tools > span { color: var(--muted); font-size: 12px; }
  .nyush-operator .inspector-body { min-height: 0; overflow: auto; }
  .nyush-operator .inspector-section { display: grid; gap: 9px; padding: 12px; border-bottom: 1px solid var(--stroke); }
  .nyush-operator .inspector-section:last-child { border-bottom: 0; }
  .nyush-operator .inspector-section label { display: grid; gap: 4px; color: var(--muted); font-size: 12px; }
  .nyush-operator .row { display: flex; align-items: center; flex-wrap: wrap; gap: 7px; }
  .nyush-operator :is(.section-note, .session-note) { color: var(--muted); font-size: 12px; overflow-wrap: anywhere; }
  .nyush-operator .session-note { padding: 9px 12px; background: var(--field); border-bottom: 1px solid var(--stroke); }
  .nyush-operator .task-switch { display: flex; gap: 4px; padding: 9px 12px 0; }
  .nyush-operator .task-switch button { flex: 1; }
  .nyush-operator .task-switch [aria-pressed="true"] { color: var(--teal); background: var(--teal-soft); border-color: #abd1c5; }
  .nyush-operator .goal-coordinate {
    display: block;
    padding: 8px 9px;
    border: 1px solid #c7dfd6;
    border-radius: 6px;
    background: #f2f9f6;
    color: var(--teal-hover);
    font-variant-numeric: tabular-nums;
  }
  .nyush-operator .goal-coordinate[data-level="idle"] { color: var(--muted); }
  .nyush-operator .replay-statline {
    display: grid;
    grid-template-columns: repeat(3, minmax(0, 1fr));
    gap: 8px;
    padding: 7px 0 8px;
    border-bottom: 1px solid var(--stroke);
  }
  .nyush-operator .replay-statline dt { color: var(--muted); font-size: 11px; }
  .nyush-operator .replay-statline dd { margin-top: 2px; font-size: 14px; font-weight: 670; font-variant-numeric: tabular-nums; }

  .nyush-operator .log-tools { display: flex; align-items: center; gap: 10px; padding: 8px 12px; }
  .nyush-operator .log-tools input { flex: 0 1 288px; }
  .nyush-operator .follow-log { display: inline-flex; align-items: center; gap: 5px; font-size: 12px; color: var(--muted); }
  .nyush-operator .follow-log input { accent-color: var(--teal); min-height: 0; }
  .nyush-operator .log-tools select { flex: 0 1 152px; }
  .nyush-operator .log-stream {
    min-height: 0;
    margin: 0 12px 12px;
    overflow: auto;
    border: 1px solid var(--stroke);
    border-radius: 7px;
    color: var(--ink);
    background: var(--field);
    font: 12px/1.55 "IBM Plex Mono", ui-monospace, monospace;
  }
  .nyush-operator .log-line {
    display: grid;
    grid-template-columns: 9ch minmax(8ch, 14ch) minmax(0, 1fr);
    align-items: start;
    gap: 9px;
    padding: 5px 9px;
    border-bottom: 1px solid #e1e9ee;
    overflow-wrap: anywhere;
  }
  .nyush-operator .log-line:nth-child(even) { background: #f0f5f7; }
  .nyush-operator .log-line > :last-child { white-space: pre-wrap; }
  .nyush-operator .log-origin { font-weight: 650; color: var(--teal-hover); }
  .nyush-operator :is(.log-empty, .log-time) { color: var(--muted); }
  .nyush-operator .log-empty { padding: 9px; }
  .nyush-operator .log-time { font-variant-numeric: tabular-nums; }

  .nyush-operator .runtime-details {
    padding: 10px 12px;
    border-top: 1px solid var(--stroke);
    color: var(--muted);
    font-size: 12px;
  }
  .nyush-operator .runtime-details summary { color: var(--ink); cursor: pointer; font-weight: 650; }
  .nyush-operator .runtime-details dl { display: grid; gap: 5px; margin-top: 8px; }
  .nyush-operator .runtime-details dl div { display: flex; justify-content: space-between; align-items: baseline; gap: 7px; }
  .nyush-operator .runtime-details dd { text-align: right; color: var(--ink); font-variant-numeric: tabular-nums; overflow-wrap: anywhere; }

  .nyush-operator .drive-dock {
    display: flex;
    flex: 0 0 auto;
    flex-direction: column;
    max-height: min(65vh, 520px);
    overflow: hidden;
    border: 1px solid var(--stroke);
    border-radius: 10px;
    background: var(--surface);
  }
  .nyush-operator .drive-dock > summary {
    display: grid;
    grid-template-columns: 1fr auto auto;
    align-items: center;
    gap: 8px;
    min-height: 43px;
    padding: 7px 11px;
    list-style: none;
    cursor: pointer;
  }
  .nyush-operator .drive-dock > summary::-webkit-details-marker { display: none; }
  .nyush-operator .drive-dock > summary::after {
    width: 8px;
    height: 8px;
    margin: 0 2px 3px 4px;
    border-right: 1.5px solid var(--teal);
    border-bottom: 1.5px solid var(--teal);
    content: "";
    transform: rotate(45deg);
  }
  .nyush-operator .drive-dock[open] > summary { border-bottom: 1px solid var(--stroke); }
  .nyush-operator .drive-dock[open] > summary::after { margin: 3px 2px 0 4px; transform: rotate(225deg); }
  .nyush-operator .drive-dock > summary > span { color: var(--muted); font-size: 12px; }
  .nyush-operator .drive-dock:not([open]) .drive-dock-body { display: none; }
  .nyush-operator .drive-dock-body {
    display: grid;
    align-content: start;
    justify-items: start;
    gap: 8px;
    min-height: 0;
    max-height: min(430px, 48vh);
    padding: 11px 12px;
    overflow: auto;
  }
  .nyush-operator .dock-feedback {
    display: grid;
    grid-template-columns: repeat(4, minmax(0, 1fr));
    gap: 4px;
    width: 100%;
    padding-top: 8px;
    border-top: 1px solid var(--stroke);
    font-size: 12px;
    font-variant-numeric: tabular-nums;
  }
  .nyush-operator .dock-feedback dt { color: var(--muted); }
  .nyush-operator .dock-feedback dd { font-weight: 650; }
  .nyush-operator .head-yaw-host {
    width: 100%;
    padding-top: 8px;
    border-top: 1px solid var(--stroke);
  }
  .nyush-operator .keys { display: grid; width: 100%; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 4px; }
  .nyush-operator .keys button { touch-action: none; user-select: none; }
  .nyush-operator .keys button[data-held="true"] { color: var(--teal); background: var(--teal-soft); border-color: #8fbcaf; }

  .nyush-operator .operator-footer {
    display: flex;
    justify-content: flex-end;
    align-items: center;
    gap: 8px;
    min-width: 0;
  }
  .nyush-operator .receipt {
    flex: 1;
    padding: 6px 8px;
    border-inline-start: 3px solid #8ac7b4;
    border-radius: 5px;
    background: var(--teal-soft);
    color: var(--teal-hover);
    font-size: 12px;
    overflow-wrap: anywhere;
  }
  .nyush-operator .receipt[data-error="true"] { border-color: #cb8996; color: var(--red); background: var(--red-soft); }

  /* Hardware health chips (header) and the diagnostics drawer they open. */
  .nyush-operator .health-chips { display: contents; }
  .nyush-operator button.health-chip { min-height: 27px; padding: 3px 9px; border-radius: 999px; font-weight: 400; }
  .nyush-operator button.health-chip strong { font-weight: 650; }
  .nyush-operator button.health-chip[data-level="ready"]:not(:disabled):hover { background: #d8efe6; }
  .nyush-operator button.health-chip[data-level="warning"]:not(:disabled):hover { background: #fbe8c4; }
  .nyush-operator button.health-chip[data-level="offline"] { font-weight: 650; }
  .nyush-operator button.health-chip[data-level="offline"]:not(:disabled):hover { background: #f7dfe4; }
  .nyush-operator .diagnostics {
    display: grid;
    gap: 10px;
    padding: 12px 14px;
    border: 1px solid var(--stroke);
    border-radius: 10px;
    background: var(--surface);
  }
  .nyush-operator .diag-head { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .nyush-operator .diag-problem { padding: 6px 9px; border-radius: 6px; font-size: 13px; background: var(--teal-soft); color: var(--teal-hover); }
  .nyush-operator .diag-problem[data-level="warning"] { background: var(--amber-soft); color: var(--amber); }
  .nyush-operator .diag-problem[data-level="offline"] { background: var(--red-soft); color: var(--red); font-weight: 650; }
  .nyush-operator .diag-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 10px 16px; }
  .nyush-operator .diag-grid section { display: grid; align-content: start; gap: 6px; min-width: 0; }
  .nyush-operator .diag-grid table { border-collapse: collapse; font-size: 12px; font-variant-numeric: tabular-nums; }
  .nyush-operator .diag-grid :is(th, td) { padding: 2px 6px 2px 0; text-align: left; }
  .nyush-operator .diag-grid th { color: var(--muted); font-weight: 500; }
  .nyush-operator .diag-grid td { color: var(--teal); font-weight: 650; }
  .nyush-operator .diag-grid dl { display: grid; gap: 3px; font-size: 12px; }
  .nyush-operator .diag-grid dl div { display: flex; justify-content: space-between; gap: 8px; }
  .nyush-operator .diag-grid dt { color: var(--muted); }
  .nyush-operator .diag-grid dd { font-weight: 650; text-align: right; overflow-wrap: anywhere; }
  .nyush-operator .diag-grid [data-bad] { color: var(--red); }

  /* Goal outcome: failure reason and why Execute is unavailable. */
  .nyush-operator .goal-coordinate[data-level="active"] { color: var(--focus); border-color: #bcd5ea; background: #eef5fb; }
  .nyush-operator .goal-coordinate[data-level="failed"] { color: var(--red); border-color: #e6c3cb; background: var(--red-soft); }
  .nyush-operator .goal-reason {
    padding: 7px 9px;
    border-inline-start: 3px solid #cb8996;
    border-radius: 5px;
    background: var(--red-soft);
    color: var(--red);
    font-size: 12.5px;
    line-height: 1.45;
  }
  .nyush-operator .goal-blocker[data-level="offline"] { color: var(--red); font-weight: 650; }

  /* Head pitch travel: fill = position between the stops, tick = target. */
  .nyush-operator .pitch-host { width: 100%; }
  .nyush-operator .pitch-gauge { display: grid; gap: 4px; }
  .nyush-operator .key-legend kbd {
    display: inline-block; min-width: 1.6em; padding: 0 4px; margin: 0 1px;
    border: 1px solid var(--stroke); border-bottom-width: 2px; border-radius: 4px;
    background: var(--field); color: var(--ink); font: 600 11px/1.5 ui-monospace, monospace; text-align: center;
  }
  .nyush-operator .pitch-track { position: relative; height: 8px; border-radius: 999px; background: var(--field); border: 1px solid var(--stroke); overflow: hidden; }
  .nyush-operator .pitch-fill { position: absolute; inset: 0 auto 0 0; background: var(--teal); border-radius: 999px; transition: width .1s linear; }
  .nyush-operator .pitch-target { position: absolute; top: -1px; bottom: -1px; width: 2px; margin-left: -1px; background: var(--ink); z-index: 1; }
  .nyush-operator .pitch-gauge[data-level="warning"] .pitch-fill { background: #c08a2e; }
  .nyush-operator .pitch-gauge[data-level="offline"] .pitch-fill { background: #cb8996; }
  .nyush-operator .pitch-text { color: var(--muted); font-size: 12px; font-variant-numeric: tabular-nums; }
  .nyush-operator .pitch-gauge[data-level="offline"] .pitch-text { color: var(--red); font-weight: 650; }

  @container (max-width: 720px) {
    .nyush-operator .system-state { grid-column: 1 / -1; grid-row: 2; justify-content: flex-start; }
    .nyush-operator .robot-stop-control { grid-column: 3; grid-row: 1; }
    .nyush-operator .map-workspace { grid-template-columns: 1fr; flex: 0 0 auto; }
    .nyush-operator .workspace-canvas { min-height: 440px; }
    .nyush-operator .drive-dock { max-height: none; }
    .nyush-operator .log-tools { flex-wrap: wrap; }
    .nyush-operator .log-line { grid-template-columns: 8ch minmax(6ch, 10ch) minmax(0,1fr); gap: 5px; }
  }
  @container (max-width: 430px) {
    .nyush-operator .operator-tabs { gap: 8px; }
    .nyush-operator .operator-tabs [role="tab"] { min-height: 39px; padding: 5px 7px; }
    .nyush-operator .workspace-canvas { min-height: 380px; }
  }
`;
