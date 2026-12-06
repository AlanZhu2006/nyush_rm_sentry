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
    display: flex;
    align-items: center;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 10px 14px;
    padding: 2px 1px 3px;
  }
  .nyush-operator .operator-title, .nyush-operator .system-state {
    display: flex;
    align-items: center;
    gap: 9px;
    min-width: 0;
  }
  .nyush-operator .system-state { flex-wrap: wrap; }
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
    display: grid;
    grid-template-columns: repeat(3, minmax(0, 1fr));
    gap: 8px;
    align-items: stretch;
  }
  .nyush-operator .operator-tabs [role="tab"] {
    display: flex;
    align-items: baseline;
    justify-content: flex-start;
    gap: 8px 10px;
    flex-wrap: wrap;
    min-height: 47px;
    padding: 8px 11px;
    text-align: left;
  }
  .nyush-operator .operator-tabs strong { font-weight: 700; }
  .nyush-operator .operator-tabs span { font-size: 12px; font-weight: 450; color: var(--muted); }
  .nyush-operator .operator-tabs [aria-selected="true"] {
    color: var(--teal-hover);
    border-color: #9dcdbd;
    background: var(--teal-soft);
    box-shadow: inset 3px 0 var(--teal);
  }
  .nyush-operator .operator-tabs [aria-selected="true"]:hover { background: var(--teal-soft); }

  .nyush-operator .workspace {
    flex: 1;
    display: grid;
    grid-template-columns: minmax(0, 1fr) clamp(252px, 25%, 420px);
    align-items: stretch;
    gap: 10px;
    min-height: 0;
  }
  .nyush-operator :is(.workspace-canvas, .logger-main, .drive-main, .drive-surface, .inspector) { min-height: 0; min-width: 0; }
  .nyush-operator .workspace-canvas { height: 100%; }
  .nyush-operator :is(.inspector, .surface) {
    overflow: hidden;
    border: 1px solid var(--stroke);
    border-radius: 10px;
    background: var(--surface);
  }
  .nyush-operator .inspector { display: flex; flex-direction: column; }
  .nyush-operator :is(.inspector-header, .surface-header) {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 7px;
    min-height: 43px;
    padding: 8px 12px;
    border-bottom: 1px solid var(--stroke);
  }
  .nyush-operator .surface-header > span, .nyush-operator .log-tools > span { color: var(--muted); font-size: 12px; }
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
  .nyush-operator .readouts { display: grid; grid-template-columns: repeat(2, minmax(0,1fr)); gap: 8px; }
  .nyush-operator :is(.readouts, .wheel-readouts) dt { color: var(--muted); font-size: 12px; }
  .nyush-operator :is(.readouts, .wheel-readouts) dd { font-size: 17px; font-weight: 680; font-variant-numeric: tabular-nums; }

  .nyush-operator .logger-main { display: grid; grid-template-rows: auto minmax(180px, 1fr); gap: 10px; }
  .nyush-operator .wheel-chart { padding: 3px 10px 8px; }
  .nyush-operator .wheel-chart canvas { display: block; width: 100%; height: clamp(158px, 28vh, 236px); }
  .nyush-operator .log-surface { display: grid; grid-template-rows: auto auto minmax(0,1fr); }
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

  .nyush-operator .drive-main {
    display: grid;
    grid-template-columns: minmax(0, 1fr) clamp(218px, 25%, 340px);
    gap: 10px;
    align-items: start;
  }
  .nyush-operator .drive-main .drive-surface { height: 100%; }
  .nyush-operator .head-yaw-host {
    padding: 12px;
    border: 1px solid var(--stroke);
    border-radius: 10px;
    background: var(--surface);
  }

  .nyush-operator .drive-surface { display: flex; flex-direction: column; }
  .nyush-operator .chassis-stage {
    flex: 1;
    display: grid;
    place-items: center;
    min-height: 302px;
    background-color: #f3f7f9;
    background-image: linear-gradient(90deg, #e4edf1 1px, transparent 1px), linear-gradient(#e4edf1 1px, transparent 1px);
    background-size: 28px 28px;
  }
  .nyush-operator .chassis-board { position: relative; width: min(440px, 92%); height: 270px; }
  .nyush-operator .front-label { position: absolute; top: 12px; left: 50%; transform: translateX(-50%); color: var(--muted); font-size: 12px; }
  .nyush-operator .chassis-illustration {
    position: absolute;
    inset: 53px 34% 32px;
    border: 2px solid #8ca9b9;
    border-radius: 15px;
    background: #dceaf0;
    transform: perspective(420px);
  }
  .nyush-operator .chassis-illustration::after {
    content: "";
    position: absolute;
    inset: 25% 19%;
    border: 1px solid #9fb7c4;
    border-radius: 7px;
    background: #ebf3f6;
  }
  .nyush-operator .chassis-illustration i {
    position: absolute;
    z-index: 1;
    width: 26px;
    height: 40px;
    border: 1px solid #435d6d;
    border-radius: 5px;
    background: repeating-linear-gradient(0deg, #405a69 0 4px, #577282 4px 6px);
  }
  .nyush-operator .chassis-illustration i:nth-child(odd) { left: -15px; }
  .nyush-operator .chassis-illustration i:nth-child(even) { right: -15px; }
  .nyush-operator .chassis-illustration i:nth-child(-n + 2) { top: 13px; }
  .nyush-operator .chassis-illustration i:nth-child(n + 3) { bottom: 13px; }
  .nyush-operator .wheel-readouts { position: absolute; inset: 57px 0 37px; display: grid; grid-template: 1fr 1fr / 1fr 1fr; align-items: start; }
  .nyush-operator .wheel-readouts > div:nth-child(even) { text-align: right; }
  .nyush-operator .wheel-readouts > div:nth-child(n + 3) { align-self: end; }
  .nyush-operator .keys { display: grid; grid-template-columns: repeat(3, minmax(0, 58px)); gap: 5px; }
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

  @container (max-width: 1000px) {
    .nyush-operator .drive-main { grid-template-columns: 1fr; grid-template-rows: auto minmax(0, 1fr); gap: 8px; }
    .nyush-operator .head-yaw-host { grid-row: 1; }
  }
  @container (max-width: 720px) {
    .nyush-operator .workspace { grid-template-columns: 1fr; flex: 0 0 auto; }
    .nyush-operator .workspace-canvas { min-height: 440px; }
    .nyush-operator .logger-main { grid-template-rows: auto minmax(230px,1fr); }
    .nyush-operator .log-tools { flex-wrap: wrap; }
    .nyush-operator .log-line { grid-template-columns: 8ch minmax(6ch, 10ch) minmax(0,1fr); gap: 5px; }
    .nyush-operator .drive-main .drive-surface { height: auto; }
  }
  @container (max-width: 430px) {
    .nyush-operator .operator-tabs [role="tab"] { min-height: 41px; padding: 5px 7px; }
    .nyush-operator .operator-tabs span { display:none; }
    .nyush-operator .workspace-canvas { min-height: 380px; }
  }
`;
