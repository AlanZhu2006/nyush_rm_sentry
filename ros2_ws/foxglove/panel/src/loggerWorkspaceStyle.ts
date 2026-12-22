export const loggerWorkspaceStyle = `
  .nyush-operator .logger-workspace {
    grid-column: 1 / -1;
    min-width: 0;
    min-height: 0;
    overflow: auto;
    padding: 15px 16px;
    border: 1px solid #d4e1e6;
    border-radius: 10px;
    color: #0f2430;
    background:
      radial-gradient(900px 430px at -10% -20%, #d9ece7, transparent 65%),
      radial-gradient(900px 430px at 120% -20%, #f7e7d8, transparent 65%),
      #f2f6f6;
  }
  .nyush-operator .logger-wrap { max-width: 1480px; margin: auto; display: grid; gap: 12px; }
  .nyush-operator .logger-top {
    display: flex;
    align-items: center;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 8px 16px;
  }
  .nyush-operator .logger-top h2 { font-size: 22px; line-height: 1.15; font-weight: 700; }
  .nyush-operator .logger-muted { margin: 4px 0 0; color: #55656d; font-size: 12px; }
  .nyush-operator .logger-actions, .nyush-operator .logger-status, .nyush-operator .logger-tabs, .nyush-operator .logger-levels {
    display: flex;
    align-items: center;
    flex-wrap: wrap;
    gap: 8px;
  }
  .nyush-operator .logger-pill {
    border: 1px solid #d4e1e6;
    border-radius: 999px;
    background: #fff;
    color: #3d5561;
    padding: 4px 9px;
    font: 12px/1.35 ui-monospace, SFMono-Regular, Menlo, monospace;
    white-space: nowrap;
  }
  .nyush-operator .logger-pill strong { margin-left: 2px; color: #0f2430; }
  .nyush-operator .logger-pill[data-tone="attached"] { background: #ecfbf2; border-color: #8ad0a8; color: #0f6a3a; }
  .nyush-operator .logger-pill[data-tone="idle"] { background: #f5f8f9; color: #55656d; }
  .nyush-operator .logger-panel {
    min-width: 0;
    padding: 10px;
    border: 1px solid #d4e1e6;
    border-radius: 12px;
    background: #fff;
    box-shadow: 0 2px 10px #1024300a;
  }
  .nyush-operator .logger-panel h2 { font-size: 14px; line-height: 1.35; color: #0f2430; }
  .nyush-operator .logger-panel-head { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .nyush-operator .logger-panel-head > span { font-size: 12px; color: #55656d; }
  .nyush-operator .logger-tabs button, .nyush-operator .logger-levels button {
    min-height: 28px;
    padding: 5px 11px;
    border: 1px solid #ccdbe1;
    border-radius: 999px;
    background: #f8fbfc;
    color: #0f2430;
    font-size: 12px;
  }
  .nyush-operator .logger-tabs button[aria-selected="true"], .nyush-operator .logger-levels button[aria-pressed="true"] {
    border-color: #83a7b7;
    background: #e9f3f7;
    color: #123e50;
  }
  .nyush-operator .logger-two-up { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 12px; }
  .nyush-operator .logger-wheel-chart { display: block; margin-top: 8px; width: 100%; height: clamp(320px, 60vh, 520px); }
  .nyush-operator .logger-kv { margin: 9px 0 0; display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px; }
  .nyush-operator .logger-kv div { min-width: 0; padding: 7px 8px; border: 1px solid #e7eef1; border-radius: 8px; }
  .nyush-operator .logger-kv dt { font-size: 11px; color: #55656d; }
  .nyush-operator .logger-kv dd { margin: 1px 0 0; font-size: 13px; overflow-wrap: anywhere; }
  .nyush-operator .logger-topics { margin: 8px 0 0; padding-left: 17px; }
  .nyush-operator .logger-topics code { font-size: 12px; overflow-wrap: anywhere; }
  .nyush-operator .logger-log-panel { display: grid; gap: 8px; }
  .nyush-operator .logger-log-tools { flex-wrap: wrap; padding: 0; }
  .nyush-operator .logger-log-panel .log-stream {
    min-height: 240px;
    max-height: min(57vh, 520px);
    margin: 0;
    border: 1px solid #233e49;
    border-radius: 9px;
    color: #d8edf1;
    background: #071b27;
  }
  .nyush-operator .logger-log-panel .log-line { border-color: #1a3440; }
  .nyush-operator .logger-log-panel .log-line:nth-child(even) { background: #0d2431; }
  .nyush-operator .logger-log-panel :is(.log-time, .log-empty) { color: #9db7c3; }
  .nyush-operator .logger-log-panel .log-origin { color: #80d1bd; }
  .nyush-operator .logger-log-panel .log-line[data-severity="warn"] > :last-child { color: #ffd2a1; }
  .nyush-operator .logger-log-panel .log-line[data-severity="error"] > :last-child { color: #ffc1bd; }
  @container (max-width: 590px) {
    .nyush-operator .logger-workspace { padding: 10px; }
    .nyush-operator .logger-top h2 { font-size: 19px; }
    .nyush-operator .logger-two-up { grid-template-columns: 1fr; }
  }
`;
