/*
 * Design tokens for the Sentry console.
 *
 * Chrome follows Foxglove's color scheme (dark first). The map and LiDAR
 * viewports stay dark in both themes so point clouds keep their contrast.
 *
 * Color carries meaning, not decoration:
 *   accent (violet)  operator intent: selection, goals, acquiring control
 *   ok (green)       live and healthy
 *   warn (amber)     degraded, stale, or waiting
 *   danger (red)     stop and faults
 *   info (cyan)      sensor data
 *   robot (gold)     the robot itself
 *
 * Custom properties inherit across shadow roots, so the map, head yaw and
 * logger modules read the same tokens.
 */

const darkTokens = `
    color-scheme: dark;
    --bg: #090c11;
    --surface: #10151c;
    --raised: #161d26;
    --sunken: #0b1016;
    --stroke: #1f2934;
    --stroke-strong: #2c3846;
    --ink: #e6ecf2;
    --ink-2: #b3bfcc;
    --muted: #7d8b9c;
    --accent: #a48bff;
    --accent-strong: #8f6fff;
    --accent-ink: #12082b;
    --accent-soft: rgba(164, 139, 255, .13);
    --accent-line: rgba(164, 139, 255, .42);
    --ok: #3ddc97;
    --ok-soft: rgba(61, 220, 151, .11);
    --ok-line: rgba(61, 220, 151, .38);
    --warn: #f7b955;
    --warn-soft: rgba(247, 185, 85, .11);
    --warn-line: rgba(247, 185, 85, .38);
    --danger: #ff5a6e;
    --danger-fill: #e5243f;
    --danger-fill-hover: #c8172f;
    --danger-soft: rgba(255, 90, 110, .11);
    --danger-line: rgba(255, 90, 110, .4);
    --info: #4cc9f0;
    --focus: #b8a3ff;
    --keycap: linear-gradient(#1c2430, #151b24);
    --keycap-edge: #0a0e13;
    --elevation: 0 1px 0 rgba(255, 255, 255, .035) inset, 0 10px 30px -12px rgba(0, 0, 0, .6);
    --chart-tile: #0d1218;
    --chart-grid: #1d2732;
    --chart-label: #8c9aab;
    --chart-ink: #c9d3de;
    --chart-actual: #3ddc97;
    --chart-target: #8c9aab;
`;

const lightTokens = `
    color-scheme: light;
    --bg: #eceff3;
    --surface: #ffffff;
    --raised: #f6f8fa;
    --sunken: #f0f3f6;
    --stroke: #d9e0e7;
    --stroke-strong: #c2ccd7;
    --ink: #101722;
    --ink-2: #33404f;
    --muted: #5d6b7c;
    --accent: #5b2bb5;
    --accent-strong: #4a1f9c;
    --accent-ink: #ffffff;
    --accent-soft: #f1ebfc;
    --accent-line: #cbb8f1;
    --ok: #057a52;
    --ok-soft: #e2f5ec;
    --ok-line: #a5d9c1;
    --warn: #9a5b00;
    --warn-soft: #fdf3dd;
    --warn-line: #ebcf8f;
    --danger: #c51d39;
    --danger-fill: #d0223f;
    --danger-fill-hover: #ad142e;
    --danger-soft: #fdecef;
    --danger-line: #efb3bf;
    --info: #0877a6;
    --focus: #5b2bb5;
    --keycap: linear-gradient(#ffffff, #f1f4f7);
    --keycap-edge: #c2ccd7;
    --elevation: 0 1px 2px rgba(16, 23, 34, .05), 0 8px 24px -14px rgba(16, 23, 34, .25);
    --chart-tile: #f6f8fa;
    --chart-grid: #dfe5ec;
    --chart-label: #5d6b7c;
    --chart-ink: #33404f;
    --chart-actual: #057a52;
    --chart-target: #7d8b9c;
`;

export const themeTokens = `
  .nyush-operator {
    ${darkTokens}
    --font-ui: "Inter", "SF Pro Text", system-ui, -apple-system, "Segoe UI", "PingFang SC", sans-serif;
    --font-mono: "JetBrains Mono", "SF Mono", "IBM Plex Mono", ui-monospace, Menlo, Consolas, monospace;
    --radius: 10px;
    --radius-sm: 7px;
  }
  .nyush-operator[data-theme="light"] {
    ${lightTokens}
  }
`;

/* Viewport palette. The viewports are dark in both themes. */
export const scene = {
  background: "#0a0e13",
  gridLine: "#131b24",
  ground: "#0f161e",
  groundLine: "#1d2935",
  divider: "#2a3644",
  label: "#c9d3de",
  outline: "#0a0e13",
  robot: "#ffc95c",
  trail: "#4cc9f0",
  goal: "#b49dff",
  initialPose: "#4cc9f0",
  plan: "#3ddc97",
  path: "#f2d28b",
  scan: "#ff8a5b",
  demoScan: "#6ee7c0",
  voxelLow: "#2f8f80",
  voxelMid: "#4fc2a2",
  voxelHigh: "#9be7c4",
  /* Occupancy raster: RGB for free (0) and occupied (100) cells. */
  free: [21, 30, 40] as const,
  occupied: [214, 224, 236] as const,
  liveCloudGradient: "linear-gradient(90deg,#4f8fe0,#3fd1b5,#ffd27d)",
};

/** Reads a theme token from the computed style of an element, with a fallback. */
export function token(element: Element, name: string, fallback: string): string {
  const view = element.ownerDocument.defaultView;
  const value = view?.getComputedStyle(element).getPropertyValue(name).trim();
  return value ? value : fallback;
}
