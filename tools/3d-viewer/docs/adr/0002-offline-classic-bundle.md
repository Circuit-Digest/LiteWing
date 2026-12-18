# ADR-0002: Offline classic-script bundle and split data chunks

- Status: Accepted (PR 1)
- Date: 2026-12-18

## Context

The viewer must remain double-clickable (`file://`) with no server, no build
step on the user's machine, and no runtime network access. Browsers restrict ES
modules and `fetch()`/XHR from `file://` origins (CORS/opaque origins), and
external fonts/CDNs would break offline use.

The prototype emitted one large `board-data.js` plus inline viewer code. That
was hard to work on in modules and produced a single giant data file.

## Decision

- Author the viewer as separate source modules under `src/viewer/` and bundle
  them with esbuild into a single classic IIFE `app.js` (no `type="module"`).
- Emit three classic data scripts loaded before `app.js`:
  - `data/board.js` — initializes `window.LW_DATA` with `schemaVersion: 1`,
    `meta`, `outline`, `components`;
  - `data/models.js` — attaches `models`;
  - `data/textures.js` — attaches embedded image data URLs.
- Use `window.LW_DATA` (with `schemaVersion`) as the viewer payload instead of
  the prototype's `window.BOARD_DATA`; the legacy single-file `board-data.js`
  is removed on rebuild.
- Inline CSS and fonts into `index.html`; store textures as data URLs.
- Keep the viewer free of `fetch`, XHR, WebSocket, EventSource, module syntax
  and runtime external URLs. Source-level offline rules are enforced by tests;
  the bundled Three.js runtime necessarily contains library-internal strings, so
  tests scan authored source/templates rather than banning every URL string in
  the bundle.
- Preserve `window.__VIEWER`, URL parameters and DOM test hooks so tests and
  deep links keep working across refactors.

## Consequences

- The built folder works by double-clicking `index.html`, including from
  network-isolated machines.
- Large data still splits into cache-friendlier/readable chunks; `app.js`
  rebuilds quickly when only data changes (data chunks are written directly).
- Any future runtime feature must avoid network/file-relative loads or it will
  break the `file://` contract; changing payload shape requires updating the
  viewer validator / `schemaVersion` and tests together.
- Dynamic `import()` and module workers are effectively unavailable for the
  same reason; keep runtime code in the single classic bundle.
