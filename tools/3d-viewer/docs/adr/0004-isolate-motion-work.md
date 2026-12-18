# ADR-0004: Isolate and defer motion fixes

- Status: Accepted (PR 1)
- Date: 2026-12-18

## Context

The prototype viewer has motion/camera-choreography rough edges (for example
tween timing/frame-rate behavior during focus and view changes). Restructuring
the code into shared tooling, moving logic into modules, and changing camera
behavior at the same time would make review and regression attribution harder.
The interaction suite depends on view transitions completing reliably.

## Decision

- Keep all camera movement/choreography in a dedicated
  `src/viewer/motion.js` module: view poses, safe-area/view-offset math,
  `flyTo` tween, and per-frame camera stepping.
- Do not change motion behavior in PR 1 beyond mechanical relocation/wiring.
  Preserve existing timing, easing, cancellation and `window.__VIEWER` surface.
- Defer actual motion fixes to PR 2 (separate branch/PR) touching primarily
  `src/viewer/motion.js`, with focused verification (interaction suite and
  targeted timing checks) and notes on any observable behavior change.

## Consequences

- PR 1 stays a restructuring change with stable observable viewer behavior, so
  regressions in geometry, UI or offline packaging are easier to isolate.
- PR 2 can evolve camera behavior behind the small motion module interface
  without touching the build pipeline, config or packaging.
- The interaction suite remains valid as a baseline for both PRs; if PR 2
  deliberately changes motion timing, tests should be updated in that PR rather
  than loosening them in PR 1.
