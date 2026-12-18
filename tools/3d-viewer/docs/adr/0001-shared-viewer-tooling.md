# ADR-0001: Shared tooling with per-version config and outputs

- Status: Accepted (PR 1)
- Date: 2026-12-18

## Context

The initial 3D board prototype consisted of a one-off build pipeline and a
self-contained viewer output. More hardware revisions live under `hardware/`
(and new ones will follow). Copying the pipeline/viewer per revision would
duplicate maintenance and drift, while moving everything into one page would
make each built viewer harder to inspect and less reliable offline.

## Decision

- Keep one shared engine and pipeline in `tools/3d-viewer/`.
- Keep generated viewers per hardware version at
  `hardware/<Version>/production/3d-prototype/`, committed so anyone can open
  them directly.
- Provide a generated catalog at `hardware/index.html` listing every built
  viewer; it reads each built `manifest.json` and uses relative links so it
  works from `file://`.
- Keep optional per-version configuration next to the hardware at
  `hardware/<Version>/production/3d-viewer.json`; shared defaults live in
  `tools/3d-viewer/config/defaults.json`.
- Discover ready boards from hardware folders that have the conventional inputs
  (`*.kicad_pcb`, `production/<folder>.zip`, `packages3D/`) or an explicit
  `production/3d-viewer.json`; skip incomplete folders such as the current
  `hardware/LiteWingV2.5C` checkout.
- Keep generated artifacts reproducible and self-describing through
  `manifest.json` (board metadata, counts, model map, input and runtime file
  hashes).

## Consequences

- A new version only needs its hardware inputs plus (optionally) a config file;
  no forked viewer source.
- Changing the engine or pipeline rebuilds all ready boards
  (`make build` / `make viewer-all`).
- Build outputs stay in commits, so diffs include generated `data/*.js` and
  `app.js`; reviewers should focus on source/config and use manifest hashes and
  tests to verify outputs.
- Discovery ignores incomplete hardware versions instead of failing the
  multi-board build; explicit `BOARD=<folder>` still errors clearly.
