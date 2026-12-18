# AGENTS.md

Working agreement for contributors and coding agents in this repository.

## Repository layout

- `hardware/<Version>/` — one KiCad hardware version: `.kicad_pcb`, schematics,
  Gerber archives under `production/`, 3D models under `packages3D/`.
- `hardware/<Version>/production/3d-viewer.json` — optional per-version viewer
  config.
- `hardware/<Version>/production/3d-prototype/` — generated offline viewer
  output (committed; do not hand-edit).
- `hardware/index.html` — generated catalog of built viewers (committed; do not
  hand-edit).
- `tools/3d-viewer/` — shared viewer engine, build pipeline, config defaults,
  tests and docs. See [`tools/3d-viewer/AGENTS.md`](tools/3d-viewer/AGENTS.md)
  before changing it.

## Ground rules

- **Offline viewer contract:** built viewers must open by double-clicking
  `index.html` (`file://`) with no server, network, extension or install. No
  ES modules in outputs, no `fetch`/XHR/WebSocket, no runtime external files or
  URLs; data is loaded through classic scripts populating `window.LW_DATA`, and
  assets are inline/data URLs.
- **Source of truth:** KiCad (`.kicad_pcb`) and the Gerber/Excellon archive are
  authoritative for placement, metadata, outline and model references. Put only
  intentional exceptions in `production/3d-viewer.json`.
- **Generated files:** rebuild via `make -C tools/3d-viewer build BOARD=<folder>`
  instead of editing `3d-prototype/**` or `hardware/index.html`.
- **Keep it small:** use lightweight, durable docs (`README.md`, `docs/*.md`,
  ADRs, `AGENTS.md`). Keep planning/ticket artifacts (including BMAD outputs)
  local and out of PRs and commits.
- **Staging:** never use `git add -A`; stage explicit paths. Ignored local
  artifacts (`.cache/`, `node_modules/`, `.venv/`, `__pycache__/`,
  `tools/3d-viewer/test-shots/`) and pre-existing untracked folders (for example
  a raw `hardware/<Version>/production/<Version>/` Gerber extraction) do not
  belong in commits.
- **Scope discipline:** one logical change per PR. Motion/camera behavior
  changes are planned for PR 2 and isolated in
  `tools/3d-viewer/src/viewer/motion.js`; avoid mixing them with structural or
  config changes.
- **License:** project content is distributed under CC BY-NC-SA 4.0.

## Checklist before opening a PR

1. `make -C tools/3d-viewer build BOARD=<Version>` (update `expect` in the
   version config deliberately if intended counts changed).
2. `make -C tools/3d-viewer test`
3. `make -C tools/3d-viewer test-e2e BOARD=<Version>` (needs Firefox and
   geckodriver).
4. Confirm `git status` contains only intended source/config/docs/tests and
   rebuilt tracked outputs.
