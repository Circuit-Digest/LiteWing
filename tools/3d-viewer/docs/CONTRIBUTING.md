# Contributing to the 3D Viewer Tooling

This repository hosts multiple hardware versions under `hardware/`; the shared
3D viewer tooling lives in `tools/3d-viewer/`. Changes should keep every built
viewer double-clickable offline and reproducible from config/source.

## Workflow

1. Create a branch from the current upstream `main`.
2. Make source/config changes.
3. Rebuild the affected viewer(s) and catalog:
   ```bash
   make -C tools/3d-viewer build BOARD=<Version>
   ```
4. Run tests:
   ```bash
   make -C tools/3d-viewer test
   make -C tools/3d-viewer test-e2e BOARD=<Version>
   ```
5. Stage explicit paths (do not use `git add -A`; avoid sweeping unrelated local
   artifacts into the commit):
   - source/config/docs/tests under `tools/3d-viewer/`
   - `hardware/<Version>/production/3d-viewer.json`
   - generated `hardware/<Version>/production/3d-prototype/` and
     `hardware/index.html`
6. Commit with a clear message and open a PR against `Circuit-Digest/LiteWing`
   `main` describing what changed, verification run, and any config/schema
   changes.

## What not to commit

Ignored/untracked local artifacts stay out of commits and PRs:

- `.cache/`, `node_modules/`, `.venv/`/`venv/`, `__pycache__/`, `*.pyc`
- `tools/3d-viewer/test-shots/`
- planning/ticket artifacts (BMAD or similar); keep durable engineering
  documentation in `tools/3d-viewer/README.md`, `tools/3d-viewer/docs/` and the
  `AGENTS.md` files.

Do not edit generated files directly:
`hardware/<Version>/production/3d-prototype/**` and `hardware/index.html`.
Edit `src/`, `pipeline/`, `config/defaults.json` or the version's
`production/3d-viewer.json`, then rebuild.

## Design constraints to preserve

- **Offline first:** the viewer must open from `file://` with no server,
  network, extension or install. No ES modules, `fetch`, XHR, WebSocket, CDN,
  remote fonts/images or runtime external files. Use classic IIFE scripts and
  data URLs. The data chunks load before `app.js` and populate `window.LW_DATA`
  (`schemaVersion: 1`).
- **KiCad remains source of truth:** placement, footprint metadata and model
  references come from the `.kicad_pcb`. Put intentional exceptions in
  `production/3d-viewer.json` (`overrides`, `extras`, `materials`, labels,
  notes, expectations).
- **Fail fast:** configuration is schema-validated; unknown keys, invalid
  references and unmet `expect` counts fail the build.
- **Stable viewer surface:** keep the `window.__VIEWER` API, URL parameters and
  DOM hooks (`#comp-list .row[data-idx]`, `.lbl`, `#tooltip`,
  `#inspector .insp-ref`, `#tgl-*` `data-on`, `#btn-shot`, etc.) unless a PR
  updates the viewer, tests and docs together. Data schema changes require a
  `schemaVersion` bump and migration notes.
- **Motion work stays isolated:** camera choreography lives in
  `src/viewer/motion.js`; behavior fixes belong in PR 2 (or a dedicated motion
  PR), not mixed into structural/config changes. See
  [ADR-0004](docs/adr/0004-isolate-motion-work.md).
- **Generated README/manifest consistency:** packaging computes file hashes and
  counts from the same payload; update templates/tests if you add outputs.

## Documentation and ADRs

- Update `docs/CONFIGURATION.md` when adding/renaming config keys or validation
  rules.
- Update `docs/ADDING-OR-CHANGING-PARTS.md` for new processors, common recipes or
  troubleshooting steps.
- Update `docs/ARCHITECTURE.md` for pipeline/viewer module boundary changes.
- Record durable architectural choices as short ADRs under `docs/adr/` (status,
  context, decision, consequences).
- Keep docs lightweight and accurate; avoid duplicating large explanations
  between README, AGENTS.md and docs—link instead.

## Tests

- Unit tests use `unittest` in `tests/test_pipeline.py`; no third-party test
  packages. Add coverage for config validation, model selection, packaging,
  catalog output and any new pipeline function.
- Built-output tests iterate every built manifest; keep them passing when you
  rebuild.
- `tests/e2e_interactions.py` is standalone stdlib WebDriver. Keep checks
  data-driven from `manifest.json` where practical and update anchors if a new
  board lacks the current refs.
- Report manual visual checks for geometry/model/transform changes.

## PR scope: PR 1 vs PR 2

- **PR 1 (this restructuring):** shared engine/pipeline, config cascade,
  multi-version discovery/catalog, modular viewer source, tests, docs, rebuilt
  V2.6.C viewer. Preserve existing viewer behavior.
- **PR 2 (motion):** camera tween/frame timing fixes confined to
  `src/viewer/motion.js` plus focused tests/notes. Avoid bundling motion changes
  with layout/config/refactor work.

## Licensing

Repository content is distributed under the repository's existing license
(CC BY-NC-SA 4.0); contributions are accepted under the same terms.
