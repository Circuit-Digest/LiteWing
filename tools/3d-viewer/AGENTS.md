# AGENTS.md — `tools/3d-viewer`

Scoped guide for the shared 3D board viewer engine and build pipeline. Read the
root [`AGENTS.md`](../../AGENTS.md) first.

## Start here

- Engine usage/build commands: [`README.md`](README.md)
- Config reference: [`docs/CONFIGURATION.md`](docs/CONFIGURATION.md)
- Common changes and onboarding a version:
  [`docs/ADDING-OR-CHANGING-PARTS.md`](docs/ADDING-OR-CHANGING-PARTS.md)
- Pipeline/viewer internals: [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)
- Testing: [`docs/TESTING.md`](docs/TESTING.md)
- PR/workflow rules: [`docs/CONTRIBUTING.md`](docs/CONTRIBUTING.md)
- Decisions: [`docs/adr/`](docs/adr/)

## Commands

Run from `tools/3d-viewer`:

```bash
make build BOARD=LieWingV2.6.C   # full rebuild + catalog
make data BOARD=LieWingV2.6.C    # data/expectation check only (fast)
make test                         # unit + built-output + offline-source tests
make test-e2e BOARD=LieWingV2.6.C # headless Firefox interactions on file://
```

`PYTHON` (default `python3`) and `NODE` (default `node`) can be overridden:
`make build PYTHON=/path/to/venv/bin/python`. Python deps are in
`requirements.txt`; Node deps in `package.json`/`package-lock.json`. Caches go
to `<repo>/.cache/3d-viewer/` (override `LW_CACHE_DIR`).

## Invariants (do not break)

1. **Offline `file://` output.** `index.html` loads classic scripts in order:
   `data/board.js`, `data/models.js`, `data/textures.js`, `app.js`. No
   `type="module"`, no `fetch`/XHR/WebSocket/EventSource, no runtime external
   URLs/assets. `data/*.js` populate `window.LW_DATA` (`schemaVersion: 1`;
   `data/board.js` creates it, the other chunks attach `models`/`textures`).
   Never reintroduce `window.BOARD_DATA` or `board-data.js`.
2. **Viewer runtime surface.** Keep `window.__VIEWER` keys, URL params
   (`view`, `ref`, `focus`, `labels`, `parts`, `hidden`, `xray`, `ui`,
   `capture`) and DOM hooks (`#comp-list .row[data-idx]`, `.lbl`, `#tooltip`,
   `#inspector .insp-ref`, `#tgl-*` with `data-on`, `#btn-shot`, `#loader`,
   `#labels-layer`, `#comp-list`, `#search`, `#tabs`, `#views`). The e2e suite
   and deep links depend on them.
3. **KiCad-first config cascade.** Shared defaults live in
   `config/defaults.json`; per-version file lives at
   `hardware/<Version>/production/3d-viewer.json`; deep-merged and strictly
   validated by `pipeline/config.py`. Unknown keys/invalid references must stay
   hard errors. Add validation + docs + tests when adding config keys.
4. **Generated outputs only from pipeline.** Edit `src/`, `pipeline/`,
   `tools/`, `config/` or version config, then rebuild. Generated README/catalog
   must not contain unresolved `{{...}}` placeholders or external URLs.
5. **Motion stays isolated.** Camera poses, safe area/view offset, `flyTo` and
   camera stepping live in `src/viewer/motion.js`. PR 1 preserves current motion
   behavior; behavior fixes belong in PR 2 (see ADR-0004).
6. **Schema/manifest discipline.** Changing the split or shape of
   `window.LW_DATA` requires bumping `schemaVersion` and updating validator,
   manifest, package tests and docs together. `manifest.json` records board
   stats, inputs and runtime file byte sizes/SHA-256; built-output tests verify
   them against files on disk.

## Module map

- `pipeline/common.py` — shared errors, JSON hashing, natural sort, deep merge,
  path/cache helpers.
- `pipeline/config.py` — `BoardSpec`, defaults cascade, schema validation, board
  discovery, input resolution.
- `pipeline/kicad.py` — `.kicad_pcb` footprint/property/model-block parser.
- `pipeline/gerbers.py` + `textures.py` — outline extraction and texture map
  rendering/packing (content-hash cached).
- `pipeline/wrl.py`, `step.py`, `models.py` — WRL parse/material rules, STEP
  raw cache + recipe processors, model fleet assembly.
- `pipeline/board_data.py` — model selection, overrides, extras, stats,
  expectation validation, payload assembly.
- `pipeline/package.py` — data chunks, esbuild bundle, HTML/README rendering,
  manifest, viewer packaging, catalog.
- `tools/build.py` — CLI (`build`, `viewer`, `viewer-all`, `catalog`, `data`,
  `textures`, `bundle`, `test`, `clean`).
- `src/viewer/` — browser modules bundled into `app.js`:
  `main.js` (init/events/loop/API), `core.js` (data/state/ctx/helpers),
  `motion.js` (camera choreography), `scene.js`, `board.js`, `components.js`,
  `labels.js`, `picking.js`, `ui/{dock,index-list,inspector,overlay}.js`.
- `src/index.template.html`, `src/catalog.template.html`,
  `src/README.template.md`, `src/style.css`, `src/fonts.css`.

## Change recipes

- **Board hardware changed (part moved/added/removed):** update KiCad/Gerbers,
  run `make data BOARD=<folder>`, update `expect` deliberately in
  `production/3d-viewer.json` if counts changed, then rebuild.
- **Model selection/transform exception:** use `overrides.<ref>` (prefer KiCad
  for normal placement). Remember the viewer currently applies footprint
  rotation + `offset`/`scale` but not the KiCad model-block `rotate` vector.
- **LED color / material tuning:** `materials.<ref>.lensColor` or
  `.properties.<MaterialName>`; color changes depend on exact material names in
  the resolved model.
- **New STEP model:** drop into `packages3D/`, add `stepModels.<stem>` recipe
  (`single`/`mesh_index`/`mesh_name`/`xh_connector`) if not simple. New
  processor = code + config validation + docs + tests.
- **Component not in KiCad:** append to `extras` with ref, model filename, and
  board-centered `x`/`z`; duplicates/wildcards are rejected.
- **New version:** create `hardware/<Version>/` inputs, optional config, run
  `make data` then `make build BOARD=<Version>`; config notes/defaults as in
  `docs/ADDING-OR-CHANGING-PARTS.md`.
- **New version lacks e2e anchor refs (`J1`, `U7`, `J2`):** update anchors in
  `tests/e2e_interactions.py`; counts/slug/hidden target are manifest-driven.

## Testing expectations

- Run `make test` after pipeline/config/packaging/viewer changes. It runs pure
  Python unit tests plus checks against every built viewer manifest (hashes,
  classic scripts, `window.LW_DATA` counts, catalog links, offline source scan).
- Run `make test-e2e BOARD=<folder>` after viewer/board/model changes. The
  script starts its own geckodriver on a free port when `127.0.0.1:4444` is not
  ready, creates/deletes its own session, and writes
  `test-shots/e2e_focus_j1.png` (ignored).
- For geometry/material/transform changes, also review the rendered board
  visually (top, bottom, USB, rear views; focus a part; inspect connectors).

## PR / git hygiene

- Stage explicit paths only. Never include `.cache/`, `node_modules/`,
  `tools/3d-viewer/test-shots/`, or a raw pre-existing
  `hardware/<Version>/production/<Version>/` folder in commits.
- Commit source/config/docs/tests **and** regenerated
  `hardware/<Version>/production/3d-prototype/` + `hardware/index.html`.
- Keep BMAD/ticket/planning files local; durable decisions go in the docs/ADRs.
- PR 1: tooling restructure/config/catalog/tests/docs + rebuilt viewer. PR 2:
  motion fixes in `src/viewer/motion.js`.
