# LiteWing 3D Board Viewer Tooling

Shared, offline 3D PCB viewer engine and build pipeline for LiteWing hardware
versions. Each onboarded board version gets its own config and self-contained
built viewer; all versions are listed in the generated catalog at
[`hardware/index.html`](../../hardware/index.html).

Current built viewer: [`hardware/LieWingV2.6.C/production/3d-prototype/index.html`](../../hardware/LieWingV2.6.C/production/3d-prototype/index.html)
— double-click it; no server or network connection is needed.

## Prerequisites

- Python 3.11+ with the packages in [`requirements.txt`](requirements.txt)
- Node.js 20+ (used for `esbuild` and `occt-import-js` STEP conversion)
- For `make test-e2e` only: Firefox and `geckodriver`

```bash
cd tools/3d-viewer
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
npm ci
```

Dependencies are only needed to build. The viewer itself requires only a modern
browser with WebGL2.

## Build

```bash
cd tools/3d-viewer
make build BOARD=LieWingV2.6.C
```

That loads the shared defaults plus `hardware/LieWingV2.6.C/production/3d-viewer.json`,
generates/caches the Gerber textures, converts the referenced WRL/STEP models,
assembles the payload, bundles the viewer, writes the built folder, and refreshes
the catalog at `hardware/index.html`.

### Make targets

| Target | What it does |
| --- | --- |
| `make build [BOARD=<folder>]` | Full rebuild of one board or all ready boards, then catalog |
| `make viewer [BOARD=<folder>]` | Package one viewer (requires `BOARD` if several boards are ready), then catalog |
| `make viewer-all` | Package every ready board viewer, then catalog |
| `make catalog` | Regenerate `hardware/index.html` from built `manifest.json` files |
| `make data [BOARD=<folder>]` | Assemble and validate board data into `.cache/3d-viewer/build/<board>/` |
| `make textures [BOARD=<folder>]` | Re-render Gerber textures from scratch (ignores texture cache) |
| `make bundle` | Bundle `src/viewer/main.js` to `.cache/3d-viewer/bundle/app.js` |
| `make test` | Pipeline, schema and built-output unit/offline tests |
| `make test-e2e [BOARD=<folder>]` | Headless Firefox interaction suite for a built viewer |
| `make clean` | Remove `<repo>/.cache/3d-viewer/` and `tools/3d-viewer/test-shots/` |
| `make help` | Show targets and current `PYTHON`/`NODE`/`BOARD` values |

Variables: `BOARD` (hardware folder name under `hardware/`), `PYTHON` (default
`python3`), `NODE` (default `node`). When `BOARD` is omitted, board discovery
uses directories that either have `production/3d-viewer.json` or have
`*.kicad_pcb`, `production/<folder>.zip` and `packages3D/`. Incomplete hardware
folders (such as the current `LiteWingV2.5C` checkout without a Gerber zip or
3D models) are skipped. Cache location can be overridden with `LW_CACHE_DIR`.

Generated build folders are committed so anyone can open them directly.

## Built output layout

Each viewer is written to `hardware/<Version>/production/3d-prototype/`:

| File | Purpose |
| --- | --- |
| `index.html` | Page markup with inline CSS and embedded fonts |
| `app.js` | Bundled Three.js + viewer logic, classic script (no ES modules) |
| `data/board.js` | Board metadata, outline and component records |
| `data/models.js` | Converted WRL/STEP geometry and materials |
| `data/textures.js` | Embedded top/bottom PCB texture maps (data URLs) |
| `README.md` | Generated usage notes, counts, sources, caveats |
| `manifest.json` | Counts, model map, input/file SHA-256 hashes |

The three `data/*.js` files are loaded before `app.js` and populate
`window.LW_DATA` (`schemaVersion: 1`). No fetch/XHR/network request is made at
runtime. The old single-file `board-data.js` output is removed on rebuild.

## Source layout

```
tools/3d-viewer/
├── config/defaults.json       Shared material, model, lens, label and texture defaults
├── pipeline/                  Python build pipeline
│   ├── config.py              Config cascade, schema validation, board discovery
│   ├── kicad.py               .kicad_pcb footprint/model parser
│   ├── gerbers.py             Gerber outline + texture generation (content-hash cache)
│   ├── textures.py            PNG maps → JPEG/PNG data URLs
│   ├── wrl.py                 VRML parser and material rules
│   ├── step.py                STEP conversion cache + recipe processors
│   ├── models.py              Per-fleet model assembly
│   ├── board_data.py          Component selection, extras, stats, expectations
│   └── package.py             Data chunks, bundle, HTML/README, manifest, catalog
├── tools/build.py             CLI behind the Makefile
├── tools/convert_step.mjs     occt-import-js STEP → raw mesh JSON converter
├── src/
│   ├── index.template.html    Viewer HTML shell
│   ├── catalog.template.html  Multi-version catalog
│   ├── README.template.md     Generated per-board README
│   ├── style.css, fonts.css   Viewer styles and embedded fonts
│   └── viewer/                Browser modules (bundled by esbuild)
│       ├── main.js            Init, actions, events, render loop
│       ├── core.js            Payload/state/context/helpers
│       ├── motion.js          Camera tweens, safe area, view poses
│       ├── scene.js           Renderer, lights, OrbitControls, PMREM environment
│       ├── board.js           PCB textures, outline geometry, x-ray
│       ├── components.js      Model geometry/material caches, toggles, highlights
│       ├── labels.js          Projected 3D reference labels
│       ├── picking.js         Raycast hover/selection
│       └── ui/                Dock, index list, inspector, overlays
├── tests/
│   ├── test_pipeline.py       Unit + built-output validation tests
│   └── e2e_interactions.py    WebDriver interaction suite (file://)
└── docs/                      Architecture, config, parts, testing, ADRs
```

Per-version files live with the hardware:

- `hardware/<Version>/production/3d-viewer.json` — optional version config
- `hardware/<Version>/production/3d-prototype/` — generated viewer output
- `hardware/index.html` — generated catalog for all built viewers

## Configuration in one minute

```json
{
  "schemaVersion": 1,
  "board": { "title": "LiteWing V2.7", "revision": "V2.7" },
  "inputs": { "pcb": "LiteWingV2.7.kicad_pcb", "gerberZip": "production/LiteWingV2.7.zip" },
  "overrides": { "U8": { "model": "ESP32-S3-WROOM-1.wrl" } },
  "materials": { "LED1": { "lensColor": "#ff3b30" } },
  "expect": { "components": 82, "visible": 77, "hidden": 5 },
  "labels": { "priority": { "U8": 92, "J1": 90 } }
}
```

The version config is deep-merged over `config/defaults.json` (dicts merge,
lists/scalars replace) and strictly validated. KiCad remains the source of truth
for placement, footprint metadata and model references; use config overrides
only for intentional exceptions. See [docs/CONFIGURATION.md](docs/CONFIGURATION.md)
for every key and validation rule.

## Testing

```bash
make test PYTHON=python3
make test-e2e BOARD=LieWingV2.6.C PYTHON=python3
```

`make test` uses only Python + Node and validates configs, model selection,
packaging, catalog generation, manifest hashes, classic-script layout and the
offline source contract. `make test-e2e` drives headless Firefox over WebDriver
against the built `file://` viewer (37 checks: counts, filters, selection,
keyboard views, toggles, picking, orbit/zoom, screenshots and no
external resource requests). See [docs/TESTING.md](docs/TESTING.md).

## Documentation

- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — pipeline stages, viewer modules, payload schema, caches
- [docs/CONFIGURATION.md](docs/CONFIGURATION.md) — full config reference
- [docs/ADDING-OR-CHANGING-PARTS.md](docs/ADDING-OR-CHANGING-PARTS.md) — common hardware changes and new-board onboarding
- [docs/TESTING.md](docs/TESTING.md) — automated and manual verification
- [docs/CONTRIBUTING.md](docs/CONTRIBUTING.md) — workflow and PR rules
- [docs/adr/](docs/adr/) — architecture decisions (shared tooling, offline bundle, config layer, deferred motion work)
- [AGENTS.md](AGENTS.md) — concise working agreement for contributors and coding agents

## Scope notes for this PR

- PR 1 restructures the existing prototype into shared tooling, config,
  multi-version output and catalog while preserving the viewer's behavior and
  `window.__VIEWER` API.
- Motion fixes (camera tween timing/frame-rate behavior) are intentionally
  isolated in `src/viewer/motion.js` and deferred to PR 2 — see
  [ADR-0004](docs/adr/0004-isolate-motion-work.md).
- Known legacy behavior preserved in PR 1: the viewer applies component
  footprint rotation and model offset/scale, but does not yet apply the KiCad
  model-block `rotate` vector stored on component records.
