# Architecture

The tooling turns local KiCad/Gerber/model inputs for one hardware version into
a self-contained offline viewer. A single build shares the same pipeline and
viewer engine across versions; per-version differences are data/config, not
forked scripts.

## Build flow

```
hardware/<Version>/production/3d-viewer.json   (optional)
                  +
tools/3d-viewer/config/defaults.json
                  │  deep merge + schema validation (pipeline/config.py)
                  ▼
          BoardSpec (paths + resolved config)
                  │
   ┌──────────────┼──────────────────────────┐
   ▼              ▼                          ▼
Gerber zip     .kicad_pcb               packages3D/
(pipeline/     (pipeline/kicad.py:      WRL: pipeline/wrl.py
 gerbers.py)    footprints, properties,  STEP: occt-import-js via
   │            model blocks)            tools/convert_step.mjs, cached
   │ outline +                              raw JSON, then recipe in
   │ textures                               pipeline/step.py + models.py
   └──────────────┬──────────────────────────┘
                  ▼
      pipeline/board_data.py
      • model choice (visible model, WRL sibling preference, overrides)
      • per-ref hidden flag, transform, lens colour, material tuning
      • config-only extras; duplicate/unknown reference checks
      • payload assembly + expectation validation + stats
                  ▼
      pipeline/package.py
      • data/board.js, data/models.js, data/textures.js
      • esbuild bundle → app.js (classic IIFE)
      • render index.html (inline fonts/CSS) and README.md
      • manifest.json (counts, input hashes, file hashes)
      • hardware/index.html catalog
```

### Stage notes

- **Config** (`pipeline/config.py`): `load_board_spec()` reads shared defaults,
  merges `production/3d-viewer.json` if present, validates strictly, resolves
  board metadata and input paths. `discover_boards()` lists ready boards and
  skips incomplete folders. Unknown keys, bad values, unknown override/material
  references and unmet expectations are build errors.
- **Gerbers** (`pipeline/gerbers.py`, `pipeline/textures.py`): opens the
  Gerber/Excellon zip with `gerbonara`, extracts the board outline/holes/NPTH
  drills and renders top/bottom copper, mask, silk and paste layers with
  `cairosvg`/Pillow. Generates albedo, ORM and normal maps and packs them as
  JPEG/PNG data URLs. The cache key hashes the Gerber zip plus resolution,
  margin, normal strength, palette and thickness.
- **KiCad** (`pipeline/kicad.py`): parses `(footprint ...)` S-expressions for
  reference, value, footprint/library, LCSC/MFR/manufacturer/datasheet
  properties, side, position, rotation and `(model ...)` blocks (file, hide,
  offset, scale, rotate). Footprints with no 3D model are omitted.
- **Model choice and components** (`pipeline/board_data.py`): for each footprint
  with models, chooses the first visible model, or the first model marked
  hidden; if it resolves to a STEP file and `models.preferWrlSibling` is true
  (default), substitutes a same-stem `.wrl`/`.wrl.gz` when present. Per-ref
  `overrides` can select another model, set `hidden`, replace offset/scale/rotate
  and lens colour. Config `extras` merge additional components not in KiCad.
  Coordinates are recentered to the Gerber board center for the viewer.
- **WRL** (`pipeline/wrl.py`, `pipeline/models.py`): parses VRML97
  `IndexedFaceSet` geometry/materials, scales by `models.wrlScale` (2.54 by
  default for legacy KiCad WRL units), remaps axes `(x, y, z) → (x, z, -y)` and
  classifies material metalness/roughness from ordered `wrlMaterialRules`.
- **STEP** (`pipeline/step.py`, `tools/convert_step.mjs`): converts `.step`/
  `.stp` files once through `occt-import-js` into raw mesh JSON cached by the
  source file SHA-256. Every build then applies the matching `stepModels[stem]`
  recipe (or `models.stepFallback`): `single`, `mesh_index`,
  `xh_connector` or `mesh_name`, plus axis mapping (`raw` or `z_up_to_y_up`).
  Changing a recipe does not require re-converting the STEP file.
- **Packaging** (`pipeline/package.py`): writes classic browser data chunks
  that populate `window.LW_DATA`, bundles `src/viewer/main.js` with esbuild into
  an IIFE, renders the HTML/README templates, records SHA-256 file hashes in
  `manifest.json` and regenerates the catalog from all built manifests.

## Viewer runtime

`index.html` loads classic scripts in this order: `data/board.js` (creates
`window.LW_DATA` with `schemaVersion`, `meta`, `outline`, `components`),
`data/models.js` (adds `models`), `data/textures.js` (adds `textures`), then the
bundled `app.js`. The viewer never calls network APIs; texture images are data
URLs in `data/textures.js` and fonts/CSS are inline in `index.html`.

Module responsibilities in `src/viewer/`:

| Module | Responsibility |
| --- | --- |
| `main.js` | Boot sequence, loader, actions (`setView`, `select`, `focusComponent`, `toggle`), keyboard/pointer/resize events, render loop, `window.__VIEWER` export |
| `core.js` | `window.LW_DATA` access/validation, URL params and state, shared runtime `ctx`, label score/passive regex, helpers |
| `motion.js` | Camera poses (`viewPose`), safe-area calculation, view offset for panels, `flyTo` tween and `stepCamera` frame step |
| `scene.js` | WebGLRenderer, ACES tone mapping, shadows, PMREM room environment, lights, shadow plane, OrbitControls |
| `board.js` | Loads texture maps, triangulates outline with holes, builds top/bottom/wall meshes, x-ray material swap |
| `components.js` | Model geometry builder (creases + bounding boxes), material and highlight caches, component transforms, visibility toggles |
| `labels.js` | Projects anchor points and places prioritized, non-overlapping labels inside the safe area |
| `picking.js` | Raycasting for hover/selection against board and visible component meshes |
| `ui/dock.js` | View buttons, toggles, summary counts and toggle state sync |
| `ui/index-list.js` | Search/filter/row list, natural sorting, narrow-screen drawer, row highlight sync |
| `ui/inspector.js` | Selected-component panel and hover tooltip |
| `ui/overlay.js` | Loader progress, toast, PNG screenshot/download, `?capture=1` canvas image |

State/context live in `core.js` and are shared through `ctx` (single viewer per
page). UI modules receive the action functions through `ctx.actions`.

Preserved public/runtime surface used by tests and deep links:

- `window.__VIEWER = { THREE, camera, controls, renderer, scene, comps, state,
  setView, select, focusComponent, refreshViewOffset, safeArea, toggle }`
- URL params: `view=iso|top|bottom|usb|rear`, `ref`, `focus=0`,
  `labels=0|1`, `parts=0|1`, `hidden=1`, `xray=1`, `ui=0`, `capture=1`
- DOM selectors used by the interaction suite: `#comp-list .row[data-idx]`,
  `.lbl`, `#tooltip`, `#inspector .insp-ref`, `#tgl-*` (`data-on`), `#btn-shot`,
  `#loader`, `#labels-layer`, `#comp-list`, `#search`, `#tabs`, `#views`.

## Payload schema (`window.LW_DATA`, `schemaVersion: 1`)

- `schemaVersion` — currently `1`; viewer rejects other values with a clear loader error.
- `meta` — `name`, `title`, `slug`, `brand`, `revision`, `eyebrow`, `silkscreen`,
  `substrate`, `source_label`, `outline_label`, `thickness_label`,
  `label_priority`, `passive_pattern`, `center_kicad`, `texture_size_mm`,
  `half`, `thickness`, `board_bbox`, `source_zip`.
- `outline` — `outer` and `holes` point rings in board-centered mm, plus `npth`
  drill metadata (`x`, `z`, `d`).
- `components` — one record per modelled part: `ref`, `value`, `footprint`,
  `lib`, `lcsc`, `mfr`, `manufacturer`, `datasheet`, `side` (`top`/`bottom`),
  `hidden`, `x`, `z`, `rot`, `model` key (`wrl:<stem>` or `step:<stem>`),
  `offset`, `scale`, `rotate`, optional `lens` and `materialTune`.
- `models` — keyed by model id: `{ type: "wrl", materials, shapes }` or
  `{ type: "step", materials, meshes }` with flat position arrays and index
  arrays.
- `textures` — `{ top: { albedo, orm, normal }, bottom: { ... } }`, each a data URL.

The `data/` chunks are internal to the offline build; changing their split or
schema requires bumping `schemaVersion` and updating the viewer validator and
manifest/tests together.

## Caches and artifacts

- `<repo>/.cache/3d-viewer/` (override with `LW_CACHE_DIR`):
  - `textures/<key>/` — rendered PNG maps, packed `textures.json`, `board_geo.json`
  - `step/<sha256>.json` — raw OCCT STEP meshes
  - `build/<board>/` — debug data chunks + `stats.json` from `make data`
  - `bundle/app.js` — last esbuild output
- `tools/3d-viewer/test-shots/` — screenshots from `make test-e2e`
- Generated tracked artifacts: `hardware/<Version>/production/3d-prototype/`
  and `hardware/index.html`.
- Ignored/untracked: `.cache/`, `node_modules/`, virtualenvs, `__pycache__/`,
  `test-shots/`.

`make clean` removes only local caches and test shots; built outputs remain.

## Design decisions

- [ADR-0001: Shared tooling with per-version config and outputs](adr/0001-shared-viewer-tooling.md)
- [ADR-0002: Offline classic-script bundle and split data chunks](adr/0002-offline-classic-bundle.md)
- [ADR-0003: KiCad-first inputs with a validated config layer](adr/0003-kicad-sources-config-layer.md)
- [ADR-0004: Isolate and defer motion fixes](adr/0004-isolate-motion-work.md)
