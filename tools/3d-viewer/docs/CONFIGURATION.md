# Configuration Reference

Each hardware version can have `hardware/<Version>/production/3d-viewer.json`.
It is optional: shared defaults in [`config/defaults.json`](../config/defaults.json)
are always loaded and deep-merged with the version file:

- objects merge recursively;
- arrays and scalar values in the version file replace the default;
- unknown keys, wrong types and invalid references are hard build errors.

`make build BOARD=<folder>` validates the merged config before reading Gerbers.
Configuration describes viewer/presentation decisions; KiCad remains the source
of truth for placement, footprint metadata and default 3D model references.

## Top-level keys

Allowed keys: `schemaVersion`, `board`, `inputs`, `models`, `stepModels`, `lens`,
`materials`, `overrides`, `extras`, `expect`, `labels`, `notes`, `textures`.

### `schemaVersion` (required in defaults, currently `1`)

Only `1` is accepted.

### `board`

Metadata for the HTML, README, catalog and manifest.

| Key | Default if omitted | Meaning |
| --- | --- | --- |
| `name` | hardware folder name | Internal board name used in generated README |
| `title` | `name` | HTML/catalog title, e.g. `LiteWing V2.6.C` |
| `brand` | `title` | Brand stored in manifest |
| `revision` | suffix matching `V<digits>...` in `name`, else `""` | H1 suffix wrapped in `<span>` when `title` ends with it |
| `slug` | `slugify(title)` | Screenshot filename prefix (`<slug>-<view>-<timestamp>.png`) |
| `eyebrow` | `3D Board Prototype` | Small header text and loader brand line |
| `silkscreen` | `name` | Stored in metadata (board artwork itself comes from Gerbers) |
| `thickness` | `1.6` | Board thickness in mm; used for geometry and texture cache key |
| `substrate` | `FR-4` | Header/material label |
| `sourceLabel` | `Gerber + WRL / STEP` | Header source label |

### `inputs`

Paths are relative to the hardware version folder.

| Key | Resolution when omitted |
| --- | --- |
| `pcb` | First `*.kicad_pcb` in the version folder |
| `gerberZip` | `production/<folder>.zip`, else first `*.zip` in `production/` |
| `modelsDir` | `packages3D/` |

Missing input files raise a `PipelineError` naming the expected path.

### `models`

Defaults for WRL handling.

| Key | Default | Meaning |
| --- | --- | --- |
| `preferWrlSibling` | `true` | If the chosen model is `.step`/`.stp` and a same-stem `.wrl`/`.wrl.gz` exists in `modelsDir`, use the WRL instead |
| `wrlScale` | `2.54` | Multiplier for WRL coordinates (KiCad legacy units → mm) |
| `defaultWrlMaterial` | `{ "metalness": 0.1, "roughness": 0.5 }` | Metalness/roughness fallback for WRL materials not matched by a rule; color comes from the WRL file |
| `wrlMaterialRules` | ordered list in defaults | `{ "match": "<regex on material name>", "metalness": 0..1, "roughness": 0..1 }`; first match wins |
| `stepFallback` | single-body recipe in defaults | Recipe used for STEP files whose stem has no `stepModels` entry |

### `stepModels`

Object keyed by STEP file stem (filename without `.step`/`.stp`; for example
`SI2302DS-T1`). Each value is a recipe:

| Field | Applies to | Description |
| --- | --- | --- |
| `processor` | all | `mesh_index`, `xh_connector`, `mesh_name`, or `single` |
| `axis` | `mesh_name`, `single` (and default `z_up_to_y_up` for all) | `raw` leaves converter coordinates unchanged; `z_up_to_y_up` maps `(x, y, z) → (x, z, -y)` |
| `materials` | all | Non-empty map of material name → `{ color, metalness, roughness }` |
| `bodyMaterial`, `otherMaterial`, `bodyMeshIndices` | `mesh_index` | Mesh indices listed in `bodyMeshIndices` use `bodyMaterial`; all others use `otherMaterial` |
| `housingMaterial`, `pinMaterial`, `markMaterial`, `params` | `xh_connector` | Splits the first mesh into housing/pins by triangle bounding rule; extra meshes become mark material. `params`: `pinBandX: [min,max]`, `legMaxY`, `bladeYRange: [min,max]`, `bladeZRange: [min,max]` |
| `defaultMaterial`, `materialRules` | `mesh_name` | Ordered `{ "match": "<regex on mesh name>", "material": "<material name>" }`; first match wins, otherwise `defaultMaterial` |
| `material` | `single` | Material applied to every mesh |

Material definitions: `color` is `#rrggbb` or `[r, g, b]` in 0..1,
`metalness` and `roughness` are 0..1. All three are required.
`xh_connector` requires every referenced material name to exist in `materials`.

STEP raw conversion (OCCT → mesh JSON) is independent of recipes and cached by
the source file's SHA-256, so recipe edits take effect on the next build without
re-converting.

### `lens`

LED lens color rules are resolved in this order:

1. `overrides.<ref>.lensColor`
2. `materials.<ref>.lensColor`
3. First `lens.byValue` rule whose `match` substring occurs in the component
   value, case-insensitively (`{ "match": "red", "color": "#ff3b30" }`)
4. none

A lens color tints plastic model materials (materials starting with `PLASTIC`,
excluding `PLASTIC-WHITE`) and gives them a small emissive glow. Colors must be
`#rrggbb`.

### `materials`

Per-component tweaks keyed by reference:

```json
{
  "LED4": { "lensColor": "#30d158" },
  "U8": {
    "properties": {
      "METAL": { "metalness": 0.85, "roughness": 0.3 }
    }
  }
}
```

- `lensColor` — `#rrggbb` (see precedence above).
- `properties` — partial material overrides (`color`, `metalness`, `roughness`;
  at least one) keyed by a material name that must exist in that component's
  resolved model. Unknown material names fail with the available list.

Every reference in `materials` must match a modelled component (from KiCad or
`extras`), otherwise the build fails.

### `overrides`

Per-reference exceptions keyed by reference:

| Key | Type | Meaning |
| --- | --- | --- |
| `model` | filename in `modelsDir` | Use this model instead of the KiCad-selected one; marks the part visible unless `hidden` is also set |
| `offset` | `[x, y, z]` | Overrides the KiCad model-block offset (KiCad model coordinates, mm) |
| `scale` | `[x, y, z]` | Overrides the model-block scale |
| `rotate` | `[x, y, z]` | Stored on the component record (see geometry note below) |
| `hidden` | boolean | Force hide/show independent of KiCad `(hide yes)` |
| `lensColor` | `#rrggbb` | Force LED lens color |

Unknown references fail. Missing override model files fail with the reference
and model directory in the message. Overrides also apply to refs defined in
`extras` (an extra's own values are the base, override values win).

Geometry note (preserved from the prototype in this PR): the viewer applies the
component footprint rotation and the model `offset`/`scale`; the KiCad
model-block `rotate` vector is parsed into each component and overridden by
config but is not yet applied to meshes. Use a correctly oriented STEP recipe
axis or a WRL as needed; see the viewer module list in
[ARCHITECTURE.md](ARCHITECTURE.md).

### `extras`

Components that exist in the viewer but not in KiCad. Board-centered viewer
coordinates match the `x`/`z` values on generated KiCad-derived components
(origin at the Gerber board center, +Z toward the bottom of the board file).

```json
{
  "extras": [
    {
      "ref": "TP9",
      "value": "Test pad",
      "footprint": "TestPoint",
      "side": "top",
      "x": 12.5,
      "z": -8.0,
      "rot": 0,
      "model": "TestPoint.step",
      "offset": [0, 0, 0],
      "scale": [1, 1, 1],
      "hidden": false
    }
  ]
}
```

- Required: non-empty `ref` (no `*` wildcards) and `model` filename in `modelsDir`.
- Optional metadata: `value`, `footprint`, `lib`, `lcsc`, `mfr`,
  `manufacturer`, `datasheet`, `side` (`top` default or `bottom`), `x`, `z`,
  `rot` (degrees, default 0), `offset`, `scale`, `rotate`, `hidden` (default false).
- Duplicate refs (already in KiCad or another extra) are errors.
- A `materials` entry can carry `lensColor`/material tuning for an extra too.

### `expect`

Optional integer counters checked before packaging; any mismatch fails the
build with a per-key list. Keys: `components`, `visible`, `hidden`, `active`,
`passive`, `uniqueModels`, `wrlModels`, `stepModels`.

`passive` counts references matching `labels.passivePattern`; `active` is
`components - passive`. These are index filter buckets, not electrical
classification.

### `labels`

- `priority` — object mapping reference → number. Higher scores are placed first
  by the label layout; unplotted parts get low automatic priority when the
  camera is close. The selected component always wins. Merged with defaults
  (defaults have an empty map).
- `passivePattern` — regex string (default `^(R|C)\d+$`) used for the
  Active/Passives index tabs and stats. Must compile.

### `notes`

Array of markdown strings appended as bullets under **Caveats** in the generated
viewer README. Use this for version-specific caveats (hidden parts, approximate
models, connector notes, etc.).

### `textures`

| Key | Default | Meaning |
| --- | --- | --- |
| `resolution` | `4096` | Texture width/height in px (integer ≥ 64); memory/quality trade-off |
| `marginMm` | `0.75` | Extra margin around the board outline in the texture frame |
| `normalStrength` | `5.5` | Strength when deriving the normal map |
| `colors` | see defaults | `base`, `copper`, `gold`, `rim`, `silkscreen`, `hole` — `#rrggbb` |

Changing any of these values (or `board.thickness`) changes the texture cache
key and triggers a re-render; `make textures` forces re-rendering regardless of
cache.

## Worked example: `LieWingV2.6.C`

[`hardware/LieWingV2.6.C/production/3d-viewer.json`](../../hardware/LieWingV2.6.C/production/3d-viewer.json)
sets:

- board metadata (`LiteWing V2.6.C`, slug `litewing-v2.6.c`, eyebrow);
- input paths (`LieWingV2.6.C.kicad_pcb`, `production/LieWingV2.6.C.zip`);
- `U8` override to `ESP32-S3-WROOM-1.wrl` (the footprint references a STEP file
  and a hidden WRL; the explicit override selects the WRL);
- LED lens colors (`LED1/2/5` red, `LED3/6` blue, `LED4` green);
- expected counts: 80 components, 75 visible, 5 hidden, 32 active, 48 passive,
  20 unique models (15 WRL, 5 STEP);
- label priority scores;
- caveat notes for hidden headers and the J2 connector.

Expected fail-fast behavior: if a footprint or model selection changes the
counts without updating `expect`, `make build` stops with an expectation error
instead of silently changing the published viewer.

## Validation summary

The loader rejects (with `Invalid config (<where>): ...`):

- unknown keys at any level and non-object where an object is required;
- bad types/ranges for numbers, booleans, arrays, regexes and `#rrggbb` colors;
- incomplete material/STEP recipe definitions or material references that do
  not exist;
- overrides/materials targeting unknown/unmodelled references;
- extras with wildcard refs, duplicate refs or missing model files;
- `expect` mismatches and missing input files.
