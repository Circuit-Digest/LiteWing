# ADR-0003: KiCad-first inputs with a validated config layer

- Status: Accepted (PR 1)
- Date: 2026-12-18

## Context

The KiCad project (`.kicad_pcb` footprint placement/rotation, properties, side,
model references) and the Gerber archive are the authoritative board sources.
The prototype carried hand-maintained lists for things such as LED lens colors,
model overrides, label priorities and expected part counts. Those lists drift
silently when the hardware changes.

## Decision

- KiCad remains the source of truth for placement, footprint metadata and
  default 3D model references; Gerber output remains the source for outline,
  copper/mask/silk textures and holes.
- Configuration is a strict, deep-merged cascade:
  `config/defaults.json` ← `hardware/<Version>/production/3d-viewer.json`.
  Objects merge recursively; arrays/scalars replace.
- The merged config is schema-validated before any heavy work. Unknown keys at
  any level, wrong types/ranges/colors/regexes, incomplete STEP recipes,
  references to unknown/unmodelled components, wildcard extras refs, missing
  input/model files and unmet expectations are hard build errors.
- Config may express only intentional exceptions and presentation choices:
  board metadata, input paths, `overrides` (model/hidden/transform/lens),
  `extras` (components not in KiCad), `materials` (per-ref lens/material
  tuning), `models`/`stepModels` (WRL/STEP conversion behavior),
  `lens.byValue`, `labels`, `notes`, `expect`, `textures`.
- `expect` counters (`components`, `visible`, `hidden`, `active`, `passive`,
  `uniqueModels`, `wrlModels`, `stepModels`) are checked before packaging so
  hardware changes require a deliberate update.
- STEP raw conversion (OCCT) is cached by source SHA-256 and separated from
  recipe processing (`single`, `mesh_index`, `mesh_name`, `xh_connector`), so
  material/geometry-recipe changes do not require re-converting STEP files.
- Gerber texture rendering is cached by a key hashing the zip plus rendering
  settings (resolution, margin, normal strength, colors, thickness).

## Consequences

- Moving a part or adding/removing parts happens in KiCad; only exceptions go in
  the version JSON, reducing duplicated data.
- Typos and stale overrides fail the build with contextual messages instead of
  producing a quietly wrong viewer.
- Adding a new STEP geometry processor requires a code change
  (`pipeline/step.py`), schema validation, docs and tests; simple models use
  the `single`/`mesh_index`/`mesh_name` recipes without code changes.
- Deliberate count changes require editing `expect`, providing a reviewable
  contract for published viewer contents.
- The model-block `rotate` vector is parsed and preserved but not applied to
  meshes yet (legacy behavior preserved in PR 1); recipes provide axis control
  until that is addressed separately.
