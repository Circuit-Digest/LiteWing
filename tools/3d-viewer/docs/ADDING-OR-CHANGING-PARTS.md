# Adding or Changing Parts

Use this guide when a board changes or a new hardware version needs a viewer.

## Where should the change go?

| You want to... | Edit | Notes |
| --- | --- | --- |
| Move/rotate a part, change its side or value, add/remove it | KiCad `.kicad_pcb` and regenerate the Gerber zip | KiCad is the source of truth; rebuild the viewer afterward |
| Choose a different model for a part | `production/3d-viewer.json` → `overrides.<ref>.model` | Model filename must exist in `packages3D/` |
| Change a part's model offset / scale | `overrides.<ref>.offset` / `.scale` | Or edit the KiCad `(model ...)` block; config wins |
| Hide/show a modelled part | KiCad `(hide yes)` or `overrides.<ref>.hidden` | Hidden parts stay in the index and board footprint pads remain visible |
| Color an LED lens | `materials.<ref>.lensColor` or `lens.byValue` rule | Precedence: override → `materials` → `lens.byValue` value substring |
| Tune a model material | `materials.<ref>.properties.<MaterialName>` | Material name must exist in that model's materials; partial `color`/`metalness`/`roughness` |
| Show a part that is not in KiCad | `extras` array | Uses board-centered `x`/`z` and a model file in `packages3D/` |
| Add a new STEP model | Drop file in `packages3D/`, add `stepModels.<file-stem>` recipe | The fallback recipe handles simple single-body models |
| Add a new WRL model | Drop file in `packages3D/`, optionally add WRL material rules | Scale defaults to 2.54 (legacy units) |
| Adjust label priority / active-passive split | `labels.priority` / `labels.passivePattern` | Pattern drives index tabs, stats and `expect.passive` |
| Change board metadata / notes / texture look | `board`, `notes`, `textures` | Board metadata feeds HTML, README, manifest and catalog |
| Add a new hardware version | New `hardware/<Version>/` inputs + optional config | See “Onboarding a new version” below |

Generated files (`production/3d-prototype/**`, `hardware/index.html`) are never
hand-edited; change sources/config and rebuild.

## Rebuild after a change

```bash
cd tools/3d-viewer
make build BOARD=LieWingV2.6.C
make test
make test-e2e BOARD=LieWingV2.6.C
```

Useful during iteration:

- `make data BOARD=<board>` — assemble/validate data only, print component and
  model counts; fast feedback before packaging.
- `make textures BOARD=<board>` — force re-render Gerber textures.
- `make bundle` — rebuild `app.js` after viewer JS changes.
- If counts changed, update `expect` in `production/3d-viewer.json` to the new
  intended values. Updating expectations is a deliberate review step; it should
  not be done blindly to silence a count error.

## Examples

### Select a model and override its transform

```json
{
  "overrides": {
    "U8": { "model": "ESP32-S3-WROOM-1.wrl" },
    "J2": {
      "offset": [0, -0.26, 1.045],
      "scale": [1.1, 1.1, 1.0],
      "rotate": [0, 0, 0]
    }
  }
}
```

Offsets/scales use KiCad model-block coordinates (mm/model units); they are
passed through to the viewer's component transform. `rotate` is stored on the
component but, as in the original prototype, is not applied to meshes yet.

### Add a STEP recipe

For a model with one body (or any single-mesh STEP file), rely on or add:

```json
{
  "stepModels": {
    "MyConnector": {
      "processor": "single",
      "axis": "z_up_to_y_up",
      "material": "body",
      "materials": {
        "body": { "color": "#2b2d31", "metalness": 0.25, "roughness": 0.45 }
      }
    }
  }
}
```

The key is the filename without extension (`MyConnector.step` or
`MyConnector.stp`). For multi-material STEP models choose one of the processors
documented in [CONFIGURATION.md](CONFIGURATION.md#stepmodels):

- `single` — one material for all meshes.
- `mesh_index` — assign body/other materials by mesh index list.
- `mesh_name` — regex rules on imported mesh names.
- `xh_connector` — the JST-XH-style connector splitter (housing/pins/mark).

If the model comes out rotated/flipped, adjust `axis` between `z_up_to_y_up`
(default) and `raw`. If a STEP file has a sibling `.wrl` with the same stem and
you want the STEP instead, note that `models.preferWrlSibling: true` would swap
it for the WRL: either override to a differently named file or set
`preferWrlSibling` to `false` in that version's config.

STEP conversion is cached per source SHA-256 under `.cache/3d-viewer/step/`.
Recipe changes apply on the next build automatically. `make clean` (or deleting
that cache entry) forces reconversion.

### Add an extra component (not in KiCad)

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
      "hidden": false
    }
  ]
}
```

`x`/`z` are board-centered viewer coordinates (same space as KiCad-derived
components' `x`/`z` in `data/board.js`; origin is the Gerber board center,
+X right, +Z down toward the bottom of the board file). Put the model in
`packages3D/`. Extras participate in the index, stats, expectations, labels and
overrides like any other component. Duplicate references are rejected.

### Tune a model material or lens color

```json
{
  "materials": {
    "LED4": { "lensColor": "#30d158" },
    "U8": {
      "properties": {
        "METAL": { "metalness": 0.85, "roughness": 0.3 }
      }
    }
  }
}
```

Run `make data` if unsure which material names a model exposes; unknown names
fail validation with the list of available names.

## Adding a new board version

1. Put the version under `hardware/<Version>/` with:
   - `<name>.kicad_pcb`;
   - `production/<name>.zip` (Gerber/Excellon archive);
   - `packages3D/` with the WRL/STEP models referenced by the board (plus any
     models used by overrides/extras).
   If the conventional names do not fit, create
   `production/3d-viewer.json` with explicit `inputs` and the folder is
   discovered by its config; missing files still fail clearly. Without a config
   file, all three conventional inputs must exist or discovery skips the folder
   (this is why `hardware/LiteWingV2.5C` is currently skipped).
2. Optionally add `hardware/<Version>/production/3d-viewer.json`:
   - `board` metadata (title/revision/slug/etc.);
   - `overrides` for model choices or exceptions;
   - `materials` for LED colors/material tweaks;
   - `labels.priority` for important references;
   - `notes` for version-specific caveats shown in the README;
   - `expect` after the first build to lock counts.
3. Run `make data BOARD=<Version>` to see resolved models/counts and catch
   missing files or config errors.
4. Set `expect` values to the intentional counts, then run
   `make build BOARD=<Version>`.
5. Verify visually (double-click `production/3d-prototype/index.html`), run
   `make test` and `make test-e2e BOARD=<Version>`. If the new board does not
   contain the refs used by the interaction suite anchors (`J1`, `U7`, `J2`,
   and a hidden part), update `tests/e2e_interactions.py` with suitable refs and
   keep the checks data-driven from the manifest.
6. Commit the config, source changes if any, the generated viewer folder and
   `hardware/index.html`. Do not commit caches or local artifacts.

If the new version needs a STEP shape not covered by existing processors, add a
processor in `pipeline/step.py`, validate its recipe in `pipeline/config.py`,
document it in `docs/CONFIGURATION.md`, and add unit tests.

## Troubleshooting

| Symptom | Likely cause / fix |
| --- | --- |
| `No 3D models directory found` / `Gerber zip not found` | Inputs missing or wrong `inputs` path; incomplete boards are skipped by discovery |
| `Expectation check failed` | Components/models changed; inspect `make data` output and update `expect` deliberately |
| `model file not found in ...` | Filename doesn't exist in `packages3D/` or override uses a path/name mismatch |
| `unknown or unmodelled component reference` | Override/material ref is hidden? (No — all modelled refs count, even hidden.) Check reference spelling and that the footprint has a 3D model |
| STEP model looks rotated/flipped | Try `axis: "raw"` vs `z_up_to_y_up`, or check model-block rotation (not applied by viewer yet) |
| `material ... not present in model` | Match the material names listed in the error/`make data` output |
| WRL colors/tones look off | Adjust `wrlMaterialRules` regex metalness/roughness or material tuning |
| Changes not appearing | Rebuild the selected board; check texture cache key changes if textures were edited; `make clean` rebuilds caches from scratch |
