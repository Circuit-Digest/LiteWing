# LiteWing V2.6.C — Local 3D Board Prototype

An offline, interactive 3D prototype of the **LieWing V2.6.C** PCB, built from the
local Gerber archive (`production/LieWingV2.6.C.zip`), the KiCad board file (`LieWingV2.6.C.kicad_pcb`) and the
local 3D models in `packages3D/`.

[Browse all board versions](../../../index.html) · [Viewer engine docs](../../../../tools/3d-viewer/README.md)

## Open it

Double-click **`index.html`** (Chrome, Edge, Firefox or Safari with WebGL enabled).
No server, network connection or installation is needed — all scripts, textures,
fonts and model data are bundled locally in this folder.

Optional URL parameters for deep links or clean captures:

| Parameter | Effect |
| --- | --- |
| `view=iso\|top\|bottom\|usb\|rear` | Start in a preset camera view |
| `ref=U8` | Pre-select a component (add `focus=0` to skip the camera fly-to) |
| `labels=0\|1` | Turn 3D reference labels off/on |
| `parts=0\|1` | Hide/show 3D component models |
| `hidden=1` | Reveal the components that are hidden by default |
| `xray=1` | Start with the PCB rendered semi-transparent |
| `ui=0` | Hide interface chrome |
| `capture=1` | Copy the rendered canvas to an `<img id="capture-img">` (used for testing) |

## Controls

- **Orbit:** left-drag. **Pan:** right-drag (or Shift + left-drag). **Zoom:** mouse wheel / pinch.
  Touch: one-finger orbit, two-finger pan & zoom.
- **Focus a component:** click it in 3D, click a row in the index, or double-click it in 3D.
  The inspector shows reference, value, footprint, board X/Z, rotation, LCSC/manufacturer
  data and the 3D model source. Click empty space or press `Esc` to clear.
- **Component index:** tabs **All / Active / Passives / Hidden** and search across
  reference, value, footprint, LCSC part and manufacturer part number. On narrow windows
  (< 880 px) the index becomes a slide-in drawer opened with the **Index** button.
- **Hover:** shows a tooltip with reference and value.
- **Screenshot:** the camera button in the dock, the `S` key, or the **Screenshot** button
  saves a PNG of the current canvas view.

### Keyboard

| Key | Action |
| --- | --- |
| `1` / `R` | Isometric overview |
| `2` | Top |
| `3` | Bottom |
| `4` | USB end |
| `5` | Rear end |
| `L` | Toggle 3D labels |
| `P` | Toggle 3D components |
| `X` | X-ray PCB |
| `H` | Reveal hidden components |
| `S` | Save PNG screenshot |
| `/` | Focus search |
| `Esc` | Deselect / close drawer |

## What is inside

| File | Size | Purpose |
| --- | --- | --- |
| `index.html` | ~247.9 KB | Page, inline CSS and embedded fonts |
| `app.js` | ~784.0 KB | Bundled Three.js and viewer logic, classic script |
| `data/board.js` | ~67.2 KB | Board metadata, outline and component records |
| `data/models.js` | ~1.47 MB | Converted WRL/STEP geometry and materials |
| `data/textures.js` | ~5.99 MB | Embedded top/bottom PCB texture maps |
| `manifest.json` | ~2.9 KB | Build manifest, counts and input hashes |

### Board

- Outline: **100 × 100 mm**, 1.6 mm FR-4.
- Textures: 4096 px top and bottom sets — albedo, ORM (occlusion/roughness/metalness)
  and normal maps generated from the Gerber copper, solder-mask, silkscreen and drill layers.
- Thickness, holes and board edge geometry come from the Gerber/Excellon outlines.

### Components

- **80** components have 3D models: **75 visible by default**, **5 hidden**.
- Index breakdown: **32 active**, **48 passive** (hidden parts are counted inside those).
- **20 unique models**: 15 converted from local `.wrl` files and
  5 built from STEP files.
- Placement (origin, rotation, side) comes from the `.kicad_pcb` footprints; model offsets
  and scales are read from the KiCad `(model …)` blocks unless a per-version override changes
  them. Model axis conventions are baked into the converted meshes by the pipeline.

- Model sourcing rules:
  - WRL sibling preferred when the footprint references a STEP model.
  - Model overrides: `U8` uses `ESP32-S3-WROOM-1.wrl`.
  - STEP-sourced models: `3x4x2mm - 2 Pad.stp` (SW2, SW3); `MPU-6050.stp` (U7); `MST22D18G2_125.step` (SW1); `SI2302DS-T1.stp` (T1, T2, T3, T4); `XH2.5_90.step` (J2).
  - LED lens colours: `LED1` #ff3b30, `LED2` #ff3b30, `LED3` #2f7bff, `LED4` #30d158, `LED5` #ff3b30, `LED6` #2f7bff.

## Caveats

- **Hidden models:** components hidden in KiCad (`(hide yes)`) or by config are hidden by
  default. Their footprint pads remain visible on the board; reveal them with **Hidden** in
  the index or with `H`. Selecting a hidden part reveals it automatically.
- **Hidden parts:** `J3`, `J4`, `J5`, `J6` (1×06 through-hole headers) and `J11` (bottom SMD 1×09 header) are hidden by default in KiCad. Their footprint pads are visible on the board, and they can be revealed with **Hidden** in the index or with `H`. The available 3D model for `J11` is a vertical through-hole header that does not match its horizontal SMD footprint or pad row — treat J11's 3D body as approximate. Selecting any hidden part (or turning it on from the index) reveals it automatically.
- **J2 connector:** the `XH2.5_90.step` model sits on the two large round through-hole pads with its body over the silkscreen outline. The footprint also contains two slotted pads 4 mm away that are not occupied by the 3D model; they remain visible on the PCB.
- **Texture resolution:** the textures span the full board outline and reconstruct solder
  mask and silkscreen appearance from the fabrication layers; they are not photographic.
- **Bottom view:** the bottom texture is stored in top-view orientation and viewed from
  below, so it appears mirrored left-to-right, matching the physical board.
- **No electrical connectivity or design-rule checking** is represented; this is a
  visual prototype for review, documentation and presentation.
- Tested in headless Firefox via WebDriver. WebGL2 is required.

## Source data

- `production/LieWingV2.6.C.zip` — Gerber/Excellon fabrication data
- `LieWingV2.6.C.kicad_pcb` — footprints and 3D model references
- `production/bom.csv` — part numbers and values
- `packages3D/` — local WRL/STEP models
- `production/3d-viewer.json` — per-version viewer configuration

No cloud services or network requests are used at runtime.

---

Generated by `tools/3d-viewer`. Edit the engine sources or `production/3d-viewer.json`,
then rebuild with `make -C tools/3d-viewer build BOARD=LieWingV2.6.C` — do not hand-edit generated files.
