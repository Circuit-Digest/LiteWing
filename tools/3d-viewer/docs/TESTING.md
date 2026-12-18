# Testing

Three layers: data/pipeline unit tests, built-output validation, and headless
browser interaction tests. Run commands from `tools/3d-viewer`.

## 1. Unit + built-output tests

```bash
make test PYTHON=python3
```

Equivalent to `python tools/build.py test` →
`python -m unittest discover -s tests -v`.

[`tests/test_pipeline.py`](../tests/test_pipeline.py) covers:

- **Helpers/config cascade** — deep merge semantics, real `LieWingV2.6.C` config
  values, discovery skipping incomplete boards (`LiteWingV2.5C`).
- **Config validation** — minimal board works; unknown top-level/expect/extra
  keys, bad override vectors, bad lens colors, missing extra fields and wildcard
  refs fail with contextual errors.
- **Model selection** — hidden/visible choice, WRL sibling preference, override
  model/transform/hidden behavior, missing model errors, lens precedence.
- **Stats/expectations** — active/passive counts, natural sorting of hidden refs,
  mismatch failure messages.
- **Packaging** — classic data chunks (`window.LW_DATA`), no module syntax,
  HTML template escaping/placeholder rejection, README sourcing text, catalog
  escaping/order/empty state.
- **Built-output validation** (skipped until a viewer is built, then runs for
  every `hardware/*/production/3d-prototype/manifest.json`):
  - manifest schema, runtime file sizes/SHA-256 hashes, legacy `board-data.js`
    absent;
  - `index.html` has only local classic script tags in order
    `data/board.js → data/models.js → data/textures.js → app.js`, no external
    URLs or `type="module"`;
  - data chunks populate valid `schemaVersion: 1` `window.LW_DATA` (via Node
    when available) with counts matching the manifest;
  - README has all placeholders resolved; catalog links every built board;
  - offline source audit: `src/viewer/**/*.js` contains no `fetch(`,
    `XMLHttpRequest`, `WebSocket`, `EventSource` or `http(s)://`, and templates
    contain no external URLs or module scripts.

Requires Python + Node. No browser needed.

## 2. Browser interaction suite

```bash
make build BOARD=LieWingV2.6.C PYTHON=python3
make test-e2e BOARD=LieWingV2.6.C PYTHON=python3
```

[`tests/e2e_interactions.py`](../tests/e2e_interactions.py) is a standalone
W3C WebDriver client (standard library only) that opens the built
`index.html` over `file://` in headless Firefox at 1440×900 inner viewport.
Counts, slug and the auto-revealed hidden ref are read from the built
`manifest.json`, so the assertions track the built artifact.

Environment requirements:

- Firefox (`firefox` on PATH or `/snap/firefox/current/usr/lib/firefox/firefox`;
  override with `LW_FIREFOX_BINARY`).
- `geckodriver` (`geckodriver` on PATH or `/snap/bin/geckodriver`; override with
  `LW_GECKODRIVER`).
- How endpoints are chosen:
  - By default the suite reuses `http://127.0.0.1:4444` only if it reports
    ready; otherwise it starts a private `geckodriver` on a free localhost port
    and terminates it afterward. A stale session on 4444 cannot block tests.
  - `--webdriver http://host:port` (or `LW_WEBDRIVER_URL`) requires an existing
    ready server and fails fast otherwise.
- The suite creates and deletes its own WebDriver session and writes
  `test-shots/e2e_focus_j1.png` (ignored).

Checks (37 for `LieWingV2.6.C`; all against the built file):

1. Boots from `file://`, loader removed, inner viewport 1440×900.
2. No external resource entries (`http(s)/ws(s)`) reported at load.
3. Component counts, visibility/hidden totals, index row count and count label.
4. Labels enabled and visible.
5. Active/Passives/Hidden/All tabs filter to expected counts.
6. Search (`jst`) finds `J2`.
7. Clicking a row selects the part, opens the inspector with its ref, highlights
   one row, and starts the focus tween.
8. Focus tween completes and re-enables controls.
9. `Esc` deselects and hides the inspector.
10. Keyboard view presets `2` top, `3` bottom, `4` USB, `5` rear, `1` iso.
11. `L` labels off/on, `P` parts hide/show, `X` x-ray on/off, `H` hidden
    models reveal/hide (with `data-on` toggle state).
12. Canvas PNG export produces a data URL (no tainted canvas).
13. Real 3D click picks `U7`; inspector close button clears selection.
14. Drag orbits the camera; wheel zooms.
15. Double-click on empty background resets to iso; double-click `J2` focuses it.
16. Screenshot button builds a PNG download named `<slug>-...` (click stubbed).
17. Selecting a hidden part (last `hiddenRefs` entry from the manifest) turns on
    Hidden and makes the part visible.

Notes:

- The suite currently uses `J1`, `U7`, `J2` and the first hidden model (`J11`
  for V2.6.C) as interaction anchors. If a future version lacks one, update the
  anchors in `e2e_interactions.py`; counts/slug/hidden target stay manifest-driven.
- There are no network requests to mock; the viewer must work entirely from
  local files.

## 3. Manual verification

Before publishing a new or changed viewer:

```bash
make data BOARD=<board>       # counts, model resolution, expectation check
make build BOARD=<board>      # full output + catalog
make test                     # unit + built-output validation
make test-e2e BOARD=<board>   # browser interactions
```

Then open the built `production/3d-prototype/index.html` directly from a file
manager (or `file://` URL) with the network disconnected. Confirm:

- the board renders with textures on both sides; top/bottom views are not
  flipped incorrectly; components sit on their pads and connectors/markings look
  right (especially parts with overrides or STEP recipes);
- index filters/search, hover tooltip, click/double-click selection, inspector
  fields and focus work;
- toggles and keyboard shortcuts work; `ui=0` shows a clean capture view;
- the catalog `hardware/index.html` opens the viewer and shows correct counts;
- browser console has no errors.

For a visual snapshot without a desktop browser, run `make test-e2e` and inspect
`tools/3d-viewer/test-shots/e2e_focus_j1.png`, or add a one-off WebDriver script
against the same file URL.

## Caching in tests

- Built-output tests only read committed files; they do not need `.cache/`.
- `make test-e2e` needs an existing built output; it does not build for you.
- `make clean` removes `.cache/3d-viewer/` and `test-shots/`; the next
  `make build` re-renders textures and re-converts uncached STEP files.
