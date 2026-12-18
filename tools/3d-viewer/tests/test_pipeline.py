"""Unit and integration checks for the 3D viewer pipeline and built outputs.

Run with `make test` from tools/3d-viewer (or `python -m unittest discover -s tests`).
Integration checks that inspect built files are skipped until a viewer has been built.
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = TOOL_ROOT.parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from pipeline import package as package_mod
from pipeline.board_data import _pick_model, _resolve_lens, compute_stats, validate_expectations
from pipeline.common import (
    HARDWARE_ROOT,
    PipelineError,
    deep_merge,
    sha256_file,
)
from pipeline.config import discover_boards, load_board_spec


def _make_board(root: Path, name: str, version_config=None) -> Path:
    board = root / name
    (board / "production").mkdir(parents=True)
    (board / "packages3D").mkdir()
    (board / f"{name}.kicad_pcb").write_text("(kicad_pcb (version 20221018))\n", encoding="utf-8")
    (board / "production" / f"{name}.zip").write_bytes(b"PK\x05\x06" + b"\x00" * 18)
    if version_config is not None:
        (board / "production" / "3d-viewer.json").write_text(
            json.dumps(version_config), encoding="utf-8"
        )
    return board


class HelperTests(unittest.TestCase):
    def test_deep_merge_merges_dicts_and_replaces_lists(self):
        base = {"a": {"b": 1, "c": 2}, "list": [1, 2], "x": "base"}
        merged = deep_merge(base, {"a": {"c": 3, "d": 4}, "list": [9]})
        self.assertEqual(merged, {"a": {"b": 1, "c": 3, "d": 4}, "list": [9], "x": "base"})
        self.assertEqual(base["a"]["c"], 2, "deep_merge must not mutate its inputs")


class RealBoardConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = load_board_spec(HARDWARE_ROOT / "LieWingV2.6.C")

    def test_shared_defaults_and_version_config_cascade(self):
        cfg = self.spec.config
        self.assertEqual(cfg["schemaVersion"], 1)
        self.assertEqual(cfg["textures"]["resolution"], 4096)
        self.assertTrue(cfg["models"]["preferWrlSibling"])
        self.assertEqual(self.spec.board["title"], "LiteWing V2.6.C")
        self.assertEqual(self.spec.board["slug"], "litewing-v2.6.c")
        self.assertEqual(cfg["overrides"]["U8"]["model"], "ESP32-S3-WROOM-1.wrl")
        self.assertEqual(cfg["materials"]["LED4"]["lensColor"], "#30d158")
        self.assertEqual(self.spec.gerber_zip.name, "LieWingV2.6.C.zip")
        self.assertEqual(self.spec.out_dir, self.spec.directory / "production" / "3d-prototype")

    def test_expectations_match_pcb_component_count(self):
        self.assertEqual(self.spec.config["expect"]["components"], 80)
        self.assertEqual(self.spec.config["expect"]["hidden"], 5)

    def test_discovery_skips_incomplete_boards(self):
        names = [s.identifier for s in discover_boards()]
        self.assertIn("LieWingV2.6.C", names)
        self.assertNotIn("LiteWingV2.5C", names)


class ConfigValidationTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def test_minimal_board_without_version_config_loads(self):
        board = _make_board(self.root, "TestBoard")
        spec = load_board_spec(board)
        self.assertEqual(spec.board["name"], "TestBoard")
        self.assertEqual(spec.board["revision"], "")
        self.assertEqual(spec.config["inputs"], {})
        self.assertEqual(spec.out_dir, board / "production" / "3d-prototype")

    def test_unknown_top_level_key_is_rejected(self):
        board = _make_board(self.root, "TestBoard", {"schemaVersion": 1, "oops": True})
        with self.assertRaisesRegex(PipelineError, r"unknown key\(s\): oops"):
            load_board_spec(board)

    def test_unknown_expect_key_is_rejected(self):
        cfg = {"schemaVersion": 1, "expect": {"componets": 80}}
        board = _make_board(self.root, "TestBoard", cfg)
        with self.assertRaisesRegex(PipelineError, r"expect.*unknown key: componets"):
            load_board_spec(board)

    def test_bad_override_vector_is_rejected(self):
        cfg = {"schemaVersion": 1, "overrides": {"U1": {"offset": [1, 2]}}}
        board = _make_board(self.root, "TestBoard", cfg)
        with self.assertRaisesRegex(PipelineError, r"overrides\.U1\.offset"):
            load_board_spec(board)

    def test_bad_lens_color_is_rejected(self):
        cfg = {"schemaVersion": 1, "materials": {"LED1": {"lensColor": "red"}}}
        board = _make_board(self.root, "TestBoard", cfg)
        with self.assertRaisesRegex(PipelineError, r"materials\.LED1\.lensColor"):
            load_board_spec(board)

    def test_extra_requires_ref_and_model(self):
        cfg = {"schemaVersion": 1, "extras": [{"ref": "X1"}]}
        board = _make_board(self.root, "TestBoard", cfg)
        with self.assertRaisesRegex(PipelineError, r"extras\[0\]\.model"):
            load_board_spec(board)

    def test_extra_rejects_wildcard_reference(self):
        cfg = {"schemaVersion": 1, "extras": [{"ref": "G***", "model": "part.step"}]}
        board = _make_board(self.root, "TestBoard", cfg)
        with self.assertRaisesRegex(PipelineError, r"extras\[0\]\.ref"):
            load_board_spec(board)

    def test_unknown_extension_key_is_rejected(self):
        cfg = {"schemaVersion": 1, "extras": [{"ref": "X1", "model": "part.step", "glow": 1}]}
        board = _make_board(self.root, "TestBoard", cfg)
        with self.assertRaisesRegex(PipelineError, r"extras\[0\].*unknown key\(s\): glow"):
            load_board_spec(board)


class ModelSelectionTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self._tmp.name)
        for name in ("Part.wrl", "Part.step", "Other.wrl"):
            (self.dir / name).write_text("model\n", encoding="utf-8")
        self.cfg = {
            "models": {"preferWrlSibling": True},
            "overrides": {},
            "materials": {},
            "lens": {
                "byValue": [
                    {"match": "red", "color": "#ff0000"},
                    {"match": "blue", "color": "#0000ff"},
                ]
            },
        }

    def tearDown(self):
        self._tmp.cleanup()

    def test_prefers_visible_model_and_hidden_flag(self):
        models = [
            {"file": "Part.wrl", "hide": True, "offset": [0, 0, 0], "scale": [1, 1, 1], "rotate": [0, 0, 0]},
            {"file": "Part.step", "hide": False, "offset": [0, 0, 0], "scale": [1, 1, 1], "rotate": [0, 0, 0]},
        ]
        chosen, hidden = _pick_model(models, {}, self.dir, self.cfg, "Component U1")
        self.assertFalse(hidden)
        self.assertEqual(chosen["file"], "Part.wrl", "visible STEP gets WRL sibling when available")

    def test_all_hidden_entries_stay_hidden(self):
        models = [
            {"file": "Part.step", "hide": True, "offset": [0, 0, 0], "scale": [1, 1, 1], "rotate": [0, 0, 0]},
        ]
        chosen, hidden = _pick_model(models, {}, self.dir, self.cfg, "Component J1")
        self.assertTrue(hidden)
        self.assertEqual(chosen["file"], "Part.wrl")

    def test_override_model_and_transform_win(self):
        models = [
            {"file": "Part.step", "hide": True, "offset": [0, 0, 0], "scale": [1, 1, 1], "rotate": [0, 0, 0]},
        ]
        override = {
            "model": "Other.wrl",
            "hidden": False,
            "offset": [1, 2, 3],
            "scale": [1.1, 1.1, 1.0],
            "rotate": [0, 90, 0],
        }
        chosen, hidden = _pick_model(models, override, self.dir, self.cfg, "Component U1")
        self.assertFalse(hidden)
        self.assertEqual(chosen["file"], "Other.wrl")
        self.assertEqual(chosen["offset"], [1, 2, 3])
        self.assertEqual(chosen["scale"], [1.1, 1.1, 1.0])
        self.assertEqual(chosen["rotate"], [0, 90, 0])

    def test_missing_override_model_has_context(self):
        with self.assertRaisesRegex(PipelineError, r"Component U1: model file not found"):
            _pick_model([], {"model": "Nope.step"}, self.dir, self.cfg, "Component U1")

    def test_lens_precedence(self):
        cfg = {
            "materials": {"LED1": {"lensColor": "#00ff00"}},
            "lens": {"byValue": [{"match": "red", "color": "#ff0000"}]},
        }
        self.assertEqual(_resolve_lens("LED1", "LED_Red", cfg, {}), "#00ff00")
        self.assertEqual(_resolve_lens("LED1", "LED_Red", cfg, {"lensColor": "#123456"}), "#123456")
        self.assertEqual(_resolve_lens("LED2", "LED_Red", cfg, {}), "#ff0000")
        self.assertIsNone(_resolve_lens("LED3", "Green", cfg, {}))


class StatsTests(unittest.TestCase):
    def test_compute_stats_and_expectations(self):
        payload = {
            "components": [
                {"ref": "R10", "hidden": False},
                {"ref": "R2", "hidden": False},
                {"ref": "C1", "hidden": True},
                {"ref": "U1", "hidden": False},
            ],
            "models": {
                "wrl:A": {"type": "wrl"},
                "step:B": {"type": "step"},
            },
        }
        stats = compute_stats(payload, r"^(R|C)\d+$")
        self.assertEqual(stats["total"], 4)
        self.assertEqual(stats["hidden"], 1)
        self.assertEqual(stats["visible"], 3)
        self.assertEqual(stats["passive"], 3)
        self.assertEqual(stats["active"], 1)
        self.assertEqual(stats["hiddenRefs"], ["C1"])
        self.assertEqual(stats["models"], {"unique": 2, "wrl": 1, "step": 1})

        spec = type("Spec", (), {"identifier": "Test", "config": {"expect": {"components": 4}}})()
        validate_expectations(spec, stats)

        bad = type("Spec", (), {"identifier": "Test", "config": {"expect": {"hidden": 2}}})()
        with self.assertRaisesRegex(PipelineError, r"Expectation check failed for Test[\s\S]*hidden: expected 2, got 1"):
            validate_expectations(bad, stats)

    def test_natural_sort_hidden_refs(self):
        payload = {"components": [{"ref": "R10", "hidden": True}, {"ref": "R2", "hidden": True}], "models": {}}
        self.assertEqual(compute_stats(payload, r"^R\d+$")["hiddenRefs"], ["R2", "R10"])


class PackagingTests(unittest.TestCase):
    def test_data_chunks_are_classic_scripts(self):
        payload = {
            "schemaVersion": 1,
            "meta": {"title": "T", "name": "N"},
            "outline": {"outer": [[0, 0]], "holes": [], "npth": []},
            "components": [{"ref": "U1"}],
            "models": {"wrl:A": {"type": "wrl"}},
            "textures": {"top": {"albedo": "data:x"}, "bottom": {"albedo": "data:y"}},
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            paths = package_mod.write_data_chunks(payload, out)
            self.assertEqual([p.name for p in paths], ["board.js", "models.js", "textures.js"])
            board_text = (out / "data" / "board.js").read_text(encoding="utf-8")
            models_text = (out / "data" / "models.js").read_text(encoding="utf-8")
            textures_text = (out / "data" / "textures.js").read_text(encoding="utf-8")
            self.assertIn("window.LW_DATA = ", board_text)
            self.assertIn(".models = ", models_text)
            self.assertIn(".textures = ", textures_text)
            self.assertNotIn("BOARD_DATA", board_text)
            for text in (board_text, models_text, textures_text):
                self.assertNotRegex(text, r"(?m)^\s*(import|export)\s")
                self.assertNotIn("https://", text)

            node = shutil.which("node")
            if node:
                script = (
                    "const fs=require('fs'),vm=require('vm');"
                    "const ctx={window:{}};vm.createContext(ctx);"
                    f"for(const f of {json.dumps([str(p) for p in paths])}) vm.runInContext(fs.readFileSync(f,'utf8'),ctx);"
                    "const d=ctx.window.LW_DATA;"
                    "console.log(JSON.stringify({v:d.schemaVersion,refs:d.components.map(c=>c.ref),"
                    "models:Object.keys(d.models),tex:Object.keys(d.textures)}));"
                )
                proc = subprocess.run([node, "-e", script], capture_output=True, text=True, check=True)
                loaded = json.loads(proc.stdout)
                self.assertEqual(loaded, {
                    "v": 1,
                    "refs": ["U1"],
                    "models": ["wrl:A"],
                    "tex": ["top", "bottom"],
                })

    def test_html_template_substitutes_and_detects_leftovers(self):
        spec = type("Spec", (), {})()
        spec.config = {"board": {"name": "N"}}
        meta = {
            "title": "LiteWing <T>",
            "revision": "V9",
            "eyebrow": "Eyebrow & Co",
            "outline_label": "100 × 100 mm",
            "thickness_label": "1.6 mm",
            "substrate": "FR-4",
            "source_label": "Gerber",
        }
        stats = {"total": 3, "hidden": 1}
        doc = package_mod.render_html(spec, meta, stats)
        self.assertIn("<title>LiteWing &lt;T&gt; — 3D Board Prototype</title>", doc)
        # Title does not end with revision here, so the H1 stays plain.
        self.assertIn("<h1>LiteWing &lt;T&gt;</h1>", doc)
        self.assertNotIn("{{", doc)
        self.assertNotRegex(doc, r"https?://")
        self.assertIn('<script src="data/board.js"></script>', doc)
        self.assertIn('<script src="app.js"></script>', doc)
        self.assertNotIn('type="module"', doc)

        derived = package_mod.render_html(spec, {**meta, "title": "LiteWing V9"}, stats)
        self.assertIn("<h1>LiteWing <span>V9</span></h1>", derived)

    def test_catalog_lists_escaped_boards_newest_first(self):
        def write_manifest(root: Path, folder: str, title: str, chips: int):
            out = root / folder / "production" / "3d-prototype"
            out.mkdir(parents=True)
            manifest = {
                "board": {
                    "id": folder,
                    "title": title,
                    "revision": "R1",
                    "outlineLabel": "10 × 10 mm",
                    "thicknessLabel": "1.6 mm",
                    "substrate": "FR-4",
                    "sourceLabel": "Gerber",
                },
                "stats": {"components": chips, "visible": chips - 1, "hidden": 1, "uniqueModels": 2},
            }
            (out / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
            (out / "index.html").write_text("<html></html>", encoding="utf-8")

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_manifest(root, "BoardV2.5", "Board <2.5>", 10)
            write_manifest(root, "BoardV2.6.C", "Board & 2.6", 12)
            doc, count = package_mod.render_catalog(root)
            self.assertEqual(count, 2)
            self.assertIn("Board &amp; 2.6", doc)
            self.assertIn("Board &lt;2.5&gt;", doc)
            self.assertLess(doc.index("BoardV2.6.C"), doc.index("BoardV2.5"))
            self.assertIn('href="BoardV2.6.C/production/3d-prototype/index.html"', doc)
            self.assertIn('<div class="fact"><b>12</b><span>Parts</span></div>', doc)
            self.assertNotIn("http://", doc)

            path, count = package_mod.write_catalog(root)
            self.assertEqual(path, root / "index.html")
            self.assertEqual(count, 2)
            self.assertTrue(path.read_text(encoding="utf-8").startswith("<!doctype html>\n<!-- Generated"))

        with tempfile.TemporaryDirectory() as tmp:
            doc, count = package_mod.render_catalog(Path(tmp))
            self.assertEqual(count, 0)
            self.assertIn("No 3D viewers have been built yet", doc)

    def test_readme_model_sourcing_lists_step_overrides_and_lens(self):
        spec = load_board_spec(HARDWARE_ROOT / "LieWingV2.6.C")
        components = [
            {"ref": "T1", "model": "step:SI2302DS-T1"},
            {"ref": "J2", "model": "step:XH2.5_90"},
            {"ref": "U8", "model": "wrl:ESP32-S3-WROOM-1"},
        ]
        stats = {"modelFiles": {"step:SI2302DS-T1": "SI2302DS-T1.stp", "step:XH2.5_90": "XH2.5_90.step"}}
        text = package_mod._model_sourcing_markdown(spec, stats, components)
        self.assertIn("`U8` uses `ESP32-S3-WROOM-1.wrl`", text)
        self.assertIn("`SI2302DS-T1.stp` (T1)", text)
        self.assertIn("`XH2.5_90.step` (J2)", text)
        self.assertIn("`LED4` #30d158", text)


class BuiltOutputTests(unittest.TestCase):
    """Checks against the checked-in built viewers; skipped if none are built yet."""

    @classmethod
    def setUpClass(cls):
        cls.manifests = sorted(HARDWARE_ROOT.glob("*/production/3d-prototype/manifest.json"))
        if not cls.manifests:
            raise unittest.SkipTest("No built viewer manifests found; run `make build` first")

    def test_offline_source_rules(self):
        for path in (TOOL_ROOT / "src" / "viewer").rglob("*.js"):
            text = path.read_text(encoding="utf-8")
            with self.subTest(file=path.name):
                for pattern in (r"\bfetch\s*\(", r"XMLHttpRequest", r"WebSocket", r"EventSource", r"https?://"):
                    self.assertNotRegex(text, pattern)
        for name in ("index.template.html", "catalog.template.html"):
            text = (TOOL_ROOT / "src" / name).read_text(encoding="utf-8")
            self.assertNotRegex(text, r"https?://")
            self.assertNotIn('type="module"', text)

    def test_every_built_viewer_matches_manifest_hashes_and_offline_layout(self):
        for manifest_path in self.manifests:
            with self.subTest(manifest=str(manifest_path)):
                out = manifest_path.parent
                manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
                self.assertEqual(manifest["schemaVersion"], 1)
                self.assertEqual(manifest["generatedBy"], "tools/3d-viewer")
                self.assertFalse((out / "board-data.js").exists(), "legacy bundle should be gone")
                self.assertTrue((out / "README.md").is_file())
                for name, meta in manifest["files"].items():
                    path = out / name
                    self.assertTrue(path.is_file(), f"missing {name}")
                    self.assertEqual(path.stat().st_size, meta["bytes"], name)
                    self.assertEqual(sha256_file(path), meta["sha256"], name)

                html = (out / "index.html").read_text(encoding="utf-8")
                self.assertEqual(re.findall(r"https?://", html), [])
                self.assertNotIn('type="module"', html)
                scripts = re.findall(r"<script([^>]*)>(.*?)</script>", html, re.S)
                self.assertEqual(len(scripts), 4)
                srcs = []
                for attrs, body in scripts:
                    self.assertNotIn("module", attrs)
                    self.assertEqual(body.strip(), "")
                    src = re.search(r'src="([^"]+)"', attrs)
                    self.assertIsNotNone(src, attrs)
                    srcs.append(src.group(1))
                    self.assertFalse(src.group(1).startswith(("http:", "https:", "/", "//")))
                    self.assertTrue((out / src.group(1)).is_file(), src.group(1))
                self.assertEqual(srcs, ["data/board.js", "data/models.js", "data/textures.js", "app.js"])

                for name in ("data/board.js", "data/models.js", "data/textures.js"):
                    text = (out / name).read_text(encoding="utf-8")
                    self.assertTrue(text.startswith("// Generated by tools/3d-viewer."), name)
                    self.assertNotRegex(text, r"(?m)^\s*(import|export)\s", name)
                self.assertNotIn("BOARD_DATA", (out / "data" / "board.js").read_text(encoding="utf-8"))
                self.assertIn("window.LW_DATA", (out / "data" / "board.js").read_text(encoding="utf-8"))
                self.assertIn(".models =", (out / "data" / "models.js").read_text(encoding="utf-8"))
                self.assertIn(".textures =", (out / "data" / "textures.js").read_text(encoding="utf-8"))

                app = (out / "app.js").read_text(encoding="utf-8")
                self.assertTrue(app.startswith("(()=>") or app.startswith("(function"))
                self.assertNotRegex(app[:4000], r"(?m)^\s*(import|export)\s")
                self.assertNotIn("BOARD_DATA", app)

                node = shutil.which("node")
                if node:
                    script = (
                        "const fs=require('fs'),path=require('path'),vm=require('vm');"
                        "const dir=process.argv[1];const ctx={window:{}};vm.createContext(ctx);"
                        "for(const f of ['data/board.js','data/models.js','data/textures.js'])"
                        " vm.runInContext(fs.readFileSync(path.join(dir,f),'utf8'),ctx);"
                        "const d=ctx.window.LW_DATA;"
                        "console.log(JSON.stringify({schemaVersion:d.schemaVersion,"
                        "meta:!!d.meta,outline:!!d.outline,"
                        "components:d.components.length,models:Object.keys(d.models).length,"
                        "textures:Object.keys(d.textures),"
                        "visible:d.components.filter(c=>!c.hidden).length,"
                        "hidden:d.components.filter(c=>c.hidden).length}));"
                    )
                    proc = subprocess.run(
                        [node, "-e", script, str(out)], capture_output=True, text=True, check=True
                    )
                    loaded = json.loads(proc.stdout)
                    stats = manifest["stats"]
                    self.assertEqual(loaded["schemaVersion"], 1)
                    self.assertTrue(loaded["meta"] and loaded["outline"])
                    self.assertEqual(loaded["components"], stats["components"])
                    self.assertEqual(loaded["visible"], stats["visible"])
                    self.assertEqual(loaded["hidden"], stats["hidden"])
                    self.assertEqual(loaded["models"], stats["uniqueModels"])
                    self.assertEqual(loaded["textures"], ["top", "bottom"])

                readme = (out / "README.md").read_text(encoding="utf-8")
                self.assertNotIn("{{", readme)
                self.assertIn("manifest.json", readme)
                self.assertIn(manifest["board"]["id"], readme)

    def test_catalog_lists_built_boards(self):
        catalog = HARDWARE_ROOT / "index.html"
        if self.manifests and not catalog.is_file():
            self.skipTest("Catalog not generated yet; run `make catalog`")
        if not catalog.is_file():
            self.skipTest("No catalog present")
        doc = catalog.read_text(encoding="utf-8")
        self.assertNotIn("{{", doc)
        self.assertNotRegex(doc, r"https?://")
        for manifest_path in self.manifests:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            folder = manifest_path.parents[2].name
            href = f"{folder}/production/3d-prototype/index.html"
            self.assertIn(f'href="{href}"', doc)
            self.assertIn(manifest["board"]["title"], doc)


if __name__ == "__main__":
    unittest.main()
