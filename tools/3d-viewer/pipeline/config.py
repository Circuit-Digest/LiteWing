"""Board configuration loading, cascading and validation."""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

from .common import (
    CONFIG_PATH,
    HARDWARE_ROOT,
    PipelineError,
    deep_merge,
    load_json,
    slugify,
)

HEX_COLOR_RE = re.compile(r"^#[0-9a-fA-F]{6}$")
TOP_KEYS = {
    "schemaVersion", "board", "inputs", "models", "stepModels", "lens",
    "materials", "overrides", "extras", "expect", "labels", "notes", "textures",
}
BOARD_KEYS = {
    "name", "title", "brand", "revision", "slug", "eyebrow", "silkscreen",
    "thickness", "substrate", "sourceLabel",
}
INPUT_KEYS = {"pcb", "gerberZip", "modelsDir"}
MODEL_KEYS = {
    "preferWrlSibling", "wrlScale", "defaultWrlMaterial", "wrlMaterialRules",
    "stepFallback",
}
STEP_PROCESSORS = {"mesh_index", "xh_connector", "mesh_name", "single"}
STEP_AXES = {"raw", "z_up_to_y_up"}
OVERRIDE_KEYS = {"model", "offset", "scale", "rotate", "hidden", "lensColor"}
EXTRA_KEYS = {
    "ref", "value", "footprint", "lib", "lcsc", "mfr", "manufacturer",
    "datasheet", "side", "x", "z", "rot", "model", "offset", "scale",
    "rotate", "hidden",
}
EXPECT_KEYS = {
    "components", "visible", "hidden", "active", "passive",
    "uniqueModels", "wrlModels", "stepModels",
}
TEXTURE_COLOR_KEYS = {"base", "copper", "gold", "rim", "silkscreen", "hole"}
MATERIAL_PROP_KEYS = {"color", "metalness", "roughness"}


@dataclass
class BoardSpec:
    identifier: str
    directory: Path
    config_path: Path
    defaults: dict
    version_config: dict
    config: dict
    pcb: Path
    gerber_zip: Path
    models_dir: Path
    out_dir: Path

    @property
    def board(self) -> dict:
        return self.config["board"]

    @property
    def production_dir(self) -> Path:
        return self.directory / "production"


def _err(where: str, msg: str):
    raise PipelineError(f"Invalid config ({where}): {msg}")


def _check_keys(obj, allowed: set[str], where: str):
    if not isinstance(obj, dict):
        _err(where, "expected an object")
    unknown = sorted(set(obj) - allowed)
    if unknown:
        _err(where, f"unknown key(s): {', '.join(unknown)}")


def _check_str(value, where: str, allow_none=False):
    if value is None and allow_none:
        return
    if not isinstance(value, str):
        _err(where, "expected a string")


def _check_num(value, where: str, lo=None, hi=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        _err(where, "expected a number")
    if lo is not None and value < lo:
        _err(where, f"must be >= {lo}")
    if hi is not None and value > hi:
        _err(where, f"must be <= {hi}")


def _check_vec3(value, where: str):
    if not isinstance(value, list) or len(value) != 3:
        _err(where, "expected an array of 3 numbers")
    for i, item in enumerate(value):
        _check_num(item, f"{where}[{i}]")


def _check_color(value, where: str):
    if isinstance(value, str):
        if not HEX_COLOR_RE.match(value):
            _err(where, f"expected #rrggbb color, got {value!r}")
    elif isinstance(value, list) and len(value) == 3:
        for i, item in enumerate(value):
            _check_num(item, f"{where}[{i}]", 0, 1)
    else:
        _err(where, "expected #rrggbb or [r,g,b] in 0..1")


def _validate_material_def(value, where: str, partial=False, allowed=None):
    keys = MATERIAL_PROP_KEYS if allowed is None else set(allowed)
    _check_keys(value, keys, where)
    if partial and not value:
        _err(where, "must set at least one material property")
    if "color" in value:
        _check_color(value["color"], f"{where}.color")
    for key in ("metalness", "roughness"):
        if key in value:
            _check_num(value[key], f"{where}.{key}", 0, 1)
    if not partial:
        for key in ("color", "metalness", "roughness"):
            if key not in value:
                _err(where, f"missing required key: {key}")


def _validate_step_recipe(recipe, where: str):
    allowed = {
        "processor", "axis", "materials", "bodyMaterial", "otherMaterial",
        "bodyMeshIndices", "housingMaterial", "pinMaterial", "markMaterial",
        "params", "materialRules", "defaultMaterial", "material",
    }
    _check_keys(recipe, allowed, where)
    processor = recipe.get("processor")
    if processor not in STEP_PROCESSORS:
        _err(f"{where}.processor", f"expected one of {sorted(STEP_PROCESSORS)}")
    axis = recipe.get("axis", "z_up_to_y_up")
    if axis not in STEP_AXES:
        _err(f"{where}.axis", f"expected one of {sorted(STEP_AXES)}")
    mats = recipe.get("materials")
    if not isinstance(mats, dict) or not mats:
        _err(f"{where}.materials", "expected a non-empty object of material definitions")
    for name, mat in mats.items():
        _validate_material_def(mat, f"{where}.materials.{name}")

    def ensure_material_name(key: str):
        value = recipe.get(key)
        if value not in mats:
            _err(f"{where}.{key}", f"must name a material in materials ({value!r})")

    if processor == "mesh_index":
        ensure_material_name("bodyMaterial")
        ensure_material_name("otherMaterial")
        indices = recipe.get("bodyMeshIndices")
        if not isinstance(indices, list) or not all(isinstance(i, int) and i >= 0 for i in indices):
            _err(f"{where}.bodyMeshIndices", "expected an array of non-negative integers")
    elif processor == "xh_connector":
        ensure_material_name("housingMaterial")
        ensure_material_name("pinMaterial")
        ensure_material_name("markMaterial")
        params = recipe.get("params")
        _check_keys(
            params, {"pinBandX", "legMaxY", "bladeYRange", "bladeZRange"},
            f"{where}.params",
        )
        band = params.get("pinBandX")
        if not isinstance(band, list) or len(band) != 2:
            _err(f"{where}.params.pinBandX", "expected [min, max]")
        for i, v in enumerate(band):
            _check_num(v, f"{where}.params.pinBandX[{i}]")
        _check_num(params.get("legMaxY"), f"{where}.params.legMaxY")
        for key in ("bladeYRange", "bladeZRange"):
            pair = params.get(key)
            if not isinstance(pair, list) or len(pair) != 2:
                _err(f"{where}.params.{key}", "expected [min, max]")
            for i, v in enumerate(pair):
                _check_num(v, f"{where}.params.{key}[{i}]")
    elif processor == "mesh_name":
        ensure_material_name("defaultMaterial")
        rules = recipe.get("materialRules")
        if not isinstance(rules, list):
            _err(f"{where}.materialRules", "expected an array")
        for i, rule in enumerate(rules):
            rw = f"{where}.materialRules[{i}]"
            _check_keys(rule, {"match", "material"}, rw)
            _check_str(rule.get("match"), f"{rw}.match")
            try:
                re.compile(rule["match"])
            except re.error as exc:
                _err(f"{rw}.match", f"invalid regex: {exc}")
            if rule.get("material") not in mats:
                _err(f"{rw}.material", "must name a material in materials")
    elif processor == "single":
        ensure_material_name("material")


def _validate_version_config(version: dict, where: str):
    _check_keys(version, TOP_KEYS, where)
    if "schemaVersion" in version and version["schemaVersion"] != 1:
        _err(f"{where}.schemaVersion", "only schemaVersion 1 is supported")


def _validate_merged_config(cfg: dict):
    _check_keys(cfg, TOP_KEYS, "config")
    if cfg.get("schemaVersion") != 1:
        _err("schemaVersion", "only schemaVersion 1 is supported")

    board = cfg["board"]
    _check_keys(board, BOARD_KEYS, "board")
    for key in ("name", "title", "brand", "revision", "slug", "eyebrow", "silkscreen", "substrate", "sourceLabel"):
        _check_str(board.get(key), f"board.{key}", allow_none=True)
    _check_num(board.get("thickness"), "board.thickness", 0.01, 20)

    _check_keys(cfg["inputs"], INPUT_KEYS, "inputs")
    for key, value in cfg["inputs"].items():
        _check_str(value, f"inputs.{key}")

    models = cfg["models"]
    _check_keys(models, MODEL_KEYS, "models")
    if not isinstance(models.get("preferWrlSibling"), bool):
        _err("models.preferWrlSibling", "expected true or false")
    _check_num(models.get("wrlScale"), "models.wrlScale", 0.0001)
    _validate_material_def(models.get("defaultWrlMaterial"), "models.defaultWrlMaterial", partial=True)
    for key in ("metalness", "roughness"):
        if key not in models["defaultWrlMaterial"]:
            _err(f"models.defaultWrlMaterial.{key}", "missing required key")
    rules = models.get("wrlMaterialRules")
    if not isinstance(rules, list):
        _err("models.wrlMaterialRules", "expected an array")
    for i, rule in enumerate(rules):
        rw = f"models.wrlMaterialRules[{i}]"
        _check_keys(rule, {"match", "metalness", "roughness"}, rw)
        _check_str(rule.get("match"), f"{rw}.match")
        try:
            re.compile(rule["match"])
        except re.error as exc:
            _err(f"{rw}.match", f"invalid regex: {exc}")
        _check_num(rule.get("metalness"), f"{rw}.metalness", 0, 1)
        _check_num(rule.get("roughness"), f"{rw}.roughness", 0, 1)
    _validate_step_recipe(models.get("stepFallback"), "models.stepFallback")

    step_models = cfg["stepModels"]
    if not isinstance(step_models, dict):
        _err("stepModels", "expected an object keyed by STEP file stem")
    for stem, recipe in step_models.items():
        _check_str(stem, f"stepModels key {stem!r}")
        _validate_step_recipe(recipe, f"stepModels.{stem}")

    lens = cfg["lens"]
    _check_keys(lens, {"byValue"}, "lens")
    by_value = lens.get("byValue")
    if not isinstance(by_value, list):
        _err("lens.byValue", "expected an array")
    for i, rule in enumerate(by_value):
        rw = f"lens.byValue[{i}]"
        _check_keys(rule, {"match", "color"}, rw)
        _check_str(rule.get("match"), f"{rw}.match")
        if not HEX_COLOR_RE.match(rule.get("color", "")):
            _err(f"{rw}.color", "expected #rrggbb")

    materials = cfg["materials"]
    if not isinstance(materials, dict):
        _err("materials", "expected an object keyed by reference")
    for ref, entry in materials.items():
        mw = f"materials.{ref}"
        _check_keys(entry, {"lensColor", "properties"}, mw)
        if "lensColor" in entry and not HEX_COLOR_RE.match(entry["lensColor"]):
            _err(f"{mw}.lensColor", "expected #rrggbb")
        if "properties" in entry:
            props = entry["properties"]
            if not isinstance(props, dict) or not props:
                _err(f"{mw}.properties", "expected a non-empty object")
            for mat_name, tweak in props.items():
                _validate_material_def(tweak, f"{mw}.properties.{mat_name}", partial=True)

    overrides = cfg["overrides"]
    if not isinstance(overrides, dict):
        _err("overrides", "expected an object keyed by reference")
    for ref, entry in overrides.items():
        ow = f"overrides.{ref}"
        _check_keys(entry, OVERRIDE_KEYS, ow)
        if "model" in entry:
            _check_str(entry["model"], f"{ow}.model")
            if not entry["model"].strip():
                _err(f"{ow}.model", "must not be empty")
        for key in ("offset", "scale", "rotate"):
            if key in entry:
                _check_vec3(entry[key], f"{ow}.{key}")
        if "hidden" in entry and not isinstance(entry["hidden"], bool):
            _err(f"{ow}.hidden", "expected true or false")
        if "lensColor" in entry and not HEX_COLOR_RE.match(entry["lensColor"]):
            _err(f"{ow}.lensColor", "expected #rrggbb")

    extras = cfg["extras"]
    if not isinstance(extras, list):
        _err("extras", "expected an array")
    for i, extra in enumerate(extras):
        ew = f"extras[{i}]"
        _check_keys(extra, EXTRA_KEYS, ew)
        for key in ("ref", "model"):
            _check_str(extra.get(key), f"{ew}.{key}")
            if not extra[key].strip():
                _err(f"{ew}.{key}", "must not be empty")
        if "*" in extra.get("ref", ""):
            _err(f"{ew}.ref", "unannotated/wildcard reference")
        for key in ("value", "footprint", "lib", "lcsc", "mfr", "manufacturer", "datasheet"):
            if key in extra:
                _check_str(extra[key], f"{ew}.{key}")
        if extra.get("side", "top") not in ("top", "bottom"):
            _err(f"{ew}.side", "expected 'top' or 'bottom'")
        for key in ("x", "z", "rot"):
            if key in extra:
                _check_num(extra[key], f"{ew}.{key}")
        for key in ("offset", "scale", "rotate"):
            if key in extra:
                _check_vec3(extra[key], f"{ew}.{key}")
        if "hidden" in extra and not isinstance(extra["hidden"], bool):
            _err(f"{ew}.hidden", "expected true or false")

    expect = cfg["expect"]
    if not isinstance(expect, dict):
        _err("expect", "expected an object")
    for key, value in expect.items():
        if key not in EXPECT_KEYS:
            _err("expect", f"unknown key: {key}")
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            _err(f"expect.{key}", "expected a non-negative integer")

    labels = cfg["labels"]
    _check_keys(labels, {"priority", "passivePattern"}, "labels")
    if not isinstance(labels.get("priority"), dict):
        _err("labels.priority", "expected an object keyed by reference")
    for ref, score in labels["priority"].items():
        _check_str(ref, f"labels.priority key {ref!r}")
        _check_num(score, f"labels.priority.{ref}")
    _check_str(labels.get("passivePattern"), "labels.passivePattern")
    try:
        re.compile(labels["passivePattern"])
    except re.error as exc:
        _err("labels.passivePattern", f"invalid regex: {exc}")

    notes = cfg["notes"]
    if not isinstance(notes, list) or not all(isinstance(n, str) for n in notes):
        _err("notes", "expected an array of strings")

    textures = cfg["textures"]
    _check_keys(textures, {"resolution", "marginMm", "normalStrength", "colors"}, "textures")
    if isinstance(textures.get("resolution"), bool) or not isinstance(textures.get("resolution"), int) or textures["resolution"] < 64:
        _err("textures.resolution", "expected an integer >= 64")
    _check_num(textures.get("marginMm"), "textures.marginMm", 0)
    _check_num(textures.get("normalStrength"), "textures.normalStrength", 0)
    colors = textures.get("colors")
    _check_keys(colors, TEXTURE_COLOR_KEYS, "textures.colors")
    for key, value in colors.items():
        if not isinstance(value, str) or not HEX_COLOR_RE.match(value):
            _err(f"textures.colors.{key}", "expected #rrggbb")


def _resolve_board_metadata(cfg: dict, folder_name: str) -> dict:
    raw = cfg["board"]
    name = raw.get("name") or folder_name
    title = raw.get("title") or name
    brand = raw.get("brand") or title
    revision = raw.get("revision")
    if revision is None:
        # Derive a revision suffix from names like "LieWingV2.6.C" if possible.
        m = re.search(r"(V\d[\w.]*)$", name, re.I)
        revision = m.group(1) if m else ""
    return {
        "name": name,
        "title": title,
        "brand": brand,
        "revision": revision,
        "slug": raw.get("slug") or slugify(title),
        "eyebrow": raw.get("eyebrow") or "3D Board Prototype",
        "silkscreen": raw.get("silkscreen") or name,
        "thickness": float(raw.get("thickness", 1.6)),
        "substrate": raw.get("substrate") or "FR-4",
        "sourceLabel": raw.get("sourceLabel") or "Gerber + WRL / STEP",
    }


def _resolve_inputs(board_dir: Path, cfg: dict) -> tuple[Path, Path, Path]:
    production = board_dir / "production"
    inputs = cfg["inputs"]

    if inputs.get("pcb"):
        pcb = (board_dir / inputs["pcb"]).resolve()
    else:
        candidates = sorted(board_dir.glob("*.kicad_pcb"))
        if not candidates:
            raise PipelineError(f"No .kicad_pcb found in {board_dir}")
        pcb = candidates[0]
    if not pcb.is_file():
        raise PipelineError(f"PCB file not found: {pcb}")

    if inputs.get("gerberZip"):
        gerber = (board_dir / inputs["gerberZip"]).resolve()
    else:
        default = production / f"{board_dir.name}.zip"
        if default.is_file():
            gerber = default
        else:
            candidates = sorted(production.glob("*.zip")) if production.is_dir() else []
            if not candidates:
                raise PipelineError(
                    f"No Gerber zip found for {board_dir.name}. Expected {default} or set inputs.gerberZip."
                )
            gerber = candidates[0]
    if not gerber.is_file():
        raise PipelineError(f"Gerber zip not found: {gerber}")

    models_dir = (board_dir / inputs.get("modelsDir", "packages3D")).resolve()
    if not models_dir.is_dir():
        raise PipelineError(
            f"3D models directory not found: {models_dir}. "
            f"Onboard this board by adding packages3D/ or setting inputs.modelsDir."
        )
    return pcb, gerber, models_dir


def load_board_spec(board_dir: Path) -> BoardSpec:
    board_dir = board_dir.resolve()
    defaults = load_json(CONFIG_PATH)
    config_path = board_dir / "production" / "3d-viewer.json"
    version = load_json(config_path) if config_path.is_file() else {}
    _validate_version_config(version, f"{board_dir.name}/production/3d-viewer.json")
    cfg = deep_merge(defaults, version)
    _validate_merged_config(cfg)
    cfg["board"] = _resolve_board_metadata(cfg, board_dir.name)
    pcb, gerber, models_dir = _resolve_inputs(board_dir, cfg)
    return BoardSpec(
        identifier=board_dir.name,
        directory=board_dir,
        config_path=config_path,
        defaults=defaults,
        version_config=version,
        config=cfg,
        pcb=pcb,
        gerber_zip=gerber,
        models_dir=models_dir,
        out_dir=board_dir / "production" / "3d-prototype",
    )


def _is_discoverable_candidate(board_dir: Path) -> bool:
    if (board_dir / "production" / "3d-viewer.json").is_file():
        return True
    has_pcb = bool(list(board_dir.glob("*.kicad_pcb")))
    has_zip = (board_dir / "production" / f"{board_dir.name}.zip").is_file()
    has_models = (board_dir / "packages3D").is_dir()
    return has_pcb and has_zip and has_models


def discover_boards(hardware_root: Path = HARDWARE_ROOT) -> list[BoardSpec]:
    """Return ready-to-build boards, sorted by folder name.

    A directory is considered onboarded when it has production/3d-viewer.json, or
    when conventional inputs exist: *.kicad_pcb, production/<folder>.zip and packages3D/.
    """
    if not hardware_root.is_dir():
        return []
    specs = []
    for child in sorted(hardware_root.iterdir()):
        if not child.is_dir() or child.name.startswith("."):
            continue
        if _is_discoverable_candidate(child):
            specs.append(load_board_spec(child))
    return specs


def resolve_board_spec(identifier: str) -> BoardSpec:
    p = Path(identifier)
    candidates = []
    if p.is_absolute():
        candidates.append(p)
    else:
        candidates.append(HARDWARE_ROOT / identifier)
        if p.is_dir():
            candidates.append(p.resolve())
    for candidate in candidates:
        if candidate.is_dir():
            return load_board_spec(candidate)
    discovered = [s.identifier for s in discover_boards()]
    hint = f" Available boards: {', '.join(discovered)}" if discovered else ""
    raise PipelineError(f"Board not found: {identifier}.{hint}")
