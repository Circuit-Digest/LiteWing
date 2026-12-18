"""Assemble the complete viewer payload from KiCad, Gerbers, models and config."""

from __future__ import annotations

import copy
import os
import re
from pathlib import Path

from .common import PipelineError, natural_key
from .gerbers import ensure_gerber_assets
from .kicad import parse_footprints
from .models import build_models, model_key, model_stem


def _fmt_num(v: float) -> str:
    s = f"{float(v):.1f}".rstrip("0").rstrip(".")
    return s or "0"


def _sibling_wrl(filename: str, models_dir: Path):
    base = os.path.splitext(filename)[0]
    if "." in base and filename.lower().endswith((".wrl.gz",)):
        base = model_stem(filename)
    for ext in (".wrl", ".wrl.gz"):
        candidate = base + ext
        if (models_dir / candidate).is_file():
            return candidate
    return None


def _is_step(filename: str) -> bool:
    return filename.lower().endswith((".step", ".stp"))


def _model_filename(name: str) -> str:
    fn = Path(name.replace("\\", "/")).name
    if not fn:
        raise PipelineError(f"Invalid model filename: {name!r}")
    return fn


def _check_model_file(models_dir: Path, fn: str, context: str) -> None:
    if not (models_dir / fn).is_file():
        raise PipelineError(f"{context}: model file not found in {models_dir}: {fn}")


def _resolve_lens(ref: str, value: str, cfg: dict, override: dict):
    if override.get("lensColor"):
        return override["lensColor"]
    entry = cfg["materials"].get(ref, {})
    if entry.get("lensColor"):
        return entry["lensColor"]
    lower = (value or "").lower()
    for rule in cfg["lens"]["byValue"]:
        if rule["match"].lower() in lower:
            return rule["color"]
    return None


def _pick_model(entry_models: list[dict], override: dict, models_dir: Path, cfg: dict, context: str):
    """Return (chosen_model_dict, hidden)."""
    pref_step = False
    if override.get("model"):
        fn = _model_filename(override["model"])
        _check_model_file(models_dir, fn, context)
        src = next((m for m in entry_models if m["file"] == fn), entry_models[0])
        chosen = dict(src)
        chosen["file"] = fn
        hidden = False
        pref_step = True
    else:
        vis = [m for m in entry_models if not m["hide"]]
        if vis:
            chosen = dict(vis[0])
            hidden = False
        else:
            chosen = dict(entry_models[0])
            hidden = True
    if not pref_step and cfg["models"]["preferWrlSibling"] and _is_step(chosen["file"]):
        wrl = _sibling_wrl(chosen["file"], models_dir)
        if wrl:
            chosen["file"] = wrl
    _check_model_file(models_dir, chosen["file"], context)
    if "hidden" in override:
        hidden = bool(override["hidden"])
    for key in ("offset", "scale", "rotate"):
        if key in override:
            chosen[key] = list(override[key])
    return chosen, hidden


def _apply_material_fields(comp: dict, cfg: dict, override: dict):
    lens = _resolve_lens(comp["ref"], comp.get("value", ""), cfg, override)
    if lens:
        comp["lens"] = lens
    props = cfg["materials"].get(comp["ref"], {}).get("properties")
    if props:
        comp["materialTune"] = copy.deepcopy(props)


def build_components(spec, geo: dict):
    cfg = spec.config
    cx_k, cy_k = geo["meta"]["center_kicad"]
    used_models: dict[str, str] = {}
    components = []
    footprints = parse_footprints(spec.pcb)
    kicad_refs = {fp["ref"] for fp in footprints}
    overrides = cfg["overrides"]

    for fp in footprints:
        if not fp["models"]:
            continue
        ref = fp["ref"]
        override = overrides.get(ref, {})
        chosen, hidden = _pick_model(fp["models"], override, spec.models_dir, cfg, f"Component {ref}")
        fn = chosen["file"]
        key = model_key(fn)
        used_models[fn] = key
        comp = {
            "ref": ref,
            "value": fp["value"],
            "footprint": fp["footprint"],
            "lib": fp["lib"],
            "lcsc": fp["lcsc"],
            "mfr": fp["mfr"],
            "manufacturer": fp["manufacturer"],
            "datasheet": fp["datasheet"],
            "side": fp["side"],
            "hidden": hidden,
            "x": round(fp["x"] - cx_k, 4),
            "z": round(fp["z"] - cy_k, 4),
            "rot": fp["rot"],
            "model": key,
            "offset": chosen["offset"],
            "scale": chosen["scale"],
            "rotate": chosen["rotate"],
        }
        _apply_material_fields(comp, cfg, override)
        components.append(comp)

    # Extras are components that exist only in the viewer config (not in KiCad).
    seen_refs = set(kicad_refs)
    for i, extra in enumerate(cfg["extras"]):
        ref = extra["ref"]
        if ref in seen_refs:
            raise PipelineError(f"Invalid config (extras[{i}]): duplicate reference {ref!r} (already in KiCad or another extra)")
        seen_refs.add(ref)
        fn = _model_filename(extra["model"])
        _check_model_file(spec.models_dir, fn, f"Extra {ref}")
        chosen = {
            "file": fn,
            "offset": list(extra.get("offset", [0, 0, 0])),
            "scale": list(extra.get("scale", [1, 1, 1])),
            "rotate": list(extra.get("rotate", [0, 0, 0])),
        }
        hidden = bool(extra.get("hidden", False))
        override = overrides.get(ref, {})
        # Overrides can tune an extra too, including switching its model.
        if override.get("model"):
            chosen_file = _model_filename(override["model"])
            _check_model_file(spec.models_dir, chosen_file, f"Component {ref}")
            # Preserve the extra's transform if the override does not replace it.
            chosen["file"] = chosen_file
        for key in ("offset", "scale", "rotate"):
            if key in extra:
                chosen[key] = list(extra[key])
        for key in ("offset", "scale", "rotate"):
            if key in override:
                chosen[key] = list(override[key])
        if "hidden" in override:
            hidden = bool(override["hidden"])
        else:
            hidden = bool(extra.get("hidden", False))
        key = model_key(chosen["file"])
        used_models[chosen["file"]] = key
        comp = {
            "ref": ref,
            "value": extra.get("value", ""),
            "footprint": extra.get("footprint", ""),
            "lib": extra.get("lib", ""),
            "lcsc": extra.get("lcsc", ""),
            "mfr": extra.get("mfr", ""),
            "manufacturer": extra.get("manufacturer", ""),
            "datasheet": extra.get("datasheet", ""),
            "side": extra.get("side", "top"),
            "hidden": hidden,
            "x": round(float(extra.get("x", 0)), 4),
            "z": round(float(extra.get("z", 0)), 4),
            "rot": float(extra.get("rot", 0)),
            "model": key,
            "offset": chosen["offset"],
            "scale": chosen["scale"],
            "rotate": chosen["rotate"],
        }
        _apply_material_fields(comp, cfg, override)
        components.append(comp)

    comp_by_ref = {c["ref"]: c for c in components}
    unknown_overrides = sorted(set(overrides) - set(comp_by_ref))
    if unknown_overrides:
        raise PipelineError(
            "Invalid config (overrides): unknown or unmodelled component reference(s): "
            + ", ".join(unknown_overrides)
        )
    unknown_materials = sorted(set(cfg["materials"]) - set(comp_by_ref))
    if unknown_materials:
        raise PipelineError(
            "Invalid config (materials): unknown or unmodelled component reference(s): "
            + ", ".join(unknown_materials)
        )
    return components, used_models


def _validate_material_tuning(spec, components: list[dict], models: dict) -> None:
    by_ref = {c["ref"]: c for c in components}
    for ref, entry in spec.config["materials"].items():
        props = entry.get("properties")
        if not props:
            continue
        comp = by_ref[ref]
        model = models[comp["model"]]
        for mat_name in props:
            if mat_name not in model["materials"]:
                available = ", ".join(sorted(model["materials"]))
                raise PipelineError(
                    f"Invalid config (materials.{ref}.properties): material {mat_name!r} not present "
                    f"in model {comp['model']} (available: {available})"
                )


def compute_stats(payload: dict, passive_pattern: str, hidden_pattern=None) -> dict:
    components = payload["components"]
    models = payload["models"]
    passive_re = re.compile(passive_pattern)
    passive_refs = [c["ref"] for c in components if passive_re.match(c["ref"])]
    passive = len(passive_refs)
    total = len(components)
    hidden_refs = sorted((c["ref"] for c in components if c["hidden"]), key=natural_key)
    return {
        "total": total,
        "visible": total - len(hidden_refs),
        "hidden": len(hidden_refs),
        "active": total - passive,
        "passive": passive,
        "hiddenRefs": hidden_refs,
        "models": {
            "unique": len(models),
            "wrl": sum(1 for m in models.values() if m.get("type") == "wrl"),
            "step": sum(1 for m in models.values() if m.get("type") == "step"),
        },
    }


def validate_expectations(spec, stats: dict) -> None:
    expect = spec.config.get("expect", {})
    actual = {
        "components": stats["total"],
        "visible": stats["visible"],
        "hidden": stats["hidden"],
        "active": stats["active"],
        "passive": stats["passive"],
        "uniqueModels": stats["models"]["unique"],
        "wrlModels": stats["models"]["wrl"],
        "stepModels": stats["models"]["step"],
    }
    mismatches = []
    for key, expected in expect.items():
        if actual.get(key) != expected:
            mismatches.append(f"{key}: expected {expected}, got {actual.get(key)}")
    if mismatches:
        raise PipelineError(
            f"Expectation check failed for {spec.identifier}:\n  - " + "\n  - ".join(mismatches)
        )


def assemble_board(spec, force_textures: bool = False, node_bin: str = "node", verbose: bool = True, cache_root=None):
    """Run the pipeline and return the complete payload plus summary stats."""
    geo_kwargs = {"force": force_textures}
    if cache_root is not None:
        geo_kwargs["cache_root"] = cache_root
    geo, textures = ensure_gerber_assets(spec, **geo_kwargs)
    components, used_models = build_components(spec, geo)
    models = build_models(spec, used_models, node_bin=node_bin, verbose=verbose)
    _validate_material_tuning(spec, components, models)

    board = spec.board
    gm = geo["meta"]
    bbox = gm["board_bbox_gerber"]
    width = bbox[2] - bbox[0]
    height = bbox[3] - bbox[1]
    outline_label = f"{_fmt_num(width)} × {_fmt_num(height)} mm"
    thickness_label = f"{_fmt_num(board['thickness'])} mm"

    meta = {
        "name": board["name"],
        "title": board["title"],
        "slug": board["slug"],
        "brand": board["brand"],
        "revision": board["revision"],
        "eyebrow": board["eyebrow"],
        "silkscreen": board["silkscreen"],
        "substrate": board["substrate"],
        "source_label": board["sourceLabel"],
        "outline_label": outline_label,
        "thickness_label": thickness_label,
        "label_priority": spec.config["labels"]["priority"],
        "passive_pattern": spec.config["labels"]["passivePattern"],
        "center_kicad": gm["center_kicad"],
        "texture_size_mm": gm["size_mm"],
        "half": gm["half"],
        "thickness": gm["thickness"],
        "board_bbox": gm["board_bbox_gerber"],
        "source_zip": spec.gerber_zip.name,
    }
    payload = {
        "schemaVersion": 1,
        "meta": meta,
        "outline": geo["outline"],
        "textures": textures,
        "models": models,
        "components": components,
    }
    stats = compute_stats(payload, spec.config["labels"]["passivePattern"])
    validate_expectations(spec, stats)
    stats["modelFiles"] = {key: fn for fn, key in sorted(used_models.items())}
    if verbose:
        print(
            f"{spec.identifier}: {stats['total']} components "
            f"({stats['visible']} visible, {stats['hidden']} hidden), "
            f"{stats['models']['unique']} models "
            f"({stats['models']['wrl']} WRL, {stats['models']['step']} STEP)",
            flush=True,
        )
    return payload, stats
