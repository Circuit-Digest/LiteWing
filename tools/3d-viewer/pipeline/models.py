"""Build compact per-model geometry/materials for the viewer."""

from __future__ import annotations

import os
from pathlib import Path

from .common import PipelineError, load_json
from .step import build_step_model, ensure_raw_steps
from .wrl import parse_wrl, wrl_material_props


def _is_wrl(filename: str) -> bool:
    return filename.lower().endswith((".wrl", ".wrl.gz"))


def model_stem(filename: str) -> str:
    lower = filename.lower()
    if lower.endswith(".wrl.gz"):
        return filename[:-7]
    return os.path.splitext(filename)[0]


def model_key(filename: str) -> str:
    stem = model_stem(filename)
    if _is_wrl(filename):
        return "wrl:" + stem
    if filename.lower().endswith((".step", ".stp")):
        return "step:" + stem
    raise PipelineError(f"Unsupported 3D model format: {filename}")


def _cache_root() -> Path:
    # Read env at call time so tests can redirect the shared cache.
    return Path(os.environ.get("LW_CACHE_DIR", Path(__file__).resolve().parents[3] / ".cache" / "3d-viewer")).resolve()


def build_models(spec, used_models: dict[str, str], node_bin: str = "node", verbose: bool = True) -> dict:
    """used_models maps model filename -> model key (wrl:... / step:...)."""
    cfg = spec.config
    models = {}

    wrl_files = sorted(fn for fn in used_models if _is_wrl(fn))
    for fn in wrl_files:
        path = spec.models_dir / fn
        mats, shapes = parse_wrl(path, scale=cfg["models"]["wrlScale"])
        key = used_models[fn]
        out_shapes = []
        used = set()
        for sh in shapes:
            used.add(sh["mat"])
            pos = []
            for (x, y, z) in sh["pos"]:
                pos.extend([round(x, 4), round(z, 4), round(-y, 4)])
            idx = []
            for (a, b, c) in sh["idx"]:
                idx.extend([a, b, c])
            out_shapes.append({"mat": sh["mat"], "p": pos, "idx": idx})
        out_mats = {}
        for name in sorted(used):
            raw = mats.get(name, {"color": [0.7, 0.7, 0.7], "shininess": 0.2})
            out_mats[name] = wrl_material_props(
                name,
                raw,
                cfg["models"]["wrlMaterialRules"],
                cfg["models"]["defaultWrlMaterial"],
            )
        models[key] = {"type": "wrl", "materials": out_mats, "shapes": out_shapes}
        if verbose:
            print(f"WRL {key}: {len(out_shapes)} shapes, {len(out_mats)} materials", flush=True)

    step_files = sorted(fn for fn in used_models if not _is_wrl(fn))
    if step_files:
        raw_paths = ensure_raw_steps(
            [spec.models_dir / fn for fn in step_files],
            cache_root=_cache_root(),
            node_bin=node_bin,
        )
        for fn in step_files:
            raw = load_json(raw_paths[spec.models_dir / fn])
            stem = model_stem(fn)
            recipe = cfg["stepModels"].get(stem, cfg["models"]["stepFallback"])
            key = used_models[fn]
            models[key] = build_step_model(raw, recipe, fn)
            if verbose:
                print(
                    f"STEP {key}: {len(models[key]['meshes'])} meshes "
                    f"(processor={recipe['processor']})",
                    flush=True,
                )

    missing = set(used_models.values()) - set(models)
    if missing:
        raise PipelineError(f"Models were not built: {sorted(missing)}")
    return models
