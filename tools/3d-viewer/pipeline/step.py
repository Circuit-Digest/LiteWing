"""STEP conversion cache and config-driven model recipes."""

from __future__ import annotations

import json
import re
import subprocess
from pathlib import Path

import numpy as np

from .common import CACHE_ROOT, TOOL_ROOT, PipelineError, sha256_file


def raw_cache_path(step_path: Path, cache_root: Path = CACHE_ROOT) -> Path:
    return cache_root / "step" / f"{sha256_file(step_path)}.json"


def ensure_raw_steps(step_files: list[Path], cache_root: Path = CACHE_ROOT, node_bin: str = "node") -> dict[Path, Path]:
    mapping = {}
    missing = []
    for src in step_files:
        dst = raw_cache_path(src, cache_root)
        mapping[src] = dst
        if not dst.is_file():
            missing.append((src, dst))
    if missing:
        missing[0][1].parent.mkdir(parents=True, exist_ok=True)
        args = [node_bin, str(TOOL_ROOT / "tools" / "convert_step.mjs")]
        for src, dst in missing:
            args.extend([str(src), str(dst)])
        proc = subprocess.run(args, cwd=TOOL_ROOT, text=True, capture_output=True)
        if proc.returncode != 0:
            raise PipelineError(
                "STEP conversion failed.\n"
                f"Command: {' '.join(args)}\n"
                f"stdout: {proc.stdout}\nstderr: {proc.stderr}"
            )
        for _, dst in missing:
            if not dst.is_file():
                raise PipelineError(f"STEP converter did not produce {dst}")
    return mapping


def _remap(points, axis: str) -> list[float]:
    p = np.array(points, dtype=np.float64).reshape(-1, 3)
    if axis == "raw":
        return [round(float(v), 4) for v in p.ravel()]
    if axis == "z_up_to_y_up":
        lp = np.stack([p[:, 0], p[:, 2], -p[:, 1]], axis=1)
        return [round(float(v), 4) for v in lp.ravel()]
    raise PipelineError(f"Unknown STEP axis mapping: {axis}")


def build_step_model(raw: dict, recipe: dict, label: str) -> dict:
    processor = recipe["processor"]
    axis = recipe.get("axis", "z_up_to_y_up")
    mats = recipe["materials"]
    meshes = []

    if processor == "mesh_index":
        body = set(recipe["bodyMeshIndices"])
        for i, m in enumerate(raw["meshes"]):
            meshes.append({
                "mat": recipe["bodyMaterial"] if i in body else recipe["otherMaterial"],
                "p": m["p"],
                "idx": m["i"],
            })

    elif processor == "xh_connector":
        if not raw["meshes"]:
            raise PipelineError(f"{label}: STEP file has no meshes")
        params = recipe["params"]
        band = params["pinBandX"]
        blade_y = params["bladeYRange"]
        blade_z = params["bladeZRange"]
        housing_mat = recipe["housingMaterial"]
        pin_mat = recipe["pinMaterial"]
        mark_mat = recipe["markMaterial"]

        m0 = raw["meshes"][0]
        p = np.array(m0["p"], dtype=np.float64).reshape(-1, 3)
        idx = np.array(m0["i"], dtype=np.int64).reshape(-1, 3)
        lp = np.stack([p[:, 0], p[:, 2], -p[:, 1]], axis=1)
        tri = lp[idx]
        ax = np.abs(tri[:, :, 0])
        all_band = (ax.min(axis=1) > band[0]) & (ax.max(axis=1) < band[1])
        y_model = -tri[:, :, 2].mean(axis=1)
        cz = tri[:, :, 1].mean(axis=1)
        leg = y_model < params["legMaxY"]
        blade = (y_model > blade_y[0]) & (y_model < blade_y[1]) & (cz > blade_z[0]) & (cz < blade_z[1])
        pin_mask = all_band & (leg | blade)
        lp_list = [round(float(v), 4) for v in lp.ravel()]
        meshes.append({
            "mat": housing_mat,
            "p": lp_list,
            "idx": [int(v) for v in idx[~pin_mask].ravel()],
        })
        if pin_mask.any():
            meshes.append({
                "mat": pin_mat,
                "p": lp_list,
                "idx": [int(v) for v in idx[pin_mask].ravel()],
            })
        for m in raw["meshes"][1:]:
            meshes.append({"mat": mark_mat, "p": m["p"], "idx": m["i"]})

    elif processor == "mesh_name":
        for m in raw["meshes"]:
            mat = recipe["defaultMaterial"]
            for r in recipe["materialRules"]:
                if re.search(r["match"], m.get("name", "")):
                    mat = r["material"]
                    break
            meshes.append({
                "mat": mat,
                "p": _remap(m["p"], axis),
                "idx": m["i"],
            })

    elif processor == "single":
        mat = recipe["material"]
        for m in raw["meshes"]:
            meshes.append({
                "mat": mat,
                "p": _remap(m["p"], axis),
                "idx": m["i"],
            })

    else:
        raise PipelineError(f"{label}: unknown STEP processor {processor!r}")

    return {"type": "step", "materials": mats, "meshes": meshes}
