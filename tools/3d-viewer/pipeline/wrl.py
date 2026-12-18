"""VRML (.wrl) model parser and material classification."""

from __future__ import annotations

import gzip
import re
from pathlib import Path

_NUM_RE = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
_SHAPE_RE = re.compile(r"Shape\s*\{")


def _match_brace(txt: str, open_idx: int) -> int:
    depth = 0
    i = open_idx
    n = len(txt)
    while i < n:
        c = txt[i]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    return n


def parse_wrl(path: Path, scale: float = 2.54):
    path = Path(path)
    if path.suffix.lower() == ".gz":
        with gzip.open(path, "rt", encoding="utf-8", errors="replace") as fh:
            txt = fh.read()
    else:
        txt = path.read_text(encoding="utf-8", errors="replace")
    txt = re.sub(r"#[^\n]*", "", txt)

    mats = {}
    for m in re.finditer(r"material\s+DEF\s+(\S+)\s+Material\s*\{([^}]*)\}", txt, re.S):
        name, body = m.group(1), m.group(2)
        dc = re.search(r"diffuseColor\s+([^\n}]+)", body)
        sc = re.search(r"specularColor\s+([^\n}]+)", body)
        sh = re.search(r"shininess\s+([-+0-9.eE]+)", body)
        tr = re.search(r"transparency\s+([-+0-9.eE]+)", body)
        mats[name] = {
            "color": [float(x) for x in _NUM_RE.findall(dc.group(1))[:3]] if dc else [0.7, 0.7, 0.7],
            "specular": [float(x) for x in _NUM_RE.findall(sc.group(1))[:3]] if sc else [0.2, 0.2, 0.2],
            "shininess": float(sh.group(1)) if sh else 0.2,
            "transparency": float(tr.group(1)) if tr else 0.0,
        }

    shapes = []
    n_facesets = txt.count("IndexedFaceSet")
    for m in _SHAPE_RE.finditer(txt):
        start = m.start()
        ob = txt.find("{", start)
        end = _match_brace(txt, ob)
        block = txt[ob:end]
        if "IndexedFaceSet" not in block:
            continue
        mm = re.search(r"material\s+USE\s+(\S+)", block)
        if not mm:
            mm = re.search(r"material\s+DEF\s+(\S+)\s+Material", block)
        mat = mm.group(1) if mm else "DEFAULT"
        ci = re.search(r"coordIndex\s*\[([^\]]*)\]", block)
        pt = re.search(r"point\s*\[([^\]]*)\]", block)
        cr = re.search(r"creaseAngle\s+([-+0-9.eE]+)", block)
        if not ci or not pt:
            continue
        coords = [float(x) * scale for x in _NUM_RE.findall(pt.group(1))]
        pts = [(coords[i], coords[i + 1], coords[i + 2]) for i in range(0, len(coords) - 2, 3)]
        raw_idx = [int(x) for x in re.findall(r"-?\d+", ci.group(1))]
        tris = []
        face = []
        for v in raw_idx:
            if v < 0:
                if len(face) >= 3:
                    for k in range(1, len(face) - 1):
                        tris.append((face[0], face[k], face[k + 1]))
                face = []
            else:
                face.append(v)
        if len(face) >= 3:
            for k in range(1, len(face) - 1):
                tris.append((face[0], face[k], face[k + 1]))
        shapes.append({
            "mat": mat,
            "pos": pts,
            "idx": tris,
            "crease": float(cr.group(1)) if cr else 0.5,
        })
    if len(shapes) != n_facesets:
        raise RuntimeError(f"{path}: parsed {len(shapes)} shapes but file has {n_facesets} IndexedFaceSet")
    return mats, shapes


def wrl_material_props(name: str, raw: dict, rules: list[dict], default: dict) -> dict:
    """Apply ordered regex material rules configured in defaults.json."""
    for rule in rules:
        if re.search(rule["match"], name):
            return {
                "color": raw["color"],
                "metalness": rule["metalness"],
                "roughness": rule["roughness"],
            }
    return {
        "color": raw["color"],
        "metalness": default.get("metalness", 0.1),
        "roughness": default.get("roughness", 0.5),
    }
