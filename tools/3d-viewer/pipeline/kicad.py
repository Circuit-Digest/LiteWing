"""KiCad board parser: footprints, properties and 3D model references."""

from __future__ import annotations

import os
import re
from pathlib import Path


def find_blocks(text: str, key: str) -> list[str]:
    """Return balanced S-expression blocks starting with `(key ...`."""
    out = []
    i = 0
    needle = "(" + key + " "
    while True:
        i = text.find(needle, i)
        if i < 0:
            break
        depth = 0
        j = i
        in_string = False
        while j < len(text):
            c = text[j]
            if in_string:
                if c == "\\":
                    j += 2
                    continue
                if c == '"':
                    in_string = False
            else:
                if c == '"':
                    in_string = True
                elif c == "(":
                    depth += 1
                elif c == ")":
                    depth -= 1
                    if depth == 0:
                        j += 1
                        break
            j += 1
        out.append(text[i:j])
        i = j
    return out


def _prop(block: str, name: str) -> str:
    m = re.search(r"\(property " + re.escape('"' + name + '"') + r' "([^"]*)"', block)
    return m.group(1) if m else ""


def parse_footprints(pcb_path: Path) -> list[dict]:
    pcb = Path(pcb_path).read_text(encoding="utf-8")
    footprints = []
    for fp in find_blocks(pcb, "footprint"):
        ref = _prop(fp, "Reference")
        if not ref or ref.startswith("G***"):
            continue
        layer_match = re.search(r'^\s*\(layer "([^"]+)"\)', fp, re.M)
        at_match = re.search(r"\(at ([^)]+)\)", fp)
        fp_match = re.search(r'\(footprint "([^"]+)"', fp)
        if not layer_match or not at_match or not fp_match:
            continue
        layer = layer_match.group(1)
        at = at_match.group(1).split()
        px, py = float(at[0]), float(at[1])
        ang = float(at[2]) if len(at) > 2 else 0.0
        fpid = fp_match.group(1)

        models = []
        for m in find_blocks(fp, "model"):
            path_match = re.search(r'\(model "([^"]+)"', m)
            if not path_match:
                continue
            raw_path = path_match.group(1)
            fn = os.path.basename(raw_path.replace("\\", "/"))
            hide = "(hide yes)" in m
            off = re.search(r"\(offset\s+\(xyz\s+([^)]+)\)", m)
            sc = re.search(r"\(scale\s+\(xyz\s+([^)]+)\)", m)
            rot = re.search(r"\(rotate\s+\(xyz\s+([^)]+)\)", m)
            models.append({
                "file": fn,
                "hide": hide,
                "offset": [float(x) for x in off.group(1).split()] if off else [0.0, 0.0, 0.0],
                "scale": [float(x) for x in sc.group(1).split()] if sc else [1.0, 1.0, 1.0],
                "rotate": [float(x) for x in rot.group(1).split()] if rot else [0.0, 0.0, 0.0],
            })

        footprints.append({
            "ref": ref,
            "value": _prop(fp, "Value"),
            "footprint": fpid.split(":", 1)[-1],
            "lib": fpid,
            "lcsc": _prop(fp, "LCSC Part #"),
            "mfr": _prop(fp, "MFR.Part #"),
            "manufacturer": _prop(fp, "Manufacturer"),
            "datasheet": _prop(fp, "Datasheet"),
            "side": "bottom" if layer.startswith("B.") else "top",
            "x": px,
            "z": py,
            "rot": ang,
            "models": models,
        })
    return footprints
