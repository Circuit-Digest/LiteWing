"""Pack rendered Gerber textures into browser-ready data URLs."""

from __future__ import annotations

import base64
import io
from pathlib import Path

from PIL import Image


def _enc_img(im: Image.Image, fmt: str, **kw) -> tuple[str, int]:
    buf = io.BytesIO()
    im.save(buf, fmt, **kw)
    mime = "image/jpeg" if fmt == "JPEG" else "image/png"
    data = f"data:{mime};base64," + base64.b64encode(buf.getvalue()).decode()
    return data, len(buf.getvalue())


def pack_side(cache_dir: Path, side: str) -> dict:
    cache_dir = Path(cache_dir)
    alb = Image.open(cache_dir / f"albedo_{side}.png").convert("RGB")
    half = alb.size[0] // 2
    orm = Image.open(cache_dir / f"orm_{side}.png").convert("RGB").resize((half, half), Image.LANCZOS)
    nrm = Image.open(cache_dir / f"normal_{side}.png").convert("RGB")
    a, sa = _enc_img(alb, "JPEG", quality=93, subsampling=0, optimize=True)
    o, so = _enc_img(orm, "JPEG", quality=90, subsampling=0, optimize=True)
    n, sn = _enc_img(nrm, "PNG", optimize=True)
    print(f"texture {side}: albedo {sa // 1024} KB, orm {so // 1024} KB, normal {sn // 1024} KB", flush=True)
    return {"albedo": a, "orm": o, "normal": n}


def pack_all(cache_dir: Path) -> dict:
    return {"top": pack_side(cache_dir, "top"), "bottom": pack_side(cache_dir, "bottom")}
