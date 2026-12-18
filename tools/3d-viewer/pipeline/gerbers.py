"""Gerber-derived PCB textures and outline geometry (cached by content hash)."""

from __future__ import annotations

import io
import json
import math
from pathlib import Path

import cairosvg
import numpy as np
from gerbonara import LayerStack
from gerbonara.graphic_primitives import approximate_arc
from PIL import Image, ImageDraw, ImageFilter

from .common import CACHE_ROOT, json_compact, load_json, sha256_file, sha256_text, write_text
from .textures import pack_all


def _cache_key(spec) -> str:
    t = spec.config["textures"]
    relevant = {
        "gerberSha256": sha256_file(spec.gerber_zip),
        "resolution": t["resolution"],
        "marginMm": t["marginMm"],
        "normalStrength": t["normalStrength"],
        "colors": t["colors"],
        "thickness": spec.board["thickness"],
    }
    return sha256_text(json_compact(relevant))


def texture_cache_dir(spec, cache_root: Path = CACHE_ROOT) -> Path:
    return cache_root / "textures" / _cache_key(spec)


def ensure_gerber_assets(spec, force: bool = False, cache_root: Path = CACHE_ROOT):
    """Return (board_geo, packed_textures), rendering Gerber layers only on cache miss."""
    key = _cache_key(spec)
    cache_dir = texture_cache_dir(spec, cache_root)
    cache_dir.mkdir(parents=True, exist_ok=True)
    geo_path = cache_dir / "board_geo.json"
    packed_path = cache_dir / "textures.json"
    png_names = ["albedo", "orm", "normal"]
    have_images = all((cache_dir / f"{n}_{s}.png").is_file() for n in png_names for s in ("top", "bottom"))

    if force:
        for path in [geo_path, packed_path] + [
            cache_dir / f"{n}_{s}.png" for n in png_names for s in ("top", "bottom")
        ]:
            if path.exists():
                path.unlink()
        have_images = False

    if not geo_path.is_file() or not have_images:
        print(f"Rendering Gerber textures ({spec.gerber_zip.name}) -> {cache_dir}", flush=True)
        _render_gerbers(spec, cache_dir)
    geo = load_json(geo_path)
    if not packed_path.is_file():
        print("Packing textures into browser data URLs", flush=True)
        textures = pack_all(cache_dir)
        write_text(packed_path, json_compact(textures))
    textures = load_json(packed_path)
    return geo, textures


def _render_gerbers(spec, out_dir: Path) -> None:
    cfg = spec.config
    tcfg = cfg["textures"]
    S = int(tcfg["resolution"])
    MARGIN = float(tcfg["marginMm"])
    normal_strength = float(tcfg["normalStrength"])
    palette = tcfg["colors"]
    ZIP = spec.gerber_zip

    def srgb_hex_to_rgb(h: str):
        return np.array([int(h[i:i + 2], 16) for i in (1, 3, 5)], dtype=np.float32) / 255.0

    ls = LayerStack.open(ZIP)

    def tess_poly(poly):
        pts = []
        for o in poly:
            if hasattr(o, "cx"):
                pts.extend(approximate_arc(o.cx, o.cy, o.x1, o.y1, o.x2, o.y2, o.clockwise, max_error=0.005))
            else:
                pts.append((o.x1, o.y1))
        return pts

    raw_polys = [tess_poly(p) for p in ls.outline_polygons()]

    def poly_area(p):
        a = 0.0
        for i in range(len(p)):
            x1, y1 = p[i]
            x2, y2 = p[(i + 1) % len(p)]
            a += x1 * y2 - x2 * y1
        return abs(a) / 2

    areas = [poly_area(p) for p in raw_polys]
    outer_i = int(np.argmax(areas))
    outer = raw_polys[outer_i]
    holes = [p for i, p in enumerate(raw_polys) if i != outer_i]
    xs = [p[0] for p in outer]
    ys = [p[1] for p in outer]
    cx_g = (min(xs) + max(xs)) / 2
    cy_g = (min(ys) + max(ys)) / 2
    half = max(max(xs) - min(xs), max(ys) - min(ys)) / 2 + MARGIN
    bounds = ((cx_g - half, cy_g - half), (cx_g + half, cy_g + half))
    print("board outer bbox gerber", min(xs), max(xs), min(ys), max(ys), "half", half, flush=True)

    def render_svg(layer, fg="#ffffff", bg="#000000"):
        svg = str(layer.to_svg(force_bounds=bounds, fg=fg, bg=bg))
        png = cairosvg.svg2png(bytestring=svg.encode(), output_width=S, output_height=S)
        img = Image.open(io.BytesIO(png)).convert("L")
        return np.asarray(img, dtype=np.float32) / 255.0

    layers = {}
    for side in ("top", "bottom"):
        for use in ("copper", "mask", "silk", "paste"):
            if (side, use) in ls.graphic_layers:
                layers[(side, use)] = render_svg(ls.graphic_layers[(side, use)])
                print("rendered", side, use, flush=True)

    x_min_g, y_min_g = bounds[0]
    x_max_g, y_max_g = bounds[1]
    x0 = x_min_g
    y0_k = -y_max_g
    w_mm = x_max_g - x_min_g
    h_mm = y_max_g - y_min_g

    def to_px(kx, ky, sc):
        return ((kx - x0) / w_mm * S * sc, (ky - y0_k) / h_mm * S * sc)

    def draw_poly_mask(polys_mm, ss=2):
        im = Image.new("L", (S * ss, S * ss), 0)
        d = ImageDraw.Draw(im)
        for pts, fill in polys_mm:
            d.polygon([to_px(x, y, ss) for x, y in pts], fill=fill)
        im = im.resize((S, S), Image.LANCZOS)
        return np.asarray(im, dtype=np.float32) / 255.0

    outer_k = [(x, -y) for x, y in outer]
    holes_k = [[(x, -y) for x, y in h] for h in holes]
    npth_list = [(o.x, -o.y, o.aperture.diameter) for o in ls.drill_npth.objects]

    def circle_pts(kx, ky, r, n=40):
        return [(kx + r * math.cos(2 * math.pi * i / n), ky + r * math.sin(2 * math.pi * i / n)) for i in range(n)]

    npth_holes = [circle_pts(x, y, d / 2) for x, y, d in npth_list]
    board_polys = [(outer_k, 255)] + [(h, 0) for h in holes_k] + [(h, 0) for h in npth_holes]
    board_fill = draw_poly_mask(board_polys, ss=2)
    print("board fill coverage", board_fill.mean(), flush=True)

    def draw_drills(objs, ss=2):
        im = Image.new("L", (S * ss, S * ss), 0)
        d = ImageDraw.Draw(im)
        for o in objs:
            r = o.aperture.diameter / 2
            rp = r / w_mm * S * ss
            if hasattr(o, "x"):
                px, py = to_px(o.x, -o.y, ss)
                d.ellipse([px - rp, py - rp, px + rp, py + rp], fill=255)
            else:
                x1, y1 = to_px(o.x1, -o.y1, ss)
                x2, y2 = to_px(o.x2, -o.y2, ss)
                d.line([x1, y1, x2, y2], fill=255, width=max(1, int(round(rp * 2))))
                for px, py in [(x1, y1), (x2, y2)]:
                    d.ellipse([px - rp, py - rp, px + rp, py + rp], fill=255)
        im = im.resize((S, S), Image.LANCZOS)
        return np.asarray(im, dtype=np.float32) / 255.0

    pth = draw_drills(ls.drill_pth.objects)
    npth = draw_drills(ls.drill_npth.objects)
    print("drills rendered", len(ls.drill_pth.objects), len(npth_list), flush=True)

    rng = np.random.default_rng(42)

    def smooth_noise(size, grid, blur=1.0):
        small = rng.random((grid, grid)).astype(np.float32)
        im = Image.fromarray((small * 255).astype(np.uint8)).resize((size, size), Image.BICUBIC)
        if blur > 0:
            im = im.filter(ImageFilter.GaussianBlur(blur))
        a = np.asarray(im, dtype=np.float32) / 255.0
        return a - a.mean()

    def blur_arr(a, radius):
        if radius <= 0:
            return a
        im = Image.fromarray(np.clip(a * 255, 0, 255).astype(np.uint8))
        im = im.filter(ImageFilter.GaussianBlur(radius))
        return np.asarray(im, dtype=np.float32) / 255.0

    c_base = srgb_hex_to_rgb(palette["base"])
    c_copper = srgb_hex_to_rgb(palette["copper"])
    c_gold = srgb_hex_to_rgb(palette["gold"])
    c_rim = srgb_hex_to_rgb(palette["rim"])
    c_silk = srgb_hex_to_rgb(palette["silkscreen"])
    c_hole = srgb_hex_to_rgb(palette["hole"])

    def compose(side):
        copper = layers[(side, "copper")]
        mask = layers[(side, "mask")]
        silk = layers[(side, "silk")]
        holes = np.clip(pth * np.clip(mask * 1.4, 0, 1) + npth, 0, 1)
        copper_soft = blur_arr(copper, 0.6)
        mask_soft = blur_arr(mask, 0.6)
        silk_soft = blur_arr(silk, 0.5)
        noise_big = smooth_noise(S, 24, 2.0)
        noise_med = smooth_noise(S, 160, 1.2)
        noise_fine = rng.normal(0, 1, (S, S)).astype(np.float32)

        albedo = np.empty((S, S, 3), dtype=np.float32)
        albedo[:] = c_base
        albedo *= (1.0 + noise_big[..., None] * 0.10 + noise_med[..., None] * 0.04)
        cop = np.clip(copper_soft * 0.95, 0, 1)[..., None]
        albedo = albedo * (1 - cop) + (c_copper * (1.0 + noise_big[..., None] * 0.08 + noise_med[..., None] * 0.03)) * cop

        exposed = np.clip(mask_soft, 0, 1)
        exposed_copper = np.clip(mask_soft * blur_arr(copper, 0.8) * 1.05, 0, 1)
        gold_var = 0.82 + 0.26 * (noise_med * 0.10 + 0.5) + noise_fine * 0.015
        gold_col = c_gold[None, None, :] * gold_var[..., None]
        albedo = albedo * (1 - exposed_copper[..., None]) + gold_col * exposed_copper[..., None]
        rim = np.clip(exposed - exposed_copper, 0, 1)[..., None]
        albedo = albedo * (1 - rim * 0.85) + c_rim * (rim * 0.85)

        sk = np.clip(silk_soft * (1 - 0.7 * exposed_copper) * (1 - holes) * 0.98, 0, 1)[..., None]
        silk_col = c_silk[None, None, :] * (0.93 + 0.10 * (noise_big * 0.5 + 0.5))[..., None] + noise_fine[..., None] * 0.008
        albedo = albedo * (1 - sk) + silk_col * sk

        hk = np.clip(holes, 0, 1)[..., None]
        albedo = albedo * (1 - hk) + c_hole[None, None, :] * hk

        bf = board_fill[..., None]
        albedo = albedo * np.where(bf > 0.01, 1.0, 0.0)
        albedo = np.clip(albedo, 0, 1)

        rough = np.full((S, S), 0.58, dtype=np.float32)
        rough = np.where(copper_soft > 0.3, 0.46, rough)
        rough = np.where(exposed_copper > 0.3, 0.26, rough)
        rough = np.where(sk[..., 0] > 0.3, 0.68, rough)
        rough = np.where(holes > 0.3, 0.95, rough)
        rough += noise_med * 0.06 + noise_fine * 0.012
        rough = np.clip(rough, 0.08, 1.0)
        metal = np.clip(exposed_copper * 0.94, 0, 1)
        ao = np.ones((S, S), dtype=np.float32) * 255
        orm = np.stack([ao, rough * 255, metal * 255], axis=-1).astype(np.float32)
        orm = np.clip(orm, 0, 255)

        height = copper_soft * 0.60 + silk_soft * 0.95 - exposed * 0.30 + holes * 0.0
        height = blur_arr(height * 0.5 + 0.5, 1.4)
        gy, gx = np.gradient(height)
        nx = -gx * normal_strength
        ny = gy * normal_strength
        nz = np.ones_like(nx)
        ln = np.sqrt(nx * nx + ny * ny + nz * nz)
        normal = np.stack([
            nx / ln * 0.5 + 0.5,
            ny / ln * 0.5 + 0.5,
            nz / ln * 0.5 + 0.5,
        ], axis=-1)
        normal = (normal * 255).astype(np.float32)

        out_dir.mkdir(parents=True, exist_ok=True)
        Image.fromarray((albedo * 255 + 0.5).astype(np.uint8), "RGB").save(out_dir / f"albedo_{side}.png", optimize=True)
        Image.fromarray(orm.astype(np.uint8), "RGB").save(out_dir / f"orm_{side}.png", optimize=True)
        Image.fromarray(np.clip(normal, 0, 255).astype(np.uint8), "RGB").resize(
            (S // 2, S // 2), Image.LANCZOS
        ).save(out_dir / f"normal_{side}.png", optimize=True)
        print("saved", side, flush=True)

    for side in ("top", "bottom"):
        compose(side)

    world_cx = cx_g
    world_cy_k = -cy_g

    def to_world(pts):
        return [[round(x - world_cx, 3), round((-y) - world_cy_k, 3)] for x, y in pts]

    outline = {
        "outer": to_world(outer),
        "holes": [to_world(h) for h in holes]
        + [[[round(kx - world_cx, 3), round(ky - world_cy_k, 3)] for kx, ky in h] for h in npth_holes],
        "npth": [{"x": round(x - world_cx, 3), "z": round(y - world_cy_k, 3), "d": d} for x, y, d in npth_list],
    }
    meta = {
        "half": round(half, 4),
        "size_mm": round(half * 2, 4),
        "center_kicad": [round(world_cx, 4), round(world_cy_k, 4)],
        "board_bbox_gerber": [round(min(xs), 3), round(min(ys), 3), round(max(xs), 3), round(max(ys), 3)],
        "thickness": spec.board["thickness"],
    }
    write_text(out_dir / "board_geo.json", json.dumps({"outline": outline, "meta": meta}))
    print("DONE", meta, flush=True)
