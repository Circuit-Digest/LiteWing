#!/usr/bin/env python3
"""Command-line build driver for the LiteWing 3D board viewer.

Run from anywhere, or from tools/3d-viewer via `make <target>`.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

try:
    from pipeline.board_data import assemble_board
    from pipeline.common import (
        CACHE_ROOT,
        HARDWARE_ROOT,
        PipelineError,
        human_size,
        write_text,
    )
    from pipeline.config import discover_boards, resolve_board_spec
    from pipeline.gerbers import ensure_gerber_assets, texture_cache_dir
    from pipeline.package import (
        bundle_viewer,
        package_board,
        write_catalog,
        write_data_chunks,
    )
except ModuleNotFoundError as exc:  # pragma: no cover - user-facing guidance
    print(
        f"Missing Python dependency: {exc.name}\n"
        f"Install build dependencies with:\n  {sys.executable} -m pip install -r {TOOL_ROOT / 'requirements.txt'}",
        file=sys.stderr,
    )
    raise SystemExit(1)


def node_bin() -> str:
    return os.environ.get("NODE", "node")


def _require_boards(board_id: str | None) -> list:
    if board_id:
        return [resolve_board_spec(board_id)]
    specs = discover_boards(HARDWARE_ROOT)
    if not specs:
        raise PipelineError(
            "No ready boards found. Onboard a board with production/3d-viewer.json, "
            "or with *.kicad_pcb, production/<name>.zip and packages3D/."
        )
    return specs


def _single_board(board_id: str | None):
    specs = _require_boards(board_id)
    if len(specs) > 1:
        names = ", ".join(s.identifier for s in specs)
        raise PipelineError(
            f"Multiple ready boards found ({names}). Choose one with BOARD=<folder> or --board <folder>."
        )
    return specs[0]


def _print_banner(spec):
    print(f"\n== {spec.identifier} ==", flush=True)


def _stats_summary(stats: dict) -> str:
    return (
        f"{stats['total']} components ({stats['visible']} visible, {stats['hidden']} hidden), "
        f"{stats['models']['unique']} models ({stats['models']['wrl']} WRL, {stats['models']['step']} STEP)"
    )


def build_one(spec, app_js: Path, force_textures: bool = False) -> dict:
    _print_banner(spec)
    payload, stats = assemble_board(
        spec,
        force_textures=force_textures,
        node_bin=node_bin(),
        verbose=True,
    )
    manifest = package_board(spec, payload, stats, app_js)
    out = spec.out_dir
    sizes = ", ".join(f"{name} {human_size((out / name).stat().st_size)}" for name in manifest["files"])
    print(f"packaged -> {out}\n  {sizes}\n  README.md {human_size((out / 'README.md').stat().st_size)}", flush=True)
    return manifest


def cmd_build(args) -> int:
    specs = _require_boards(args.board)
    app_js = bundle_viewer()
    print(f"bundle: {app_js} ({human_size(app_js.stat().st_size)})", flush=True)
    for spec in specs:
        build_one(spec, app_js, force_textures=args.force_textures)
    catalog_path, count = write_catalog(HARDWARE_ROOT)
    print(f"\ncatalog: {catalog_path} ({count} board(s))", flush=True)
    return 0


def cmd_viewer(args) -> int:
    spec = _single_board(args.board)
    app_js = bundle_viewer()
    print(f"bundle: {app_js} ({human_size(app_js.stat().st_size)})", flush=True)
    build_one(spec, app_js, force_textures=args.force_textures)
    catalog_path, count = write_catalog(HARDWARE_ROOT)
    print(f"\ncatalog: {catalog_path} ({count} board(s))", flush=True)
    return 0


def cmd_viewer_all(args) -> int:
    return cmd_build(args)


def cmd_data(args) -> int:
    specs = _require_boards(args.board)
    for spec in specs:
        _print_banner(spec)
        payload, stats = assemble_board(
            spec,
            force_textures=args.force_textures,
            node_bin=node_bin(),
            verbose=True,
        )
        build_dir = CACHE_ROOT / "build" / spec.identifier
        chunks = write_data_chunks(payload, build_dir)
        write_text(build_dir / "stats.json", json.dumps(stats, indent=2, ensure_ascii=False) + "\n")
        print(
            f"data: {spec.identifier}: {_stats_summary(stats)}\n"
            f"  -> {build_dir} ({', '.join(p.name for p in chunks)})",
            flush=True,
        )
    return 0


def cmd_textures(args) -> int:
    specs = _require_boards(args.board)
    for spec in specs:
        _print_banner(spec)
        geo, textures = ensure_gerber_assets(spec, force=True)
        cache_dir = texture_cache_dir(spec)
        print(
            f"textures: {spec.identifier}: {len(geo['outline']['outer'])} outline points, "
            f"top/bottom packed -> {cache_dir}",
            flush=True,
        )
    return 0


def cmd_bundle(args) -> int:
    app_js = bundle_viewer()
    print(f"bundle: {app_js} ({human_size(app_js.stat().st_size)})", flush=True)
    return 0


def cmd_catalog(args) -> int:
    path, count = write_catalog(HARDWARE_ROOT)
    print(f"catalog: {path} ({count} board(s))", flush=True)
    return 0


def cmd_test(args) -> int:
    tests_dir = TOOL_ROOT / "tests"
    cmd = [sys.executable, "-m", "unittest", "discover", "-s", str(tests_dir), "-v"]
    proc = subprocess.run(cmd, cwd=TOOL_ROOT)
    return proc.returncode


def cmd_clean(args) -> int:
    targets = [CACHE_ROOT, TOOL_ROOT / "test-shots"]
    for target in targets:
        if target.exists():
            if target.is_dir():
                shutil.rmtree(target)
            else:
                target.unlink()
            print(f"removed {target}")
        else:
            print(f"not present: {target}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Build LiteWing offline 3D board viewers")
    sub = p.add_subparsers(dest="command", required=True)

    for name, fn in [
        ("build", cmd_build),
        ("viewer", cmd_viewer),
        ("viewer-all", cmd_viewer_all),
        ("catalog", cmd_catalog),
        ("data", cmd_data),
        ("textures", cmd_textures),
        ("bundle", cmd_bundle),
        ("test", cmd_test),
        ("clean", cmd_clean),
    ]:
        sp = sub.add_parser(name)
        sp.add_argument("--board", dest="board", help="Hardware folder name under hardware/")
        if name in ("build", "viewer", "viewer-all", "data"):
            sp.add_argument("--force-textures", action="store_true", help="Re-render Gerber textures from scratch")
        sp.set_defaults(func=fn)
    return p


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except PipelineError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
