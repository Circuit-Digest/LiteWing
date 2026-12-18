#!/usr/bin/env python3
"""End-to-end browser interaction checks for a built offline 3D viewer.

Uses the W3C WebDriver HTTP protocol directly (no Python packages required) against
headless Firefox. If geckodriver is not already listening, this script starts a
temporary one for the duration of the run.

Requirements:
  - geckodriver (on PATH, at /snap/bin/geckodriver, or LW_GECKODRIVER=/path)
  - Firefox (on PATH, at /snap/firefox/current/usr/lib/firefox/firefox, or LW_FIREFOX_BINARY=/path)
  - a built viewer (`make build`) for the board under test

Usage:
  python tests/e2e_interactions.py [--board LieWingV2.6.C] [--webdriver http://127.0.0.1:4444]
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import shutil
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from pipeline.common import PipelineError
from pipeline.config import discover_boards, resolve_board_spec

SHOTS_DIR = TOOL_ROOT / "test-shots"
LOAD_TIMEOUT = 90


# ---------------------------------------------------------------------------
# Minimal W3C WebDriver client
# ---------------------------------------------------------------------------
def wd_request(base: str, method: str, path: str, data=None, timeout: float = 120):
    url = base.rstrip("/") + path
    body = json.dumps(data).encode("utf-8") if data is not None else None
    req = urllib.request.Request(
        url,
        data=body,
        method=method,
        headers={"Content-Type": "application/json"},
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read()
            return json.loads(raw) if raw else {}
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode("utf-8", "replace")[:1200]
        raise RuntimeError(f"WebDriver {method} {path} failed ({exc.code}): {detail}") from exc
    except urllib.error.URLError as exc:
        raise RuntimeError(f"Cannot reach WebDriver at {url}: {exc.reason}") from exc


def server_ready(base: str, timeout: float = 1.0):
    deadline = time.time() + timeout
    message = ""
    while time.time() < deadline:
        try:
            status = wd_request(base, "GET", "/status", timeout=2)
            value = status.get("value", {})
            if value.get("ready"):
                return True, ""
            message = value.get("message", "")
        except Exception as exc:
            message = str(exc)
        if timeout <= 1:
            break
        time.sleep(0.2)
    return False, message


def free_port(host: str = "127.0.0.1") -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind((host, 0))
        return sock.getsockname()[1]


def resolve_webdriver(requested: str | None):
    """Return (base_url, spawned_geckodriver_or_None).

    With an explicit URL, that server must already be ready. In auto mode we reuse
    a ready server on 127.0.0.1:4444, otherwise start a private geckodriver on a free
    port so a stale session cannot block the test run.
    """
    if requested:
        base = requested.rstrip("/")
        ready, message = server_ready(base, timeout=2)
        if not ready:
            raise RuntimeError(
                f"WebDriver at {base} is not ready ({message or 'no response'}). "
                "Stop the existing session or omit --webdriver to let the test start its own geckodriver."
            )
        return base, None

    default = "http://127.0.0.1:4444"
    ready, _ = server_ready(default, timeout=1)
    if ready:
        return default, None

    candidates = [
        os.environ.get("LW_GECKODRIVER"),
        shutil.which("geckodriver"),
        "/snap/bin/geckodriver",
    ]
    exe = next((c for c in candidates if c and Path(c).exists()), None)
    if not exe:
        raise RuntimeError(
            "geckodriver was not found. Install geckodriver or set LW_GECKODRIVER=/path/to/geckodriver."
        )
    host = "127.0.0.1"
    port = free_port(host)
    base = f"http://{host}:{port}"
    proc = subprocess.Popen(
        [exe, "--host", host, "--port", str(port)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    ready, message = server_ready(base, timeout=15)
    if not ready:
        proc.terminate()
        raise RuntimeError(f"geckodriver failed to start on {base}: {message}")
    return base, proc


def find_firefox():
    candidates = [
        os.environ.get("LW_FIREFOX_BINARY"),
        "/snap/firefox/current/usr/lib/firefox/firefox",
        shutil.which("firefox"),
    ]
    return next((c for c in candidates if c and Path(c).exists()), None)


class Browser:
    def __init__(self, base: str):
        self.base = base.rstrip("/")
        self.session_id = None

    def start(self):
        opts = {
            "args": ["-headless", "--width=1440", "--height=900"],
            "prefs": {
                "layout.css.devPixelsPerPx": "1.0",
                "dom.max_script_run_time": 0,
            },
        }
        binary = find_firefox()
        if binary:
            opts["binary"] = binary
        caps = {
            "capabilities": {
                "alwaysMatch": {
                    "browserName": "firefox",
                    "acceptInsecureCerts": True,
                    "moz:firefoxOptions": opts,
                }
            }
        }
        res = wd_request(self.base, "POST", "/session", caps, timeout=180)
        value = res.get("value", res)
        sid = value.get("sessionId") or res.get("sessionId")
        if not sid:
            raise RuntimeError(f"WebDriver did not return a session id: {res}")
        self.session_id = sid

    def stop(self):
        if not self.session_id:
            return
        try:
            wd_request(self.base, "DELETE", f"/session/{self.session_id}", timeout=30)
        except Exception:
            pass
        self.session_id = None

    def req(self, method: str, path: str, data=None, timeout: float = 120):
        if not self.session_id:
            raise RuntimeError("No WebDriver session")
        return wd_request(self.base, method, f"/session/{self.session_id}{path}", data, timeout)

    def js(self, script: str, args=None):
        res = self.req("POST", "/execute/sync", {"script": script, "args": args or []})
        if "value" in res:
            return res["value"]
        return res

    def actions(self, acts):
        self.req("POST", "/actions", {"actions": [{
            "type": "pointer",
            "id": "mouse1",
            "parameters": {"pointerType": "mouse"},
            "actions": acts,
        }]})

    def move_xy(self, x, y):
        self.actions([{"type": "pointerMove", "duration": 80, "x": x, "y": y, "origin": "viewport"}])

    def click_xy(self, x, y):
        self.actions([
            {"type": "pointerMove", "duration": 40, "x": x, "y": y, "origin": "viewport"},
            {"type": "pointerDown", "button": 0},
            {"type": "pointerUp", "button": 0},
        ])

    def set_rect(self, w, h):
        self.req("POST", "/window/rect", {"width": w, "height": h, "x": 0, "y": 0})

    def goto(self, url):
        self.req("POST", "/url", {"url": url})

    def wait_ready(self, timeout: float = LOAD_TIMEOUT):
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                if self.js("return !!(window.__READY && window.__VIEWER)"):
                    return True
            except Exception:
                pass
            time.sleep(0.25)
        return False

    def screenshot(self, name: str) -> Path:
        res = self.req("GET", "/screenshot", timeout=120)
        data = res.get("value")
        if not data:
            raise RuntimeError(f"No screenshot data returned: {str(res)[:300]}")
        SHOTS_DIR.mkdir(parents=True, exist_ok=True)
        path = SHOTS_DIR / f"{name}.png"
        path.write_bytes(base64.b64decode(data))
        return path


# ---------------------------------------------------------------------------
# Test runner
# ---------------------------------------------------------------------------
class Checks:
    def __init__(self):
        self.results: list[tuple[str, bool, object]] = []

    def check(self, name: str, cond, info=""):
        ok = bool(cond)
        self.results.append((name, ok, info))
        suffix = f" — {info}" if info != "" else ""
        print(("PASS " if ok else "FAIL ") + name + suffix, flush=True)
        return ok

    def summary(self) -> int:
        passed = sum(1 for _, ok, _ in self.results if ok)
        print(f"\nSUMMARY {passed} / {len(self.results)}")
        fails = [name for name, ok, _ in self.results if not ok]
        if fails:
            print("FAILED:", ", ".join(fails))
            return 1
        return 0


def select_board(args):
    if args.board:
        spec = resolve_board_spec(args.board)
    else:
        specs = discover_boards()
        if len(specs) != 1:
            names = ", ".join(s.identifier for s in specs) or "none"
            raise RuntimeError(
                f"Found {len(specs)} ready board(s) ({names}). Pass --board <folder> to choose one."
            )
        spec = specs[0]
    index = spec.out_dir / "index.html"
    manifest_path = spec.out_dir / "manifest.json"
    if not index.is_file() or not manifest_path.is_file():
        raise RuntimeError(
            f"No built viewer at {spec.out_dir}. Run `make build BOARD={spec.identifier}` first."
        )
    return spec, index, json.loads(manifest_path.read_text(encoding="utf-8"))


def run_checks(b: Browser, file_url: str, manifest: dict, checks: Checks):
    stats = manifest["stats"]
    slug = manifest["board"]["slug"]
    total = stats["components"]
    visible_expected = stats["visible"]
    hidden_expected = stats["hidden"]
    active_expected = stats["active"]
    passive_expected = stats["passive"]
    hidden_ref = stats["hiddenRefs"][-1] if stats.get("hiddenRefs") else "J11"

    b.set_rect(1440, 900 + 86)
    b.goto(file_url)
    ok = b.wait_ready()
    time.sleep(1.6)
    checks.check("ready on file://", ok)
    checks.check("no loader left", b.js("return !document.getElementById('loader')"))
    checks.check(
        "inner size 1440x900",
        b.js("return [innerWidth, innerHeight]") == [1440, 900],
        b.js("return [innerWidth, innerHeight]"),
    )

    resources = b.js("""
      return performance.getEntriesByType('resource')
        .map(e => e.name)
        .filter(n => /^(https?|wss?):/i.test(n));
    """)
    checks.check("no external resource requests", resources == [] and not resources, resources)

    base = b.js("""
      const v = window.__VIEWER;
      return {
        comps: v.comps.length,
        visible: v.comps.filter(c => c.visible).length,
        hidden: v.comps.filter(c => c.hidden).length,
        rows: document.querySelectorAll('#comp-list .row').length,
        count: document.getElementById('comp-count').textContent,
        labelsOn: v.state.labels, parts: v.state.parts, xray: v.state.xray, hiddenOn: v.state.hidden,
        labelsLayer: getComputedStyle(document.getElementById('labels-layer')).display,
        labelsShown: [...document.querySelectorAll('.lbl')].filter(e => e.style.display !== 'none').length,
        listScrollTop: document.getElementById('comp-list').scrollTop,
      };
    """)
    print(base, flush=True)
    checks.check(
        f"{total} comps, {visible_expected} visible, {hidden_expected} hidden",
        base["comps"] == total and base["visible"] == visible_expected and base["hidden"] == hidden_expected,
        base,
    )
    checks.check(
        f"list {total} rows",
        base["rows"] == total and base["count"] == f"{total} / {total}",
    )
    checks.check(
        "labels on & shown",
        base["labelsOn"] and base["labelsLayer"] != "none" and base["labelsShown"] > 10,
        base["labelsShown"],
    )

    def tab(label):
        b.js(f"document.querySelector('#tabs button[data-filter=\"{label}\"]').click()")
        time.sleep(0.15)
        return b.js(
            "return {rows: document.querySelectorAll('#comp-list .row').length, "
            "count: document.getElementById('comp-count').textContent}"
        )

    r = tab("active")
    checks.check("Active tab filters", 0 < r["rows"] < total and r["rows"] == active_expected, r)
    r = tab("passive")
    checks.check("Passives tab filters", r["rows"] == passive_expected, r)
    r = tab("hidden")
    checks.check(f"Hidden tab shows {hidden_expected}", r["rows"] == hidden_expected, r)
    r = tab("all")
    checks.check(f"All tab restores {total}", r["rows"] == total, r)

    # Search
    b.js("const s=document.getElementById('search'); s.value='jst'; s.dispatchEvent(new Event('input',{bubbles:true}));")
    time.sleep(0.15)
    r = b.js(
        "return {rows: [...document.querySelectorAll('#comp-list .row .row-ref')].map(e=>e.textContent), "
        "count: document.getElementById('comp-count').textContent}"
    )
    checks.check("search jst -> J2", r["rows"] == ["J2"], r)
    b.js("const s=document.getElementById('search'); s.value=''; s.dispatchEvent(new Event('input',{bubbles:true}));")
    time.sleep(0.15)

    # Click row J1
    b.js(
        "document.querySelector('#comp-list .row[data-idx=\"' + window.__VIEWER.comps.find(c=>c.ref==='J1').idx + '\"]')"
        ".scrollIntoView({block:'center'})"
    )
    time.sleep(0.15)
    idx_j1 = b.js("return window.__VIEWER.comps.find(c=>c.ref==='J1').idx")
    rect = b.js(
        f"const r=document.querySelector('#comp-list .row[data-idx=\"{idx_j1}\"]').getBoundingClientRect(); "
        "return [r.left+r.width/2, r.top+r.height/2]"
    )
    b.click_xy(*rect)
    time.sleep(0.2)
    st = b.js(
        "const v=window.__VIEWER; return {sel: v.state.selected, "
        "ref: v.state.selected>=0 ? v.comps[v.state.selected].ref : null, "
        "inspHidden: document.getElementById('inspector').hidden, "
        "inspRef: document.querySelector('#inspector .insp-ref')?.textContent, "
        "rowSel: document.querySelectorAll('#comp-list .row.sel').length, tween: v.state.view}"
    )
    checks.check(
        "canvas/row click selects J1",
        st["sel"] == idx_j1 and st["ref"] == "J1" and not st["inspHidden"]
        and st["inspRef"] == "J1" and st["rowSel"] == 1,
        st,
    )
    cam1 = None
    t0 = time.time()
    while time.time() - t0 < 5:
        cam1 = b.js(
            "const v=window.__VIEWER; return {pos: v.camera.position.toArray(), "
            "target: v.controls.target.toArray(), view: v.state.view, enabled: v.controls.enabled}"
        )
        if cam1["enabled"]:
            break
        time.sleep(0.2)
    checks.check("focus tween completes", cam1["enabled"] and cam1["view"] == "focus", cam1)
    b.screenshot("e2e_focus_j1")

    # Escape deselect
    b.js("window.dispatchEvent(new KeyboardEvent('keydown', {key:'Escape', bubbles:true}))")
    time.sleep(0.2)
    st = b.js(
        "const v=window.__VIEWER; return {sel:v.state.selected, "
        "hidden:document.getElementById('inspector').hidden}"
    )
    checks.check("Esc deselects", st["sel"] == -1 and st["hidden"], st)

    # Views via keyboard
    for key, name, test in [
        ("2", "top", "v.camera.position.y > 100 && Math.abs(v.camera.position.x) < 1"),
        ("3", "bottom", "v.camera.position.y < -100"),
        ("4", "usb", "v.camera.position.z < -60"),
        ("5", "rear", "v.camera.position.z > 60"),
        ("1", "iso", "v.camera.position.y > 30 && v.camera.position.x > 30 && v.camera.position.z > 30"),
    ]:
        b.js(f"window.dispatchEvent(new KeyboardEvent('keydown', {{key:'{key}', bubbles:true}}))")
        time.sleep(1.15)
        okv = b.js(f"const v=window.__VIEWER; return ({test}) && v.state.view === '{name}'")
        checks.check(
            f"key {key} -> {name}",
            okv,
            b.js("const v=window.__VIEWER; return {view:v.state.view, pos:v.camera.position.toArray().map(x=>+x.toFixed(1))}"),
        )

    # Toggles
    def press(k):
        b.js(f"window.dispatchEvent(new KeyboardEvent('keydown', {{key:'{k}', bubbles:true}}))")
        time.sleep(0.15)

    press("l")
    checks.check(
        "L toggles labels off",
        b.js("return window.__VIEWER.state.labels === false && getComputedStyle(document.getElementById('labels-layer')).display === 'none'"),
    )
    press("l")
    checks.check("L toggles labels on", b.js("return window.__VIEWER.state.labels === true"))
    press("p")
    checks.check(
        "P hides parts",
        b.js("return window.__VIEWER.state.parts === false && window.__VIEWER.comps.every(c => !c.group.visible)"),
    )
    press("p")
    checks.check(
        "P shows parts",
        b.js(f"return window.__VIEWER.state.parts === true && window.__VIEWER.comps.filter(c=>c.visible).length === {visible_expected}"),
    )
    press("x")
    checks.check(
        "X x-ray on",
        b.js("const v=window.__VIEWER; return v.state.xray === true && document.getElementById('tgl-xray').dataset.on === 'true'"),
    )
    press("x")
    checks.check("X x-ray off", b.js("return window.__VIEWER.state.xray === false"))
    press("h")
    checks.check(
        "H reveals hidden models",
        b.js(f"const v=window.__VIEWER; return v.state.hidden === true && v.comps.filter(c=>c.visible).length === {total} && document.getElementById('tgl-hidden').dataset.on === 'true'"),
    )
    press("h")
    checks.check(
        "H hides hidden models",
        b.js(f"return window.__VIEWER.state.hidden === false && window.__VIEWER.comps.filter(c=>c.visible).length === {visible_expected}"),
    )

    # Screenshot data URL
    shotinfo = b.js(
        "const v=window.__VIEWER; v.renderer.render(v.scene, v.camera); "
        "const d=v.renderer.domElement.toDataURL('image/png'); "
        "return {head: d.slice(0,22), len: d.length}"
    )
    checks.check(
        "canvas PNG export works",
        shotinfo["head"] == "data:image/png;base64," and shotinfo["len"] > 200000,
        shotinfo,
    )

    # Picking via click on U7 in iso
    b.js("window.dispatchEvent(new KeyboardEvent('keydown', {key:'1', bubbles:true}))")
    time.sleep(1.2)
    pt = b.js("""
      const v = window.__VIEWER; const c = v.comps.find(c => c.ref === 'U7');
      const p = c.center.clone().project(v.camera);
      return [Math.round((p.x*0.5+0.5)*innerWidth), Math.round((-p.y*0.5+0.5)*innerHeight)];
    """)
    b.click_xy(*pt)
    time.sleep(0.25)
    st = b.js(
        "const v=window.__VIEWER; return {ref: v.state.selected>=0?v.comps[v.state.selected].ref:null, "
        "insp: document.querySelector('#inspector .insp-ref')?.textContent}"
    )
    checks.check("3D click picks U7", st["ref"] == "U7" and st["insp"] == "U7", st)

    # Close inspector via button
    box = b.js(
        "const r=document.getElementById('insp-close').getBoundingClientRect(); "
        "return [r.left+r.width/2, r.top+r.height/2]"
    )
    b.click_xy(*box)
    time.sleep(0.2)
    checks.check(
        "Inspector close button",
        b.js("return window.__VIEWER.state.selected === -1 && document.getElementById('inspector').hidden"),
    )

    # Drag orbit changes camera
    before = b.js("return window.__VIEWER.camera.position.toArray()")
    b.actions([
        {"type": "pointerMove", "duration": 30, "x": 900, "y": 620, "origin": "viewport"},
        {"type": "pointerDown", "button": 0},
        {"type": "pointerMove", "duration": 200, "x": 1010, "y": 590, "origin": "viewport"},
        {"type": "pointerUp", "button": 0},
    ])
    time.sleep(0.6)
    after = b.js("return window.__VIEWER.camera.position.toArray()")
    moved = max(abs(x - y) for x, y in zip(before, after))
    checks.check("drag orbits camera", moved > 3, round(moved, 2))

    # Wheel zoom
    dist0 = b.js("return window.__VIEWER.camera.position.distanceTo(window.__VIEWER.controls.target)")
    b.req("POST", "/actions", {"actions": [{
        "type": "wheel",
        "id": "wheel1",
        "actions": [{"type": "scroll", "x": 900, "y": 500, "deltaX": 0, "deltaY": -240}],
    }]})
    time.sleep(0.6)
    dist1 = b.js("return window.__VIEWER.camera.position.distanceTo(window.__VIEWER.controls.target)")
    checks.check("wheel zooms camera", dist1 < dist0 - 1, (round(dist0, 1), round(dist1, 1)))

    # Double click empty background resets iso
    b.js("const v=window.__VIEWER; v.setView('top');")
    time.sleep(1.1)
    b.actions([
        {"type": "pointerMove", "duration": 40, "x": 1380, "y": 300, "origin": "viewport"},
        {"type": "pointerDown", "button": 0}, {"type": "pause", "duration": 55}, {"type": "pointerUp", "button": 0},
        {"type": "pause", "duration": 70},
        {"type": "pointerDown", "button": 0}, {"type": "pause", "duration": 55}, {"type": "pointerUp", "button": 0},
    ])
    time.sleep(1.2)
    checks.check(
        "double-click background resets iso",
        b.js("const v=window.__VIEWER; return v.state.view === 'iso'"),
        b.js("return window.__VIEWER.state.view"),
    )

    # Double click a component focuses it
    pt = b.js("""
      const v = window.__VIEWER; const c = v.comps.find(c => c.ref === 'J2');
      const p = c.center.clone().project(v.camera);
      return [Math.round((p.x*0.5+0.5)*innerWidth), Math.round((-p.y*0.5+0.5)*innerHeight)];
    """)
    b.actions([
        {"type": "pointerMove", "duration": 60, "x": pt[0], "y": pt[1], "origin": "viewport"},
        {"type": "pointerDown", "button": 0}, {"type": "pause", "duration": 55}, {"type": "pointerUp", "button": 0},
        {"type": "pause", "duration": 70},
        {"type": "pointerDown", "button": 0}, {"type": "pause", "duration": 55}, {"type": "pointerUp", "button": 0},
    ])
    time.sleep(2.6)
    st = b.js(
        "const v = window.__VIEWER; return {sel: v.state.selected >= 0 ? v.comps[v.state.selected].ref : null, "
        "view: v.state.view, enabled: v.controls.enabled}"
    )
    checks.check("double-click component focuses J2", st["sel"] == "J2" and st["view"] == "focus" and st["enabled"], st)

    # Screenshot button builds a download link without navigating
    r = b.js("""
      let clicked = null;
      const orig = HTMLAnchorElement.prototype.click;
      HTMLAnchorElement.prototype.click = function(){ clicked = {download: this.download, href: this.href.slice(0, 22)}; };
      document.getElementById('btn-shot').click();
      HTMLAnchorElement.prototype.click = orig;
      return clicked;
    """)
    checks.check(
        "Screenshot button builds PNG download",
        r and r["download"].startswith(slug + "-") and r["href"] == "data:image/png;base64,",
        r,
    )

    # Hidden selection auto-enables hidden toggle
    b.js("window.dispatchEvent(new KeyboardEvent('keydown', {key:'Escape', bubbles:true}))")
    time.sleep(0.1)
    idx_hidden = b.js(f"return window.__VIEWER.comps.find(c=>c.ref==='{hidden_ref}').idx")
    b.js(f"document.querySelector('#comp-list .row[data-idx=\"{idx_hidden}\"]').click()")
    time.sleep(0.3)
    st = b.js(
        "const v=window.__VIEWER; return {sel:v.comps[v.state.selected].ref, hidden:v.state.hidden, "
        f"vis:v.comps.find(c=>c.ref==='{hidden_ref}').visible, "
        "chipDisabled: getComputedStyle(document.getElementById('tgl-hidden')).opacity}"
    )
    checks.check(
        f"Selecting hidden {hidden_ref} auto-reveals it",
        st["sel"] == hidden_ref and st["hidden"] and st["vis"],
        st,
    )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--board", help="Hardware folder name under hardware/ (default: the single ready board)")
    parser.add_argument(
        "--webdriver",
        default=os.environ.get("LW_WEBDRIVER_URL") or None,
        help="Existing WebDriver endpoint (default: reuse 127.0.0.1:4444 if ready, else start a private geckodriver)",
    )
    args = parser.parse_args(argv)

    try:
        spec, index, manifest = select_board(args)
    except (PipelineError, RuntimeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    geckodriver = None
    browser = None
    checks = Checks()
    file_url = "file://" + urllib.parse.quote(str(index.resolve()))
    print(f"board: {spec.identifier} ({manifest['board']['title']})", flush=True)
    print(f"viewer: {file_url}", flush=True)
    try:
        base, geckodriver = resolve_webdriver(args.webdriver)
        browser = Browser(base)
        browser.start()
        run_checks(browser, file_url, manifest, checks)
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    finally:
        if browser is not None:
            browser.stop()
        if geckodriver is not None:
            geckodriver.terminate()
            try:
                geckodriver.wait(timeout=5)
            except subprocess.TimeoutExpired:
                geckodriver.kill()
    return checks.summary()


if __name__ == "__main__":
    raise SystemExit(main())
