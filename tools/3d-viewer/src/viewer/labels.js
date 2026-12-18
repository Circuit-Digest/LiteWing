import * as THREE from 'three';
import { KEY_SCORE, UI_HIDDEN, ctx, state } from './core.js';
import { safeArea } from './motion.js';

const _proj = new THREE.Vector3();

export function updateLabels() {
  ctx.labelDirty = false;
  const layer = document.getElementById('labels-layer');
  if (!layer) return;
  if (!state.labels) { layer.style.display = 'none'; return; }
  layer.style.display = '';

  const { camera, controls, comps } = ctx;
  const W = window.innerWidth, H = window.innerHeight;
  const camPos = camera.position;
  const camDist = camera.position.distanceTo(controls.target);
  const placed = [];
  const cands = [];

  for (const c of comps) {
    if (!c.visible) continue;
    let priority;
    if (c.idx === state.selected) priority = 1000;
    else if (KEY_SCORE[c.ref] != null) priority = 100 + KEY_SCORE[c.ref];
    else if (camDist < 48) priority = 10 + Math.min(20, c.size * 2);
    else continue;

    // Only label parts that face the camera.
    if (c.side === 'top') {
      if (camPos.y < -0.5) continue;
    } else {
      if (camPos.y > 0.5 && !state.xray) continue;
    }

    const facing = c.side === 'top' ? (camPos.y - c.anchor.y) : (c.anchor.y - camPos.y);
    if (facing < 0.1) continue;
    cands.push({ c, priority });
  }
  cands.sort((a, b) => b.priority - a.priority);

  // Hide all first, then show winners (keeps DOM updates cheap and deterministic).
  for (const c of comps) {
    if (c.labelEl.style.display !== 'none') c.labelEl.style.display = 'none';
  }

  const safe = safeArea();
  const dock = UI_HIDDEN ? null : document.querySelector('.dock-wrap');
  const dockRect = dock ? dock.getBoundingClientRect() : null;

  for (const { c } of cands) {
    _proj.copy(c.anchor).project(camera);
    if (_proj.z < -1 || _proj.z > 1) continue;
    const sx = (_proj.x * 0.5 + 0.5) * W;
    const sy = (-_proj.y * 0.5 + 0.5) * H;
    const isSel = c.idx === state.selected;
    if (sx < -20 || sx > W + 20 || sy < 4 || sy > H + 20) continue;
    if (!isSel && (sx < safe.left - 6 || sx > safe.right + 6 || sy < safe.top - 10 || sy > safe.bottom + 14)) continue;
    const w = c.labelW || 36, h = 18;
    const rect = {
      x1: sx - w / 2 - 3,
      y1: sy - 10 - h - 4,
      x2: sx + w / 2 + 3,
      y2: sy + 5,
    };
    if (!isSel && (rect.x1 < safe.left - 2 || rect.x2 > safe.right + 2 || rect.y1 < safe.top + 2 || rect.y2 > safe.bottom + 10)) continue;
    let hit = placed.some((r) => !(rect.x2 < r.x1 || rect.x1 > r.x2 || rect.y2 < r.y1 || rect.y1 > r.y2));
    if (!hit && !isSel && dockRect) {
      if (!(rect.x2 < dockRect.left || rect.x1 > dockRect.right || rect.y2 < dockRect.top || rect.y1 > dockRect.bottom)) hit = true;
    }
    if (hit && !isSel) continue;
    if (!hit) placed.push(rect);
    c.labelEl.style.display = '';
    c.labelEl.style.transform = `translate(${sx.toFixed(1)}px, ${(sy - 10).toFixed(1)}px) translate(-50%, -100%)`;
    c.labelEl.classList.toggle('sel', isSel);
  }
}
