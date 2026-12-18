import * as THREE from 'three';
import { ctx, state } from './core.js';
import { refreshHighlights } from './components.js';
import { updateTooltip } from './ui/inspector.js';
import { syncRowHighlight } from './ui/index-list.js';

const raycaster = new THREE.Raycaster();
const ndc = new THREE.Vector2();

export function pickAt(clientX, clientY) {
  const { canvas, camera, boardPickables, pickables, comps } = ctx;
  const rect = canvas.getBoundingClientRect();
  ndc.x = ((clientX - rect.left) / rect.width) * 2 - 1;
  ndc.y = -((clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(ndc, camera);
  const targets = boardPickables.concat(pickables);
  const hits = raycaster.intersectObjects(targets, false);
  for (const h of hits) {
    const o = h.object;
    if (o.userData.isBoard) {
      if (!state.xray) return -1;
      continue;
    }
    const idx = o.userData.comp;
    if (idx != null && comps[idx].visible) return idx;
  }
  return -1;
}

export function setHover(idx, showTip = true) {
  if (state.hovered === idx) {
    if (idx >= 0 && showTip) updateTooltip(ctx.pointerClient);
    return;
  }
  state.hovered = idx;
  refreshHighlights();
  syncRowHighlight();
  updateTooltip(idx >= 0 && showTip ? ctx.pointerClient : null);
  if (ctx.canvas) ctx.canvas.style.cursor = idx >= 0 ? 'pointer' : 'grab';
}
