import * as THREE from 'three';
import { UI_HIDDEN, state, ctx, tick, validateData } from './core.js';
import { createScene } from './scene.js';
import {
  flyTo, isTweening, refreshViewOffset, safeArea, stepCamera, viewPose,
} from './motion.js';
import { applyXray, buildBoard, loadTextures } from './board.js';
import {
  applyVisibility, buildComponents, refreshHighlights, toggle,
} from './components.js';
import { updateLabels } from './labels.js';
import { pickAt, setHover } from './picking.js';
import { bindDock, syncToggles, syncViewButtons } from './ui/dock.js';
import { bindIndexUI, renderList, syncRowHighlight } from './ui/index-list.js';
import { renderInspector, updateTooltip } from './ui/inspector.js';
import { doCapture, screenshot, setLoader } from './ui/overlay.js';

if (UI_HIDDEN) document.body.classList.add('hide-ui');

// ---------------------------------------------------------------------------
// Actions (shared with UI modules through ctx.actions and window.__VIEWER)
// ---------------------------------------------------------------------------
function setView(name, { instant = false } = {}) {
  const pose = viewPose(name);
  state.view = name;
  syncViewButtons();
  flyTo(pose.pos, pose.target, instant ? 0 : 0.82);
}

function focusComponent(idx, { instant = false } = {}) {
  const c = ctx.comps[idx];
  if (!c) return;
  const dir = c.side === 'bottom'
    ? new THREE.Vector3(0.42, -0.88, 0.72)
    : new THREE.Vector3(0.42, 0.88, 0.72);
  dir.normalize();
  const d = Math.min(150, Math.max(28, c.size * 4.2 + 17));
  const pos = c.center.clone().addScaledVector(dir, d);
  state.view = 'focus';
  syncViewButtons();
  flyTo(pos, c.center.clone(), instant ? 0 : 0.8);
}

function select(idx, { focus = false, instant = false } = {}) {
  if (idx >= 0 && ctx.comps[idx].hidden && !state.hidden) {
    state.hidden = true;
    applyVisibility();
  }
  state.selected = idx;
  if (state.hovered === idx) {
    state.hovered = -1;
    updateTooltip(null);
  }
  refreshHighlights();
  renderInspector();
  syncRowHighlight();
  refreshViewOffset();
  if (idx >= 0) {
    const row = document.querySelector(`#comp-list .row[data-idx="${idx}"]`);
    if (row) row.scrollIntoView({ block: 'nearest' });
  }
  ctx.labelDirty = true;
  if (focus && idx >= 0) focusComponent(idx, { instant });
}

const actions = {
  select, focusComponent, setView, toggle, screenshot, setHover, refreshViewOffset,
};
ctx.actions = actions;

// ---------------------------------------------------------------------------
// Render loop
// ---------------------------------------------------------------------------
const clock = new THREE.Clock();

function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(clock.getDelta(), 0.05);

  if (stepCamera(dt)) ctx.labelDirty = true;

  ctx.renderer.render(ctx.scene, ctx.camera);
  if (ctx.labelDirty) updateLabels();

  if (state.capture && ctx.ready && !ctx.captured) {
    ctx.captureFrames++;
    if (ctx.captureFrames >= 4) {
      ctx.captured = true;
      doCapture();
    }
  }
}

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------
function bindEvents() {
  const canvas = ctx.canvas;

  canvas.addEventListener('pointermove', (e) => {
    ctx.pointerClient.x = e.clientX;
    ctx.pointerClient.y = e.clientY;
    if (e.buttons !== 0) {
      if (!state.dragging && (Math.abs(e.movementX) + Math.abs(e.movementY) > 0)) {
        // Drag handled by OrbitControls; clear transient hover state.
      }
      state.dragging = true;
      setHover(-1, false);
      canvas.style.cursor = 'grabbing';
      return;
    }
    const idx = pickAt(e.clientX, e.clientY);
    setHover(idx, idx >= 0);
  });

  canvas.addEventListener('pointerdown', (e) => {
    state.downInfo = { x: e.clientX, y: e.clientY, button: e.button };
    state.dragging = false;
    setHover(-1, false);
  });

  window.addEventListener('pointerup', (e) => {
    const d = state.downInfo;
    state.downInfo = null;
    const wasDragging = state.dragging;
    state.dragging = false;
    canvas.style.cursor = state.hovered >= 0 ? 'pointer' : 'grab';
    if (!d) return;
    const moved = Math.hypot(e.clientX - d.x, e.clientY - d.y);
    if (d.button === 0 && moved < 5 && !wasDragging && e.target === canvas && !isTweening()) {
      const idx = pickAt(e.clientX, e.clientY);
      if (idx >= 0) select(idx);
      else if (state.selected >= 0) select(-1);
    }
  });

  canvas.addEventListener('pointerleave', () => {
    if (!state.downInfo) setHover(-1, false);
  });

  canvas.addEventListener('dblclick', (e) => {
    const idx = pickAt(e.clientX, e.clientY);
    if (idx >= 0) select(idx, { focus: true });
    else setView('iso');
  });

  window.addEventListener('resize', () => {
    const W = window.innerWidth, H = window.innerHeight;
    ctx.camera.aspect = W / H;
    ctx.renderer.setSize(W, H);
    refreshViewOffset();
    ctx.labelDirty = true;
  });

  window.addEventListener('keydown', (e) => {
    const t = e.target;
    if (t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA')) {
      if (e.key === 'Escape') t.blur();
      return;
    }
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    switch (e.key) {
      case '1': setView('iso'); break;
      case '2': setView('top'); break;
      case '3': setView('bottom'); break;
      case '4': setView('usb'); break;
      case '5': setView('rear'); break;
      case 'l': case 'L': toggle('labels'); break;
      case 'p': case 'P': toggle('parts'); break;
      case 'x': case 'X': toggle('xray'); break;
      case 'h': case 'H': toggle('hidden'); break;
      case 's': case 'S': screenshot(); break;
      case 'r': case 'R': setView('iso'); break;
      case 'Escape': document.body.classList.remove('show-sidebar'); select(-1); break;
      case '/': {
        e.preventDefault();
        const s = document.getElementById('search');
        if (s) s.focus();
        break;
      }
      default: break;
    }
  });
}

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------
async function init() {
  try {
    validateData();
    setLoader('Reading local board data…', 5);
    await tick(10);

    createScene();
    bindEvents();

    const textures = await loadTextures();
    setLoader('Building board outline & copper stack…', 56);
    await tick(10);
    buildBoard(textures);

    setLoader('Preparing 3D component models…', 68);
    await tick(10);
    buildComponents();

    setLoader('Placing components on footprints…', 88);
    await tick(10);
    bindDock(actions);
    bindIndexUI(actions);
    syncToggles();
    applyVisibility();
    applyXray();
    renderList();
    refreshHighlights();

    // Initial camera
    const params = new URLSearchParams(location.search);
    const wanted = params.get('view');
    const initialView = ['iso', 'top', 'bottom', 'usb', 'rear'].includes(wanted) ? wanted : 'iso';
    ctx.camera.aspect = window.innerWidth / window.innerHeight;
    refreshViewOffset();
    const pose = viewPose(initialView);
    ctx.camera.position.copy(pose.pos);
    ctx.controls.target.copy(pose.target);
    ctx.controls.update();
    state.view = initialView;
    syncViewButtons();

    // Optional deep link: ?ref=U8&focus=0
    const refParam = params.get('ref');
    if (refParam) {
      const idx = ctx.comps.findIndex((c) => c.ref.toLowerCase() === refParam.toLowerCase());
      if (idx >= 0) {
        const doFocus = params.get('focus') !== '0' && !params.has('view');
        select(idx, { focus: doFocus, instant: true });
      }
    }

    // Make sure UI font is ready before revealing
    if (document.fonts && document.fonts.ready) {
      await Promise.race([document.fonts.ready.catch(() => {}), tick(500)]);
    }
    // Warm-up frames
    ctx.renderer.compile(ctx.scene, ctx.camera);
    ctx.renderer.render(ctx.scene, ctx.camera);
    updateLabels();
    setLoader('Ready', 100);
    ctx.ready = true;

    const loaderEl = document.getElementById('loader');
    if (state.capture) {
      if (loaderEl) loaderEl.style.display = 'none';
    } else if (loaderEl) {
      loaderEl.classList.add('done');
      setTimeout(() => { if (loaderEl.parentNode) loaderEl.remove(); }, 700);
    }
    window.__READY = true;
    window.__VIEWER = {
      THREE,
      camera: ctx.camera,
      controls: ctx.controls,
      renderer: ctx.renderer,
      scene: ctx.scene,
      comps: ctx.comps,
      state,
      setView,
      select,
      focusComponent,
      refreshViewOffset,
      safeArea,
      toggle,
    };
    animate();
  } catch (err) {
    console.error(err);
    const loaderEl = document.getElementById('loader');
    if (loaderEl) {
      loaderEl.classList.add('error');
      const step = document.getElementById('loader-step');
      if (step) step.textContent = 'Could not initialise 3D viewer:\n' + (err && err.message ? err.message : String(err));
    }
  }
}

init();
