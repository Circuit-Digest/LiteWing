import { DATA, ctx, state } from '../core.js';

export function toast(msg) {
  const el = document.getElementById('toast');
  if (!el) return;
  el.textContent = msg;
  el.classList.add('show');
  clearTimeout(toast._t);
  toast._t = setTimeout(() => el.classList.remove('show'), 2200);
}

export function setLoader(text, pct) {
  const step = document.getElementById('loader-step'), bar = document.getElementById('loader-bar');
  if (step) step.textContent = text;
  if (bar) bar.style.width = `${pct}%`;
}

export function screenshot() {
  const { renderer, scene, camera } = ctx;
  renderer.render(scene, camera);
  const url = renderer.domElement.toDataURL('image/png');
  const a = document.createElement('a');
  const stamp = new Date().toISOString().replace(/[:]/g, '-').slice(0, 19);
  const slug = (DATA.meta && DATA.meta.slug) || 'board';
  a.download = `${slug}-${state.view}-${stamp}.png`;
  a.href = url;
  document.body.appendChild(a);
  a.click();
  a.remove();
  toast('Screenshot saved as PNG');
}

export function doCapture() {
  try {
    const { renderer } = ctx;
    const url = renderer.domElement.toDataURL('image/png');
    const img = new Image();
    img.id = 'capture-img';
    img.src = url;
    const app = document.getElementById('app');
    app.insertBefore(img, app.children[1]);
    window.__CAPTURED = true;
  } catch (err) {
    console.error('capture failed', err);
  }
}
