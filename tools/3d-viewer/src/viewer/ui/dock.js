import { ctx, state } from '../core.js';

export function syncToggles() {
  const set = (id, on) => {
    const el = document.querySelector(id);
    if (el) {
      el.dataset.on = on ? 'true' : 'false';
      el.setAttribute('aria-pressed', on ? 'true' : 'false');
    }
  };
  set('#tgl-labels', state.labels);
  set('#tgl-parts', state.parts);
  set('#tgl-xray', state.xray);
  set('#tgl-hidden', state.hidden);
}

export function syncViewButtons() {
  document.querySelectorAll('#views button').forEach((b) => {
    b.classList.toggle('active', b.dataset.view === state.view);
  });
}

export function bindDock(actions) {
  const views = document.getElementById('views');
  if (views) views.addEventListener('click', (e) => {
    const b = e.target.closest('button[data-view]');
    if (b) actions.setView(b.dataset.view);
  });
  const bind = (id, fn) => {
    const el = document.querySelector(id);
    if (el) el.addEventListener('click', fn);
  };
  bind('#tgl-labels', () => actions.toggle('labels'));
  bind('#tgl-parts', () => actions.toggle('parts'));
  bind('#tgl-xray', () => actions.toggle('xray'));
  bind('#tgl-hidden', () => actions.toggle('hidden'));
  bind('#btn-shot', () => actions.screenshot());

  // Summary counts in the header and hidden badge.
  const comps = ctx.comps;
  const hiddenN = comps.filter((c) => c.hidden).length;
  const partsStat = document.getElementById('stat-parts');
  if (partsStat) partsStat.textContent = String(comps.length);
  const partsLabel = document.getElementById('stat-parts-label');
  if (partsLabel) partsLabel.textContent = hiddenN ? `${comps.length - hiddenN} shown · ${hiddenN} hidden` : 'Placed parts';
  const hiddenCount = document.getElementById('hidden-count');
  if (hiddenCount) hiddenCount.textContent = String(hiddenN);
}
