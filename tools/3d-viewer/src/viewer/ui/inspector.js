import { ctx, esc, state } from '../core.js';
import { shortFootprint } from './index-list.js';

function modelFile(key) {
  const name = key.replace(/^(wrl|step):/, '');
  return name + (key.startsWith('wrl:') ? '.wrl' : ' (STEP)');
}

function fmtMm(v) {
  return `${v >= 0 ? '+' : '−'}${Math.abs(v).toFixed(2)}`;
}

export function renderInspector() {
  const insp = document.getElementById('inspector');
  if (!insp) return;
  if (state.selected < 0) { insp.hidden = true; insp.innerHTML = ''; return; }
  const c = ctx.comps[state.selected];
  const rot = ((c.rot % 360) + 360) % 360;
  const rotStr = Number.isInteger(rot) ? String(rot) : rot.toFixed(1);
  insp.hidden = false;
  insp.innerHTML = `
    <div class="insp-top">
      <span class="insp-eyebrow">Selected component</span>
      <button class="icon-btn" id="insp-close" title="Close (Esc)" aria-label="Close inspector">
        <svg width="11" height="11" viewBox="0 0 12 12" fill="none"><path d="M2 2l8 8M10 2l-8 8" stroke="currentColor" stroke-width="1.6" stroke-linecap="round"/></svg>
      </button>
    </div>
    <div class="insp-title">
      <span class="insp-ref">${esc(c.ref)}</span>
      <span class="chip ${c.side}">${c.side === 'bottom' ? 'Bottom' : 'Top'}</span>
      ${c.hidden ? '<span class="chip hid">Hidden model</span>' : ''}
    </div>
    <div class="insp-value">${esc(c.value || c.footprint)}</div>
    <div class="insp-sub">${esc(c.footprint)}</div>
    <div class="insp-grid">
      <div class="insp-cell"><label>Board X · Z (mm)</label><div>${fmtMm(c.x)} · ${fmtMm(c.z)}</div></div>
      <div class="insp-cell"><label>Rotation</label><div>${rotStr}°</div></div>
      <div class="insp-cell"><label>LCSC part</label><div>${esc(c.lcsc || '—')}</div></div>
      <div class="insp-cell"><label>Manufacturer</label><div>${esc(c.manufacturer || '—')}</div></div>
      <div class="insp-cell full"><label>MFR part number</label><div>${esc(c.mfr || '—')}</div></div>
      <div class="insp-cell full"><label>3D model</label><div>${esc(modelFile(c.model))}</div></div>
    </div>
    <div class="insp-actions">
      <button class="btn primary" id="insp-focus">
        <svg width="13" height="13" viewBox="0 0 16 16" fill="none"><circle cx="8" cy="8" r="4.4" stroke="currentColor" stroke-width="1.4"/><path d="M8 1v3M8 12v3M1 8h3M12 8h3" stroke="currentColor" stroke-width="1.4" stroke-linecap="round"/></svg>
        Focus camera
      </button>
      <button class="btn" id="insp-clear">Clear</button>
    </div>`;
  document.getElementById('insp-close').addEventListener('click', () => ctx.actions.select(-1));
  document.getElementById('insp-clear').addEventListener('click', () => ctx.actions.select(-1));
  document.getElementById('insp-focus').addEventListener('click', () => ctx.actions.focusComponent(state.selected));
}

export function updateTooltip(pos) {
  const tt = document.getElementById('tooltip');
  if (!tt) return;
  if (!pos || state.hovered < 0) { tt.hidden = true; return; }
  const c = ctx.comps[state.hovered];
  tt.innerHTML = `<span class="tt-ref">${esc(c.ref)}</span><span class="tt-val">${esc(c.value || c.footprint)}</span><div class="tt-meta">${c.side === 'bottom' ? 'Bottom side' : 'Top side'} · ${esc(shortFootprint(c.footprint))} · click to inspect</div>`;
  tt.hidden = false;
  const w = tt.offsetWidth, h = tt.offsetHeight, W = window.innerWidth, H = window.innerHeight;
  let x = pos.x + 16, y = pos.y + 16;
  if (x + w > W - 8) x = pos.x - w - 14;
  if (y + h > H - 8) y = pos.y - h - 14;
  tt.style.transform = `translate(${Math.round(x)}px, ${Math.round(y)}px)`;
}
