import { PASSIVE_PATTERN, ctx, esc, state } from '../core.js';

const PASSIVE_RE = new RegExp(PASSIVE_PATTERN);
const NAT_RE = /^([A-Za-z]+)(\d+)/;

function naturalCompare(a, b) {
  const ma = a.match(NAT_RE), mb = b.match(NAT_RE);
  if (ma && mb) {
    if (ma[1] !== mb[1]) return ma[1].localeCompare(mb[1]);
    return (+ma[2]) - (+mb[2]);
  }
  return a.localeCompare(b);
}

export function shortFootprint(fp) {
  return String(fp || '')
    .replace(/^USB_C_Receptacle_/, 'USB-C ')
    .replace(/^CONN-TH_2P-P2\.50_XH-2AW$/, 'JST XH 2P')
    .replace(/^Tactile 3x4x2mm TS-A010$/, 'Tactile 3×4×2')
    .replace(/^SW-SMD_MST22D18G2$/, 'MST22D18G2')
    .replace(/^SOT-363_SC-70-6$/, 'SC-70-6')
    .replace(/^SOT-95P237X112-3N$/, 'SOT-23')
    .replace(/^PinHeader_1x06_P2\.54mm_Vertical$/, '1×06 header')
    .replace(/^Conn_01x0(\d)$/, '1×0$1 header')
    .replace(/^SOIC127P600X175-9N$/, 'SOIC-8')
    .replace(/^ESSOP-10_3\.9x4\.9mm_P1\.00mm$/, 'SSOP-10')
    .replace(/^D_SOD-123F$/, 'SOD-123F')
    .replace(/^SOD-123F$/, 'SOD-123F')
    .replace(/^SO-8_3\.9x4\.9mm_P1\.27mm$/, 'SOIC-8')
    .replace(/^C_0603_1608Metric$/, 'C 0603')
    .replace(/^C_0805_2012Metric$/, 'C 0805')
    .replace(/^R_0603_1608Metric$/, 'R 0603')
    .replace(/^LED_0603_1608Metric$/, 'LED 0603');
}

export function renderList() {
  const list = document.getElementById('comp-list');
  if (!list) return;
  const q = state.search.trim().toLowerCase().split(/\s+/).filter(Boolean);
  const rows = [];
  for (const c of ctx.comps) {
    const passive = PASSIVE_RE.test(c.ref);
    if (state.filter === 'active' && passive) continue;
    if (state.filter === 'passive' && !passive) continue;
    if (state.filter === 'hidden' && !c.hidden) continue;
    if (q.length) {
      const hay = `${c.ref} ${c.value} ${c.footprint} ${c.lcsc} ${c.mfr} ${c.manufacturer} ${c.side} ${c.hidden ? 'hidden' : ''}`.toLowerCase();
      if (!q.every((t) => hay.includes(t))) continue;
    }
    rows.push(c);
  }
  rows.sort((a, b) => naturalCompare(a.ref, b.ref));
  list.innerHTML = '';
  const frag = document.createDocumentFragment();
  for (const c of rows) {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'row'
      + (c.side === 'bottom' ? ' bottom' : '')
      + (c.hidden ? ' hidden-model' : '')
      + (c.idx === state.selected ? ' sel' : '')
      + (c.idx === state.hovered ? ' hov' : '');
    btn.dataset.idx = c.idx;
    btn.setAttribute('role', 'option');
    btn.innerHTML = `<span class="row-dot"></span><span class="row-ref">${esc(c.ref)}</span><span class="row-val">${esc(c.value || c.footprint)}</span><span class="row-fp">${esc(shortFootprint(c.footprint))}</span>`;
    frag.appendChild(btn);
  }
  list.appendChild(frag);
  if (!rows.length) {
    const d = document.createElement('div');
    d.className = 'empty-list';
    d.textContent = 'No components match this filter.';
    list.appendChild(d);
  }
  const count = document.getElementById('comp-count');
  if (count) count.textContent = `${rows.length} / ${ctx.comps.length}`;
}

export function syncRowHighlight() {
  document.querySelectorAll('#comp-list .row').forEach((row) => {
    const idx = +row.dataset.idx;
    row.classList.toggle('sel', idx === state.selected);
    row.classList.toggle('hov', idx === state.hovered);
  });
}

export function bindIndexUI(actions) {
  // Component list
  const list = document.getElementById('comp-list');
  if (list) {
    list.addEventListener('click', (e) => {
      const row = e.target.closest('.row');
      if (!row) return;
      document.body.classList.remove('show-sidebar');
      const indexBtn = document.getElementById('btn-index');
      if (indexBtn) indexBtn.setAttribute('aria-expanded', 'false');
      actions.select(+row.dataset.idx, { focus: true });
    });
    list.addEventListener('mouseover', (e) => {
      const row = e.target.closest('.row');
      if (row) actions.setHover(+row.dataset.idx, false);
    });
    list.addEventListener('mouseleave', () => actions.setHover(-1, false));
  }

  // Search
  const search = document.getElementById('search');
  if (search) search.addEventListener('input', () => {
    state.search = search.value;
    renderList();
    syncRowHighlight();
  });

  // Tabs
  const tabs = document.getElementById('tabs');
  if (tabs) tabs.addEventListener('click', (e) => {
    const b = e.target.closest('button[data-filter]');
    if (!b) return;
    state.filter = b.dataset.filter;
    document.querySelectorAll('#tabs button').forEach((x) => x.classList.toggle('active', x === b));
    renderList();
    syncRowHighlight();
  });

  // Narrow-screen index drawer
  const indexBtn = document.getElementById('btn-index');
  if (indexBtn) indexBtn.addEventListener('click', () => {
    const on = document.body.classList.toggle('show-sidebar');
    indexBtn.setAttribute('aria-expanded', on ? 'true' : 'false');
    actions.refreshViewOffset();
  });
}
