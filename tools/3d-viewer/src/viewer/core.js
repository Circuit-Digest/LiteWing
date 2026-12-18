import * as THREE from 'three';

// Board payload assembled by the pipeline. Data chunks loaded before this bundle
// populate window.LW_DATA (schemaVersion + board/models/textures chunks).
export const DATA = window.LW_DATA || {};
export const params = new URLSearchParams(location.search);
export const UI_HIDDEN = params.get('ui') === '0';

export const state = {
  labels: params.has('labels') ? params.get('labels') !== '0' : !UI_HIDDEN,
  parts: params.get('parts') !== '0',
  xray: params.get('xray') === '1',
  hidden: params.get('hidden') === '1',
  selected: -1,
  hovered: -1,
  view: 'iso',
  filter: 'all',
  search: '',
  dragging: false,
  capture: params.get('capture') === '1',
};

// Mutable runtime context shared between modules (single viewer instance per page).
export const ctx = {
  renderer: null,
  scene: null,
  camera: null,
  controls: null,
  canvas: null,
  ground: null,
  topMat: null,
  botMat: null,
  wallMat: null,
  topMesh: null,
  botMesh: null,
  wallMesh: null,
  componentGroup: null,
  comps: [],
  pickables: [],
  boardPickables: [],
  labelDirty: true,
  ready: false,
  captured: false,
  captureFrames: 0,
  pointerClient: { x: 0, y: 0 },
  actions: {},
};

export const rad = THREE.MathUtils.degToRad;
export const clamp = THREE.MathUtils.clamp;

const meta = DATA.meta || {};
export const KEY_SCORE = meta.label_priority || {};
export const PASSIVE_PATTERN = meta.passive_pattern || '^(R|C)\\d+$';

export function esc(s) {
  return String(s == null ? '' : s).replace(/[&<>"']/g, (ch) => ({
    '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;',
  }[ch]));
}

export const tick = (ms = 16) => new Promise((r) => setTimeout(r, ms));

export function validateData() {
  if (!window.LW_DATA) {
    throw new Error('Missing board data (window.LW_DATA). Rebuild with tools/3d-viewer.');
  }
  if (DATA.schemaVersion !== 1) {
    throw new Error(`Unsupported board data schemaVersion: ${DATA.schemaVersion}`);
  }
  for (const key of ['meta', 'outline', 'textures', 'models', 'components']) {
    if (!DATA[key]) throw new Error(`Board data is missing the "${key}" chunk.`);
  }
  if (!Array.isArray(DATA.components) || !DATA.models || !DATA.textures.top || !DATA.textures.bottom) {
    throw new Error('Board data is malformed. Rebuild with tools/3d-viewer.');
  }
}
