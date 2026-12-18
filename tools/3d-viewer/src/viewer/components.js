import * as THREE from 'three';
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';
import { DATA, KEY_SCORE, ctx, rad, state } from './core.js';
import { applyXray } from './board.js';
import { syncToggles } from './ui/dock.js';

// ---------------------------------------------------------------------------
// Component models
// ---------------------------------------------------------------------------
const geometryCache = new Map();
const materialCache = new Map();
const highlightCache = new Map();

function getModelParts(modelKey) {
  if (geometryCache.has(modelKey)) return geometryCache.get(modelKey);
  const model = DATA.models[modelKey];
  if (!model) throw new Error(`Missing model data: ${modelKey}`);
  const byMat = new Map();
  const list = model.type === 'wrl' ? model.shapes : model.meshes;
  for (const sh of list) {
    if (!byMat.has(sh.mat)) byMat.set(sh.mat, []);
    byMat.get(sh.mat).push(sh);
  }
  const crease = model.type === 'wrl' ? 0.52 : 0.62;
  const parts = [];
  for (const [matName, shapes] of byMat) {
    let vcount = 0, icount = 0;
    for (const s of shapes) { vcount += s.p.length / 3; icount += s.idx.length; }
    const pos = new Float32Array(vcount * 3);
    const idx = new Uint32Array(icount);
    let vo = 0, io = 0, base = 0;
    for (const s of shapes) {
      pos.set(s.p, vo);
      vo += s.p.length;
      for (let i = 0; i < s.idx.length; i++) idx[io + i] = s.idx[i] + base;
      io += s.idx.length;
      base += s.p.length / 3;
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setIndex(new THREE.BufferAttribute(idx, 1));
    const creased = toCreasedNormals(g, crease);
    creased.computeBoundingBox();
    creased.computeBoundingSphere();
    parts.push({ matName, geometry: creased });
  }
  geometryCache.set(modelKey, parts);
  return parts;
}

function getMaterial(modelKey, matName, lens) {
  const key = modelKey + '|' + matName + (lens ? '|' + lens : '');
  if (materialCache.has(key)) return materialCache.get(key);
  const model = DATA.models[modelKey];
  const def = model.materials[matName] || { color: [0.6, 0.6, 0.6], metalness: 0.15, roughness: 0.5 };
  const mat = new THREE.MeshStandardMaterial();
  if (lens) {
    mat.color.set(lens);
    mat.metalness = 0.0;
    mat.roughness = 0.26;
    mat.emissive.set(lens);
    mat.emissiveIntensity = 0.32;
  } else if (Array.isArray(def.color)) {
    mat.color.setRGB(def.color[0], def.color[1], def.color[2], THREE.SRGBColorSpace);
    mat.metalness = def.metalness;
    mat.roughness = def.roughness;
  } else {
    mat.color.set(def.color);
    mat.metalness = def.metalness;
    mat.roughness = def.roughness;
  }
  mat.envMapIntensity = 0.95;
  materialCache.set(key, mat);
  return mat;
}

function hlMaterial(base, color, intensity) {
  const key = base.uuid + '|' + color + '|' + intensity;
  if (!highlightCache.has(key)) {
    const m = base.clone();
    m.emissive = new THREE.Color(color);
    m.emissiveIntensity = intensity;
    highlightCache.set(key, m);
  }
  return highlightCache.get(key);
}

export function refreshHighlights() {
  for (const c of ctx.comps) {
    const sel = c.idx === state.selected;
    const hov = c.idx === state.hovered && !sel;
    for (const mesh of c.meshes) {
      const base = mesh.userData.baseMat;
      mesh.material = sel ? hlMaterial(base, 0xffc45c, 0.22) : hov ? hlMaterial(base, 0xd8ffe9, 0.11) : base;
    }
  }
}

export function buildComponents() {
  const componentGroup = new THREE.Group();
  ctx.scene.add(componentGroup);
  ctx.componentGroup = componentGroup;

  const labelLayer = document.getElementById('labels-layer');
  DATA.components.forEach((c, idx) => {
    const parts = getModelParts(c.model);
    const group = new THREE.Group();
    const inner = new THREE.Group();

    // KiCad model transform: (mx,my,mz) -> local kicad (mx*sx+ox, -(my*sy+oy), mz*sz+oz)
    // Our local three coords are (lx, height, ly_kicad), so scale = (sx, sz, sy), offset = (ox, oz, -oy).
    const [ox, oy, oz] = c.offset;
    const [sx, sy, sz] = c.scale;
    inner.scale.set(sx, sz, sy);
    inner.position.set(ox, oz, -oy);

    const meshes = [];
    for (const p of parts) {
      const lens = c.lens && p.matName.startsWith('PLASTIC') && !p.matName.includes('WHITE') ? c.lens : null;
      const mat = getMaterial(c.model, p.matName, lens);
      const mesh = new THREE.Mesh(p.geometry, mat);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.userData.comp = idx;
      mesh.userData.baseMat = mat;
      inner.add(mesh);
      meshes.push(mesh);
      ctx.pickables.push(mesh);
    }
    group.add(inner);
    group.position.set(c.x, c.side === 'bottom' ? -DATA.meta.thickness : 0, c.z);
    group.rotation.y = rad(c.rot);
    if (c.side === 'bottom') group.scale.y = -1;
    componentGroup.add(group);

    const labelEl = document.createElement('div');
    labelEl.className = 'lbl' + (KEY_SCORE[c.ref] != null ? ' major' : '') + (c.hidden ? ' hidden-model' : '');
    labelEl.textContent = c.ref;
    labelLayer.appendChild(labelEl);
    labelEl.style.display = '';
    labelEl.style.visibility = 'hidden';
    const labelW = labelEl.offsetWidth || (c.ref.length * 7 + 16);
    labelEl.style.display = 'none';
    labelEl.style.visibility = '';

    ctx.comps.push({
      ...c, idx, group, inner, meshes, labelEl, labelW,
      visible: true,
      bbox: new THREE.Box3(),
      anchor: new THREE.Vector3(),
      center: new THREE.Vector3(),
      size: 1,
    });
  });

  componentGroup.updateMatrixWorld(true);
  for (const c of ctx.comps) {
    c.bbox.setFromObject(c.group);
    const cx = (c.bbox.min.x + c.bbox.max.x) / 2;
    const cz = (c.bbox.min.z + c.bbox.max.z) / 2;
    if (c.side === 'bottom') c.anchor.set(cx, c.bbox.min.y - 1.2, cz);
    else c.anchor.set(cx, c.bbox.max.y + 1.2, cz);
    c.center.set(cx, (c.bbox.min.y + c.bbox.max.y) / 2, cz);
    c.size = Math.max(c.bbox.max.x - c.bbox.min.x, c.bbox.max.z - c.bbox.min.z);
  }
}

export function applyVisibility() {
  for (const c of ctx.comps) {
    c.visible = state.parts && (!c.hidden || state.hidden);
    c.group.visible = c.visible;
  }
  ctx.labelDirty = true;
}

export function toggle(which) {
  if (which === 'labels') state.labels = !state.labels;
  else if (which === 'parts') { state.parts = !state.parts; applyVisibility(); }
  else if (which === 'xray') { state.xray = !state.xray; applyXray(); }
  else if (which === 'hidden') { state.hidden = !state.hidden; applyVisibility(); }
  syncToggles();
  ctx.labelDirty = true;
}
