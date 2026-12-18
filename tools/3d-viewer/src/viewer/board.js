import * as THREE from 'three';
import { DATA, ctx, state } from './core.js';
import { setLoader } from './ui/overlay.js';

// ---------------------------------------------------------------------------
// Textures
// ---------------------------------------------------------------------------
function loadTexture(url, srgb, aniso) {
  return new Promise((resolve, reject) => {
    new THREE.TextureLoader().load(url, (t) => {
      t.flipY = false;
      t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace;
      t.anisotropy = aniso;
      t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
      t.generateMipmaps = true;
      t.minFilter = THREE.LinearMipmapLinearFilter;
      t.magFilter = THREE.LinearFilter;
      t.needsUpdate = true;
      resolve(t);
    }, undefined, (err) => reject(err));
  });
}

export async function loadTextures() {
  const aniso = Math.min(16, ctx.renderer.capabilities.getMaxAnisotropy());
  const t = DATA.textures;
  const names = ['top', 'bottom'];
  let done = 0;
  const total = names.length * 3;
  const out = { top: {}, bottom: {} };
  const jobs = [];
  for (const side of names) {
    jobs.push(loadTexture(t[side].albedo, true, aniso).then((tex) => {
      out[side].albedo = tex; done++;
      setLoader(`Decoding Gerber textures · ${side} ${'albedo'}`, 8 + (done / total) * 44);
    }));
    jobs.push(loadTexture(t[side].orm, false, aniso).then((tex) => {
      out[side].orm = tex; done++;
      setLoader(`Decoding Gerber textures · ${side} materials`, 8 + (done / total) * 44);
    }));
    jobs.push(loadTexture(t[side].normal, false, aniso).then((tex) => {
      out[side].normal = tex; done++;
      setLoader(`Decoding Gerber textures · ${side} relief`, 8 + (done / total) * 44);
    }));
  }
  await Promise.all(jobs);
  return out;
}

// ---------------------------------------------------------------------------
// Board geometry
// ---------------------------------------------------------------------------
export function buildBoard(textures) {
  const { scene } = ctx;
  const { half, thickness: t, texture_size_mm: size } = DATA.meta;
  const outer = DATA.outline.outer.map(([x, z]) => new THREE.Vector2(x, z));
  const holes = DATA.outline.holes.map((h) => h.map(([x, z]) => new THREE.Vector2(x, z)));
  // ShapeUtils mutates its inputs (drops duplicated closing points), so keep the mutated clones as vertex source.
  const c2 = outer.map((v) => v.clone());
  const h2 = holes.map((h) => h.map((v) => v.clone()));
  const faces = THREE.ShapeUtils.triangulateShape(c2, h2);
  const all = [...c2, ...h2.flat()];

  const uvOf = (x, z) => [(x + half) / size, (z + half) / size];

  function faceGeometry(up) {
    const pos = new Float32Array(all.length * 3);
    const nor = new Float32Array(all.length * 3);
    const uv = new Float32Array(all.length * 2);
    all.forEach((v, i) => {
      const y = up ? 0 : -t;
      pos[i * 3] = v.x; pos[i * 3 + 1] = y; pos[i * 3 + 2] = v.y;
      nor[i * 3 + 1] = up ? 1 : -1;
      const [u, w] = uvOf(v.x, v.y);
      uv[i * 2] = u; uv[i * 2 + 1] = w;
    });
    const idx = [];
    for (const [a, b, c] of faces) {
      const A = all[a], B = all[b], C = all[c];
      const cross2 = (B.x - A.x) * (C.y - A.y) - (B.y - A.y) * (C.x - A.x);
      // CCW in (x,z) gives -Y normal; top face wants +Y, bottom face wants -Y.
      const wantCCW = !up;
      if ((cross2 > 0) === wantCCW) idx.push(a, b, c);
      else idx.push(a, c, b);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.setAttribute('normal', new THREE.BufferAttribute(nor, 3));
    geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
    geo.setIndex(idx);
    return geo;
  }

  const wallPos = [];
  const contours = [DATA.outline.outer, ...DATA.outline.holes];
  for (const contour of contours) {
    for (let i = 0; i < contour.length; i++) {
      const [x1, z1] = contour[i];
      const [x2, z2] = contour[(i + 1) % contour.length];
      wallPos.push(x1, 0, z1, x2, 0, z2, x2, -t, z2, x1, 0, z1, x2, -t, z2, x1, -t, z1);
    }
  }
  const wallGeo = new THREE.BufferGeometry();
  wallGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(wallPos), 3));
  wallGeo.computeVertexNormals();
  wallGeo.computeBoundingSphere();

  const mkMat = (side) => new THREE.MeshStandardMaterial({
    map: textures[side].albedo,
    normalMap: textures[side].normal,
    normalScale: new THREE.Vector2(0.85, 0.85),
    roughnessMap: textures[side].orm,
    metalnessMap: textures[side].orm,
    aoMap: textures[side].orm,
    roughness: 1.0,
    metalness: 1.0,
    envMapIntensity: 0.8,
  });
  ctx.topMat = mkMat('top');
  ctx.botMat = mkMat('bottom');
  ctx.wallMat = new THREE.MeshStandardMaterial({
    color: 0x143a29, roughness: 0.62, metalness: 0.06, envMapIntensity: 0.6, side: THREE.DoubleSide,
  });

  ctx.topMesh = new THREE.Mesh(faceGeometry(true), ctx.topMat);
  ctx.botMesh = new THREE.Mesh(faceGeometry(false), ctx.botMat);
  ctx.wallMesh = new THREE.Mesh(wallGeo, ctx.wallMat);
  for (const m of [ctx.topMesh, ctx.botMesh, ctx.wallMesh]) {
    m.castShadow = true;
    m.receiveShadow = true;
    m.userData.isBoard = true;
    scene.add(m);
    ctx.boardPickables.push(m);
  }
}

export function applyXray() {
  const on = state.xray;
  for (const m of [ctx.topMat, ctx.botMat, ctx.wallMat]) {
    if (!m) continue;
    m.transparent = on;
    m.opacity = on ? 0.3 : 1.0;
    m.depthWrite = !on;
    m.needsUpdate = true;
  }
  for (const m of [ctx.topMesh, ctx.botMesh, ctx.wallMesh]) if (m) m.castShadow = !on;
  if (ctx.ground) ctx.ground.material.opacity = on ? 0.2 : 0.36;
  ctx.labelDirty = true;
}
