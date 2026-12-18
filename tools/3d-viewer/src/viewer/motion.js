import * as THREE from 'three';
import { UI_HIDDEN, ctx, rad } from './core.js';

// Camera choreography. Kept in its own module so motion behaviour (tween timing,
// frame clamping) can evolve independently of scene construction and UI wiring.
const camTween = {
  active: false, t: 0, dur: 0.8,
  fromPos: new THREE.Vector3(), toPos: new THREE.Vector3(),
  fromTarget: new THREE.Vector3(), toTarget: new THREE.Vector3(),
};

export function isTweening() {
  return camTween.active;
}

export function safeArea() {
  const W = window.innerWidth, H = window.innerHeight;
  const a = { left: 0, top: 0, right: W, bottom: H, W, H };
  if (UI_HIDDEN) return a;
  const sb = document.getElementById('sidebar');
  if (sb && sb.getClientRects().length > 0) {
    const r = sb.getBoundingClientRect();
    if (r.width > 0) a.left = Math.max(a.left, r.right + 12);
  }
  const insp = document.getElementById('inspector');
  if (insp && !insp.hidden) {
    const r = insp.getBoundingClientRect();
    if (r.width > 0) a.right = Math.min(a.right, r.left - 12);
  }
  a.top = 76;
  const dock = document.querySelector('.dock-wrap');
  if (dock) {
    const r = dock.getBoundingClientRect();
    if (r.height > 0) a.bottom = Math.min(a.bottom, r.top - 10);
  }
  if (a.right - a.left < 260) { a.left = 0; a.right = W; }
  if (a.bottom - a.top < 260) { a.top = 0; a.bottom = H; }
  return a;
}

export function viewPose(name) {
  const { camera } = ctx;
  const H = window.innerHeight;
  const a = safeArea();
  const sw = Math.max(160, a.right - a.left);
  const sh = Math.max(160, a.bottom - a.top);
  const tanV = Math.tan(rad(camera.fov / 2));
  const k = H / (2 * tanV);
  if (name === 'top') {
    const d = k * 106 / Math.min(sw, sh);
    return { target: new THREE.Vector3(0, 0, 0), pos: new THREE.Vector3(0, d, 0.02) };
  }
  if (name === 'bottom') {
    const d = k * 106 / Math.min(sw, sh);
    return { target: new THREE.Vector3(0, 0, 0), pos: new THREE.Vector3(0, -d, 0.02) };
  }
  if (name === 'usb') {
    const d = k * Math.max(112 / sw, 32 / sh);
    const t = new THREE.Vector3(0, 2.0, -4);
    const dir = new THREE.Vector3(0.2, 0.34, -1).normalize();
    return { target: t, pos: t.clone().addScaledVector(dir, d) };
  }
  if (name === 'rear') {
    const d = k * Math.max(112 / sw, 42 / sh);
    const t = new THREE.Vector3(0, 4.2, 2);
    const dir = new THREE.Vector3(-0.2, 0.34, 1).normalize();
    return { target: t, pos: t.clone().addScaledVector(dir, d) };
  }
  const d = k * 118 / Math.min(sw, sh);
  const t = new THREE.Vector3(0, 0.7, 0);
  const dir = new THREE.Vector3(0.55, 0.64, 0.86).normalize();
  return { target: t, pos: t.clone().addScaledVector(dir, d) };
}

export function refreshViewOffset() {
  const { camera } = ctx;
  const W = window.innerWidth, H = window.innerHeight;
  const a = safeArea();
  const cx = (a.left + a.right) / 2;
  const cy = (a.top + a.bottom) / 2;
  const ox = W / 2 - cx;
  const oy = H / 2 - cy;
  if (Math.abs(ox) < 0.5 && Math.abs(oy) < 0.5) {
    if (camera.view && camera.view.enabled) camera.clearViewOffset();
    return;
  }
  // Positive view offsets move the virtual window right/down, which shifts the scene left/up.
  // Negative offsets therefore push the board toward the centre of the unobstructed safe area.
  camera.setViewOffset(W, H, ox, oy, W, H);
}

export function flyTo(pos, target, dur = 0.78) {
  const { camera, controls } = ctx;
  if (dur <= 0) {
    camTween.active = false;
    controls.enabled = true;
    camera.position.copy(pos);
    controls.target.copy(target);
    controls.update();
    ctx.labelDirty = true;
    return;
  }
  camTween.active = true;
  camTween.t = 0;
  camTween.dur = dur;
  camTween.fromPos.copy(camera.position);
  camTween.toPos.copy(pos);
  camTween.fromTarget.copy(controls.target);
  camTween.toTarget.copy(target);
  controls.enabled = false;
}

// Advance camera animation/controls by dt seconds. Returns true when labels
// need to be recomputed this frame (mirrors the original render loop contract).
export function stepCamera(dt) {
  const { camera, controls } = ctx;
  if (camTween.active) {
    camTween.t += dt / camTween.dur;
    const k = Math.min(1, camTween.t);
    const e = k < 0.5 ? 4 * k * k * k : 1 - Math.pow(-2 * k + 2, 3) / 2;
    camera.position.lerpVectors(camTween.fromPos, camTween.toPos, e);
    controls.target.lerpVectors(camTween.fromTarget, camTween.toTarget, e);
    if (k >= 1) {
      camTween.active = false;
      controls.enabled = true;
      controls.update();
    }
    return true;
  }
  return controls.update();
}
