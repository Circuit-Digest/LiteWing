import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { ctx } from './core.js';

export function createScene() {
  const canvas = document.getElementById('gl');
  const renderer = new THREE.WebGLRenderer({
    canvas, antialias: true, alpha: true, preserveDrawingBuffer: true, powerPreference: 'high-performance',
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.06;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;

  const scene = new THREE.Scene();
  const pmrem = new THREE.PMREMGenerator(renderer);
  const envTexture = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environment = envTexture;
  scene.environmentIntensity = 0.62;

  const camera = new THREE.PerspectiveCamera(34, window.innerWidth / window.innerHeight, 0.5, 1200);

  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.dampingFactor = 0.085;
  controls.rotateSpeed = 0.78;
  controls.zoomSpeed = 0.92;
  controls.panSpeed = 0.85;
  controls.screenSpacePanning = true;
  controls.minDistance = 9;
  controls.maxDistance = 440;
  controls.target.set(0, 0.7, 0);
  controls.addEventListener('change', () => { ctx.labelDirty = true; });

  // Lights
  const keyLight = new THREE.DirectionalLight(0xfff0d6, 2.05);
  keyLight.position.set(58, 135, 74);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.set(2048, 2048);
  keyLight.shadow.camera.left = -86;
  keyLight.shadow.camera.right = 86;
  keyLight.shadow.camera.top = 86;
  keyLight.shadow.camera.bottom = -86;
  keyLight.shadow.camera.near = 20;
  keyLight.shadow.camera.far = 380;
  keyLight.shadow.bias = -0.00025;
  keyLight.shadow.normalBias = 0.08;
  keyLight.shadow.camera.updateProjectionMatrix();
  scene.add(keyLight);

  const fillLight = new THREE.DirectionalLight(0xbcd6ff, 0.42);
  fillLight.position.set(-85, 55, -70);
  scene.add(fillLight);

  const underLight = new THREE.DirectionalLight(0xfff0df, 1.05);
  underLight.position.set(26, -95, 38);
  scene.add(underLight);

  // Soft shadow catcher
  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(900, 900),
    new THREE.ShadowMaterial({ opacity: 0.36, transparent: true, color: 0x000000 })
  );
  ground.rotation.x = -Math.PI / 2;
  ground.position.y = -19;
  ground.receiveShadow = true;
  scene.add(ground);

  Object.assign(ctx, { renderer, scene, camera, controls, canvas, ground });
}
