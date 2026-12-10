import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { PARTS, MESH_DOWNLOADS } from './specs.js';

// Align Three.js world with ROS/Gazebo convention (+X forward, +Y left, +Z up)
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const container = document.getElementById('canvas-container');
const loadingEl = document.getElementById('loading-overlay');

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0c1117);
scene.fog = new THREE.FogExp2(0x0c1117, 0.06);

const camera = new THREE.PerspectiveCamera(
  45,
  container.clientWidth / Math.max(container.clientHeight, 1),
  0.02,
  50
);
camera.up.set(0, 0, 1);
camera.position.set(1.35, -1.25, 0.95);

const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(container.clientWidth, container.clientHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.15;
container.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.target.set(0, 0, 0.25);
controls.maxPolarAngle = Math.PI * 0.495;
controls.minDistance = 0.45;
controls.maxDistance = 8.0;

// Studio lighting
const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.95);
scene.add(hemi);

const keyLight = new THREE.DirectionalLight(0xffffff, 1.8);
keyLight.position.set(2.5, -2.2, 3.8);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.near = 0.5;
keyLight.shadow.camera.far = 12;
const d = 1.6;
keyLight.shadow.camera.left = -d;
keyLight.shadow.camera.right = d;
keyLight.shadow.camera.top = d;
keyLight.shadow.camera.bottom = -d;
keyLight.shadow.bias = -0.0005;
scene.add(keyLight);

const rimLight = new THREE.DirectionalLight(0x60a5fa, 0.75);
rimLight.position.set(-2.5, 2.5, 1.8);
scene.add(rimLight);

// Ground plane + XY metric grid
const floorGeo = new THREE.PlaneGeometry(20, 20);
const floorMat = new THREE.MeshStandardMaterial({
  color: 0x0f1620,
  roughness: 0.92,
  metalness: 0.05,
});
const floor = new THREE.Mesh(floorGeo, floorMat);
floor.receiveShadow = true;
scene.add(floor);

const grid = new THREE.GridHelper(8, 32, 0x334155, 0x1e293b);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.001;
scene.add(grid);

// World axis at base_footprint (subtle)
const originAxes = new THREE.AxesHelper(0.22);
originAxes.position.z = 0.002;
scene.add(originAxes);

// Groups
const robotGroup = new THREE.Group();
scene.add(robotGroup);

const sensorGroup = new THREE.Group();
const nav2Group = new THREE.Group();
const tfGroup = new THREE.Group();
const dimsGroup = new THREE.Group();
scene.add(sensorGroup, nav2Group, tfGroup, dimsGroup);

// Build Sensor FOV Overlays
let lidarSweepMesh = null;
function buildSensorOverlays() {
  // Unitree 4D LiDAR L2 360-deg disc at Z = 0.575 m
  const discGeo = new THREE.RingGeometry(0.12, 1.8, 72);
  const discMat = new THREE.MeshBasicMaterial({
    color: 0xf43f5e,
    transparent: true,
    opacity: 0.08,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const disc = new THREE.Mesh(discGeo, discMat);
  disc.position.set(0.22, 0, 0.575);
  sensorGroup.add(disc);

  // Rotating LiDAR sweep wedge
  const sweepGeo = new THREE.RingGeometry(0.08, 1.8, 24, 1, 0, Math.PI / 5);
  const sweepMat = new THREE.MeshBasicMaterial({
    color: 0xfb7185,
    transparent: true,
    opacity: 0.26,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  lidarSweepMesh = new THREE.Mesh(sweepGeo, sweepMat);
  lidarSweepMesh.position.set(0.22, 0, 0.577);
  sensorGroup.add(lidarSweepMesh);

  // OAK-D Lite stereo depth frustum (origin: [0.375, 0, 0.35], pitched +10 deg around Y)
  const oakdPivot = new THREE.Group();
  oakdPivot.position.set(0.375, 0, 0.35);
  oakdPivot.rotation.y = (10 * Math.PI) / 180;

  const range = 1.25;
  const hw = range * Math.tan((34.5 * Math.PI) / 180);
  const hh = range * Math.tan((27 * Math.PI) / 180);
  const pts = [
    new THREE.Vector3(0, 0, 0),
    new THREE.Vector3(range, hw, hh),
    new THREE.Vector3(range, -hw, hh),
    new THREE.Vector3(range, -hw, -hh),
    new THREE.Vector3(range, hw, -hh),
  ];
  const lineIndices = [0, 1, 0, 2, 0, 3, 0, 4, 1, 2, 2, 3, 3, 4, 4, 1];
  const linePos = [];
  for (const idx of lineIndices) {
    linePos.push(pts[idx].x, pts[idx].y, pts[idx].z);
  }
  const frustumGeo = new THREE.BufferGeometry();
  frustumGeo.setAttribute('position', new THREE.Float32BufferAttribute(linePos, 3));
  const frustumLines = new THREE.LineSegments(
    frustumGeo,
    new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.65 })
  );
  oakdPivot.add(frustumLines);
  sensorGroup.add(oakdPivot);

  // 4x VL53L1X corner ToF beams
  const tofMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.22,
    depthWrite: false,
  });
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      const cone = new THREE.Mesh(new THREE.ConeGeometry(0.09, 0.45, 16, 1, true), tofMat);
      cone.position.set(sx * 0.56, sy * 0.32, 0.14);
      // Point outward & slightly downward
      const dir = new THREE.Vector3(sx * 0.85, sy * 0.5, -0.2).normalize();
      cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), dir);
      sensorGroup.add(cone);
    }
  }
}

function buildNav2Overlay() {
  // Exact Nav2 rectangular footprint: [±0.42, ±0.32]
  const fpShape = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0.42, 0.32, 0.005),
    new THREE.Vector3(0.42, -0.32, 0.005),
    new THREE.Vector3(-0.42, -0.32, 0.005),
    new THREE.Vector3(-0.42, 0.32, 0.005),
    new THREE.Vector3(0.42, 0.32, 0.005),
  ]);
  const fpLine = new THREE.Line(
    fpShape,
    new THREE.LineBasicMaterial({ color: 0x10b981, linewidth: 2 })
  );
  nav2Group.add(fpLine);

  // Robot direction arrow on floor
  const arrow = new THREE.ArrowHelper(
    new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0, 0, 0.006),
    0.55,
    0x10b981,
    0.12,
    0.07
  );
  nav2Group.add(arrow);

  // Inflation zone ring (approx radius 0.42 + 0.65 = 1.07 m outer contour)
  const infGeo = new THREE.RingGeometry(0.82, 1.07, 64);
  const infMat = new THREE.MeshBasicMaterial({
    color: 0x3b82f6,
    transparent: true,
    opacity: 0.12,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const infMesh = new THREE.Mesh(infGeo, infMat);
  infMesh.position.z = 0.003;
  nav2Group.add(infMesh);
}

function buildTfOverlay() {
  const frames = [
    [0, 0, 0.005],
    [0, 0, 0.125],
    [0, 0.278, 0.125],
    [0, -0.278, 0.125],
    [0.22, 0, 0.575],
    [0.375, 0, 0.35],
    [0, 0, 0.21],
  ];
  for (const [x, y, z] of frames) {
    const ax = new THREE.AxesHelper(0.14);
    ax.position.set(x, y, z);
    tfGroup.add(ax);
  }
  tfGroup.visible = false;
}

function buildDimsOverlay() {
  // 800 x 618 x 607 mm envelope box
  const box = new THREE.Box3(
    new THREE.Vector3(-0.4, -0.309, 0.0),
    new THREE.Vector3(0.4, 0.309, 0.607)
  );
  const helper = new THREE.Box3Helper(box, 0x38bdf8);
  dimsGroup.add(helper);

  // 125 mm ground clearance slab indicator
  const clrGeo = new THREE.BoxGeometry(0.5, 0.35, 0.125);
  const clrEdges = new THREE.EdgesGeometry(clrGeo);
  const clrWire = new THREE.LineSegments(
    clrEdges,
    new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.65 })
  );
  clrWire.position.set(0, 0, 0.0625);
  dimsGroup.add(clrWire);
  dimsGroup.visible = false;
}

buildSensorOverlays();
buildNav2Overlay();
buildTfOverlay();
buildDimsOverlay();

// Load STL parts
const loader = new STLLoader();
const loadedParts = new Map(); // id -> { spec, mesh, basePos }
let selectedId = null;

const partTogglesEl = document.getElementById('part-toggles');
const inspectorEl = document.getElementById('inspector-card');

function updateInspector(spec) {
  if (!spec) return;
  inspectorEl.innerHTML = `
    <div class="insp-badge">${spec.badge}</div>
    <h3>${spec.name}</h3>
    <p class="insp-desc">${spec.description}</p>
    <div class="kv-grid">
      <div><span>Dimensions</span><strong>${spec.dims}</strong></div>
      <div><span>URDF Link</span><strong class="mono">${spec.link}</strong></div>
      <div><span>Material</span><strong>${spec.material}</strong></div>
      <div><span>Mass</span><strong>${spec.mass}</strong></div>
    </div>
  `;
}

function selectPart(id) {
  selectedId = id;
  for (const [pid, entry] of loadedParts.entries()) {
    const isSel = pid === id;
    entry.mesh.material.emissive.setHex(isSel ? 0x1d4ed8 : 0x000000);
    entry.mesh.material.emissiveIntensity = isSel ? 0.38 : 0;
  }
  document.querySelectorAll('.part-item').forEach((el) => {
    el.classList.toggle('selected', el.dataset.partId === id);
  });
  const chosen = loadedParts.get(id);
  if (chosen) updateInspector(chosen.spec);
}

Promise.all(
  PARTS.map(
    (spec) =>
      new Promise((resolve, reject) => {
        loader.load(
          spec.file,
          (geometry) => {
            geometry.computeVertexNormals();
            const material = new THREE.MeshStandardMaterial({
              color: spec.color,
              metalness: spec.metalness,
              roughness: spec.roughness,
            });
            const mesh = new THREE.Mesh(geometry, material);
            mesh.castShadow = true;
            mesh.receiveShadow = true;
            mesh.position.set(...spec.position);
            mesh.rotation.set(...spec.rotation);
            mesh.userData.partId = spec.id;
            robotGroup.add(mesh);

            loadedParts.set(spec.id, {
              spec,
              mesh,
              basePos: new THREE.Vector3(...spec.position),
            });
            resolve();
          },
          undefined,
          reject
        );
      })
  )
)
  .then(() => {
    loadingEl.classList.add('hidden');
  })
  .catch((err) => {
    loadingEl.innerHTML = `<div style="color:#f43f5e">Failed to load CAD meshes: ${err.message || err}</div>`;
  });

// Build Left Sidebar Part Toggles
for (const spec of PARTS) {
  const row = document.createElement('div');
  row.className = 'part-item';
  row.dataset.partId = spec.id;

  const left = document.createElement('div');
  left.className = 'part-left';
  const swatch = document.createElement('span');
  swatch.className = 'swatch';
  swatch.style.background = spec.swatch;
  const label = document.createElement('span');
  label.textContent = spec.name;
  left.append(swatch, label);

  const chk = document.createElement('input');
  chk.type = 'checkbox';
  chk.checked = true;
  chk.addEventListener('click', (e) => e.stopPropagation());
  chk.addEventListener('change', () => {
    const entry = loadedParts.get(spec.id);
    if (entry) entry.mesh.visible = chk.checked;
  });

  row.addEventListener('click', () => selectPart(spec.id));
  row.append(left, chk);
  partTogglesEl.appendChild(row);
}

// Build STL Download Links
const meshLinksEl = document.getElementById('mesh-links');
for (const item of MESH_DOWNLOADS) {
  const a = document.createElement('a');
  a.href = item.href;
  a.download = item.label;
  a.textContent = item.label;
  a.className = 'mono';
  meshLinksEl.appendChild(a);
}

// Camera presets
const CAM_PRESETS = {
  iso: { pos: [1.35, -1.25, 0.95], target: [0, 0, 0.25] },
  front: { pos: [1.65, 0, 0.38], target: [0, 0, 0.28] },
  side: { pos: [0, 1.65, 0.35], target: [0, 0, 0.28] },
  top: { pos: [0.001, 0, 1.95], target: [0, 0, 0.25] },
  rear: { pos: [-1.65, 0, 0.38], target: [0, 0, 0.28] },
};

document.querySelectorAll('[data-cam]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const preset = CAM_PRESETS[btn.dataset.cam];
    if (!preset) return;
    camera.position.set(...preset.pos);
    controls.target.set(...preset.target);
    controls.update();
    document.querySelectorAll('[data-cam]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
  });
});

// Payload mode toggle
const btnEmpty = document.getElementById('btn-empty');
const btnLoaded = document.getElementById('btn-loaded');
const specMassEl = document.getElementById('spec-mass');
btnEmpty.addEventListener('click', () => {
  btnEmpty.classList.add('active');
  btnLoaded.classList.remove('active');
  specMassEl.textContent = '40.2 kg';
});
btnLoaded.addEventListener('click', () => {
  btnLoaded.classList.add('active');
  btnEmpty.classList.remove('active');
  specMassEl.textContent = '80.2 kg (40 kg load)';
});

// Exploded View & Wireframe & Overlays
const explodeSlider = document.getElementById('explode-slider');
const explodeVal = document.getElementById('explode-val');
explodeSlider.addEventListener('input', () => {
  const t = Number(explodeSlider.value) / 100;
  explodeVal.textContent = `${explodeSlider.value}%`;
  for (const entry of loadedParts.values()) {
    const [ex, ey, ez] = entry.spec.explodeOffset;
    entry.mesh.position.set(
      entry.basePos.x + ex * t,
      entry.basePos.y + ey * t,
      entry.basePos.z + ez * t
    );
  }
});

let wheelSpeedKmh = 0;
const speedSlider = document.getElementById('speed-slider');
const speedVal = document.getElementById('speed-val');
speedSlider.addEventListener('input', () => {
  wheelSpeedKmh = Number(speedSlider.value) / 10;
  speedVal.textContent = `${wheelSpeedKmh.toFixed(1)} km/h`;
});

document.getElementById('chk-wireframe').addEventListener('change', (e) => {
  for (const entry of loadedParts.values()) {
    entry.mesh.material.wireframe = e.target.checked;
  }
});
document.getElementById('chk-sensors').addEventListener('change', (e) => {
  sensorGroup.visible = e.target.checked;
});
document.getElementById('chk-nav2').addEventListener('change', (e) => {
  nav2Group.visible = e.target.checked;
});
document.getElementById('chk-tf').addEventListener('change', (e) => {
  tfGroup.visible = e.target.checked;
});
document.getElementById('chk-dims').addEventListener('change', (e) => {
  dimsGroup.visible = e.target.checked;
});

// Click-to-inspect raycasting
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
let downPos = { x: 0, y: 0 };

renderer.domElement.addEventListener('pointerdown', (e) => {
  downPos = { x: e.clientX, y: e.clientY };
});

renderer.domElement.addEventListener('pointerup', (e) => {
  const dist = Math.hypot(e.clientX - downPos.x, e.clientY - downPos.y);
  if (dist > 5) return; // Ignore orbit drag
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
  pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointer, camera);
  const hits = raycaster.intersectObjects(robotGroup.children, false);
  if (hits.length > 0 && hits[0].object.userData.partId) {
    selectPart(hits[0].object.userData.partId);
  }
});

// Responsive resize
window.addEventListener('resize', () => {
  const w = container.clientWidth;
  const h = Math.max(container.clientHeight, 1);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
});

// Animation loop
let lastTime = performance.now();
function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min((now - lastTime) / 1000, 0.1);
  lastTime = now;

  if (lidarSweepMesh && sensorGroup.visible) {
    lidarSweepMesh.rotation.z += dt * 4.5;
  }

  if (wheelSpeedKmh > 0) {
    // v (m/s) = kmh / 3.6; omega = v / R (R = 0.125 m)
    const omega = wheelSpeedKmh / 3.6 / 0.125;
    for (const id of ['left_wheel', 'right_wheel']) {
      const entry = loadedParts.get(id);
      if (entry) entry.mesh.rotation.y += omega * dt;
    }
  }

  controls.update();
  renderer.render(scene, camera);
}
requestAnimationFrame(animate);
