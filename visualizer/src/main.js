import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { SAMPLE_PARTS, MESH_DOWNLOADS } from './specs.js';
import { initCodeDock, parseSimpleUrdf } from './codePanel.js';

// ROS/CAD world convention: +X forward, +Y left, +Z up
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const container = document.getElementById('canvas-container');
const viewportWrap = document.getElementById('viewport-wrap');
const workspaceEl = document.getElementById('workspace');
const loadingEl = document.getElementById('loading-overlay');
const dropEl = document.getElementById('drop-overlay');
const partTogglesEl = document.getElementById('part-toggles');
const inspectorEl = document.getElementById('inspector-card');
const sampleControlsEl = document.getElementById('sample-controls');

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x090a0d);

const camera = new THREE.PerspectiveCamera(
  42,
  container.clientWidth / Math.max(container.clientHeight, 1),
  0.005,
  150
);
camera.up.set(0, 0, 1);
camera.position.set(1.35, -1.25, 0.92);

// Lightweight renderer: no heavy shadow-map pass, capped pixel ratio, on-demand frames
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'low-power' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
renderer.setSize(container.clientWidth, container.clientHeight);
container.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.1;
controls.target.set(0, 0, 0.25);
controls.minDistance = 0.05;
controls.maxDistance = 40.0;

// Clean 3-point CAD studio lighting (fast, crisp shading)
scene.add(new THREE.HemisphereLight(0xe2e8f0, 0x181b20, 1.15));
const keyLight = new THREE.DirectionalLight(0xffffff, 1.35);
keyLight.position.set(2.5, -2.2, 3.6);
scene.add(keyLight);
const rimLight = new THREE.DirectionalLight(0xff9b54, 0.45);
rimLight.position.set(-2.5, 2.2, 1.6);
scene.add(rimLight);

// Ground grid
const grid = new THREE.GridHelper(8, 32, 0x333945, 0x1a1e26);
grid.rotation.x = Math.PI / 2;
scene.add(grid);

const originAxes = new THREE.AxesHelper(0.2);
originAxes.position.z = 0.002;
scene.add(originAxes);

const modelRoot = new THREE.Group();
const sensorGroup = new THREE.Group();
const nav2Group = new THREE.Group();
const tfGroup = new THREE.Group();
const dimsGroup = new THREE.Group();
scene.add(modelRoot, sensorGroup, nav2Group, tfGroup, dimsGroup);

const stlLoader = new STLLoader();
const CUSTOM_PALETTE = [0xff6b1a, 0x22d3ee, 0xa3e635, 0x94a3b8, 0xfbbf24, 0x60a5fa];

let sceneMode = 'sample';
let sceneObjects = new Map();
let selectedId = null;
let wheelSpeedKmh = 0;
let autoRotate = false;
let animFrameId = null;
let renderQueued = false;

const switchState = {
  wireframe: false,
  grid: true,
  dims: false,
  tf: false,
  spin: false,
  sensors: true,
  nav2: true,
};

function requestRender() {
  if (renderQueued) return;
  renderQueued = true;
  requestAnimationFrame(() => {
    renderQueued = false;
    controls.update();
    renderer.render(scene, camera);
  });
}

function updateAnimLoop() {
  const needsLoop = autoRotate || (sceneMode === 'sample' && wheelSpeedKmh > 0);
  if (needsLoop && !animFrameId) {
    let last = performance.now();
    const tick = (now) => {
      const dt = Math.min((now - last) / 1000, 0.08);
      last = now;
      if (sceneMode === 'sample' && wheelSpeedKmh > 0) {
        const omega = wheelSpeedKmh / 3.6 / 0.125;
        for (const id of ['left_wheel', 'right_wheel']) {
          const e = sceneObjects.get(id);
          if (e) e.object3D.rotation.y += omega * dt;
        }
      }
      controls.update();
      renderer.render(scene, camera);
      if (autoRotate || (sceneMode === 'sample' && wheelSpeedKmh > 0)) {
        animFrameId = requestAnimationFrame(tick);
      } else {
        animFrameId = null;
      }
    };
    animFrameId = requestAnimationFrame(tick);
  }
}

controls.addEventListener('change', requestRender);

function formatDim(meters) {
  if (!Number.isFinite(meters)) return '—';
  return meters < 1.0 ? `${(meters * 1000).toFixed(1)} mm` : `${meters.toFixed(3)} m`;
}

function countTriangles(obj) {
  let tris = 0;
  obj.traverse((c) => {
    if (c.isMesh && c.geometry) {
      tris += c.geometry.index ? c.geometry.index.count / 3 : c.geometry.attributes.position.count / 3;
    }
  });
  return Math.round(tris);
}

function collectMeshes(obj) {
  const list = [];
  obj.traverse((c) => {
    if (c.isMesh) list.push(c);
  });
  return list;
}

// Custom LED Hardware Switch builder
function createHardwareSwitch(containerEl, key, label, onChange) {
  const btn = document.createElement('button');
  btn.type = 'button';
  btn.className = 'hw-switch';
  btn.setAttribute('role', 'switch');
  btn.setAttribute('aria-checked', String(switchState[key]));
  btn.innerHTML = `<span>${label}</span><span class="hw-switch-led"></span>`;
  btn.addEventListener('click', () => {
    switchState[key] = !switchState[key];
    btn.setAttribute('aria-checked', String(switchState[key]));
    onChange(switchState[key]);
    requestRender();
  });
  containerEl.appendChild(btn);
}

// Custom Precision Fader builder
function initFader(faderEl, onValue) {
  const min = Number(faderEl.dataset.min || 0);
  const max = Number(faderEl.dataset.max || 100);
  const fill = faderEl.querySelector('.hw-fader-fill');
  const cap = faderEl.querySelector('.hw-fader-cap');

  function setVal(val) {
    const clamped = Math.max(min, Math.min(max, Math.round(val)));
    const pct = ((clamped - min) / (max - min)) * 100;
    fill.style.width = `${pct}%`;
    cap.style.left = `${pct}%`;
    faderEl.dataset.val = String(clamped);
    onValue(clamped);
  }

  function updateFromEvent(e) {
    const rect = faderEl.getBoundingClientRect();
    const ratio = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
    setVal(min + ratio * (max - min));
  }

  let dragging = false;
  faderEl.addEventListener('pointerdown', (e) => {
    dragging = true;
    faderEl.setPointerCapture(e.pointerId);
    updateFromEvent(e);
  });
  faderEl.addEventListener('pointermove', (e) => {
    if (dragging) updateFromEvent(e);
  });
  faderEl.addEventListener('pointerup', () => { dragging = false; });

  return { setVal };
}

function buildSampleOverlays() {
  sensorGroup.clear();
  nav2Group.clear();
  tfGroup.clear();

  // LiDAR 360° disc
  const disc = new THREE.Mesh(
    new THREE.RingGeometry(0.12, 1.7, 64),
    new THREE.MeshBasicMaterial({ color: 0xff6b1a, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false })
  );
  disc.position.set(0.22, 0, 0.575);
  sensorGroup.add(disc);

  // OAK-D frustum wireframe
  const oakdPivot = new THREE.Group();
  oakdPivot.position.set(0.375, 0, 0.35);
  oakdPivot.rotation.y = (10 * Math.PI) / 180;
  const r = 1.15;
  const hw = r * Math.tan((34.5 * Math.PI) / 180);
  const hh = r * Math.tan((27 * Math.PI) / 180);
  const pts = [
    new THREE.Vector3(0, 0, 0),
    new THREE.Vector3(r, hw, hh),
    new THREE.Vector3(r, -hw, hh),
    new THREE.Vector3(r, -hw, -hh),
    new THREE.Vector3(r, hw, -hh),
  ];
  const idx = [0, 1, 0, 2, 0, 3, 0, 4, 1, 2, 2, 3, 3, 4, 4, 1];
  const pos = [];
  idx.forEach((i) => pos.push(pts[i].x, pts[i].y, pts[i].z));
  const fGeo = new THREE.BufferGeometry();
  fGeo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  oakdPivot.add(new THREE.LineSegments(fGeo, new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.65 })));
  sensorGroup.add(oakdPivot);

  // Nav2 footprint & inflation
  const fpGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0.42, 0.32, 0.004),
    new THREE.Vector3(0.42, -0.32, 0.004),
    new THREE.Vector3(-0.42, -0.32, 0.004),
    new THREE.Vector3(-0.42, 0.32, 0.004),
    new THREE.Vector3(0.42, 0.32, 0.004),
  ]);
  nav2Group.add(new THREE.Line(fpGeo, new THREE.LineBasicMaterial({ color: 0xa3e635 })));
  nav2Group.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.006), 0.52, 0xa3e635, 0.1, 0.06));
  const infMesh = new THREE.Mesh(
    new THREE.RingGeometry(0.84, 1.07, 64),
    new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.1, side: THREE.DoubleSide, depthWrite: false })
  );
  infMesh.position.z = 0.002;
  nav2Group.add(infMesh);

  for (const [x, y, z] of [
    [0, 0, 0.005],
    [0, 0, 0.125],
    [0, 0.278, 0.125],
    [0, -0.278, 0.125],
    [0.22, 0, 0.575],
    [0.375, 0, 0.35],
    [0, 0, 0.21],
  ]) {
    const ax = new THREE.AxesHelper(0.14);
    ax.position.set(x, y, z);
    tfGroup.add(ax);
  }
}

function updateSceneBoundsAndBox() {
  dimsGroup.clear();
  modelRoot.updateMatrixWorld(true);
  const box = new THREE.Box3();
  let count = 0;
  let totalTris = 0;
  for (const entry of sceneObjects.values()) {
    if (entry.object3D.visible) {
      box.expandByObject(entry.object3D);
      totalTris += countTriangles(entry.object3D);
      count += 1;
    }
  }
  document.getElementById('obj-badge').textContent = String(sceneObjects.size).padStart(2, '0');
  document.getElementById('scene-tris').textContent = count ? totalTris.toLocaleString() : '—';

  if (count === 0 || box.isEmpty()) {
    document.getElementById('scene-x').textContent = '—';
    document.getElementById('scene-y').textContent = '—';
    document.getElementById('scene-z').textContent = '—';
    return null;
  }

  const size = new THREE.Vector3();
  box.getSize(size);
  document.getElementById('scene-x').textContent = formatDim(size.x);
  document.getElementById('scene-y').textContent = formatDim(size.y);
  document.getElementById('scene-z').textContent = formatDim(size.z);
  dimsGroup.add(new THREE.Box3Helper(box, 0x22d3ee));
  return box;
}

function fitCameraToBox(box, preset = 'iso') {
  const b = box || updateSceneBoundsAndBox();
  if (!b || b.isEmpty()) return;
  const center = new THREE.Vector3();
  const size = new THREE.Vector3();
  b.getCenter(center);
  b.getSize(size);
  const radius = Math.max(size.length() * 0.5, 0.2);
  const dist = (radius / Math.sin((camera.fov * Math.PI) / 360)) * 1.15;
  const dirs = {
    iso: new THREE.Vector3(0.72, -0.68, 0.48).normalize(),
    front: new THREE.Vector3(1, 0, 0.1).normalize(),
    side: new THREE.Vector3(0, 1, 0.1).normalize(),
    top: new THREE.Vector3(0.001, 0, 1).normalize(),
    rear: new THREE.Vector3(-1, 0, 0.1).normalize(),
  };
  camera.position.copy(center).addScaledVector(dirs[preset] || dirs.iso, dist);
  controls.target.copy(center);
  controls.update();
  requestRender();
}

function renderSidebarList() {
  partTogglesEl.innerHTML = '';
  for (const entry of sceneObjects.values()) {
    const row = document.createElement('div');
    row.className = 'tree-row';
    row.dataset.partId = entry.id;
    if (entry.id === selectedId) row.classList.add('selected');

    const left = document.createElement('div');
    left.className = 'tree-left';
    const pip = document.createElement('span');
    pip.className = 'tree-pip';
    pip.style.background = entry.swatch;
    const name = document.createElement('span');
    name.className = 'tree-name';
    name.textContent = entry.name;
    name.title = entry.name;
    left.append(pip, name);

    const visBtn = document.createElement('button');
    visBtn.type = 'button';
    visBtn.className = `tree-vis ${entry.object3D.visible ? 'on' : ''}`;
    visBtn.textContent = entry.object3D.visible ? 'ON' : 'OFF';
    visBtn.addEventListener('click', (e) => {
      e.stopPropagation();
      entry.object3D.visible = !entry.object3D.visible;
      visBtn.textContent = entry.object3D.visible ? 'ON' : 'OFF';
      visBtn.classList.toggle('on', entry.object3D.visible);
      updateSceneBoundsAndBox();
      requestRender();
    });

    row.addEventListener('click', () => selectObject(entry.id));
    row.append(left, visBtn);
    partTogglesEl.appendChild(row);
  }
}

let codeDockApi = null;

function selectObject(id) {
  selectedId = id;
  for (const [oid, entry] of sceneObjects.entries()) {
    const isSel = oid === id;
    for (const m of entry.meshes) {
      if (m.material && m.material.emissive) {
        m.material.emissive.setHex(isSel ? 0xff6b1a : 0x000000);
        m.material.emissiveIntensity = isSel ? 0.3 : 0;
      }
    }
  }
  document.querySelectorAll('.tree-row').forEach((el) => {
    el.classList.toggle('selected', el.dataset.partId === id);
  });

  const entry = sceneObjects.get(id);
  if (!entry) return;
  entry.object3D.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(entry.object3D);
  const size = new THREE.Vector3();
  box.getSize(size);
  const tris = countTriangles(entry.object3D);

  inspectorEl.innerHTML = `
    <div class="insp-tag">${entry.badge}</div>
    <h3>${entry.name}</h3>
    <p class="insp-desc">${entry.description}</p>
    <div class="metric-grid">
      <div class="metric-cell"><span>DIM X</span><strong class="mono">${formatDim(size.x)}</strong></div>
      <div class="metric-cell"><span>DIM Y</span><strong class="mono">${formatDim(size.y)}</strong></div>
      <div class="metric-cell"><span>DIM Z</span><strong class="mono">${formatDim(size.z)}</strong></div>
      <div class="metric-cell"><span>TRIS</span><strong class="mono">${tris.toLocaleString()}</strong></div>
    </div>
  `;

  if (codeDockApi && sceneMode === 'sample') codeDockApi.focusLink(entry.link);
  requestRender();
}

function resetInspectorOverview() {
  selectedId = null;
  const box = updateSceneBoundsAndBox();
  const size = new THREE.Vector3();
  if (box && !box.isEmpty()) box.getSize(size);
  let tris = 0;
  for (const e of sceneObjects.values()) tris += countTriangles(e.object3D);

  inspectorEl.innerHTML = `
    <div class="insp-tag">${sceneMode === 'sample' ? 'AMR ASSEMBLY' : 'MODEL SCENE'}</div>
    <h3>${sceneMode === 'sample' ? '6-Wheel Differential AMR' : 'Loaded Geometry'}</h3>
    <p class="insp-desc">
      Click any mesh to inspect dimensions &amp; jump to its URDF definition, or drop .stl / .obj / .glb / .gltf / .urdf files into the viewport.
    </p>
    <div class="metric-grid">
      <div class="metric-cell"><span>DIM X</span><strong class="mono">${box ? formatDim(size.x) : '—'}</strong></div>
      <div class="metric-cell"><span>DIM Y</span><strong class="mono">${box ? formatDim(size.y) : '—'}</strong></div>
      <div class="metric-cell"><span>DIM Z</span><strong class="mono">${box ? formatDim(size.z) : '—'}</strong></div>
      <div class="metric-cell"><span>TRIS</span><strong class="mono">${tris ? tris.toLocaleString() : '—'}</strong></div>
    </div>
  `;
  requestRender();
}

function clearScene() {
  modelRoot.clear();
  modelRoot.position.set(0, 0, 0);
  modelRoot.rotation.set(0, 0, 0);
  modelRoot.scale.set(1, 1, 1);
  sceneObjects.clear();
  selectedId = null;
  wheelSpeedKmh = 0;
  sensorGroup.clear();
  nav2Group.clear();
  tfGroup.clear();
  dimsGroup.clear();
  renderSidebarList();
  resetInspectorOverview();
}

function applyCustomTransform({ centerAndGround = false } = {}) {
  if (sceneMode !== 'custom') return;
  const scale = Number(document.getElementById('unit-select').value);
  const up = document.getElementById('up-select').value;
  modelRoot.position.set(0, 0, 0);
  modelRoot.scale.setScalar(scale);
  modelRoot.rotation.set(up === 'y' ? Math.PI / 2 : 0, 0, 0);
  modelRoot.updateMatrixWorld(true);

  if (centerAndGround) {
    const box = new THREE.Box3().setFromObject(modelRoot);
    if (!box.isEmpty()) {
      const center = new THREE.Vector3();
      box.getCenter(center);
      modelRoot.position.set(-center.x, -center.y, -box.min.z);
    }
  }

  document.getElementById('hud-frame').textContent = `${up === 'y' ? 'Y→Z UP' : 'Z-UP'} // SCALE ${scale}×`;
  const box = updateSceneBoundsAndBox();
  if (selectedId) selectObject(selectedId);
  else resetInspectorOverview();
  if (box) fitCameraToBox(box, 'iso');
}

function renderUrdfString(xmlText, filename = 'sandbox.urdf') {
  const items = parseSimpleUrdf(xmlText);
  if (items.length === 0) throw new Error('No <visual> <box>/<cylinder>/<sphere> links found in URDF.');
  clearScene();
  sceneMode = 'custom';
  sampleControlsEl.classList.add('hidden');
  document.getElementById('unit-select').value = '1';
  document.getElementById('up-select').value = 'z';

  items.forEach((it, idx) => {
    const id = `urdf_${idx}_${it.name}`;
    it.mesh.userData.partId = id;
    modelRoot.add(it.mesh);
    sceneObjects.set(id, {
      id,
      name: it.name,
      badge: 'URDF LINK',
      description: `Parsed from ${filename}.`,
      link: it.name,
      object3D: it.mesh,
      basePos: it.mesh.position.clone(),
      explodeOffset: [0, 0, 0],
      swatch: it.color,
      meshes: [it.mesh],
    });
  });

  renderSidebarList();
  applyCustomTransform({ centerAndGround: false });
}

let explodeFaderApi = null;
let speedFaderApi = null;

async function loadSampleModel() {
  clearScene();
  sceneMode = 'sample';
  sampleControlsEl.classList.remove('hidden');
  document.getElementById('unit-select').value = '1';
  document.getElementById('up-select').value = 'z';
  if (explodeFaderApi) explodeFaderApi.setVal(0);
  if (speedFaderApi) speedFaderApi.setVal(0);
  document.getElementById('hud-frame').textContent = 'Z-UP // IDLE (ON-DEMAND)';
  loadingEl.classList.remove('hidden');

  try {
    await Promise.all(
      SAMPLE_PARTS.map(
        (spec) =>
          new Promise((resolve, reject) => {
            stlLoader.load(
              spec.file,
              (geometry) => {
                geometry.computeVertexNormals();
                const material = new THREE.MeshLambertMaterial({
                  color: spec.color,
                  wireframe: switchState.wireframe,
                });
                const mesh = new THREE.Mesh(geometry, material);
                mesh.position.set(...spec.position);
                mesh.rotation.set(...spec.rotation);
                mesh.userData.partId = spec.id;
                modelRoot.add(mesh);

                sceneObjects.set(spec.id, {
                  id: spec.id,
                  name: spec.name,
                  badge: spec.badge,
                  description: spec.description,
                  link: spec.link,
                  object3D: mesh,
                  basePos: new THREE.Vector3(...spec.position),
                  explodeOffset: spec.explodeOffset,
                  swatch: spec.swatch,
                  meshes: [mesh],
                });
                resolve();
              },
              undefined,
              reject
            );
          })
      )
    );

    buildSampleOverlays();
    sensorGroup.visible = switchState.sensors;
    nav2Group.visible = switchState.nav2;
    tfGroup.visible = switchState.tf;
    dimsGroup.visible = switchState.dims;

    renderSidebarList();
    resetInspectorOverview();
    fitCameraToBox(updateSceneBoundsAndBox(), 'iso');
  } catch (err) {
    loadingEl.innerHTML = `<div class="mono" style="color:#ef4444">LOAD ERROR: ${err.message || err}</div>`;
    return;
  }
  loadingEl.classList.add('hidden');
}

async function loadUserFiles(fileList) {
  const files = Array.from(fileList).filter((f) => /\.(stl|obj|gltf|glb|urdf)$/i.test(f.name));
  if (files.length === 0) return;

  // Handle single URDF upload directly via URDF viewer + editor
  if (files.length === 1 && /\.urdf$/i.test(files[0].name)) {
    const txt = await files[0].text();
    if (codeDockApi) codeDockApi.setCustomUrdf(txt, files[0].name);
    try {
      renderUrdfString(txt, files[0].name);
    } catch (err) {
      alert(err.message || String(err));
    }
    return;
  }

  clearScene();
  sceneMode = 'custom';
  sampleControlsEl.classList.add('hidden');
  loadingEl.classList.remove('hidden');

  try {
    for (let i = 0; i < files.length; i += 1) {
      const file = files[i];
      const ext = file.name.split('.').pop().toLowerCase();
      if (ext === 'urdf') continue;
      const id = `custom_${i}_${file.name}`;
      const hex = CUSTOM_PALETTE[i % CUSTOM_PALETTE.length];
      const swatch = `#${hex.toString(16).padStart(6, '0')}`;
      let obj3d;

      if (ext === 'stl') {
        const geo = stlLoader.parse(await file.arrayBuffer());
        geo.computeVertexNormals();
        obj3d = new THREE.Mesh(
          geo,
          new THREE.MeshLambertMaterial({ color: hex, wireframe: switchState.wireframe })
        );
      } else if (ext === 'obj') {
        const { OBJLoader } = await import('three/examples/jsm/loaders/OBJLoader.js');
        obj3d = new OBJLoader().parse(await file.text());
        obj3d.traverse((c) => {
          if (c.isMesh) {
            c.material = new THREE.MeshLambertMaterial({ color: hex, wireframe: switchState.wireframe });
          }
        });
      } else {
        const { GLTFLoader } = await import('three/examples/jsm/loaders/GLTFLoader.js');
        const buf = await file.arrayBuffer();
        const gltf = await new Promise((res, rej) => new GLTFLoader().parse(buf, '', res, rej));
        obj3d = gltf.scene;
        if (files.length === 1) document.getElementById('up-select').value = 'y';
        obj3d.traverse((c) => {
          if (c.isMesh && c.material) c.material.wireframe = switchState.wireframe;
        });
      }

      obj3d.traverse((c) => {
        if (c.isMesh) c.userData.partId = id;
      });
      modelRoot.add(obj3d);
      sceneObjects.set(id, {
        id,
        name: file.name,
        badge: ext.toUpperCase(),
        description: `Imported ${ext.toUpperCase()} geometry (${(file.size / 1024).toFixed(1)} KB).`,
        link: 'custom',
        object3D: obj3d,
        basePos: obj3d.position.clone(),
        explodeOffset: [0, 0, 0],
        swatch,
        meshes: collectMeshes(obj3d),
      });
    }
    renderSidebarList();
    applyCustomTransform({ centerAndGround: true });
    dimsGroup.visible = switchState.dims;
  } catch (err) {
    alert(`Failed to load 3D file: ${err.message || err}`);
  } finally {
    loadingEl.classList.add('hidden');
  }
}

// Init Code Dock
codeDockApi = initCodeDock({ onRenderUrdf: renderUrdfString });

// Build Custom Switches & Faders
const displaySwitchEl = document.getElementById('display-switches');
createHardwareSwitch(displaySwitchEl, 'wireframe', 'WIREFRAME', (on) => {
  for (const e of sceneObjects.values()) for (const m of e.meshes) if (m.material) m.material.wireframe = on;
});
createHardwareSwitch(displaySwitchEl, 'grid', 'METRIC GRID', (on) => { grid.visible = on; });
createHardwareSwitch(displaySwitchEl, 'dims', 'BOUNDING ENVELOPE', (on) => { dimsGroup.visible = on; });
createHardwareSwitch(displaySwitchEl, 'tf', 'URDF TF AXES', (on) => {
  tfGroup.visible = on;
  originAxes.visible = on || sceneMode === 'sample';
});
createHardwareSwitch(displaySwitchEl, 'spin', 'AUTO-ORBIT', (on) => {
  autoRotate = on;
  controls.autoRotate = on;
  controls.autoRotateSpeed = 1.6;
  updateAnimLoop();
});

const sampleSwitchEl = document.getElementById('sample-switches');
createHardwareSwitch(sampleSwitchEl, 'sensors', 'SENSOR FOV', (on) => { sensorGroup.visible = on; });
createHardwareSwitch(sampleSwitchEl, 'nav2', 'NAV2 FOOTPRINT', (on) => { nav2Group.visible = on; });

explodeFaderApi = initFader(document.getElementById('fader-explode'), (val) => {
  document.getElementById('explode-val').textContent = `${val}%`;
  if (sceneMode !== 'sample') return;
  const t = val / 100;
  for (const e of sceneObjects.values()) {
    const [ex, ey, ez] = e.explodeOffset;
    e.object3D.position.set(e.basePos.x + ex * t, e.basePos.y + ey * t, e.basePos.z + ez * t);
  }
  updateSceneBoundsAndBox();
  requestRender();
});

speedFaderApi = initFader(document.getElementById('fader-speed'), (val) => {
  wheelSpeedKmh = val / 10;
  document.getElementById('speed-val').textContent = `${wheelSpeedKmh.toFixed(1)} KM/H`;
  updateAnimLoop();
});

// Layout switcher (3D | SPLIT | CODE)
document.querySelectorAll('[data-layout]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const mode = btn.dataset.layout;
    workspaceEl.classList.remove('layout-3d', 'layout-split', 'layout-code');
    workspaceEl.classList.add(`layout-${mode}`);
    document.querySelectorAll('[data-layout]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    setTimeout(() => {
      const w = container.clientWidth;
      const h = Math.max(container.clientHeight, 1);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
      requestRender();
    }, 10);
  });
});

// Camera presets
document.querySelectorAll('[data-cam]').forEach((btn) => {
  btn.addEventListener('click', () => {
    fitCameraToBox(updateSceneBoundsAndBox(), btn.dataset.cam);
    document.querySelectorAll('[data-cam]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
  });
});
document.getElementById('btn-fit').addEventListener('click', () => fitCameraToBox(updateSceneBoundsAndBox(), 'iso'));

// Exports
const meshLinksEl = document.getElementById('mesh-links');
for (const item of MESH_DOWNLOADS) {
  const a = document.createElement('a');
  a.href = item.href;
  a.download = item.label;
  a.textContent = item.label;
  meshLinksEl.appendChild(a);
}

// Upload & Drag/Drop
const fileInput = document.getElementById('file-input');
document.getElementById('btn-upload').addEventListener('click', () => fileInput.click());
fileInput.addEventListener('change', (e) => {
  if (e.target.files.length) loadUserFiles(e.target.files);
  fileInput.value = '';
});

viewportWrap.addEventListener('dragover', (e) => {
  e.preventDefault();
  dropEl.classList.remove('hidden');
});
viewportWrap.addEventListener('dragleave', (e) => {
  if (e.target === viewportWrap || !viewportWrap.contains(e.relatedTarget)) dropEl.classList.add('hidden');
});
viewportWrap.addEventListener('drop', (e) => {
  e.preventDefault();
  dropEl.classList.add('hidden');
  if (e.dataTransfer?.files?.length) loadUserFiles(e.dataTransfer.files);
});

document.getElementById('btn-reset-sample').addEventListener('click', loadSampleModel);
document.getElementById('btn-clear').addEventListener('click', () => {
  clearScene();
  sceneMode = 'custom';
  sampleControlsEl.classList.add('hidden');
  requestRender();
});

document.getElementById('unit-select').addEventListener('change', () => applyCustomTransform({ centerAndGround: true }));
document.getElementById('up-select').addEventListener('change', () => applyCustomTransform({ centerAndGround: true }));
document.getElementById('btn-center').addEventListener('click', () => {
  if (sceneMode === 'custom') applyCustomTransform({ centerAndGround: true });
  else fitCameraToBox(updateSceneBoundsAndBox(), 'iso');
});

// Raycasting selection
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
let downPos = { x: 0, y: 0 };

renderer.domElement.addEventListener('pointerdown', (e) => { downPos = { x: e.clientX, y: e.clientY }; });
renderer.domElement.addEventListener('pointerup', (e) => {
  if (Math.hypot(e.clientX - downPos.x, e.clientY - downPos.y) > 5) return;
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
  pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointer, camera);
  const hits = raycaster.intersectObjects(modelRoot.children, true);
  if (hits.length > 0 && hits[0].object.userData.partId) selectObject(hits[0].object.userData.partId);
});

window.addEventListener('resize', () => {
  const w = container.clientWidth;
  const h = Math.max(container.clientHeight, 1);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
  requestRender();
});

loadSampleModel();
