import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { SAMPLE_PARTS, MESH_DOWNLOADS } from './specs.js';

// ROS/CAD world convention: +X forward, +Y left, +Z up
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const container = document.getElementById('canvas-container');
const viewportWrap = document.getElementById('viewport-wrap');
const loadingEl = document.getElementById('loading-overlay');
const dropEl = document.getElementById('drop-overlay');
const partTogglesEl = document.getElementById('part-toggles');
const inspectorEl = document.getElementById('inspector-card');
const sampleControlsEl = document.getElementById('sample-controls');

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0c1117);
scene.fog = new THREE.FogExp2(0x0c1117, 0.04);

const camera = new THREE.PerspectiveCamera(
  45,
  container.clientWidth / Math.max(container.clientHeight, 1),
  0.005,
  200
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
controls.minDistance = 0.05;
controls.maxDistance = 50.0;

// Lighting
scene.add(new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.0));

const keyLight = new THREE.DirectionalLight(0xffffff, 1.8);
keyLight.position.set(2.5, -2.2, 3.8);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.bias = -0.0005;
scene.add(keyLight);

const rimLight = new THREE.DirectionalLight(0x60a5fa, 0.75);
rimLight.position.set(-2.5, 2.5, 1.8);
scene.add(rimLight);

// Floor + Grid
const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(60, 60),
  new THREE.MeshStandardMaterial({ color: 0x0f1620, roughness: 0.92, metalness: 0.05 })
);
floor.receiveShadow = true;
scene.add(floor);

const grid = new THREE.GridHelper(10, 40, 0x334155, 0x1e293b);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.001;
scene.add(grid);

const originAxes = new THREE.AxesHelper(0.22);
originAxes.position.z = 0.002;
scene.add(originAxes);

// Scene groups
const modelRoot = new THREE.Group();
const sensorGroup = new THREE.Group();
const nav2Group = new THREE.Group();
const tfGroup = new THREE.Group();
const dimsGroup = new THREE.Group();
scene.add(modelRoot, sensorGroup, nav2Group, tfGroup, dimsGroup);

// Loaders
const stlLoader = new STLLoader();
const objLoader = new OBJLoader();
const gltfLoader = new GLTFLoader();

const CUSTOM_PALETTE = [0x60a5fa, 0x34d399, 0xfbbf24, 0xf472b6, 0xa78bfa, 0x38bdf8];

let sceneMode = 'sample'; // 'sample' | 'custom'
let sceneObjects = new Map(); // id -> { id, name, badge, description, materialLabel, link, object3D, basePos, explodeOffset, swatch, meshes }
let selectedId = null;
let lidarSweepMesh = null;
let wheelSpeedKmh = 0;

function formatDim(meters) {
  if (!Number.isFinite(meters)) return '—';
  if (meters < 1.0) return `${(meters * 1000).toFixed(1)} mm`;
  return `${meters.toFixed(3)} m`;
}

function countTriangles(obj) {
  let tris = 0;
  obj.traverse((child) => {
    if (child.isMesh && child.geometry) {
      const geo = child.geometry;
      tris += geo.index ? geo.index.count / 3 : geo.attributes.position.count / 3;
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

function buildSampleOverlays() {
  sensorGroup.clear();
  nav2Group.clear();
  tfGroup.clear();

  // LiDAR 360 disc
  const disc = new THREE.Mesh(
    new THREE.RingGeometry(0.12, 1.8, 72),
    new THREE.MeshBasicMaterial({ color: 0xf43f5e, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false })
  );
  disc.position.set(0.22, 0, 0.575);
  sensorGroup.add(disc);

  lidarSweepMesh = new THREE.Mesh(
    new THREE.RingGeometry(0.08, 1.8, 24, 1, 0, Math.PI / 5),
    new THREE.MeshBasicMaterial({ color: 0xfb7185, transparent: true, opacity: 0.26, side: THREE.DoubleSide, depthWrite: false })
  );
  lidarSweepMesh.position.set(0.22, 0, 0.577);
  sensorGroup.add(lidarSweepMesh);

  // OAK-D frustum
  const oakdPivot = new THREE.Group();
  oakdPivot.position.set(0.375, 0, 0.35);
  oakdPivot.rotation.y = (10 * Math.PI) / 180;
  const r = 1.25;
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
  oakdPivot.add(new THREE.LineSegments(fGeo, new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.65 })));
  sensorGroup.add(oakdPivot);

  // Corner ToF cones
  const tofMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.22, depthWrite: false });
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      const cone = new THREE.Mesh(new THREE.ConeGeometry(0.09, 0.45, 16, 1, true), tofMat);
      cone.position.set(sx * 0.56, sy * 0.32, 0.14);
      const dir = new THREE.Vector3(sx * 0.85, sy * 0.5, -0.2).normalize();
      cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), dir);
      sensorGroup.add(cone);
    }
  }

  // Nav2 footprint & inflation
  const fpGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0.42, 0.32, 0.005),
    new THREE.Vector3(0.42, -0.32, 0.005),
    new THREE.Vector3(-0.42, -0.32, 0.005),
    new THREE.Vector3(-0.42, 0.32, 0.005),
    new THREE.Vector3(0.42, 0.32, 0.005),
  ]);
  nav2Group.add(new THREE.Line(fpGeo, new THREE.LineBasicMaterial({ color: 0x10b981 })));
  nav2Group.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.006), 0.55, 0x10b981, 0.12, 0.07));
  const infMesh = new THREE.Mesh(
    new THREE.RingGeometry(0.82, 1.07, 64),
    new THREE.MeshBasicMaterial({ color: 0x3b82f6, transparent: true, opacity: 0.12, side: THREE.DoubleSide, depthWrite: false })
  );
  infMesh.position.z = 0.003;
  nav2Group.add(infMesh);

  // TF Frames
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
}

function updateSceneBoundsAndBox() {
  dimsGroup.clear();
  modelRoot.updateMatrixWorld(true);
  const box = new THREE.Box3();
  let count = 0;
  for (const entry of sceneObjects.values()) {
    if (entry.object3D.visible) {
      box.expandByObject(entry.object3D);
      count += 1;
    }
  }
  document.getElementById('obj-count').textContent = String(sceneObjects.size);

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

  dimsGroup.add(new THREE.Box3Helper(box, 0x38bdf8));
  return box;
}

function fitCameraToBox(box, preset = 'iso') {
  const b = box || updateSceneBoundsAndBox();
  if (!b || b.isEmpty()) return;
  const center = new THREE.Vector3();
  const size = new THREE.Vector3();
  b.getCenter(center);
  b.getSize(size);
  const radius = Math.max(size.length() * 0.5, 0.25);
  const dist = (radius / Math.sin((camera.fov * Math.PI) / 360)) * 1.15;

  const dirs = {
    iso: new THREE.Vector3(0.72, -0.68, 0.48).normalize(),
    front: new THREE.Vector3(1, 0, 0.1).normalize(),
    side: new THREE.Vector3(0, 1, 0.1).normalize(),
    top: new THREE.Vector3(0.001, 0, 1).normalize(),
    rear: new THREE.Vector3(-1, 0, 0.1).normalize(),
  };
  const dir = dirs[preset] || dirs.iso;
  camera.position.copy(center).addScaledVector(dir, dist);
  controls.target.copy(center);
  controls.update();
}

function renderSidebarList() {
  partTogglesEl.innerHTML = '';
  for (const entry of sceneObjects.values()) {
    const row = document.createElement('div');
    row.className = 'part-item';
    row.dataset.partId = entry.id;
    if (entry.id === selectedId) row.classList.add('selected');

    const left = document.createElement('div');
    left.className = 'part-left';
    const swatch = document.createElement('span');
    swatch.className = 'swatch';
    swatch.style.background = entry.swatch;
    const label = document.createElement('span');
    label.textContent = entry.name;
    label.title = entry.name;
    left.append(swatch, label);

    const chk = document.createElement('input');
    chk.type = 'checkbox';
    chk.checked = entry.object3D.visible;
    chk.addEventListener('click', (e) => e.stopPropagation());
    chk.addEventListener('change', () => {
      entry.object3D.visible = chk.checked;
      updateSceneBoundsAndBox();
    });

    row.addEventListener('click', () => selectObject(entry.id));
    row.append(left, chk);
    partTogglesEl.appendChild(row);
  }
}

function selectObject(id) {
  selectedId = id;
  for (const [oid, entry] of sceneObjects.entries()) {
    const isSel = oid === id;
    for (const m of entry.meshes) {
      if (m.material && m.material.emissive) {
        m.material.emissive.setHex(isSel ? 0x1d4ed8 : 0x000000);
        m.material.emissiveIntensity = isSel ? 0.35 : 0;
      }
    }
  }
  document.querySelectorAll('.part-item').forEach((el) => {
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
    <div class="insp-badge">${entry.badge}</div>
    <h3>${entry.name}</h3>
    <p class="insp-desc">${entry.description}</p>
    <div class="kv-grid">
      <div><span>Width (X)</span><strong>${formatDim(size.x)}</strong></div>
      <div><span>Depth (Y)</span><strong>${formatDim(size.y)}</strong></div>
      <div><span>Height (Z)</span><strong>${formatDim(size.z)}</strong></div>
      <div><span>Triangles</span><strong>${tris.toLocaleString()}</strong></div>
    </div>
  `;
}

function resetInspectorOverview() {
  selectedId = null;
  const box = updateSceneBoundsAndBox();
  const size = new THREE.Vector3();
  if (box && !box.isEmpty()) box.getSize(size);
  let totalTris = 0;
  for (const e of sceneObjects.values()) totalTris += countTriangles(e.object3D);

  inspectorEl.innerHTML = `
    <div class="insp-badge">${sceneMode === 'sample' ? 'Sample Assembly' : 'Custom Model'}</div>
    <h3>${sceneMode === 'sample' ? '6-Wheel AMR Assembly' : 'Loaded 3D Scene'}</h3>
    <p class="insp-desc">
      Click any mesh to inspect its dimensions and triangle count, or drag and drop .stl, .obj, .glb, or .gltf files into the viewport.
    </p>
    <div class="kv-grid">
      <div><span>Width (X)</span><strong>${box ? formatDim(size.x) : '—'}</strong></div>
      <div><span>Depth (Y)</span><strong>${box ? formatDim(size.y) : '—'}</strong></div>
      <div><span>Height (Z)</span><strong>${box ? formatDim(size.z) : '—'}</strong></div>
      <div><span>Triangles</span><strong>${totalTris ? totalTris.toLocaleString() : '—'}</strong></div>
    </div>
  `;
}

function clearScene() {
  modelRoot.clear();
  modelRoot.position.set(0, 0, 0);
  modelRoot.rotation.set(0, 0, 0);
  modelRoot.scale.set(1, 1, 1);
  sceneObjects.clear();
  selectedId = null;
  lidarSweepMesh = null;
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

  document.getElementById('hud-frame').textContent =
    `${up === 'y' ? 'Y-Up → Z-Up' : 'Z-Up'} • Scale ${scale}×`;

  const box = updateSceneBoundsAndBox();
  if (selectedId) selectObject(selectedId);
  else resetInspectorOverview();
  if (box) fitCameraToBox(box, 'iso');
}

async function loadSampleModel() {
  clearScene();
  sceneMode = 'sample';
  sampleControlsEl.classList.remove('hidden');
  document.getElementById('unit-select').value = '1';
  document.getElementById('up-select').value = 'z';
  document.getElementById('explode-slider').value = '0';
  document.getElementById('explode-val').textContent = '0%';
  document.getElementById('hud-frame').textContent = 'Z-Up • Metric Grid (0.25 m)';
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
                modelRoot.add(mesh);

                sceneObjects.set(spec.id, {
                  id: spec.id,
                  name: spec.name,
                  badge: spec.badge,
                  description: spec.description,
                  materialLabel: spec.material,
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
    sensorGroup.visible = document.getElementById('chk-sensors').checked;
    nav2Group.visible = document.getElementById('chk-nav2').checked;
    tfGroup.visible = document.getElementById('chk-tf').checked;
    dimsGroup.visible = document.getElementById('chk-dims').checked;

    renderSidebarList();
    resetInspectorOverview();
    fitCameraToBox(updateSceneBoundsAndBox(), 'iso');
  } catch (err) {
    loadingEl.innerHTML = `<div style="color:#f43f5e">Failed to load sample meshes: ${err.message || err}</div>`;
    return;
  }
  loadingEl.classList.add('hidden');
}

async function loadUserFiles(fileList) {
  const files = Array.from(fileList).filter((f) => /\.(stl|obj|gltf|glb)$/i.test(f.name));
  if (files.length === 0) return;

  clearScene();
  sceneMode = 'custom';
  sampleControlsEl.classList.add('hidden');
  loadingEl.classList.remove('hidden');

  const wireframe = document.getElementById('chk-wireframe').checked;

  try {
    for (let i = 0; i < files.length; i += 1) {
      const file = files[i];
      const ext = file.name.split('.').pop().toLowerCase();
      const id = `custom_${i}_${file.name}`;
      const hex = CUSTOM_PALETTE[i % CUSTOM_PALETTE.length];
      const swatch = `#${hex.toString(16).padStart(6, '0')}`;
      let obj3d;

      if (ext === 'stl') {
        const buf = await file.arrayBuffer();
        const geo = stlLoader.parse(buf);
        geo.computeVertexNormals();
        const mat = new THREE.MeshStandardMaterial({
          color: hex,
          metalness: 0.35,
          roughness: 0.48,
          wireframe,
        });
        obj3d = new THREE.Mesh(geo, mat);
      } else if (ext === 'obj') {
        const txt = await file.text();
        obj3d = objLoader.parse(txt);
        obj3d.traverse((c) => {
          if (c.isMesh) {
            c.material = new THREE.MeshStandardMaterial({
              color: hex,
              metalness: 0.3,
              roughness: 0.55,
              wireframe,
            });
          }
        });
      } else {
        const buf = await file.arrayBuffer();
        const gltf = await new Promise((res, rej) => gltfLoader.parse(buf, '', res, rej));
        obj3d = gltf.scene;
        // glTF is Y-up by spec; default Up Axis to Y-Up when loading glb/gltf alone
        if (files.length === 1) document.getElementById('up-select').value = 'y';
        obj3d.traverse((c) => {
          if (c.isMesh && c.material) c.material.wireframe = wireframe;
        });
      }

      obj3d.traverse((c) => {
        if (c.isMesh) {
          c.castShadow = true;
          c.receiveShadow = true;
          c.userData.partId = id;
        }
      });

      modelRoot.add(obj3d);
      sceneObjects.set(id, {
        id,
        name: file.name,
        badge: ext.toUpperCase(),
        description: `Imported local ${ext.toUpperCase()} mesh (${(file.size / 1024).toFixed(1)} KB).`,
        materialLabel: 'Imported mesh',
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
    dimsGroup.visible = document.getElementById('chk-dims').checked;
  } catch (err) {
    alert(`Failed to load 3D file: ${err.message || err}`);
  } finally {
    loadingEl.classList.add('hidden');
  }
}

// Wire mesh export links
const meshLinksEl = document.getElementById('mesh-links');
for (const item of MESH_DOWNLOADS) {
  const a = document.createElement('a');
  a.href = item.href;
  a.download = item.label;
  a.textContent = item.label;
  a.className = 'mono';
  meshLinksEl.appendChild(a);
}

// File upload & drag/drop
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
  if (e.target === viewportWrap || !viewportWrap.contains(e.relatedTarget)) {
    dropEl.classList.add('hidden');
  }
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
});

document.getElementById('unit-select').addEventListener('change', () => applyCustomTransform({ centerAndGround: true }));
document.getElementById('up-select').addEventListener('change', () => applyCustomTransform({ centerAndGround: true }));
document.getElementById('btn-center').addEventListener('click', () => {
  if (sceneMode === 'custom') {
    applyCustomTransform({ centerAndGround: true });
  } else {
    fitCameraToBox(updateSceneBoundsAndBox(), 'iso');
  }
});

// Camera presets
document.querySelectorAll('[data-cam]').forEach((btn) => {
  btn.addEventListener('click', () => {
    fitCameraToBox(updateSceneBoundsAndBox(), btn.dataset.cam);
    document.querySelectorAll('[data-cam]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
  });
});
document.getElementById('btn-fit').addEventListener('click', () => {
  fitCameraToBox(updateSceneBoundsAndBox(), 'iso');
});

// Display controls
document.getElementById('chk-wireframe').addEventListener('change', (e) => {
  for (const entry of sceneObjects.values()) {
    for (const m of entry.meshes) {
      if (m.material) m.material.wireframe = e.target.checked;
    }
  }
});
document.getElementById('chk-grid').addEventListener('change', (e) => {
  grid.visible = e.target.checked;
});
document.getElementById('chk-dims').addEventListener('change', (e) => {
  dimsGroup.visible = e.target.checked;
});
document.getElementById('chk-tf').addEventListener('change', (e) => {
  tfGroup.visible = e.target.checked;
  originAxes.visible = e.target.checked || sceneMode === 'sample';
});
document.getElementById('chk-spin').addEventListener('change', (e) => {
  controls.autoRotate = e.target.checked;
  controls.autoRotateSpeed = 1.6;
});
document.getElementById('chk-sensors').addEventListener('change', (e) => {
  sensorGroup.visible = e.target.checked;
});
document.getElementById('chk-nav2').addEventListener('change', (e) => {
  nav2Group.visible = e.target.checked;
});

const explodeSlider = document.getElementById('explode-slider');
const explodeVal = document.getElementById('explode-val');
explodeSlider.addEventListener('input', () => {
  if (sceneMode !== 'sample') return;
  const t = Number(explodeSlider.value) / 100;
  explodeVal.textContent = `${explodeSlider.value}%`;
  for (const entry of sceneObjects.values()) {
    const [ex, ey, ez] = entry.explodeOffset;
    entry.object3D.position.set(
      entry.basePos.x + ex * t,
      entry.basePos.y + ey * t,
      entry.basePos.z + ez * t
    );
  }
  updateSceneBoundsAndBox();
});

const speedSlider = document.getElementById('speed-slider');
const speedVal = document.getElementById('speed-val');
speedSlider.addEventListener('input', () => {
  wheelSpeedKmh = Number(speedSlider.value) / 10;
  speedVal.textContent = `${wheelSpeedKmh.toFixed(1)} km/h`;
});

// Raycasting selection
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
let downPos = { x: 0, y: 0 };

renderer.domElement.addEventListener('pointerdown', (e) => {
  downPos = { x: e.clientX, y: e.clientY };
});

renderer.domElement.addEventListener('pointerup', (e) => {
  if (Math.hypot(e.clientX - downPos.x, e.clientY - downPos.y) > 5) return;
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
  pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointer, camera);
  const hits = raycaster.intersectObjects(modelRoot.children, true);
  if (hits.length > 0 && hits[0].object.userData.partId) {
    selectObject(hits[0].object.userData.partId);
  }
});

window.addEventListener('resize', () => {
  const w = container.clientWidth;
  const h = Math.max(container.clientHeight, 1);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
});

let lastTime = performance.now();
function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min((now - lastTime) / 1000, 0.1);
  lastTime = now;

  if (lidarSweepMesh && sensorGroup.visible) {
    lidarSweepMesh.rotation.z += dt * 4.5;
  }
  if (sceneMode === 'sample' && wheelSpeedKmh > 0) {
    const omega = wheelSpeedKmh / 3.6 / 0.125;
    for (const id of ['left_wheel', 'right_wheel']) {
      const entry = sceneObjects.get(id);
      if (entry) entry.object3D.rotation.y += omega * dt;
    }
  }

  controls.update();
  renderer.render(scene, camera);
}
requestAnimationFrame(animate);

loadSampleModel();
