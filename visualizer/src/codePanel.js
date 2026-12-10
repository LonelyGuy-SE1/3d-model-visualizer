import * as THREE from 'three';

const DEFAULT_SANDBOX_URDF = `<?xml version="1.0"?>
<robot name="custom_bot">
  <!-- Edit links/joints below and click RENDER URDF -->
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.14" rpy="0 0 0"/>
      <geometry>
        <box size="0.60 0.42 0.12"/>
      </geometry>
      <material name="gunmetal"><color rgba="0.35 0.38 0.44 1.0"/></material>
    </visual>
  </link>

  <link name="left_wheel">
    <visual>
      <origin xyz="0 0.24 0.10" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="0.10" length="0.05"/>
      </geometry>
      <material name="tire"><color rgba="0.12 0.13 0.16 1.0"/></material>
    </visual>
  </link>

  <link name="right_wheel">
    <visual>
      <origin xyz="0 -0.24 0.10" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="0.10" length="0.05"/>
      </geometry>
      <material name="tire"><color rgba="0.12 0.13 0.16 1.0"/></material>
    </visual>
  </link>

  <link name="lidar_link">
    <visual>
      <origin xyz="0.18 0 0.24" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.04" length="0.06"/>
      </geometry>
      <material name="amber"><color rgba="1.0 0.42 0.10 1.0"/></material>
    </visual>
  </link>
</robot>`;

const CODE_FILES = {
  urdf: { filename: 'amr.urdf.xacro', url: './robot/amr.urdf.xacro', lang: 'xml', content: '' },
  gazebo: { filename: 'gazebo.xacro', url: './robot/gazebo.xacro', lang: 'xml', content: '' },
  nav2: { filename: 'nav2_params.yaml', url: './robot/nav2_params.yaml', lang: 'yaml', content: '' },
  sandbox: { filename: 'sandbox.urdf', url: null, lang: 'xml', content: DEFAULT_SANDBOX_URDF },
};

function escHtml(s) {
  return s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
}

function highlightXml(src) {
  return src
    .split('\n')
    .map((line) => {
      const escaped = escHtml(line);
      if (/^\s*&lt;!--/.test(escaped)) {
        return `<span class="tok-cmt">${escaped}</span>`;
      }
      return escaped.replace(
        /(&lt;\/?)([\w:.-]+)([^&]*?)(\/?&gt;)/g,
        (_, open, tag, attrs, close) => {
          const styledAttrs = attrs.replace(
            /([\w:.-]+)=("[^"]*")/g,
            '<span class="tok-attr">$1</span>=<span class="tok-str">$2</span>'
          );
          return `<span class="tok-tag">${open}${tag}</span>${styledAttrs}<span class="tok-tag">${close}</span>`;
        }
      );
    })
    .join('\n');
}

function highlightYaml(src) {
  return src
    .split('\n')
    .map((line) => {
      const escaped = escHtml(line);
      if (/^\s*#/.test(escaped)) return `<span class="tok-cmt">${escaped}</span>`;
      return escaped
        .replace(/^(\s*[\w.-]+)(:)/, '<span class="tok-attr">$1</span>$2')
        .replace(/("[^"]*")/g, '<span class="tok-str">$1</span>')
        .replace(/\b(-?\d+(?:\.\d+)?)\b/g, '<span class="tok-num">$1</span>');
    })
    .join('\n');
}

export function parseSimpleUrdf(xmlText) {
  const parser = new DOMParser();
  const doc = parser.parseFromString(xmlText, 'application/xml');
  const err = doc.querySelector('parsererror');
  if (err) throw new Error('Invalid URDF XML syntax');

  const materials = new Map();
  doc.querySelectorAll('material[name]').forEach((mat) => {
    const colEl = mat.querySelector('color');
    if (colEl) {
      const rgba = (colEl.getAttribute('rgba') || '0.6 0.6 0.6 1').trim().split(/\s+/).map(Number);
      materials.set(mat.getAttribute('name'), new THREE.Color(rgba[0] ?? 0.6, rgba[1] ?? 0.6, rgba[2] ?? 0.6));
    }
  });

  // Resolve joint transforms relative to parent if simple tree
  const jointsByChild = new Map();
  doc.querySelectorAll('joint').forEach((j) => {
    const child = j.querySelector('child')?.getAttribute('link');
    const parent = j.querySelector('parent')?.getAttribute('link');
    const org = j.querySelector('origin');
    const xyz = (org?.getAttribute('xyz') || '0 0 0').trim().split(/\s+/).map(Number);
    const rpy = (org?.getAttribute('rpy') || '0 0 0').trim().split(/\s+/).map(Number);
    if (child) jointsByChild.set(child, { parent, xyz, rpy });
  });

  const linkPositions = new Map();
  function resolveLinkOrigin(name, depth = 0) {
    if (linkPositions.has(name) || depth > 12) return linkPositions.get(name) || new THREE.Matrix4();
    const j = jointsByChild.get(name);
    const mat = new THREE.Matrix4();
    if (j) {
      const pMat = j.parent ? resolveLinkOrigin(j.parent, depth + 1) : new THREE.Matrix4();
      const euler = new THREE.Euler(j.rpy[0] || 0, j.rpy[1] || 0, j.rpy[2] || 0, 'ZYX');
      const local = new THREE.Matrix4().compose(
        new THREE.Vector3(j.xyz[0] || 0, j.xyz[1] || 0, j.xyz[2] || 0),
        new THREE.Quaternion().setFromEuler(euler),
        new THREE.Vector3(1, 1, 1)
      );
      mat.multiplyMatrices(pMat, local);
    }
    linkPositions.set(name, mat);
    return mat;
  }

  const items = [];
  doc.querySelectorAll('link').forEach((linkEl) => {
    const name = linkEl.getAttribute('name') || 'link';
    const linkMat = resolveLinkOrigin(name);
    linkEl.querySelectorAll('visual').forEach((vis, idx) => {
      const geomEl = vis.querySelector('geometry');
      if (!geomEl) return;
      let geo = null;
      const box = geomEl.querySelector('box');
      const cyl = geomEl.querySelector('cylinder');
      const sph = geomEl.querySelector('sphere');

      if (box) {
        const s = (box.getAttribute('size') || '0.2 0.2 0.2').trim().split(/\s+/).map(Number);
        geo = new THREE.BoxGeometry(s[0] || 0.2, s[1] || 0.2, s[2] || 0.2);
      } else if (cyl) {
        const r = Number(cyl.getAttribute('radius') || 0.05);
        const len = Number(cyl.getAttribute('length') || 0.1);
        geo = new THREE.CylinderGeometry(r, r, len, 28);
        geo.rotateX(Math.PI / 2); // Three cylinder is Y-axis; URDF cylinder is Z-axis
      } else if (sph) {
        const r = Number(sph.getAttribute('radius') || 0.05);
        geo = new THREE.SphereGeometry(r, 20, 16);
      }
      if (!geo) return;

      const matEl = vis.querySelector('material');
      let color = new THREE.Color(0x94a3b8);
      if (matEl) {
        const inlineColor = matEl.querySelector('color');
        if (inlineColor) {
          const rgba = (inlineColor.getAttribute('rgba') || '0.6 0.6 0.6 1').trim().split(/\s+/).map(Number);
          color = new THREE.Color(rgba[0] ?? 0.6, rgba[1] ?? 0.6, rgba[2] ?? 0.6);
        } else if (materials.has(matEl.getAttribute('name'))) {
          color = materials.get(matEl.getAttribute('name')).clone();
        }
      }

      const mesh = new THREE.Mesh(
        geo,
        new THREE.MeshLambertMaterial({ color })
      );

      const org = vis.querySelector('origin');
      const xyz = (org?.getAttribute('xyz') || '0 0 0').trim().split(/\s+/).map(Number);
      const rpy = (org?.getAttribute('rpy') || '0 0 0').trim().split(/\s+/).map(Number);
      const visLocal = new THREE.Matrix4().compose(
        new THREE.Vector3(xyz[0] || 0, xyz[1] || 0, xyz[2] || 0),
        new THREE.Quaternion().setFromEuler(new THREE.Euler(rpy[0] || 0, rpy[1] || 0, rpy[2] || 0, 'ZYX')),
        new THREE.Vector3(1, 1, 1)
      );
      const worldMat = new THREE.Matrix4().multiplyMatrices(linkMat, visLocal);
      mesh.applyMatrix4(worldMat);
      items.push({ name: idx === 0 ? name : `${name}_${idx}`, mesh, color: `#${color.getHexString()}` });
    });
  });
  return items;
}

export function initCodeDock({ onRenderUrdf }) {
  const gutterEl = document.getElementById('code-gutter');
  const viewEl = document.getElementById('code-view');
  const editorEl = document.getElementById('code-editor');
  const btnEdit = document.getElementById('btn-edit-code');
  const btnRender = document.getElementById('btn-render-urdf');
  const btnCopy = document.getElementById('btn-copy-code');
  const btnDl = document.getElementById('btn-dl-code');

  let activeKey = 'urdf';
  let editing = false;

  async function ensureLoaded(key) {
    const entry = CODE_FILES[key];
    if (!entry.content && entry.url) {
      const res = await fetch(entry.url);
      entry.content = res.ok ? await res.text() : `<!-- Unable to load ${entry.filename} -->`;
    }
  }

  function renderCode() {
    const entry = CODE_FILES[activeKey];
    const lines = entry.content.split('\n');
    gutterEl.textContent = lines.map((_, i) => i + 1).join('\n');
    viewEl.innerHTML = entry.lang === 'yaml' ? highlightYaml(entry.content) : highlightXml(entry.content);
    editorEl.value = entry.content;

    const isUrdf = entry.lang === 'xml';
    btnRender.classList.toggle('hidden', !isUrdf);
  }

  async function selectTab(key) {
    activeKey = key;
    document.querySelectorAll('.code-tab').forEach((t) => {
      t.classList.toggle('active', t.dataset.file === key);
    });
    await ensureLoaded(key);
    renderCode();
  }

  document.querySelectorAll('.code-tab').forEach((btn) => {
    btn.addEventListener('click', () => selectTab(btn.dataset.file));
  });

  btnEdit.addEventListener('click', () => {
    editing = !editing;
    btnEdit.textContent = editing ? 'PREVIEW' : 'EDIT';
    btnEdit.classList.toggle('accent', editing);
    viewEl.classList.toggle('hidden', editing);
    editorEl.classList.toggle('hidden', !editing);
    if (!editing) {
      CODE_FILES[activeKey].content = editorEl.value;
      renderCode();
    }
  });

  editorEl.addEventListener('input', () => {
    CODE_FILES[activeKey].content = editorEl.value;
    const count = editorEl.value.split('\n').length;
    gutterEl.textContent = Array.from({ length: count }, (_, i) => i + 1).join('\n');
  });

  btnRender.addEventListener('click', () => {
    const src = editing ? editorEl.value : CODE_FILES[activeKey].content;
    try {
      onRenderUrdf(src, CODE_FILES[activeKey].filename);
    } catch (e) {
      alert(e.message || String(e));
    }
  });

  btnCopy.addEventListener('click', async () => {
    const src = editing ? editorEl.value : CODE_FILES[activeKey].content;
    await navigator.clipboard.writeText(src);
    btnCopy.textContent = 'COPIED';
    setTimeout(() => { btnCopy.textContent = 'COPY'; }, 1200);
  });

  btnDl.addEventListener('click', () => {
    const entry = CODE_FILES[activeKey];
    const blob = new Blob([editing ? editorEl.value : entry.content], { type: 'text/plain' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = entry.filename;
    a.click();
    URL.revokeObjectURL(a.href);
  });

  selectTab('urdf');

  return {
    focusLink(linkName) {
      if (!linkName || linkName === 'custom') return;
      selectTab('urdf').then(() => {
        const lines = CODE_FILES.urdf.content.split('\n');
        const idx = lines.findIndex((l) => l.includes(`name="${linkName}"`) || l.includes(`prefix="${linkName.replace('_wheel_link', '')}"`));
        if (idx >= 0) {
          const lineH = 16.5;
          viewEl.parentElement.scrollTop = Math.max(0, idx * lineH - 40);
        }
      });
    },
    setCustomUrdf(text, filename) {
      CODE_FILES.sandbox.content = text;
      if (filename) CODE_FILES.sandbox.filename = filename;
      selectTab('sandbox');
    },
  };
}
