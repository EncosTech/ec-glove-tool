// Embeddable live 3D viewer for the glove: the URDF mesh model is driven by
// configured joint angles (V1 calibrated, V2 direction-corrected PDO radians + YAML offsets). The optional
// MediaPipe skeleton is enabled on the V1 pose page. Both pages mount one:
//
//   <script type="importmap">{ "imports": { "three": "/vendor/three.module.js" } }</script>
//   <script type="module">
//     import { createGloveViewer } from '/viz/viewer.js';
//     createGloveViewer(document.getElementById('view3d'));
//   </script>
//
// The container gets position:relative and owns all overlay DOM; sizing tracks
// the container via ResizeObserver. Model configuration and data use
// GET /api/viz/model and /api/viz/state, with a per-viewer glove_type.
import * as THREE from 'three';
import { STLLoader } from '/vendor/addons/loaders/STLLoader.js';
import { OrbitControls } from '/vendor/addons/controls/OrbitControls.js';

// MediaPipe hand landmark connectivity; our pose layout is wrist + 4 per finger
// (mcp/pip/dip/tip), matching the MediaPipe indices 0..20.
const HAND_BONES = [
  [0, 1], [1, 2], [2, 3], [3, 4],
  [0, 5], [5, 6], [6, 7], [7, 8],
  [0, 9], [9, 10], [10, 11], [11, 12],
  [0, 13], [13, 14], [14, 15], [15, 16],
  [0, 17], [17, 18], [18, 19], [19, 20],
  [5, 9], [9, 13], [13, 17],
];

function parseVec(text, fallback = [0, 0, 0]) {
  if (!text) return fallback;
  const parts = text.trim().split(/\s+/).map(Number);
  return parts.length === 3 && parts.every(Number.isFinite) ? parts : fallback;
}

function originToMatrix(originEl) {
  const xyz = parseVec(originEl?.getAttribute('xyz'));
  const rpy = parseVec(originEl?.getAttribute('rpy'));
  const quat = new THREE.Quaternion().setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX'));
  return new THREE.Matrix4().compose(new THREE.Vector3(...xyz), quat, new THREE.Vector3(1, 1, 1));
}

export function createGloveViewer(container, { pollIntervalMs = 33, gloveType = 'v1', modelConfig = null, onLivePose } = {}) {
  container.style.position = 'relative';
  container.style.overflow = 'hidden';

  // Hand geometry at the neutral pose: fingers point +Y, spread along X
  // (index at +X), curl toward -Z. Presets are view DIRECTIONS; the distance
  // is fitted to the model's bounding sphere at click time so the whole glove
  // is always in frame regardless of the panel's aspect ratio.
  const VIEW_DIRS = {
    side: ['侧视', new THREE.Vector3(1, -0.3, 0.12)],
    top: ['俯视', new THREE.Vector3(0, -0.08, 1)],
    iso: ['斜视', new THREE.Vector3(0.75, -0.85, 0.55)],
  };
  let viewCenter = new THREE.Vector3(0.05, -0.045, -0.01);  // neutral-pose hand center
  let viewRadius = 0.12;

  // --- overlay DOM ---------------------------------------------------------
  const overlay = document.createElement('div');
  overlay.style.cssText = 'position:absolute;top:0;left:0;right:0;padding:8px 12px;pointer-events:none;' +
    'font:12px/1.6 Inter,"PingFang SC","Microsoft YaHei",system-ui,sans-serif;color:#9fb0c8;' +
    'background:linear-gradient(#14181fcc,#14181f00);display:flex;justify-content:space-between;gap:12px;';
  const statusEl = document.createElement('span');
  statusEl.textContent = '连接中…';
  const viewBar = document.createElement('span');
  viewBar.style.cssText = 'pointer-events:auto;align-self:flex-start;';
  const legend = document.createElement('span');
  legend.style.cssText = 'text-align:right;white-space:nowrap;';
  const legendMesh = document.createElement('span');
  legendMesh.innerHTML = 'URDF 网格模型<span style="display:inline-block;width:9px;height:9px;border-radius:2px;' +
    'background:#c7d2e0;margin-left:5px;vertical-align:-1px;"></span>';
  // The encoder page reports skeleton:false — the pose overlay is meaningless
  // there, so its legend entry is hidden instead of annotating nothing.
  const legendSkeleton = document.createElement('span');
  legendSkeleton.innerHTML = '　MediaPipe 骨骼<span style="display:inline-block;width:9px;height:9px;' +
    'border-radius:2px;background:#4fc3f7;margin-left:5px;vertical-align:-1px;"></span>';
  legend.append(legendMesh, legendSkeleton);
  overlay.append(statusEl, viewBar, legend);
  const errBox = document.createElement('div');
  errBox.style.cssText = 'position:absolute;left:50%;top:40%;transform:translateX(-50%);color:#ff8a80;' +
    'font:13px/1.6 sans-serif;background:#2a1a1a;border:1px solid #5c2b2b;border-radius:8px;' +
    'padding:12px 16px;display:none;white-space:pre-wrap;';
  container.append(overlay, errBox);

  // --- three.js scene --------------------------------------------------------
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  container.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x14181f);
  const camera = new THREE.PerspectiveCamera(50, 1, 0.001, 10);
  // Z-up world: OrbitControls captures camera.up at construction as its orbit
  // pole axis. With the Y-up default the poles sit at ±Y (straight down the
  // finger axis), so front/wrist views flip and some angles are unreachable.
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, renderer.domElement);

  // Fits the whole model (bounding sphere) using the tighter of the vertical
  // and horizontal FOV, so tall narrow panels frame the glove too.
  function applyView(dir) {
    const halfVertical = THREE.MathUtils.degToRad(camera.fov) / 2;
    const halfHorizontal = Math.atan(Math.tan(halfVertical) * camera.aspect);
    const dist = (viewRadius / Math.sin(Math.min(halfVertical, halfHorizontal))) * 1.12;
    camera.position.copy(viewCenter).addScaledVector(dir.clone().normalize(), dist);
    controls.target.copy(viewCenter);
    controls.update();
  }
  applyView(VIEW_DIRS.side[1]);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x30363f, 1.1));
  const dirLight = new THREE.DirectionalLight(0xffffff, 1.4);
  dirLight.position.set(0.4, -0.5, 0.8);
  scene.add(dirLight);
  const grid = new THREE.GridHelper(0.4, 20, 0x3a4552, 0x262d38);
  grid.rotation.x = Math.PI / 2;  // z-up world
  scene.add(grid);
  scene.add(new THREE.AxesHelper(0.06));

  // One-click camera presets next to the status line. Inline width:auto keeps
  // host pages with a global `button { width: 100% }` rule from stretching
  // these onto separate lines.
  for (const [, [label, dir]] of Object.entries(VIEW_DIRS)) {
    const button = document.createElement('button');
    button.textContent = label;
    button.style.cssText = 'display:inline-block;width:auto;white-space:nowrap;min-height:0;' +
      'font:600 11px/1 sans-serif;color:#c7d2e0;background:#262d38cc;border:1px solid #3a4552;' +
      'border-radius:4px;padding:5px 10px;margin-right:6px;cursor:pointer;';
    button.onclick = () => applyView(dir);
    viewBar.appendChild(button);
  }

  const observer = new ResizeObserver(() => {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  });
  observer.observe(container);

  // --- URDF loading (minimal: fixed + revolute joints, mesh visuals only) ----
  const stlLoader = new STLLoader();
  const geometryCache = new Map();
  function loadGeometry(url) {
    if (!geometryCache.has(url)) {
      geometryCache.set(url, stlLoader.loadAsync(url).then(g => g));
    }
    return geometryCache.get(url);
  }

  let robot = null;          // THREE.Group of the wrist link
  let jointsByName = null;   // name -> {group, origin: Matrix4, axis: Vector3}
  let config = modelConfig;
  const lastAngles = Array(50).fill(0);

  async function loadRobot(urdfUrl) {
    const text = await (await fetch(urdfUrl)).text();
    const xml = new DOMParser().parseFromString(text, 'text/xml');
    if (xml.querySelector('parsererror')) throw new Error('URDF XML 解析失败');

    const linkGroups = new Map();
    const visualJobs = [];
    for (const link of xml.querySelectorAll('link')) {
      const group = new THREE.Group();
      group.name = link.getAttribute('name');
      for (const visual of link.querySelectorAll(':scope > visual')) {
        const meshEl = visual.querySelector('geometry > mesh');
        if (!meshEl) continue;
        const filename = meshEl.getAttribute('filename');
        const scale = parseVec(meshEl.getAttribute('scale'), [1, 1, 1]);
        const matrix = originToMatrix(visual.querySelector('origin'));
        const colorEl = visual.querySelector('material > color');
        const rgba = parseVec(colorEl?.getAttribute('rgba'), [0.78, 0.82, 0.88, 1]);
        const material = new THREE.MeshStandardMaterial({
          color: new THREE.Color(rgba[0], rgba[1], rgba[2]), metalness: 0.15, roughness: 0.75,
        });
        const url = new URL(filename, new URL(urdfUrl, location.origin)).href;
        visualJobs.push(loadGeometry(url).then(geometry => {
          const mesh = new THREE.Mesh(geometry, material);
          mesh.scale.set(...scale);
          mesh.applyMatrix4(matrix);
          group.add(mesh);
        }));
      }
      linkGroups.set(group.name, group);
    }

    const childLinks = new Set();
    const movable = new Map();
    const fixedChain = [];
    for (const joint of xml.querySelectorAll('joint')) {
      const name = joint.getAttribute('name');
      const type = joint.getAttribute('type');
      const parentName = joint.querySelector('parent')?.getAttribute('link');
      const childName = joint.querySelector('child')?.getAttribute('link');
      const parent = linkGroups.get(parentName), child = linkGroups.get(childName);
      if (!parent || !child) continue;
      childLinks.add(childName);
      const origin = originToMatrix(joint.querySelector('origin'));
      parent.add(child);
      if (type === 'revolute' || type === 'continuous') {
        const axis = parseVec(joint.querySelector('axis')?.getAttribute('xyz'), [1, 0, 0]);
        movable.set(name, { group: child, origin, axis: new THREE.Vector3(...axis).normalize() });
      } else {
        fixedChain.push({ group: child, origin });
      }
    }
    await Promise.all(visualJobs);

    // Static placement for fixed joints; movable joints get their pose per frame.
    for (const { group, origin } of fixedChain) group.applyMatrix4(origin);

    let root = null;
    for (const [name, group] of linkGroups) {
      if (!childLinks.has(name)) root = group;
    }
    if (!root) throw new Error('URDF 没有根 link');
    return { root, movable };
  }

  function applyAngles(angles, valid = null) {
    config.joint_names.forEach((name, index) => {
      if ((!valid || valid[index]) && Number.isFinite(angles[index])) lastAngles[index] = angles[index];
      const joint = jointsByName.get(name);
      if (!joint) throw new Error('URDF 缺少关节：' + name);
      const q = new THREE.Quaternion().setFromAxisAngle(joint.axis, lastAngles[index]);
      const m = new THREE.Matrix4().multiplyMatrices(joint.origin, new THREE.Matrix4().makeRotationFromQuaternion(q));
      m.decompose(joint.group.position, joint.group.quaternion, joint.group.scale);
    });
  }

  // --- MediaPipe skeleton overlay --------------------------------------------
  const skeletonPoints = new THREE.Points(
    new THREE.BufferGeometry(),
    new THREE.PointsMaterial({ color: 0x4fc3f7, size: 0.006, sizeAttenuation: true }));
  const skeletonLines = new THREE.LineSegments(
    new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ color: 0x4fc3f7 }));
  skeletonPoints.frustumCulled = skeletonLines.frustumCulled = false;
  skeletonPoints.visible = skeletonLines.visible = false;
  scene.add(skeletonPoints, skeletonLines);

  function updateSkeleton(pose) {
    if (!pose || pose.length !== 63) {
      skeletonPoints.visible = skeletonLines.visible = false;
      return;
    }
    const points = [];
    for (let i = 0; i < 21; ++i) points.push(new THREE.Vector3(pose[3 * i], pose[3 * i + 1], pose[3 * i + 2]));
    skeletonPoints.geometry.setFromPoints(points);
    const linePts = [];
    for (const [a, b] of HAND_BONES) linePts.push(points[a], points[b]);
    skeletonLines.geometry.setFromPoints(linePts);
    skeletonPoints.visible = skeletonLines.visible = true;
  }

  // --- live loop ---------------------------------------------------------------
  let timer = 0;
  let frame = 0;
  let disposed = false;

  async function initialize() {
    try {
      config = config || await (await fetch(`/api/viz/model?glove_type=${encodeURIComponent(gloveType)}`)).json();
      if (!config.ok) throw new Error(config.message);
      legendSkeleton.style.display = config.skeleton ? '' : 'none';
      statusEl.textContent = config.label + ' · 加载模型…';
      const loaded = await loadRobot(config.urdf_url);
      if (disposed) {
        loaded.root.traverse(object => {
          if (object.material) object.material.dispose();
        });
        return;
      }
      robot = loaded.root;
      jointsByName = loaded.movable;
      // Before the first valid sample, show the encoder-zero pose from YAML.
      applyAngles(config.offsets_rad || lastAngles);
      if (config.initial_pose) updateSkeleton(config.initial_pose);
      scene.add(robot);
      const box = new THREE.Box3().setFromObject(robot);
      if (!box.isEmpty()) {
        viewCenter = box.getCenter(new THREE.Vector3());
        viewRadius = box.getBoundingSphere(new THREE.Sphere()).radius || viewRadius;
      }
      applyView(VIEW_DIRS.side[1]);
      poll();
    } catch (error) {
      if (!disposed) {
        statusEl.textContent = '模型加载失败';
        errBox.textContent = error.message;
        errBox.style.display = 'block';
      }
    }
  }

  async function poll() {
    let livePose = null;
    try {
      const state = await (await fetch(`/api/viz/state?glove_type=${encodeURIComponent(gloveType)}&side=${encodeURIComponent(config.side)}`)).json();
      if (disposed) return;
      if (!state.ok) { statusEl.textContent = config.label + ' · ' + (state.message || '等待数据'); return; }
      applyAngles(state.angles || state.angles_calibrated, state.valid);
      updateSkeleton(config.skeleton ? state.pose : null);
      const online = state.valid.filter(Boolean).length;
      if (config.skeleton && online === 50) livePose = state.pose;
      statusEl.textContent = `${config.label} · 编码器在线 ${online}/50`;
    } catch (error) {
      if (!disposed) statusEl.textContent = config.label + ' · 数据读取失败：' + error.message;
    } finally {
      if (!disposed) {
        onLivePose?.(livePose);
        timer = setTimeout(poll, pollIntervalMs);
      }
    }
  }

  function render() {
    if (disposed) return;
    frame = requestAnimationFrame(render);
    controls.update();
    renderer.render(scene, camera);
  }

  initialize();
  render();

  return {
    dispose() {
      disposed = true;
      clearTimeout(timer);
      cancelAnimationFrame(frame);
      observer.disconnect();
      controls.dispose();
      const geometries = new Set();
      const materials = new Set();
      scene.traverse(object => {
        if (object.geometry) geometries.add(object.geometry);
        if (object.material) {
          for (const material of [].concat(object.material)) materials.add(material);
        }
      });
      geometries.forEach(geometry => geometry.dispose());
      materials.forEach(material => material.dispose());
      geometryCache.forEach(promise => promise.then(geometry => geometry.dispose()).catch(() => {}));
      renderer.dispose();
      renderer.domElement.remove();
      overlay.remove();
      errBox.remove();
    },
  };
}
