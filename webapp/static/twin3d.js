// CSE Chess - the machine in 3D (three.js), live from game_server.py's /api/pose/events.
// Same model and geometry as the old dashboard's digital twin, restyled for the CSE Chess palette.
// Scene frame = Blender's = mat (x, -y, h) in mm, Z up.
// window.CSETwin.mount(el, { pickable, onPick }) -> Promise<{ setView(v), destroy() }>
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';

const S = v => new THREE.Vector3(v[0], -v[1], v[2]);
let assets = null;                      // { meta, bin } shared by every mount
function loadAssets() {
  if (!assets) {
    assets = Promise.all([
      fetch('/twin/scene.json', { cache: 'no-store' }).then(r => { if (!r.ok) throw new Error('3D model missing (scene ' + r.status + ')'); return r.json(); }),
      fetch('/twin/scene.bin', { cache: 'no-store' }).then(r => { if (!r.ok) throw new Error('3D model missing (mesh ' + r.status + ')'); return r.arrayBuffer(); }),
    ]).then(([meta, bin]) => ({ meta, bin }));
    assets.catch(() => { assets = null; });
  }
  return assets;
}
function cssVar(name, fallback) {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return v || fallback;
}
function hexColor(v) { try { return new THREE.Color(v.length === 9 ? v.slice(0, 7) : v); } catch (e) { return new THREE.Color('#888'); } }

function material(rgb) {
  const [r, g, b] = rgb, lum = (r + g + b) / 3;
  let metalness = 0.2, roughness = 0.6;
  if (lum > 0.6) { metalness = 0.8; roughness = 0.32; }
  else if (lum > 0.45) { metalness = 0.5; roughness = 0.45; }
  else if (lum < 0.2) { metalness = 0.3; roughness = 0.5; }
  if (r > 0.8 && g < 0.45) { metalness = 0.0; roughness = 0.42; }
  if (g > r + 0.2) { metalness = 0.1; roughness = 0.55; }
  return new THREE.MeshStandardMaterial({ color: new THREE.Color().setRGB(r, g, b), metalness, roughness, flatShading: true, side: THREE.DoubleSide });
}
function textTexture(text, { color = '#fff', size = 64, weight = 600, bg = null, w = 128, h = 64 } = {}) {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const g = c.getContext('2d');
  if (bg) { g.fillStyle = bg; g.beginPath(); g.roundRect(2, 2, w - 4, h - 4, h / 2.4); g.fill(); }
  g.fillStyle = color;
  g.font = `${weight} ${size}px Geist, system-ui, -apple-system, Segoe UI, sans-serif`;
  g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText(text, w / 2, h / 2 + 2);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

// ───── chess pieces (turned on a lathe; the knight's head is an extruded profile). Sizes in mm for 50 mm squares.
const arc = (cz, r, a0, a1, n = 10) => Array.from({ length: n + 1 }, (_, i) => { const a = (a0 + (a1 - a0) * i / n) * Math.PI / 180; return [r * Math.cos(a), cz + r * Math.sin(a)]; });
const BASE = [[0, 0], [16, 0], [16.5, 1.5], [16, 3.5], [14, 5], [14, 7.5], [11.5, 9.5]];
const PROFILES = {
  p: [...BASE, [7.5, 12], [5.5, 21], [9, 22.5], [9, 24.5], [5.5, 25.5], ...arc(32.5, 8, -62, 90)],
  r: [...BASE, [10, 13], [9, 33], [11.5, 35], [11.5, 37.5], [10, 38.5], [12, 40], [12, 48], [8.5, 48], [8.5, 45], [0, 45]],
  b: [...BASE, [7, 13], [5, 33], [9.5, 34.5], [9.5, 36.5], [5.5, 37.5], ...arc(45, 8.5, -55, 62, 8), [3.5, 54.5], ...arc(57.5, 3, -70, 90, 6)],
  q: [...BASE, [8, 13], [5.5, 38], [10.5, 40], [10.5, 42.5], [6.5, 43.5], [9, 50], [12, 57], [10.5, 58], [7.5, 57], [6, 59], ...arc(62.5, 3.6, -60, 90, 6)],
  k: [...BASE, [8.5, 13], [6, 40], [11, 42], [11, 44.5], [7, 45.5], [9.5, 53], [11.5, 59], [9.5, 60.5], [0, 60.5]],
  n: [...BASE, [11.5, 13], [0, 13]],
};
const pieceGeo = {};
function geoFor(t) {
  if (pieceGeo[t]) return pieceGeo[t];
  const parts = [];
  const lathe = new THREE.LatheGeometry(PROFILES[t].map(([r, h]) => new THREE.Vector2(Math.max(0, r), h)), 40);
  lathe.rotateX(Math.PI / 2);                 // lathe axis Y -> scene Z (up)
  parts.push(lathe);
  if (t === 'n') {
    const sh = new THREE.Shape();             // u = forward, v = up
    [[-10, 12], [9, 12], [8, 20], [5, 25], [13, 30], [15.5, 36], [13, 40], [5, 44], [1, 51], [-2, 46], [-6, 47], [-11, 40], [-13, 28]].forEach(([u, v], i) => i ? sh.lineTo(u, v) : sh.moveTo(u, v));
    sh.closePath();
    const head = new THREE.ExtrudeGeometry(sh, { depth: 10, bevelEnabled: true, bevelThickness: 2, bevelSize: 1.6, bevelSegments: 3, curveSegments: 6 });
    head.translate(0, 0, -5);                 // centre the thickness
    head.rotateX(Math.PI / 2);                // v -> Z up, depth -> -Y
    head.rotateZ(Math.PI / 2);                // forward u -> +Y
    parts.push(head);
  }
  if (t === 'k') {
    const a = new THREE.BoxGeometry(4.2, 4.2, 14); a.translate(0, 0, 66.5);
    const b = new THREE.BoxGeometry(11, 4.2, 4.2); b.translate(0, 0, 67.5);
    parts.push(a, b);
  }
  return (pieceGeo[t] = parts);
}
const PIECE_MAT = {
  w: new THREE.MeshStandardMaterial({ color: 0xf2e4cf, roughness: 0.38, metalness: 0.02 }),
  b: new THREE.MeshStandardMaterial({ color: 0x2b211c, roughness: 0.3, metalness: 0.08 }),
};
function makePiece(ch) {
  const t = ch.toLowerCase(), side = ch === t ? 'b' : 'w', g = new THREE.Group();
  for (const geo of geoFor(t)) { const m = new THREE.Mesh(geo, PIECE_MAT[side]); m.castShadow = m.receiveShadow = true; g.add(m); }
  g.userData.ch = ch;
  return g;
}
function fenSquares(fen) {
  const out = new Map(), rows = (fen || '').split(' ')[0].split('/');
  if (rows.length !== 8) return out;
  rows.forEach((r, i) => { let f = 0; for (const c of r) { if (/\d/.test(c)) f += +c; else { out.set('abcdefgh'[f] + (8 - i), c); f++; } } });
  return out;
}

async function mount(el, opts = {}) {
  const { meta, bin } = await loadAssets();
  let info = null;
  try { info = await fetch('/api/twin/info', { cache: 'no-store' }).then(r => r.ok ? r.json() : null); } catch (e) { /* older server */ }
  const cell = meta.grid.cell, cols = meta.grid.cols, rows = meta.grid.rows, boardCols = meta.grid.board_cols;
  const cellInfo = new Map();
  for (const c of (info && info.cells) || []) cellInfo.set(c.col + ',' + c.row, c);

  const pal = () => ({
    scene: hexColor(cssVar('--scene', '#f3e9df')),
    accent: hexColor(cssVar('--accent', '#f9a66c')),
    accentInk: hexColor(cssVar('--accent-ink', '#b3541a')),
    ink: cssVar('--ink-2', '#5d4c3f'), muted: cssVar('--ink-muted', '#7a6a5c'),
    axisX: hexColor(cssVar('--axis-x', '#3567b8')),
  });
  let P = pal();
  const lineMats = [];
  const fatLine = (color, width, dashed = false, opacity = 1) => {
    const m = new LineMaterial({ color, linewidth: width, dashed, dashSize: 14, gapSize: 9, transparent: true, opacity, worldUnits: false });
    lineMats.push(m);
    return m;
  };

  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.setClearColor(0x000000, 0);
  el.prepend(renderer.domElement);

  const scene = new THREE.Scene();
  scene.fog = new THREE.Fog(P.scene, 4200, 11000);
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.6;

  const camera = new THREE.PerspectiveCamera(32, 1, 10, 40000);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.09;
  controls.minDistance = 150;
  controls.maxDistance = 7000;
  controls.maxPolarAngle = Math.PI * 0.56;
  let tween = null, view = 'front', followLast = null;
  controls.addEventListener('start', () => { tween = null; });

  scene.add(new THREE.HemisphereLight(0xfff4ea, 0x6b5546, 0.85));
  const key = new THREE.DirectionalLight(0xfff1e2, 2.3);
  key.position.set(1300, -1900, 2600);
  key.target.position.set(300, -205, 0);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  Object.assign(key.shadow.camera, { left: -1100, right: 1100, top: 1100, bottom: -1100, near: 500, far: 6500 });
  key.shadow.bias = -0.0003;
  key.shadow.normalBias = 1.2;
  scene.add(key, key.target);
  const rim = new THREE.DirectionalLight(0xffd2b0, 0.6);
  rim.position.set(-1500, 1600, 1200);
  scene.add(rim);

  // the machine: static frame + moving groups
  const groups = {}, shown = {}, rig = {};
  for (const g of ['bridge', 'carriage', 'zslide']) { groups[g] = new THREE.Group(); shown[g] = new THREE.Vector3(); scene.add(groups[g]); }
  const mats = new Map();
  for (const m of meta.meshes) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(bin, m.pos[0], m.pos[1]), 3));
    geo.setIndex(new THREE.BufferAttribute(new Uint32Array(bin, m.idx[0], m.idx[1]), 1));
    geo.computeBoundingSphere();
    const k = m.color.join(',');
    if (!mats.has(k)) mats.set(k, material(m.color));
    const mesh = new THREE.Mesh(geo, mats.get(k));
    mesh.castShadow = mesh.receiveShadow = true;
    if (m.rig && meta.gripper) {
      const side = m.rig.slice(-1), kind = m.rig.slice(0, -1);
      const pv = meta.gripper.pivots[kind === 'servo_gea' ? 'servo' : kind === 'crank' ? 'A' + side : kind === 'rocker' ? 'B' + side : null];
      const holder = new THREE.Group();
      if (pv) { holder.position.set(0, pv[0], pv[1]); mesh.position.set(0, -pv[0], -pv[1]); }
      holder.add(mesh);
      rig[m.rig] = holder;
      groups.zslide.add(holder);
    } else (groups[m.group] || scene).add(mesh);
  }
  const alu = material(meta.frame.color || [0.74, 0.75, 0.77]);
  for (const b of meta.boxes) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(...b.size), alu);
    mesh.position.set(...b.centre);
    mesh.castShadow = mesh.receiveShadow = true;
    scene.add(mesh);
  }

  // mat, table, floor
  const loader = new THREE.TextureLoader();
  const [x0, y0, x1, y1] = meta.mat.rect;
  const matTex = loader.load('/twin/' + meta.mat.image);
  matTex.colorSpace = THREE.SRGBColorSpace;
  matTex.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const matPlane = new THREE.Mesh(new THREE.PlaneGeometry(x1 - x0, y1 - y0), new THREE.MeshStandardMaterial({ map: matTex, roughness: 0.92, metalness: 0 }));
  matPlane.position.set((x0 + x1) / 2, -(y0 + y1) / 2, 0.1);
  matPlane.receiveShadow = true;
  scene.add(matPlane);
  const [tx0, ty0, tx1, ty1] = meta.table;
  const wood = new THREE.MeshStandardMaterial({ color: 0xc89a72, roughness: 0.62, metalness: 0.02 });
  const top = new THREE.Mesh(new THREE.BoxGeometry(tx1 - tx0, ty1 - ty0, 28), wood);
  top.position.set((tx0 + tx1) / 2, -(ty0 + ty1) / 2, -14.6);
  top.castShadow = top.receiveShadow = true;
  scene.add(top);
  const legMat = new THREE.MeshStandardMaterial({ color: 0x3a2f28, roughness: 0.5, metalness: 0.5 });
  for (const x of [tx0 + 60, tx1 - 60]) for (const y of [ty0 + 60, ty1 - 60]) {
    const leg = new THREE.Mesh(new THREE.BoxGeometry(50, 50, 730), legMat);
    leg.position.set(x, -y, -28.6 - 365);
    leg.castShadow = true;
    scene.add(leg);
  }
  const floorMat = new THREE.ShadowMaterial({ opacity: 0.18 });
  const floor = new THREE.Mesh(new THREE.CircleGeometry(9000, 96), floorMat);
  floor.position.set(300, -205, -760);
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(9000, 90);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(300, -205, -759);
  grid.material.transparent = true;
  scene.add(grid);

  for (const mk of meta.markers) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(mk.corners.flat()), 3));
    geo.setAttribute('uv', new THREE.BufferAttribute(new Float32Array([0, 1, 1, 1, 1, 0, 0, 0]), 2));
    geo.setIndex([0, 1, 2, 0, 2, 3]);
    geo.computeVertexNormals();
    const tex = loader.load('/twin/' + mk.image);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.magFilter = THREE.NearestFilter;
    groups.zslide.add(new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ map: tex, roughness: 0.7, side: THREE.DoubleSide })));
  }

  // labels round the board
  const labelGroup = new THREE.Group();
  scene.add(labelGroup);
  function buildLabels() {
    for (const o of labelGroup.children) o.material.map.dispose();
    labelGroup.clear();
    const names = [...cellInfo.values()];
    const add = (text, x, y, color, s = 17) => {
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: textTexture(text, { color, size: 50 }), depthWrite: false, transparent: true }));
      sp.scale.set(s * 2, s, 1);
      sp.position.set(x, -y, 3);
      labelGroup.add(sp);
    };
    const edge = (pick, label) => {
      const cs = names.filter(pick);
      for (const c of cs) {
        const cx = (c.col + 0.5) * cell, cy = (c.row + 0.5) * cell;
        if (cs.every(o => o.col === cs[0].col)) add(label(c), c.col === 0 ? -14 : boardCols * cell + 14, cy, P.ink);
        else add(label(c), cx, c.row === 0 ? -14 : rows * cell + 14, P.ink);
      }
    };
    edge(c => /^[a-h]1$/.test(c.name), c => c.name[0]);
    edge(c => /^a[1-8]$/.test(c.name), c => c.name[1]);
    for (const c of names) if (/^C\d+$/.test(c.name)) add(c.name, (c.col + 0.5) * cell, (c.row + 0.5) * cell, P.muted, 12);
  }
  buildLabels();

  // the real camera body and its field of view
  const camMeta = (() => {
    const c = meta.camera, Mx = new THREE.Matrix4().set(...c.matrix.flat());
    const C = new THREE.Vector3().setFromMatrixPosition(Mx);
    const R = new THREE.Matrix3().setFromMatrix4(Mx);
    const f = c.fy, [W, H] = c.size;
    const ray = (u, v) => { const d = new THREE.Vector3((u - c.cx) / f, -(v - c.cy) / f, -1).applyMatrix3(R); return C.clone().addScaledVector(d, -C.z / d.z); };
    const foot = [ray(0, 0), ray(W, 0), ray(W, H), ray(0, H)];
    const fov = new THREE.Group();
    const g = new LineGeometry();
    g.setPositions([...foot, foot[0]].flatMap(p => [p.x, p.y, 1.2]));
    fov.add(new Line2(g, fatLine(P.axisX, 1.6, true, 0.6)));
    const body = new THREE.Group();
    const shell = new THREE.Mesh(new THREE.BoxGeometry(70, 50, 40), new THREE.MeshStandardMaterial({ color: 0x2a1d14, roughness: 0.35, metalness: 0.5 }));
    shell.position.z = 22;
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(13, 15, 16, 32), new THREE.MeshStandardMaterial({ color: 0x0b0c0f, roughness: 0.2, metalness: 0.8 }));
    lens.rotation.x = Math.PI / 2;
    body.add(shell, lens);
    body.position.copy(C);
    body.quaternion.setFromRotationMatrix(Mx);
    scene.add(body, fov);
    const quat = new THREE.Quaternion().setFromRotationMatrix(Mx);   // camera looks down its -Z, +Y is up in the picture
    return { C, M: Mx, quat, f, W, H, cx: c.cx, cy: c.cy };
  })();

  // beacon: a beam from the jaws to the mat, a dot at the jaws, a cross + ring under them
  const beacon = {};
  const beaconMat = new THREE.MeshBasicMaterial({ color: P.accentInk });
  {
    const beamGeo = new THREE.CylinderGeometry(1, 1, 1, 16);
    beamGeo.rotateX(Math.PI / 2); beamGeo.translate(0, 0, 0.5);
    beacon.beam = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({ color: P.accent, transparent: true, opacity: 0.95 }));
    beacon.beam.scale.set(1.4, 1.4, 1);
    beacon.glow = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({ color: P.accent, transparent: true, opacity: 0.22, depthWrite: false }));
    beacon.glow.scale.set(5, 5, 1);
    beacon.dot = new THREE.Mesh(new THREE.SphereGeometry(4.5, 24, 16), beaconMat);
    beacon.cross = new THREE.Group();
    for (const [w, h] of [[46, 2.6], [2.6, 46]]) beacon.cross.add(new THREE.Mesh(new THREE.PlaneGeometry(w, h), beaconMat));
    beacon.ring = new THREE.Mesh(new THREE.RingGeometry(9, 11.5, 48), new THREE.MeshBasicMaterial({ color: P.accentInk, transparent: true, opacity: 0.6, depthWrite: false }));
    beacon.cross.add(beacon.ring);
    scene.add(beacon.beam, beacon.glow, beacon.dot, beacon.cross);
    beacon.base = new THREE.Vector3(...meta.beacon.jaw);
  }

  // target / hover cell, planned path
  const cellPos = (col, row, z = 1.4) => new THREE.Vector3((col + 0.5) * cell, -(row + 0.5) * cell, z);
  const mark = {};
  {
    const sq = (color, opacity) => new THREE.Mesh(new THREE.PlaneGeometry(cell, cell), new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false }));
    const outline = (color, w) => { const g = new LineGeometry(), hh = cell / 2; g.setPositions([-hh, -hh, 0, hh, -hh, 0, hh, hh, 0, -hh, hh, 0, -hh, -hh, 0]); return new Line2(g, fatLine(color, w, false, 0.95)); };
    mark.hover = new THREE.Group(); mark.hover.add(sq(P.accent, 0.18), outline(P.accentInk, 1.5)); mark.hover.visible = false;
    mark.target = new THREE.Group(); mark.target.add(sq(P.accent, 0.3), outline(P.accentInk, 2.5));
    mark.tRing = new THREE.Mesh(new THREE.RingGeometry(17, 20, 64), new THREE.MeshBasicMaterial({ color: P.accentInk, transparent: true, opacity: 0.8, depthWrite: false }));
    mark.target.add(mark.tRing);
    mark.tLabel = new THREE.Sprite(new THREE.SpriteMaterial({ map: textTexture(''), depthWrite: false, depthTest: false, transparent: true }));
    mark.tLabel.scale.set(56, 28, 1); mark.tLabel.position.set(0, 0, 70);
    mark.target.add(mark.tLabel); mark.target.visible = false;
    mark.path = new Line2(new LineGeometry(), fatLine(P.accentInk, 3, true, 0.95)); mark.path.visible = false;
    scene.add(mark.hover, mark.target, mark.path);
  }
  let lastNavSeq = -1;
  function showPlan(nav) {
    const has = nav.path && nav.path.length > 1;
    mark.path.visible = has;
    if (has) {
      const g = new LineGeometry();
      g.setPositions(nav.path.flatMap(p => [p[0], -p[1], p[2]]));
      mark.path.geometry.dispose(); mark.path.geometry = g; mark.path.computeLineDistances();
    }
    if (nav.cell) {
      mark.target.visible = true;
      mark.target.position.copy(cellPos(nav.cell[0], nav.cell[1]));
      mark.tLabel.material.map.dispose();
      mark.tLabel.material.map = textTexture(nav.target, { color: '#2a1608', bg: '#f9a66c', size: 40, weight: 700 });
      mark.tLabel.material.needsUpdate = true;
    } else mark.target.visible = false;
  }

  function paint() {
    P = pal();
    scene.fog.color.copy(P.scene);
    const night = document.documentElement.dataset.theme === 'night';
    grid.material.color = new THREE.Color(night ? 0x2a221c : 0xd9c8b8);
    grid.material.opacity = night ? 0.7 : 0.55;
    floorMat.opacity = night ? 0.35 : 0.14;
    renderer.toneMappingExposure = night ? 0.95 : 1.05;
    buildLabels();
  }
  paint();
  const onTheme = () => paint();
  window.addEventListener('cse-theme', onTheme);

  // gripper linkage
  let gripShown = null;
  function gripRow(a) {
    const T = meta.gripper.table, s = Math.max(0, Math.min(180, a));
    let i = 0; while (i < T.length - 2 && T[i + 1][0] <= s) i++;
    const A = T[i], B = T[i + 1], k = (s - A[0]) / ((B[0] - A[0]) || 1);
    return A.map((v, j) => v + (B[j] - v) * k);
  }
  function poseGripper(a) {
    const [, cL, rL, yL, zL, cR, rR, yR, zR] = gripRow(a), d = Math.PI / 180;
    if (rig.crankL) rig.crankL.rotation.x = cL * d;
    if (rig.crankR) rig.crankR.rotation.x = cR * d;
    if (rig.rockerL) rig.rockerL.rotation.x = rL * d;
    if (rig.rockerR) rig.rockerR.rotation.x = rR * d;
    if (rig.fingerL) rig.fingerL.position.set(0, yL, zL);
    if (rig.fingerR) rig.fingerR.position.set(0, yR, zR);
    if (rig.servo_gear) rig.servo_gear.rotation.x = -cL * d;
  }

  // the game's pieces: drawn from the FEN, carried by the gripper while the robot moves them
  const pieceLayer = new THREE.Group();
  scene.add(pieceLayer);
  const nameCell = new Map();
  for (const c of cellInfo.values()) nameCell.set(c.name, c);
  const onBoard = new Map(), parked = [];   // square name -> piece group; pieces taken off the board
  let held = null, heldOff = new THREE.Vector3(), gripOpen = null, gripMin = null, lastGame = null;
  const placeAt = (g, col, row) => g.position.set((col + 0.5) * cell, -(row + 0.5) * cell, 0);
  const faceFor = (g) => {                // knights look towards the other side
    const a1 = nameCell.get('a1'), a8 = nameCell.get('a8');
    if (!a1 || !a8) return;
    const ang = Math.atan2(-(a8.row - a1.row), a8.col - a1.col) - Math.PI / 2;   // +Y of the piece -> towards rank 8
    g.rotation.z = g.userData.ch === g.userData.ch.toUpperCase() ? ang : ang + Math.PI;
  };
  const drop = g => { pieceLayer.remove(g); };
  let liveMode = false;                     // real robot: only the pieces the camera sees are drawn
  function syncPieces(fen, fresh) {
    if (!nameCell.size || liveMode) return;
    const want = fenSquares(fen);
    if (fresh) { parked.splice(0).forEach(drop); }
    for (const [sq, g] of [...onBoard]) if (want.get(sq) !== g.userData.ch) { drop(g); onBoard.delete(sq); }
    for (const [sq, ch] of want) {
      if (onBoard.has(sq)) continue;
      const c = nameCell.get(sq);
      if (!c) continue;
      const g = makePiece(ch);
      placeAt(g, c.col, c.row); faceFor(g);
      pieceLayer.add(g); onBoard.set(sq, g);
    }
  }
  const ARM = new Set(['ARM_MOVING', 'ARM_WAITING', 'ARM_ERROR']);
  const offGame = window.CSEApp.onGame ? window.CSEApp.onGame(gm => {
    const fresh = !gm.moves || !gm.moves.length;
    const changed = !lastGame || lastGame.fen !== gm.fen || lastGame.phase !== gm.phase;
    lastGame = gm;
    // while the robot is moving pieces the gripper carries them; the FEN is applied once it is done
    if (!held && !onBoard.size) syncPieces(gm.fen, fresh);          // first look: draw what the game says
    else if (changed && !held && !ARM.has(gm.phase)) syncPieces(gm.fen, fresh);
    else if (fresh && !held && !ARM.has(gm.phase) && parked.length) syncPieces(gm.fen, true);
  }) : () => {};
  // ── live pieces (real robot): /api/pieces/live = camera detections fused with the game's FEN.
  // Each detected piece is drawn where the camera found it, typed from the FEN when the colours
  // agree; red ring = camera and game disagree (wrong colour, a piece the game doesn't have),
  // dashed red ring on an empty square = the game has a piece there the camera can't see.
  const liveLayer = new THREE.Group();
  scene.add(liveLayer);
  const ringGeo = new THREE.RingGeometry(19, 23, 40);
  const ringBad = new THREE.MeshBasicMaterial({ color: 0xe0463c, transparent: true, opacity: 0.85, depthWrite: false });
  const ringMiss = new THREE.MeshBasicMaterial({ color: 0xe0463c, transparent: true, opacity: 0.35, depthWrite: false });
  const UNKNOWN = { w: new THREE.MeshStandardMaterial({ color: 0xf2e4cf, roughness: 0.5, transparent: true, opacity: 0.6 }),
                    b: new THREE.MeshStandardMaterial({ color: 0x2b211c, roughness: 0.5, transparent: true, opacity: 0.6 }) };
  const liveHud = document.createElement('div');
  liveHud.style.cssText = 'position:absolute;left:10px;bottom:10px;font:12px/1.3 system-ui,sans-serif;padding:4px 8px;border-radius:6px;background:rgba(0,0,0,.55);color:#fff;pointer-events:none;display:none';
  if (getComputedStyle(el).position === 'static') el.style.position = 'relative';
  el.appendChild(liveHud);
  let liveKey = '', liveAlive = true, liveTimer = null;
  function drawLive(d) {
    const key = JSON.stringify([d.pieces, d.missing]);
    if (key === liveKey) return;
    liveKey = key;
    liveLayer.clear();
    for (const e of d.pieces || []) {
      const known = !!e.piece;
      const ch = known ? e.piece : (e.color === 'w' ? 'P' : 'p');
      const g = makePiece(ch);
      if (!known) g.traverse(o => { if (o.isMesh) o.material = UNKNOWN[e.color === 'w' ? 'w' : 'b']; });
      g.position.set(e.mat[0], -e.mat[1], 0);
      faceFor(g);
      if (e.status !== 'ok' && e.status !== 'capture') {
        const r = new THREE.Mesh(ringGeo, ringBad); r.position.set(0, 0, 0.6); g.add(r);
      }
      liveLayer.add(g);
    }
    for (const m of d.missing || []) {
      const r = new THREE.Mesh(ringGeo, ringMiss); r.position.set(m.mat[0], -m.mat[1], 0.6); liveLayer.add(r);
    }
  }
  async function pollLive() {
    if (!liveAlive) return;
    let d = null;
    if (pose && pose.mode === 'real') {
      try { d = await fetch('/api/pieces/live', { cache: 'no-store' }).then(r => r.json()); } catch (e) { /* server restarting */ }
    }
    const real = !!(pose && pose.mode === 'real' && d && !d.disabled);   // live scan off: the FEN draws the pieces
    if (real !== liveMode) {
      liveMode = real;
      if (real) { held = null; parked.splice(0).forEach(drop); for (const g of onBoard.values()) drop(g); onBoard.clear(); }
      else { liveLayer.clear(); liveKey = ''; liveHud.style.display = 'none'; if (lastGame) syncPieces(lastGame.fen, true); }
    }
    if (liveMode) {
      try {
        liveHud.style.display = '';
        if (d.ok) {
          drawLive(d);
          const n = (d.pieces || []).filter(e => e.status !== 'capture' && e.status !== 'off').length;
          const miss = (d.missing || []).length, wrong = (d.n_issues || 0) - miss;
          liveHud.textContent = 'Camera: ' + n + ' on the board · ' + (d.agree ? 'matches the game ✓'
            : [miss ? miss + ' missing (' + (d.missing || []).slice(0, 6).map(m => m.square).join(' ') + (miss > 6 ? ' …' : '') + ')' : '',
               wrong ? wrong + ' not in the game' : ''].filter(Boolean).join(' · '));
          liveHud.style.background = d.agree ? 'rgba(20,110,60,.75)' : 'rgba(150,40,30,.8)';
        } else {
          liveLayer.clear(); liveKey = '';
          liveHud.textContent = 'Camera pieces: ' + (d.why || 'off');
          liveHud.style.background = 'rgba(0,0,0,.55)';
        }
      } catch (e) { /* server restarting */ }
    }
    liveTimer = setTimeout(pollLive, 600);
  }
  liveTimer = setTimeout(pollLive, 300);       // after `pose` below is set up
  function cellAtJaw(jaw) {
    const col = Math.floor(jaw.x / cell), row = Math.floor(-jaw.y / cell);
    return col >= 0 && col < cols && row >= 0 && row < rows ? { col, row, name: cellInfo.get(col + ',' + row)?.name } : null;
  }
  function gripStep(jaw, grip) {
    if (grip == null) return;
    if (!held) {
      gripOpen = gripOpen == null ? grip : Math.max(grip, gripOpen - 0.02);
      if (gripOpen - grip > 25) {          // the jaws closed: take whatever stands under them
        const c = cellAtJaw(jaw);
        let g = c && c.name && onBoard.get(c.name);
        if (g) onBoard.delete(c.name);
        else if (c) { g = parked.find(p => Math.hypot(p.position.x - jaw.x, p.position.y - jaw.y) < cell * 0.5); if (g) parked.splice(parked.indexOf(g), 1); }
        if (g) { held = g; heldOff.copy(g.position).sub(jaw); heldOff.x = heldOff.y = 0; }
        gripMin = grip;
      }
    } else {
      gripMin = Math.min(gripMin, grip);
      if (grip - gripMin > 25) {           // the jaws opened: set it down on the square below
        const c = cellAtJaw(jaw), g = held;
        held = null; gripOpen = grip;
        if (c) {
          placeAt(g, c.col, c.row);
          const old = c.name && onBoard.get(c.name);
          if (old && old !== g) drop(old);
          if (c.name && /^[a-h][1-8]$/.test(c.name)) onBoard.set(c.name, g); else parked.push(g);
        } else { g.position.z = 0; parked.push(g); }
        if (lastGame && !ARM.has(lastGame.phase)) syncPieces(lastGame.fen, false);
      }
    }
    if (!held) gripOpen = Math.max(gripOpen ?? grip, grip);
  }

  // live pose (shared stream from core.js)
  let pose = null;
  const offPose = window.CSEApp.onPose(p => {
    pose = p;
    if (p.nav && p.nav.seq !== lastNavSeq) { lastNavSeq = p.nav.seq; showPlan(p.nav); }
  });

  // The real camera's projection (its pinhole intrinsics), scaled to cover the viewport the way
  // the camera tab shows the picture (object-fit: cover), so the twin lines up with the real image.
  function camCover() {
    const w = el.clientWidth || 1, h = el.clientHeight || 1, c = camMeta;
    const s = Math.min(w / c.W, h / c.H);          // contain: the whole camera frame, like the camera tab
    return { w, h, s, ox: (w - c.W * s) / 2, oy: (h - c.H * s) / 2, vfov: 2 * Math.atan(h / 2 / (c.f * s)) * 180 / Math.PI };
  }
  function applyProjection() {
    if (view !== 'cam' || tween) { camera.clearViewOffset(); camera.updateProjectionMatrix(); return; }
    const c = camMeta, k = camCover(), n = camera.near, fr = camera.far;
    const a = 2 * k.s * c.f / k.w, cc = 2 * k.s * c.f / k.h;
    const b = 1 - 2 * (k.ox + k.s * c.cx) / k.w, d = 2 * (k.oy + k.s * c.cy) / k.h - 1;
    camera.projectionMatrix.set(a, 0, b, 0, 0, cc, d, 0, 0, 0, -(fr + n) / (fr - n), -2 * fr * n / (fr - n), 0, 0, -1, 0);
    camera.projectionMatrixInverse.copy(camera.projectionMatrix).invert();
  }
  const FRONT = { tx: 300, ty: -230, el: 36 * Math.PI / 180 };
  let frontTouched = false;
  controls.addEventListener('start', () => { frontTouched = true; });
  function frontDist() {                 // back off until the whole mat (710 mm) fits across the panel
    const asp = (el.clientWidth || 1) / (el.clientHeight || 1);
    const half = Math.atan(Math.tan(16 * Math.PI / 180) * asp);
    return Math.max(1050, 400 / Math.tan(half));
  }
  const lookQuat = (eye, target) => new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().lookAt(eye, target, camera.up));

  function setView(v, instant = false) {
    view = v;
    const ov = meta.overview, mid = new THREE.Vector3(300, -205, 40);
    let eye, target, fov = 32, quat;
    if (v === 'front') {               // the player's side of the board, looking over the white pieces
      target = new THREE.Vector3(FRONT.tx, FRONT.ty, 0);
      const d = frontDist(); frontTouched = false;
      eye = target.clone().add(new THREE.Vector3(0, -d * Math.cos(FRONT.el), d * Math.sin(FRONT.el))); fov = 32;
    } else if (v === 'top') { eye = new THREE.Vector3(300, -215, 1900); target = mid.clone(); }
    else if (v === 'cam') {
      const dir = new THREE.Vector3(0, 0, -1).applyQuaternion(camMeta.quat);
      eye = camMeta.C.clone(); target = camMeta.C.clone().addScaledVector(dir, -camMeta.C.z / dir.z);
      fov = camCover().vfov; quat = camMeta.quat.clone();
    } else if (v === 'follow') {
      const jaw = followLast || mid;
      target = jaw.clone(); eye = jaw.clone().add(new THREE.Vector3(420, -520, 360)); fov = 36;
    } else { eye = new THREE.Vector3(...ov.eye); target = new THREE.Vector3(...ov.target); }
    controls.enabled = v !== 'cam';       // the camera view is fixed: it is the real camera
    tween = { t0: performance.now(), ms: instant ? 1 : 900, fromEye: camera.position.clone(), fromTarget: controls.target.clone(), fromFov: camera.fov,
      fromQuat: camera.quaternion.clone(), eye, target, fov, quat: quat || lookQuat(eye, target) };
  }

  const clock = new THREE.Clock(), tmp = new THREE.Vector3();
  function tick() {
    const dt = Math.min(clock.getDelta(), 0.1), t = clock.elapsedTime;
    if (pose && pose.off) {
      const k = 1 - Math.exp(-dt * 16);
      for (const g of ['bridge', 'carriage', 'zslide']) { shown[g].lerp(tmp.set(...pose.off[g]), shown.init ? k : 1); groups[g].position.copy(shown[g]); }
      shown.init = true;
    }
    if (meta.gripper) {
      const want = pose && pose.grip != null ? +pose.grip : 180;
      gripShown = gripShown == null ? want : gripShown + (want - gripShown) * (1 - Math.exp(-dt * 10));
      poseGripper(gripShown);
    }
    const jaw = beacon.base.clone().add(shown.zslide);
    if (meta.gripper) gripStep(jaw, gripShown);
    if (held) held.position.copy(jaw).add(heldOff);
    beacon.dot.position.copy(jaw);
    beacon.beam.position.set(jaw.x, jaw.y, 0);
    beacon.glow.position.copy(beacon.beam.position);
    beacon.beam.scale.z = beacon.glow.scale.z = Math.max(1, jaw.z);
    beacon.cross.position.set(jaw.x, jaw.y, 1.6);
    const s = 0.5 + 0.5 * Math.sin(t * 4);
    beacon.ring.scale.setScalar(1 + 0.35 * s);
    beacon.ring.material.opacity = 0.65 - 0.4 * s;
    if (mark.target.visible) {
      mark.tRing.scale.setScalar(pose && pose.nav && pose.nav.busy ? 1 + 0.25 * Math.sin(t * 6) : 1);
      mark.tRing.rotation.z = t * 0.8;
    }
    if (tween) {
      const k = Math.min(1, (performance.now() - tween.t0) / tween.ms), e = k < 0.5 ? 4 * k * k * k : 1 - Math.pow(-2 * k + 2, 3) / 2;
      camera.position.lerpVectors(tween.fromEye, tween.eye, e);
      controls.target.lerpVectors(tween.fromTarget, tween.target, e);
      camera.quaternion.slerpQuaternions(tween.fromQuat, tween.quat, e);
      camera.fov = tween.fromFov + (tween.fov - tween.fromFov) * e;
      camera.updateProjectionMatrix();
      if (k >= 1) { tween = null; applyProjection(); }
    } else if (view === 'follow' && followLast) {
      const d = jaw.clone().sub(followLast);
      camera.position.add(d); controls.target.add(d);
    }
    followLast = jaw.clone();
    if (!tween && view !== 'cam') controls.update();
    renderer.render(scene, camera);
  }

  function resize() {
    const w = el.clientWidth || 1, h = el.clientHeight || 1;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    if (view === 'cam' && !tween) camera.fov = camCover().vfov;
    if (view === 'front' && !tween && !frontTouched && camera.position.lengthSq()) setView('front', true);
    applyProjection();
    for (const m of lineMats) m.resolution.set(w, h);
  }
  const ro = new ResizeObserver(resize);
  ro.observe(el);
  resize();

  // picking a cell (admin): hover highlight, click -> onPick(name)
  const ray = new THREE.Raycaster(), ndc = new THREE.Vector2();
  function cellUnder(ev) {
    const r = renderer.domElement.getBoundingClientRect();
    ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(ndc, camera);
    const hit = ray.intersectObject(matPlane)[0];
    if (!hit) return null;
    const col = Math.floor(hit.point.x / cell), row = Math.floor(-hit.point.y / cell);
    if (col < 0 || col >= cols || row < 0 || row >= rows) return null;
    return { col, row };
  }
  const cvs = renderer.domElement;
  let down = null;
  const onDown = e => { down = { x: e.clientX, y: e.clientY }; };
  const onMove = e => {
    if (!opts.pickable || e.buttons) { mark.hover.visible = false; return; }
    const c = cellUnder(e);
    mark.hover.visible = !!c;
    cvs.style.cursor = c ? 'pointer' : '';
    cvs.title = c ? (cellInfo.get(c.col + ',' + c.row)?.name || '') : '';
    if (c) mark.hover.position.copy(cellPos(c.col, c.row, 1.3));
  };
  const onUp = e => {
    if (!opts.pickable || !down || e.button !== 0 || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 5) return;
    const c = cellUnder(e);
    if (c && opts.onPick) opts.onPick(cellInfo.get(c.col + ',' + c.row)?.name || `${c.col},${c.row}`);
  };
  const onLeave = () => { mark.hover.visible = false; };
  const onDbl = () => setView(view);
  cvs.addEventListener('pointerdown', onDown);
  cvs.addEventListener('pointermove', onMove);
  cvs.addEventListener('pointerup', onUp);
  cvs.addEventListener('pointerleave', onLeave);
  cvs.addEventListener('dblclick', onDbl);

  setView(opts.view || 'front', true);
  renderer.setAnimationLoop(tick);

  return {
    setView: v => setView(v),
    destroy() {
      renderer.setAnimationLoop(null);
      offPose();
      offGame();
      liveAlive = false; clearTimeout(liveTimer); liveHud.remove();
      ro.disconnect();
      window.removeEventListener('cse-theme', onTheme);
      controls.dispose();
      scene.traverse(o => { if (o.geometry) o.geometry.dispose(); if (o.material) [].concat(o.material).forEach(m => { if (m.map) m.map.dispose(); m.dispose(); }); });
      pmrem.dispose();
      renderer.dispose();
      renderer.forceContextLoss();
      cvs.remove();
    },
  };
}

window.CSETwin = { mount };
window.dispatchEvent(new Event('cse-twin-ready'));
