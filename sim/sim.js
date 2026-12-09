// Gyzmo simulator: 3D arm, kinematics and a physics world. Loaded when the Simulator tab first opens.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import * as CANNON from 'cannon-es';
import { makePhysics, STEP } from './physics.js';

const $ = id => document.getElementById(id);
const D2R = Math.PI / 180;

// ---------------------------------------------------------------- scene
const view = $('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
renderer.outputColorSpace = THREE.SRGBColorSpace;
view.prepend(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xF1EEF7);
const camera = new THREE.PerspectiveCamera(32, 1, 10, 20000);
camera.up.set(0, 0, 1);
camera.position.set(1720, -330, 1260);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(300, 120, 40); controls.enableDamping = true; controls.update();
scene.add(new THREE.HemisphereLight(0xffffff, 0xd9d2ea, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(250, -500, 2600); sun.target.position.set(150, 100, 0);
sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -900, right: 900, top: 900, bottom: -900, near: 100, far: 4000 });
sun.shadow.bias = -0.0004; sun.shadow.normalBias = 1.5;
scene.add(sun, sun.target);
function resize() { const r = view.getBoundingClientRect(); if (!r.width) return; renderer.setSize(r.width, r.height, false); camera.aspect = r.width / Math.max(r.height, 1); camera.updateProjectionMatrix(); }
new ResizeObserver(resize).observe(view);

// ---------------------------------------------------------------- robot model
let K, BENCH = -110, RACK, slotMat;
// brand mix: midnight-purple covers with yellow trim on the base, joints and grippers; yellow arm links
const YELLOW = [0.98, 0.76, 0.12], PURPLE = [0.17, 0.11, 0.29];
const MIX = new Set(['base', 'pedestal', 'rack', 'forearm_root', 'wrist', 'master', 'headA', 'headB']);
const groups = {};
function makeGroup(name, meshes, bin, scale) {
  const g = new THREE.Group(); g.matrixAutoUpdate = false;
  for (const m of meshes) {
    const geo = new THREE.BufferGeometry();
    const pos = new Int16Array(bin, m.pos, m.n * 3), f = new Float32Array(m.n * 3);
    for (let i = 0; i < f.length; i++) f[i] = pos[i] * scale;
    geo.setAttribute('position', new THREE.BufferAttribute(f, 3));
    geo.setAttribute('normal', new THREE.BufferAttribute(new Int8Array(bin, m.nrm, m.n * 3), 3, true));
    geo.setIndex(new THREE.BufferAttribute(m.i32 ? new Uint32Array(bin, m.idx, m.t * 3) : new Uint16Array(bin, m.idx, m.t * 3), 1));
    let rgb = m.color;
    if (MIX.has(name.replace(/_(body|side[AB])$/, ''))) { const k = rgb.map(v => v.toFixed(2)).join(); rgb = k === '0.98,0.76,0.12' ? PURPLE : k === '0.17,0.11,0.29' ? YELLOW : rgb; }
    const c = new THREE.Color().setRGB(rgb[0], rgb[1], rgb[2], THREE.SRGBColorSpace);
    const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: c, roughness: 0.6, metalness: 0.05 }));
    mesh.castShadow = true; mesh.receiveShadow = true;
    g.add(mesh);
  }
  g.name = name; scene.add(g); groups[name] = g; return g;
}
const M4 = () => new THREE.Matrix4();
const T = (x, y, z) => M4().makeTranslation(x, y, z);
const Rx = a => M4().makeRotationX(a * D2R), Ry = a => M4().makeRotationY(a * D2R), Rz = a => M4().makeRotationZ(a * D2R);
const mul = (...ms) => ms.reduce((a, b) => a.clone().multiply(b));
function chain(q) {
  const L1 = Rz(q[0]);
  const L2 = mul(L1, T(0, 0, K.H_J2), Ry(-q[1]));
  const L3 = mul(L2, T(K.A2, 0, 0), Ry(-q[2]));
  const L4 = mul(L3, T(K.X4, 0, 0), Rx(q[3]));
  const L5 = mul(L4, T(K.D4 - K.X4, 0, 0), Ry(-q[4]));
  const L6 = mul(L5, T(K.X6, 0, 0), Rx(q[5]));
  const LT = mul(L6, T(K.OUT_GAP + 8, 0, 0), Ry(90));
  return [L1, L2, L3, L4, L5, L6, LT];
}
const col = (m, i) => new THREE.Vector3().setFromMatrixColumn(m, i);
const tcpOf = LT => col(LT, 3).add(col(LT, 2).multiplyScalar(K.TCP));
// finger geometry in the tool frame (measured from the CAD): z range of the finger pads, how far the tips reach past the TCP
const FING = { A: { z0: 113, z1: 145, t: 9.5 }, B: { z0: 100, z1: 165, t: 12 } };
const tipDepth = () => (S.tool ? FING[S.tool].z1 : 0) - K.TCP;

// ---------------------------------------------------------------- state
const HOME_Q = [0, 40, -70, 0, -60, 0];
const S = { q: HOME_Q.slice(), tool: 'A', open: 30, held: null, heads: { A: 'robot', B: 'slot' }, speed: 2, stop: false, running: false, pct: 100 };
function setOpen(o) {
  S.open = o;
  for (const h of ['A', 'B']) { const d = (o - 30) / 2; groups[`head${h}_sideA`].userData.off = d; groups[`head${h}_sideB`].userData.off = -d; }
}
function placeRobot() {
  const L = chain(S.q);
  ['turret', 'upper_arm', 'forearm_root', 'forearm', 'wrist', 'flange', 'master'].forEach((n, i) => { groups[n].matrix.copy(L[Math.min(i, 6)]); });
  for (const h of ['A', 'B']) {
    const on = S.heads[h] === 'robot', base = on ? L[6] : slotMat(h === 'A' ? 0 : 1);
    groups[`head${h}_body`].matrix.copy(base);
    groups[`head${h}_sideA`].matrix.copy(mul(base, T(on ? groups[`head${h}_sideA`].userData.off || 0 : 0, 0, 0)));
    groups[`head${h}_sideB`].matrix.copy(mul(base, T(on ? groups[`head${h}_sideB`].userData.off || 0 : 0, 0, 0)));
  }
  for (const g of Object.values(groups)) g.matrixWorldNeedsUpdate = true;
  status(L);
}

// ---------------------------------------------------------------- IK (damped least squares on position + tool z + tool x)
function residual(q, pO, zd, xd) {
  const LT = chain(q)[6];
  const o = col(LT, 3), z = col(LT, 2), x = col(LT, 0);
  return [(o.x - pO.x) / 10, (o.y - pO.y) / 10, (o.z - pO.z) / 10, (z.x - zd.x) * 10, (z.y - zd.y) * 10, (z.z - zd.z) * 10, (x.x - xd.x) * 10, (x.y - xd.y) * 10, (x.z - xd.z) * 10];
}
function solve6(A, b) {
  const n = 6, M = A.map((r, i) => [...r, b[i]]);
  for (let i = 0; i < n; i++) {
    let p = i; for (let r = i + 1; r < n; r++) if (Math.abs(M[r][i]) > Math.abs(M[p][i])) p = r;
    [M[i], M[p]] = [M[p], M[i]];
    const d = M[i][i] || 1e-12;
    for (let r = 0; r < n; r++) if (r !== i) { const f = M[r][i] / d; for (let c = i; c <= n; c++) M[r][c] -= f * M[i][c]; }
  }
  return M.map((r, i) => r[n] / (r[i] || 1e-12));
}
const clampQ = q => q.map((v, i) => Math.min(K.LIM[i][1] - 1e-3, Math.max(K.LIM[i][0] + 1e-3, v)));
function ikFrom(q0, pO, zd, xd) {
  let q = clampQ(q0.slice()), r = residual(q, pO, zd, xd), e = r.reduce((s, v) => s + v * v, 0), lam = 1e-2;
  for (let it = 0; it < 120 && e > 1e-10; it++) {
    const J = [];
    for (let j = 0; j < 6; j++) { const qq = q.slice(); qq[j] += 1e-3; const rr = residual(qq, pO, zd, xd); J.push(rr.map((v, k) => (v - r[k]) / 1e-3)); }
    const JtJ = [...Array(6)].map((_, a) => [...Array(6)].map((_, b) => J[a].reduce((s, v, k) => s + v * J[b][k], 0) + (a === b ? lam : 0)));
    const g = [...Array(6)].map((_, a) => -J[a].reduce((s, v, k) => s + v * r[k], 0));
    const dq = solve6(JtJ, g);
    const qn = clampQ(q.map((v, i) => v + Math.max(-20, Math.min(20, dq[i]))));
    const rn = residual(qn, pO, zd, xd), en = rn.reduce((s, v) => s + v * v, 0);
    if (en < e) { q = qn; r = rn; e = en; lam = Math.max(lam / 3, 1e-6); } else { lam *= 4; if (lam > 1e6) break; }
  }
  const LT = chain(q)[6];
  return { q, pos: col(LT, 3).distanceTo(pO), dir: col(LT, 2).distanceTo(zd) + col(LT, 0).distanceTo(xd) };
}
function ik(pO, zd = DOWN, xd = new THREE.Vector3(1, 0, 0), quick = false, from = S.q) {
  if (quick) { const r = ikFrom(from, pO, zd, xd); if (r.pos < 0.5 && r.dir < 0.01) return r.q; }
  const a = Math.atan2(pO.y, pO.x) / D2R;
  const seeds = [from, [a, 20, -60, 0, -60, 0], [a, 45, -30, 0, -90, 0], [a, 10, -100, 0, 0, 0], [a, 25, -90, 180, 0, 0], [a, 30, -60, 0, -60, 90], [a, 30, -60, 0, -60, -90]];
  let best = null;
  for (const s of seeds) {
    const r = ikFrom(s, pO, zd, xd);
    const travel = r.q.reduce((t, v, i) => t + Math.abs(v - from[i]), 0);
    const score = r.pos + 100 * r.dir + travel * 0.002;
    if (!best || score < best.score) best = { ...r, score };
  }
  if (best.pos > 1.5 || best.dir > 0.02) return null;
  return best.q;
}
const DOWN = new THREE.Vector3(0, 0, -1), UP = new THREE.Vector3(0, 0, 1);
function radialX(x, y) { const a = Math.atan2(y, x) + Math.PI / 2; return new THREE.Vector3(Math.cos(a), Math.sin(a), 0); }

// ---------------------------------------------------------------- simulated clock: physics and motion share it
let simT = 0, P = null, ready = false;
const waiters = [];
const frame = () => new Promise(r => waiters.push(r));
function check() { if (S.stop) throw new Error('__stop__'); }
class RobotError extends Error {}
function fail(msg) { throw new RobotError(msg); }
const heldWater = () => S.held && OBJ[S.held].container ? P.waterIn(S.held) : 0;
const effPct = () => (S.pct / 100) * (heldWater() > 0 ? 0.35 : 1);   // carry water gently
// move joints along a list of targets; only joints that change are written, so other scripts can move other joints
async function animateQ(qs, degPerSec = 80) {
  for (const qt of qs) {
    const q0 = S.q.slice(), js = qt.map((v, i) => i).filter(i => Math.abs(qt[i] - q0[i]) > 1e-9);
    if (!js.length) continue;
    const d = Math.max(...js.map(i => Math.abs(qt[i] - q0[i])));
    const dur = Math.max(d / (degPerSec * effPct()), 0.04), t0 = simT;
    while (true) {
      check(); await frame(); check();
      let t = Math.min((simT - t0) / dur, 1);
      if (qs.length === 1) t = t * t * (3 - 2 * t);
      for (const i of js) S.q[i] = q0[i] + (qt[i] - q0[i]) * t;
      safety(); placeRobot();
      if (t >= 1) break;
    }
  }
}
// fair locks: each command takes the joints (and gripper) it needs all at once, first come first served
const ALL = [0, 1, 2, 3, 4, 5, 'grip'];
const busy = new Set(), queue = [];
async function acquire(res) {
  const ticket = { res }; queue.push(ticket);
  try {
    while (true) {
      const earlier = queue.slice(0, queue.indexOf(ticket));
      if (!res.some(r => busy.has(r)) && !earlier.some(t => t.res.some(r => res.includes(r)))) break;
      check(); await frame();
    }
  } finally { queue.splice(queue.indexOf(ticket), 1); }
  res.forEach(r => busy.add(r));
}
async function withRes(res, fn) { await acquire(res); try { return await fn(); } finally { res.forEach(r => busy.delete(r)); } }
// follow joint vectors with given times (seconds of simulated time from now)
async function followTimed(qs, times) {
  const q0 = S.q.slice(), t0 = simT, all = [q0, ...qs], ts = [0, ...times];
  while (true) {
    check(); await frame(); check();
    const t = simT - t0;
    let i = 1; while (i < ts.length - 1 && t > ts[i]) i++;
    const u = Math.min(1, Math.max(0, (t - ts[i - 1]) / Math.max(ts[i] - ts[i - 1], 1e-6)));
    S.q = all[i - 1].map((v, j) => v + (all[i][j] - v) * u);
    safety(); placeRobot();
    if (t >= ts[ts.length - 1]) break;
  }
}
function safety() {
  const L = chain(S.q), LT = L[6], tcp = tcpOf(LT), fl = col(LT, 3);
  if (S.tool) {
    const tip = tcp.clone().add(col(LT, 2).multiplyScalar(tipDepth()));
    if (Math.min(tip.z, tcp.z, fl.z) < BENCH + 1) fail('Bump! The gripper hit the table. Try a higher z.');
  } else if (fl.z < BENCH + 2) fail('Bump! The arm hit the table.');
  for (const p of [fl, tcp]) if (Math.abs(p.x) < 225 && Math.abs(p.y) < 185 && p.z < 15) fail('Bump! That would hit Gyzmo’s own base.');
  if (!S.docking) for (const [who, box] of robotBoxes(LT)) for (const [what, sol] of SOLIDS) if (obbHit(box, sol)) fail(`Bump! ${who === 'gripper' ? 'The gripper' : who} hit ${what}. Try a different path or a higher z.`);
  if (S.held) {
    // where the held object will be this frame
    const m = mul(LT, OBJ[S.held].rel), c = OBJ[S.held];
    let minz = Infinity;
    for (const p of c.corners) minz = Math.min(minz, p.clone().applyMatrix4(m).z);
    if (minz < BENCH - 0.5) fail(`Bump! The ${S.held} hit the table.`);
  }
}
// ---- solid things the robot must never pass through (checked every frame with oriented boxes)
function obbFrom(m, c, size) {   // box of given size centred at c in frame m
  const ctr = new THREE.Vector3(...c).applyMatrix4(m);
  return { c: ctr, ax: [0, 1, 2].map(i => col(m, i).normalize()), h: size.map(v => v / 2) };
}
const aabb = (x, y, z, w, d, h) => ({ c: new THREE.Vector3(x, y, z), ax: [new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1)], h: [w / 2, d / 2, h / 2] });
function obbHit(A, B) {
  const t = B.c.clone().sub(A.c), axes = [...A.ax, ...B.ax];
  for (const a of A.ax) for (const b of B.ax) { const v = a.clone().cross(b); if (v.lengthSq() > 1e-8) axes.push(v.normalize()); }
  for (const L of axes) {
    const ra = A.ax.reduce((s, a, i) => s + A.h[i] * Math.abs(a.dot(L)), 0), rb = B.ax.reduce((s, b, i) => s + B.h[i] * Math.abs(b.dot(L)), 0);
    if (Math.abs(t.dot(L)) > ra + rb - 0.3) return false;
  }
  return true;
}
let SOLIDS = [];
function makeSolids() {
  const b = BIN, o = b.in / 2 + b.wall / 2;
  SOLIDS = [
    ['the bin', aabb(b.x, b.y, BENCH + 1.5, b.in + 2 * b.wall, b.in + 2 * b.wall, 3)],
    ['the bin', aabb(b.x - o, b.y, BENCH + b.h / 2, b.wall, b.in + 2 * b.wall, b.h)], ['the bin', aabb(b.x + o, b.y, BENCH + b.h / 2, b.wall, b.in + 2 * b.wall, b.h)],
    ['the bin', aabb(b.x, b.y - o, BENCH + b.h / 2, b.in, b.wall, b.h)], ['the bin', aabb(b.x, b.y + o, BENCH + b.h / 2, b.in, b.wall, b.h)],
    ['Gyzmo’s base', aabb(0, 177, BENCH + 55, 420, 730, 110)],
  ];
}
function robotBoxes(LT) {
  const out = GRIP_BOXES().map(g => [g.what, obbFrom(LT, g.c, g.s)]);
  if (S.held) {
    const o = OBJ[S.held], m = mul(LT, o.rel);
    out.push([`The ${S.held}`, obbFrom(m, [0, 0, 0], [o.w, o.w, o.h])]);
    if (o.kind === 'jug') out.push([`The ${S.held}`, obbFrom(m, [0, -o.w / 2 - HANDLE.len / 2, o.h / 2 - HANDLE.h / 2], [HANDLE.t, HANDLE.len, HANDLE.h])]);
  }
  return out;
}
function needIK(p, xd, what) { const q = ik(p, DOWN, xd); if (!q) fail(`I can’t reach ${what}. Try somewhere closer to the arm.`); return q; }
const curX = () => col(chain(S.q)[6], 0).setZ(0).normalize();
// straight-line move of the tool-frame origin, tool pointing down, turning smoothly to xdEnd
async function lineTo(pO, xdEnd, degPerSec = 60) {
  const L = chain(S.q), from = col(L[6], 3), x0 = curX();
  const a0 = Math.atan2(x0.y, x0.x); let da = Math.atan2(xdEnd.y, xdEnd.x) - a0;
  while (da > Math.PI) da -= 2 * Math.PI; while (da < -Math.PI) da += 2 * Math.PI;
  const n = Math.max(2, Math.ceil(Math.max(from.distanceTo(pO) / 12, Math.abs(da) / (8 * D2R))));
  let q = S.q.slice(); const qs = [];
  for (let i = 1; i <= n; i++) {
    const u = i / n, p = from.clone().lerp(pO, u);
    const xd = new THREE.Vector3(Math.cos(a0 + da * u), Math.sin(a0 + da * u), 0);
    const qn = ik(p, DOWN, xd, true, q); if (!qn) fail('That path goes out of reach.');
    qs.push(qn); q = qn;
  }
  await animateQ(qs, degPerSec);
}
const tcpToOrigin = p => p.clone().add(new THREE.Vector3(0, 0, K.TCP));   // tool pointing down
const toolTCP = () => tcpOf(chain(S.q)[6]);

// ---------------------------------------------------------------- world
const LOC = { 'spot 1': [430, -160], 'spot 2': [430, 0], 'spot 3': [430, 160], 'pad 1': [560, 40], 'pad 2': [545, 175], 'bin': [555, -150], 'home': null };
const BIN = { x: 555, y: -150, in: 92, wall: 4, h: 36 };
function addBox(w, d, h, color, x, y, z, cast = true) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), new THREE.MeshStandardMaterial({ color, roughness: 0.5 }));
  m.position.set(x, y, z); m.castShadow = cast; m.receiveShadow = true; scene.add(m); return m;
}
function label(text, x, y, color, parent = scene, z = BENCH + 14) {
  const cv = document.createElement('canvas'); cv.width = 256; cv.height = 72;
  const g = cv.getContext('2d'); g.font = '600 40px Rubik, sans-serif'; g.fillStyle = '#' + color.toString(16).padStart(6, '0'); g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(text, 128, 36);
  const t = new THREE.CanvasTexture(cv); t.colorSpace = THREE.SRGBColorSpace;
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: t, transparent: true, depthWrite: false }));
  sp.scale.set(110, 31, 1); sp.position.set(x, y, z); parent.add(sp); return sp;
}
function makeWorldVisuals() {
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(6000, 6000), new THREE.MeshStandardMaterial({ color: 0xE9E4F3, roughness: 0.95 }));
  floor.position.z = BENCH; floor.receiveShadow = true; scene.add(floor);
  const c = 0x1E1233, b = BIN, o = b.in / 2 + b.wall / 2;
  addBox(b.in + 2 * b.wall, b.in + 2 * b.wall, 3, c, b.x, b.y, BENCH + 1.5);
  addBox(b.wall, b.in + 2 * b.wall, b.h, c, b.x - o, b.y, BENCH + b.h / 2);
  addBox(b.wall, b.in + 2 * b.wall, b.h, c, b.x + o, b.y, BENCH + b.h / 2);
  addBox(b.in, b.wall, b.h, c, b.x, b.y - o, BENCH + b.h / 2);
  addBox(b.in, b.wall, b.h, c, b.x, b.y + o, BENCH + b.h / 2);
  for (const [name, col_] of [['pad 1', 0x6B4FD8], ['pad 2', 0x2BA66F]]) { const [x, y] = LOC[name]; const m = addBox(70, 70, 1, col_, x, y, BENCH + 0.5, false); m.material.transparent = true; m.material.opacity = 0.35; label(name.replace('pad', 'Pad'), x + 62, y, col_); }
  for (const s of ['spot 1', 'spot 2', 'spot 3']) { const [x, y] = LOC[s]; const ring = new THREE.Mesh(new THREE.RingGeometry(24, 27, 40), new THREE.MeshBasicMaterial({ color: 0xB9AED6 })); ring.position.set(x, y, BENCH + 0.6); scene.add(ring); label(s.replace('spot', 'Spot'), x - 62, y, 0x6E6390); }
  label('Bin', BIN.x + 82, BIN.y, 0x1E1233);
}
const JUG_XY = [337, 283], CUP_XY = [341, 406];
const JUG_YAW = Math.atan2(JUG_XY[1], JUG_XY[0]) - Math.PI / 2;     // handle faces the arm
const START = {
  'red block': { kind: 'block', xy: LOC['spot 1'], color: 0xD93B2B, w: 30 },
  'blue block': { kind: 'block', xy: LOC['spot 2'], color: 0x2F6FD6, w: 30 },
  'yellow block': { kind: 'block', xy: LOC['spot 3'], color: 0xFFC31F, w: 30 },
  'green ball': { kind: 'ball', xy: [340, -250], color: 0x2E9E5B, w: 36 },
  'jug': { kind: 'jug', xy: JUG_XY, yaw: JUG_YAW, color: 0x9B82EA, water: 70 },
  'cup': { kind: 'cup', xy: CUP_XY, yaw: Math.atan2(CUP_XY[1], CUP_XY[0]), color: 0xFFC31F },
};
const CUP = { outer: 48, height: 64, wall: 5, floor: 6 }, HANDLE = { t: 6, len: 60, h: 24 };
const OBJ = {};   // name -> {mesh, body, kind, w, h, rel, corners, container}
let water = null; // instanced mesh

function cupMesh(color, handle, name) {
  const g = new THREE.Group(); g.matrixAutoUpdate = false;
  const glass = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.1, transparent: true, opacity: 0.28, depthWrite: false, side: THREE.DoubleSide });
  const trim = new THREE.MeshStandardMaterial({ color, roughness: 0.45 });
  const { outer: o, height: h } = CUP, vw = 4, hz = h / 2;
  const add = (w, d, hh, x, y, z, mat) => { const m = new THREE.Mesh(new THREE.BoxGeometry(w, d, hh), mat); m.position.set(x, y, z); m.renderOrder = mat === glass ? 3 : 0; m.castShadow = mat !== glass; g.add(m); return m; };
  add(o, o, CUP.floor, 0, 0, -hz + CUP.floor / 2, trim);
  add(vw, o, h - CUP.floor, o / 2 - vw / 2, 0, CUP.floor / 2, glass); add(vw, o, h - CUP.floor, -o / 2 + vw / 2, 0, CUP.floor / 2, glass);
  add(o - 2 * vw, vw, h - CUP.floor, 0, o / 2 - vw / 2, CUP.floor / 2, glass); add(o - 2 * vw, vw, h - CUP.floor, 0, -o / 2 + vw / 2, CUP.floor / 2, glass);
  for (const [w, d, x, y] of [[vw, o, o / 2 - vw / 2, 0], [vw, o, -o / 2 + vw / 2, 0], [o - 2 * vw, vw, 0, o / 2 - vw / 2], [o - 2 * vw, vw, 0, -o / 2 + vw / 2]]) add(w, d, 5, x, y, hz - 2.5, trim);
  if (handle) add(HANDLE.t, HANDLE.len, HANDLE.h, 0, -o / 2 - HANDLE.len / 2, hz - HANDLE.h / 2, trim);
  label(name[0].toUpperCase() + name.slice(1), 0, handle ? 10 : 0, 0x1E1233, g, hz + 16).scale.set(90, 25, 1);
  scene.add(g); return g;
}
function buildWorld() {
  if (P) { for (const b of [...P.world.bodies]) P.world.removeBody(b); }
  P = makePhysics(CANNON, { bench: BENCH });
  P.staticBox(0, 177, BENCH + 55, 420, 730, 110);           // pedestal under the arm and rack
  P.staticBox(0, 450, 0, 300, 92, 110);                     // tool rack
  P.addBin('bin', BIN.x, BIN.y, BIN.in, BIN.wall, BIN.h);
  for (const [name, s] of Object.entries(START)) {
    let o;
    if (s.kind === 'block') o = P.addBlock(name, s.xy[0], s.xy[1], s.w);
    else if (s.kind === 'ball') o = P.addBall(name, s.xy[0], s.xy[1], s.w);
    else o = P.addCup(name, s.xy[0], s.xy[1], { ...CUP, handle: s.kind === 'jug' ? HANDLE : null, yaw: s.yaw });
    let ob = OBJ[name];
    if (!ob) {
      let mesh;
      if (s.kind === 'block' || s.kind === 'ball') {
        const geo = s.kind === 'ball' ? new THREE.SphereGeometry(s.w / 2, 32, 20) : new THREE.BoxGeometry(s.w, s.w, s.w);
        mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: s.color, roughness: 0.45 }));
        mesh.castShadow = mesh.receiveShadow = true; mesh.matrixAutoUpdate = false; scene.add(mesh);
      } else mesh = cupMesh(s.color, s.kind === 'jug', name);
      ob = OBJ[name] = { mesh, kind: s.kind };
    }
    Object.assign(ob, { body: o.body, w: o.w, h: o.h, container: s.kind === 'jug' || s.kind === 'cup', rel: null });
    const hw = o.w / 2, hh = o.h / 2, pts = [];
    if (s.kind === 'ball') for (const v of [[0, 0, -hh], [hw, 0, 0], [-hw, 0, 0], [0, hw, 0], [0, -hw, 0]]) pts.push(new THREE.Vector3(...v));
    else for (const x of [-hw, hw]) for (const y of [-hw, hw]) for (const z of [-hh, hh]) pts.push(new THREE.Vector3(x, y, z));
    if (s.kind === 'jug') for (const x of [-3, 3]) for (const y of [-hw, -hw - HANDLE.len]) pts.push(new THREE.Vector3(x, y, hh - HANDLE.h));
    ob.corners = pts;
  }
  P.finalize();
  P.fillCup('jug', START.jug.water);
  P.settle(1.2);
  if (!water) {
    water = new THREE.InstancedMesh(new THREE.SphereGeometry(5.2, 12, 8), new THREE.MeshStandardMaterial({ color: 0x3A9BEA, roughness: 0.12, metalness: 0 }), P.water.length);
    water.castShadow = false; water.receiveShadow = true; water.renderOrder = 1; scene.add(water);
  }
  buildColliders(true);
  syncMeshes();
}
// kinematic copies of the fitted gripper so the arm can push things
let colliders = [];
const LINKBOX = {};      // link name -> {frame, c: centre, s: size} from the CAD meshes
const GRIP_BOXES = () => {
  if (!S.tool) return [];
  const f = FING[S.tool];
  return [{ s: [128, 100, 72], c: [0, 0, 59], what: 'gripper' },
    ...[1, -1].map(side => ({ s: [f.t, 20, f.z1 - f.z0], c: [side * (S.open / 2 + 0.75 + f.t / 2), 0, (f.z0 + f.z1) / 2], what: 'gripper' }))];
};
function buildColliders(fresh) {
  for (const c of colliders) P.world.removeBody(c.body);
  colliders = [];
  for (const [n, b] of Object.entries(LINKBOX)) colliders.push({ body: P.makeKinematicBox(...b.s), frame: b.frame, local: () => T(...b.c) });
  GRIP_BOXES().forEach((g, i) => colliders.push({ body: P.makeKinematicBox(...g.s), frame: 6, local: () => T(...GRIP_BOXES()[i].c) }));
  for (const c of colliders) { P.world.addBody(c.body); c.fresh = fresh !== false; }
}
const _p = new THREE.Vector3(), _q = new THREE.Quaternion(), _s = new THREE.Vector3();
function driveTo(body, m, dt, teleport) { m.decompose(_p, _q, _s); P.drive(body, [_p.x, _p.y, _p.z], _q, dt, teleport); }
function physicsTick(n) {
  const dt = n * STEP, L = chain(S.q), LT = L[6];
  for (const c of colliders) { driveTo(c.body, mul(L[c.frame], c.local()), dt, c.fresh); c.fresh = false; }
  if (S.held) driveTo(OBJ[S.held].body, mul(LT, OBJ[S.held].rel), dt, false);
  P.step(n);
}
const _m = new THREE.Matrix4(), _dummy = new THREE.Object3D();
function bodyMatrix(b, out = new THREE.Matrix4()) {
  _q.set(b.quaternion.x, b.quaternion.y, b.quaternion.z, b.quaternion.w);
  return out.compose(new THREE.Vector3(b.position.x * 1000, b.position.y * 1000, b.position.z * 1000), _q, new THREE.Vector3(1, 1, 1));
}
function syncMeshes() {
  for (const o of Object.values(OBJ)) { bodyMatrix(o.body, o.mesh.matrix); o.mesh.matrixWorldNeedsUpdate = true; }
  P.water.forEach((b, i) => { _dummy.position.set(b.position.x * 1000, b.position.y * 1000, b.position.z * 1000); _dummy.updateMatrix(); water.setMatrixAt(i, _dummy.matrix); });
  water.instanceMatrix.needsUpdate = true;
}
const objPos = n => { const p = OBJ[n].body.position; return new THREE.Vector3(p.x * 1000, p.y * 1000, p.z * 1000); };
const objQuat = n => { const q = OBJ[n].body.quaternion; return new THREE.Quaternion(q.x, q.y, q.z, q.w); };
const localAxis = (n, v) => v.clone().applyQuaternion(objQuat(n));
function supportTop(x, y, ignore = []) { return P.supportTop(x, y, ignore.filter(Boolean).map(n => OBJ[n].body)); }
function bodyTop(n) { const b = OBJ[n].body; b.updateAABB(); return b.aabb.upperBound.z * 1000; }
function bodyBottom(n) { const b = OBJ[n].body; b.updateAABB(); return b.aabb.lowerBound.z * 1000; }
function uprightAxis(n) {   // which local axis points up, and how well
  const ups = [[0, 0, 1], [0, 0, -1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]].map(v => new THREE.Vector3(...v));
  let best = null; for (const v of ups) { const d = localAxis(n, v).z; if (!best || d > best.d) best = { v, d }; }
  return best;
}
function locXY(name) {
  if (OBJ[name]) { const p = objPos(name); return [p.x, p.y]; }
  const v = LOC[name]; if (!v) fail(`I don’t know where “${name}” is.`); return v;
}
// where and how to hold each kind of thing: grasp point (world), finger axis choices, width between the fingers
function graspInfo(n) {
  const o = OBJ[n], pos = objPos(n);
  if (o.kind === 'ball') return { p: pos, axes: [radialX(pos.x, pos.y)], w: o.w };
  const up = uprightAxis(n);
  if (o.kind === 'block') {
    if (up.d < 0.94) fail(`The ${n} is leaning at an angle, so I can’t get a flat grip on it.`);
    const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(v => new THREE.Vector3(...v)).filter(v => Math.abs(v.dot(up.v)) < 0.5).map(v => localAxis(n, v).setZ(0).normalize());
    return { p: pos, axes, w: o.w };
  }
  if (up.v.z !== 1 || up.d < 0.94) fail(`The ${n} has fallen over. Press Reset to stand it back up.`);
  if (o.kind === 'cup') return { p: pos.clone().add(localAxis(n, new THREE.Vector3(0, 0, o.h / 2 - 18))), axes: [localAxis(n, new THREE.Vector3(1, 0, 0)).setZ(0).normalize(), localAxis(n, new THREE.Vector3(0, 1, 0)).setZ(0).normalize()], w: o.w };
  return { p: pos.clone().add(localAxis(n, new THREE.Vector3(0, -o.w / 2 - HANDLE.len / 2, o.h / 2 - 12))), axes: [localAxis(n, new THREE.Vector3(1, 0, 0)).setZ(0).normalize()], w: HANDLE.t };
}
function bestAxis(axes, p) {   // finger direction that needs the least wrist twist
  const r = radialX(p.x, p.y); let best = null;
  for (const a of axes) for (const s of [1, -1]) { const v = a.clone().multiplyScalar(s), d = v.dot(r); if (!best || d > best.d) best = { v, d }; }
  return best.v;
}
const graspZ = p => Math.max(p.z, BENCH + tipDepth() + 3);

// ---------------------------------------------------------------- robot API used by the blocks
const fmt = v => Math.round(v);
const needTool = () => { if (!S.tool) fail('Fit a gripper first: use “change tool to”.'); };
function heldOffset() {   // horizontal offset from the held thing's centre to the TCP
  if (!S.held) return new THREE.Vector3();
  return toolTCP().sub(objPos(S.held)).setZ(0);
}
const hang = () => S.held ? toolTCP().z - bodyBottom(S.held) : 0;
const impl = {
  async tick() { check(); await frame(); },
  async wait(s) { const end = simT + Math.max(0, +s || 0); while (simT < end) { check(); await frame(); } },
  async home() {
    if (S.held && heldWater() > 0) fail('Put the water down before going home, or it will spill.');
    await animateQ([HOME_Q]);
  },
  async setJoint(j, deg) { const q = S.q.slice(); q[j] = +deg; const l = K.LIM[j]; if (deg < l[0] || deg > l[1]) fail(`Joint ${j + 1} only turns from ${l[0]}° to ${l[1]}°.`); await animateQ([q]); },
  async changeJoint(j, d) { await impl.setJoint(j, S.q[j] + (+d)); },
  async moveXYZ(x, y, z) {
    needTool();
    const target = new THREE.Vector3(+x, +y, BENCH + (+z));
    if (S.held && heldWater() > 0) return lineTo(tcpToOrigin(target), curX());
    await animateQ([needIK(tcpToOrigin(target), radialX(+x, +y), `x ${fmt(x)}, y ${fmt(y)}, z ${fmt(z)}`)]);
  },
  async moveBy(dx, dy, dz) { needTool(); const p = toolTCP(); await lineTo(tcpToOrigin(new THREE.Vector3(p.x + (+dx), p.y + (+dy), p.z + (+dz))), curX()); },
  async moveAbove(name) {
    if (name === 'home') return impl.home();
    needTool();
    const [x, y] = locXY(name), off = heldOffset();
    const top = Math.max(supportTop(x, y, [S.held]), BENCH + 40);
    const p = new THREE.Vector3(x + off.x, y + off.y, top + 70 + hang());
    if (S.held && heldWater() > 0) return carryTo(p, curX());
    await animateQ([needIK(tcpToOrigin(p), S.held ? curX() : radialX(x, y), name)]);
  },
  async gripTo(target) {
    needTool();
    target = Math.max(4, Math.min(52, +target));
    if (S.held && target > S.open) release();
    const LT = chain(S.q)[6], inv = LT.clone().invert(), f = FING[S.tool];
    let catchN = null, stopAt = target;
    if (!S.held && target < S.open) {
      for (const n of Object.keys(OBJ)) {
        let g; try { g = graspInfo(n); } catch { continue; }
        const lp = g.p.clone().applyMatrix4(inv);
        if (Math.abs(lp.x) > S.open / 2 || Math.abs(lp.y) > 12 || lp.z < f.z0 - 4 || lp.z > f.z1 + 2) continue;
        const xw = col(LT, 0).setZ(0).normalize();
        if (OBJ[n].kind !== 'ball' && Math.max(...g.axes.map(a => Math.abs(a.dot(xw)))) < 0.96) continue;   // twisted: fingers land on corners
        if (g.w > target && g.w <= S.open + 0.1) { catchN = n; stopAt = g.w; break; }
      }
    }
    const from = S.open, dur = Math.abs(stopAt - from) / 40 + 0.08, t0 = simT;
    while (true) { check(); await frame(); check(); const t = Math.min((simT - t0) / dur, 1); setOpen(from + (stopAt - from) * t); placeRobot(); if (t >= 1) break; }
    if (catchN) {
      const o = OBJ[catchN];
      if (o.kind === 'ball' && S.tool === 'A') { await impl.gripTo(44); fail('The ball slipped out! Round things need gripper B (the V-groove one).'); }
      S.held = catchN; o.rel = mul(chain(S.q)[6].clone().invert(), bodyMatrix(o.body)); P.setHeld(catchN, true);
    }
    placeRobot();
  },
  async open() { await impl.gripTo(52); },
  async close() { await impl.gripTo(4); },
  async pickUp(name) {
    if (!OBJ[name]) fail(`There’s no ${name}.`);
    needTool();
    if (S.held === name) return;
    if (S.held) fail(`I’m already holding the ${S.held}. Place it first.`);
    const g = graspInfo(name);
    if (g.w > 52) fail(`The ${name} is too wide for the gripper.`);
    const xd = bestAxis(g.axes, g.p);
    const top = Math.max(supportTop(g.p.x, g.p.y), bodyTop(name), BENCH + 40);
    const above = new THREE.Vector3(g.p.x, g.p.y, top + 70);
    await animateQ([needIK(tcpToOrigin(above), xd, `the ${name}`)]);
    await impl.open();
    await lineTo(tcpToOrigin(new THREE.Vector3(g.p.x, g.p.y, graspZ(g.p))), xd);
    await impl.close();
    if (S.held !== name) { await impl.open(); fail(`I missed the ${name}. Did it move?`); }
    await lineTo(tcpToOrigin(above), xd, heldWater() ? 40 : 60);
  },
  async placeOn(name) {
    if (!S.held) fail('I’m not holding anything to place.');
    if (name === S.held) fail('I can’t put something on top of itself!');
    const [x, y] = locXY(name), off = heldOffset(), h = hang(), xd = curX();
    const top = supportTop(x, y, [S.held]);
    const above = new THREE.Vector3(x + off.x, y + off.y, Math.max(top, BENCH + 40) + 70 + h);
    if (heldWater() > 0) await carryTo(above, xd); else await impl.moveAbove(name);
    await lineTo(tcpToOrigin(new THREE.Vector3(x + off.x, y + off.y, top + h + 2)), xd, heldWater() ? 40 : 60);
    await impl.open();
    const p = toolTCP();
    await lineTo(tcpToOrigin(new THREE.Vector3(p.x, p.y, Math.max(p.z + 70, top + 60))), xd);
  },
  async pourInto(name) {
    if (!S.held) fail('Pick up the jug first.');
    const o = OBJ[S.held];
    if (o.kind === 'cup') fail('Pouring from the cup would splash the gripper. Use the jug: it has a handle.');
    if (o.kind !== 'jug') fail(`The ${S.held} has nothing to pour.`);
    if (name === S.held) fail('I can’t pour the jug into itself!');
    let tc, rim;
    if (OBJ[name]) {
      if (OBJ[name].kind === 'cup') { graspInfo(name); }
      tc = objPos(name); rim = bodyTop(name);
    } else { const [x, y] = locXY(name); tc = new THREE.Vector3(x, y, BENCH); rim = name === 'bin' ? BENCH + BIN.h : supportTop(x, y, [S.held]); }
    say(`Pouring into the ${name}…`);
    const plan = planPour(tc, rim);
    if (!plan) fail(`I can’t find a good angle to pour into the ${name}. Try moving it closer to the arm.`);
    await carryTo(plan.above, plan.xd);
    await lineTo(plan.prePO, plan.xd, 30);
    await followTimed(plan.qs, plan.times);
    await lineTo(plan.prePO.clone().add(new THREE.Vector3(0, 0, 40)), plan.xd, 30);
  },
  async changeTool(want) {
    if (S.tool === want) return;
    if (S.held) fail('Put down what you’re holding before changing tools.');
    if (S.tool) await dock(S.tool);
    if (want) await fetchTool(want);
  },
  say(text) { say(String(text)); },
  holding: () => !!S.held,
  holdingName: () => S.held || 'nothing',
  tool: () => S.tool ? `gripper ${S.tool}` : 'none',
  pos(axis) { const p = toolTCP(); return fmt(axis === 'z' ? p.z - BENCH : p[axis]); },
  joint: j => fmt(S.q[j]),
  isAt(obj, place) {
    if (!OBJ[obj] || S.held === obj || obj === place) return false;
    const [x, y] = locXY(place), p = objPos(obj);
    const r = place === 'bin' ? BIN.in / 2 : OBJ[place] ? OBJ[place].w / 2 + 4 : 40;
    if (Math.hypot(p.x - x, p.y - y) > r) return false;
    if (OBJ[place]) return p.z > objPos(place).z;    // on top of (or inside) it
    return true;
  },
  waterIn(name) { return Math.round(100 * P.waterIn(name) / P.water.length); },
  setSpeed(p) { S.pct = Math.max(10, Math.min(100, +p)); },
};
// keep the tool pointing down, lift up first, travel level, then lower: for carrying water
async function carryTo(p, xd) {
  const cur = toolTCP(), high = Math.max(cur.z, p.z);
  if (cur.z < high - 1) await lineTo(tcpToOrigin(new THREE.Vector3(cur.x, cur.y, high)), curX(), 40);
  await lineTo(tcpToOrigin(new THREE.Vector3(p.x, p.y, high)), xd, 40);
  if (high > p.z + 1) await lineTo(tcpToOrigin(p), xd, 40);
}
// plan a pour: tip the jug about its spout lip, which sits just inside the target's rim; keep the jug clear of the rim
const PLANLOG = [];
function solidsFor(tc) {   // the fixed solids, plus the thing we are pouring into
  const out = SOLIDS.map(s => s[1]);
  for (const [n, o] of Object.entries(OBJ)) if (n !== S.held && objPos(n).distanceTo(tc) < 1) out.push(obbFrom(bodyMatrix(o.body), [0, 0, 0], [o.w, o.w, o.h]));
  return out;
}
function planPour(tc, rim) {
  PLANLOG.length = 0;
  const o = OBJ[S.held], rel = o.rel, relInv = rel.clone().invert();
  const lip = new THREE.Vector3(0, o.w / 2, o.h / 2);
  const pts = o.corners.filter(p => p.y > -o.w / 2 - 1);     // jug body only; the handle rises as it tips
  const base = Math.atan2(tc.y, tc.x);
  const sched = [[0, 0], [45, 1.2], [95, 4.7], [105, 5.7], [105, 7.2], [0, 8.7]];   // tested: 100° already empties the jug
  const angs = []; for (let a = 0; a <= 105; a += 2.5) angs.push(a);
  // tipping towards the arm keeps the wrist inside its range, so try that first
  for (const off of [130, -130, 105, -105, 155, -155, 180, 80, -80, 0]) {
    const yaw = base + off * D2R, d = new THREE.Vector3(Math.cos(yaw), Math.sin(yaw), 0);
    const q0 = new THREE.Quaternion().setFromAxisAngle(UP, yaw - Math.PI / 2);
    const axis = UP.clone().cross(d).normalize();
    const toolAt = th => {
      const q = new THREE.Quaternion().setFromAxisAngle(axis, th * D2R).multiply(q0);
      let minz = Infinity; for (const p of pts) minz = Math.min(minz, p.clone().sub(lip).applyQuaternion(q).z);
      const piv = tc.clone().addScaledVector(d, -8).setZ(rim + 5 - minz);
      const jugM = new THREE.Matrix4().compose(piv.clone().add(lip.clone().negate().applyQuaternion(q)), q, new THREE.Vector3(1, 1, 1));
      return mul(jugM, relInv);
    };
    const pre = toolAt(0), preO = col(pre, 3), xd = col(pre, 0);
    const qPre = ik(preO, DOWN, xd); if (!qPre) { PLANLOG.push([off, 'pre']); continue; }
    let q = qPre, ok = true; const qa = {};
    for (const a of angs) {
      const m = toolAt(a), qn = ik(col(m, 3), col(m, 2), col(m, 0), true, q);
      if (!qn || qn.some((v, i) => Math.abs(v - q[i]) > 25)) { PLANLOG.push([off, a, qn ? 'jump' : 'ik', q.map(Math.round)]); ok = false; break; }
      // fingers and wrist must stay above the table
      const LT = chain(qn)[6]; if (tcpOf(LT).z < BENCH + 10 || col(LT, 3).z < BENCH + 10) { PLANLOG.push([off, a, 'low']); ok = false; break; }
      if (robotBoxes(LT).some(([who, box]) => solidsFor(tc).some(sol => obbHit(box, sol)))) { PLANLOG.push([off, a, 'bump']); ok = false; break; }
      qa[a] = qn; q = qn;
    }
    if (!ok) continue;
    // build the timed path from the schedule
    const qs = [], times = [];
    for (let s = 1; s < sched.length; s++) {
      const [a0, t0] = sched[s - 1], [a1, t1] = sched[s];
      const n = Math.max(1, Math.round(Math.abs(a1 - a0) / 2.5));
      for (let i = 1; i <= n; i++) { const a = a0 + (a1 - a0) * i / n; qs.push(qa[Math.round(a / 2.5) * 2.5]); times.push(t0 + (t1 - t0) * i / n); }
    }
    const preTCP = tcpOf(pre);
    return { prePO: preO, xd: xd.setZ(0).normalize(), above: new THREE.Vector3(preTCP.x, preTCP.y, preTCP.z + 40), qs, times };
  }
  return null;
}
function release() {
  const n = S.held; if (!n) return;
  S.held = null; OBJ[n].rel = null; P.setHeld(n, false);
}
// tool changing: same waypoints as the tested CAD plan (rack slot 1 = gripper A, slot 2 = gripper B)
const XD_RACK = new THREE.Vector3(1, 0, 0);
async function dock(h) {
  const xs = RACK.xs[h === 'A' ? 0 : 1], z = RACK.z_mate + RACK.Z_MATE, yo = RACK.y - 66;
  say(`Parking gripper ${h} in the rack…`);
  S.docking = true; try {
  await animateQ([needIK(new THREE.Vector3(xs, yo, z + 60), XD_RACK, 'the tool rack')]);
  await lineTo(new THREE.Vector3(xs, yo, z), XD_RACK);
  await lineTo(new THREE.Vector3(xs, RACK.y, z), XD_RACK);
  S.heads[h] = 'slot'; S.tool = null; setOpen(30); buildColliders(); placeRobot(); await impl.wait(0.3);
  await lineTo(new THREE.Vector3(xs, RACK.y, z + 40), XD_RACK);
  } finally { S.docking = false; }
}
async function fetchTool(h) {
  const xs = RACK.xs[h === 'A' ? 0 : 1], z = RACK.z_mate + RACK.Z_MATE, yo = RACK.y - 66;
  say(`Picking up gripper ${h}…`);
  S.docking = true; try {
  const p = col(chain(S.q)[6], 3);
  if (p.y > RACK.y - 120 && p.z > z) await lineTo(new THREE.Vector3(xs, RACK.y, z + 40), XD_RACK);
  else await animateQ([needIK(new THREE.Vector3(xs, RACK.y, z + 40), XD_RACK, 'the tool rack')]);
  await lineTo(new THREE.Vector3(xs, RACK.y, z), XD_RACK);
  S.heads[h] = 'robot'; S.tool = h; setOpen(30); placeRobot(); buildColliders(); await impl.wait(0.3);
  await lineTo(new THREE.Vector3(xs, yo, z), XD_RACK);
  await lineTo(new THREE.Vector3(xs, yo, z + 60), XD_RACK);
  } finally { S.docking = false; }
  say(`Gripper ${h} fitted.`);
}


// what the blocks call: every command waits for the parts of the robot it needs
const LOCKED = { gripTo: ['grip'], open: ['grip'], close: ['grip'] };
const FREE = new Set(['tick', 'wait', 'say', 'holding', 'holdingName', 'tool', 'pos', 'joint', 'isAt', 'waterIn', 'setSpeed']);
const api = {};
for (const [k, f] of Object.entries(impl)) {
  if (FREE.has(k)) api[k] = f;
  else if (k === 'setJoint' || k === 'changeJoint') api[k] = (j, v) => withRes([+j], () => f(+j, v));
  else api[k] = (...a) => withRes(LOCKED[k] || ALL, () => f(...a));
}
// run several scripts at once; if one fails, stop the others
api.all = async (fns) => {
  let first = null;
  const rs = await Promise.allSettled(fns.map(fn => fn().catch(e => { if (!first && e.message !== '__stop__') first = e; S.stop = true; throw e; })));
  if (first) throw first;
  const st = rs.find(r => r.status === 'rejected'); if (st) throw st.reason;
};
// ---------------------------------------------------------------- status panel
const jEl = $('joints'); jEl.innerHTML = [1, 2, 3, 4, 5, 6].map(i => `<div><span>J${i}</span><b id="j${i}">0°</b></div>`).join('');
function status(L) {
  const p = tcpOf(L[6]);
  $('s-x').textContent = fmt(p.x); $('s-y').textContent = fmt(p.y); $('s-z').textContent = fmt(p.z - BENCH);
  $('s-tool').textContent = S.tool ? `Gripper ${S.tool}` : 'none';
  $('s-hold').textContent = S.held || 'nothing';
  $('s-open').textContent = `${fmt(S.open)} mm`;
  S.q.forEach((v, i) => $(`j${i + 1}`).textContent = `${fmt(v)}°`);
}
function say(t) { $('say').textContent = t; }
let toastT;
function toast(msg, err) { const t = $('toast'); t.textContent = msg; t.className = err ? 'err' : ''; t.style.display = 'block'; clearTimeout(toastT); toastT = setTimeout(() => t.style.display = 'none', 6000); }

// ---------------------------------------------------------------- main loop
let last = performance.now(), acc = 0;
const MAXSUB = 40;
const visible = () => !$('sim').hidden;
renderer.setAnimationLoop(now => {
  const dt = Math.min((now - last) / 1000, 0.1); last = now;
  if (ready) {
    acc += dt * S.speed;
    let n = Math.floor(acc / STEP);
    if (n > MAXSUB) { n = MAXSUB; acc = 0; } else acc -= n * STEP;
    if (n > 0) { physicsTick(n); simT += n * STEP; syncMeshes(); }
  }
  if (visible()) { controls.update(); renderer.render(scene, camera); }
  if (waiters.length) waiters.splice(0).forEach(r => r());
});

// ---------------------------------------------------------------- load
async function loadMesh() {
  const man = await fetch(new URL('gyzmo_mesh.json', import.meta.url)).then(r => r.json());
  const txt = await fetch(new URL('gyzmo_mesh.b64.txt', import.meta.url)).then(r => r.text());
  const raw = atob(txt.trim()), bin = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) bin[i] = raw.charCodeAt(i);
  return [man, bin.buffer];
}
const loaded = (async () => {
  const [man, bin] = await loadMesh();
  K = man.kin; RACK = man.rack;
  slotMat = i => mul(T(RACK.xs[i], RACK.y, RACK.z_mate + RACK.Z_MATE), Rx(180));
  for (const [n, meshes] of Object.entries(man.groups)) makeGroup(n, meshes, bin, man.scale);
  groups.base.matrix.identity(); groups.pedestal.matrix.identity(); groups.rack.matrix.identity();
  // tight collision shapes for the arm: slice each link along its longest side and wrap every slice in its own box
  [['upper_arm', 1], ['forearm_root', 2], ['forearm', 3], ['wrist', 4], ['master', 6]].forEach(([n, frame]) => {
    const pts = [];
    for (const m of groups[n].children) { const a = m.geometry.attributes.position.array; for (let i = 0; i < a.length; i += 3) pts.push([a[i], a[i + 1], a[i + 2]]); }
    const lo = [0, 1, 2].map(k => Math.min(...pts.map(p => p[k]))), hi = [0, 1, 2].map(k => Math.max(...pts.map(p => p[k])));
    const ax = [0, 1, 2].reduce((b, k) => hi[k] - lo[k] > hi[b] - lo[b] ? k : b, 0);
    const N = Math.max(1, Math.ceil((hi[ax] - lo[ax]) / 25)), slices = [...Array(N)].map(() => ({ lo: [Infinity, Infinity, Infinity], hi: [-Infinity, -Infinity, -Infinity] }));
    for (const p of pts) {
      const sl = slices[Math.min(N - 1, Math.floor((p[ax] - lo[ax]) / (hi[ax] - lo[ax] + 1e-9) * N))];
      for (let k = 0; k < 3; k++) { sl.lo[k] = Math.min(sl.lo[k], p[k]); sl.hi[k] = Math.max(sl.hi[k], p[k]); }
    }
    slices.filter(sl => sl.lo[0] < Infinity).forEach((sl, i) => {
      LINKBOX[`${n}_${i}`] = { frame, c: [0, 1, 2].map(k => (sl.lo[k] + sl.hi[k]) / 2), s: [0, 1, 2].map(k => Math.max(sl.hi[k] - sl.lo[k], 4)) };
    });
  });
  const bb = new THREE.Box3().setFromObject(groups.pedestal); BENCH = Math.round(bb.min.z);
  makeWorldVisuals(); makeSolids(); setOpen(30); buildWorld(); placeRobot(); resize();
  $('loading').remove(); $('run').disabled = false; ready = true;
})().catch(e => { console.error(e); $('loading').textContent = 'Could not load the robot model. ' + e.message; throw e; });

// ---------------------------------------------------------------- run / stop / reset
window.gyzmo = {
  api, S, loaded, get simT() { return simT; }, objPos: n => objPos(n).toArray(), P: () => P, OBJ,
  async run(code) {
    if (S.running || !ready) return;
    S.running = true; S.stop = false; busy.clear(); queue.length = 0;
    $('run').disabled = true; $('stop').disabled = false; $('reset').disabled = true;
    say('Running…');
    try {
      const AsyncFunction = Object.getPrototypeOf(async function () {}).constructor;
      await new AsyncFunction('api', code)(api);
      say('Done!');
    } catch (e) {
      if (e.message === '__stop__') say('Stopped.');
      else if (e instanceof RobotError) { say(e.message); toast(e.message, true); }
      else { console.error(e); toast('Something went wrong: ' + e.message, true); say('Something went wrong: ' + e.message); }
    } finally {
      busy.clear(); queue.length = 0;
      S.running = false; $('run').disabled = false; $('stop').disabled = true; $('reset').disabled = false;
    }
  },
  stop() { S.stop = true; },
  reset() {
    if (S.running) return;
    S.q = HOME_Q.slice(); S.tool = 'A'; S.docking = false; S.heads = { A: 'robot', B: 'slot' }; S.held = null; S.pct = 100;
    setOpen(30); buildWorld(); placeRobot(); say('Ready. Snap blocks under “when ⚑ clicked”, then press Run.');
  },
  setSpeed(x) { S.speed = x; },
  resize,
  _dbg: { LINKBOX, scene, camera, controls, renderer, PLANLOG, ik, tcpToOrigin, radialX, THREE, chain, DOWN },
};
