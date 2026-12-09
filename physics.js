// Gyzmo simulator physics: rigid blocks, a ball, cups and particle water on cannon-es.
// The public API works in millimetres; the engine itself runs in metres and seconds.
export const STEP = 1 / 240;   // fixed physics step, simulated seconds

export function makePhysics(CANNON, { bench }) {
  const K = 0.001;
  const world = new CANNON.World({ gravity: new CANNON.Vec3(0, 0, -9.81) });
  world.broadphase = new CANNON.SAPBroadphase(world);
  world.broadphase.axisIndex = 2;
  world.allowSleep = false;
  world.solver.iterations = 20;
  world.solver.tolerance = 1e-7;

  const solid = new CANNON.Material('solid'), wet = new CANNON.Material('water');
  world.defaultContactMaterial.friction = 0.5;
  world.defaultContactMaterial.restitution = 0.05;
  world.addContactMaterial(new CANNON.ContactMaterial(solid, solid, { friction: 0.5, restitution: 0.05 }));
  world.addContactMaterial(new CANNON.ContactMaterial(wet, wet, { friction: 0, restitution: 0 }));
  world.addContactMaterial(new CANNON.ContactMaterial(wet, solid, { friction: 0.02, restitution: 0 }));

  const v3 = (x, y, z) => new CANNON.Vec3(x * K, y * K, z * K);
  const statics = [];
  function staticBox(cx, cy, cz, w, d, h) {
    const b = new CANNON.Body({ mass: 0, type: CANNON.Body.STATIC, material: solid, position: v3(cx, cy, cz) });
    b.addShape(new CANNON.Box(v3(w / 2, d / 2, h / 2)));
    world.addBody(b); statics.push(b); return b;
  }
  const ground = new CANNON.Body({ mass: 0, type: CANNON.Body.STATIC, material: solid, position: v3(0, 0, bench) });
  ground.addShape(new CANNON.Plane());
  world.addBody(ground);

  const objects = {};       // name -> {body, kind, w, h, ...}
  const containers = {};    // name -> {body?, inner, floorZ, rimZ} (interior in body frame, or static)
  const water = [];         // particle bodies
  const WATER_R = 4;

  function addBlock(name, x, y, size, mass = 0.03) {
    const b = new CANNON.Body({ mass, material: solid, position: v3(x, y, bench + size / 2) });
    b.addShape(new CANNON.Box(v3(size / 2, size / 2, size / 2)));
    b.linearDamping = 0.02; b.angularDamping = 0.05;
    world.addBody(b);
    return (objects[name] = { name, body: b, kind: 'block', w: size, h: size });
  }
  function addBall(name, x, y, d, mass = 0.03) {
    const b = new CANNON.Body({ mass, material: solid, position: v3(x, y, bench + d / 2) });
    b.addShape(new CANNON.Sphere(d / 2 * K));
    b.linearDamping = 0.05; b.angularDamping = 0.35;    // rolling resistance on a mat
    world.addBody(b);
    return (objects[name] = { name, body: b, kind: 'ball', w: d, h: d, round: true });
  }
  // open-topped square cup; body origin at its geometric centre
  // a jug is a cup with a flat handle fin sticking out of its back (local -y), for the gripper to hold
  function addCup(name, x, y, { outer = 48, height = 64, wall = 5, floor = 6, mass = 0.06, handle = null, yaw = 0 } = {}) {
    const b = new CANNON.Body({ mass, material: solid, position: v3(x, y, bench + height / 2) });
    const hz = height / 2, o = outer / 2, iw = outer - 2 * wall;
    b.addShape(new CANNON.Box(v3(o, o, floor / 2)), v3(0, 0, -hz + floor / 2));
    b.addShape(new CANNON.Box(v3(wall / 2, o, hz)), v3(o - wall / 2, 0, 0));
    b.addShape(new CANNON.Box(v3(wall / 2, o, hz)), v3(-o + wall / 2, 0, 0));
    b.addShape(new CANNON.Box(v3(iw / 2, wall / 2, hz)), v3(0, o - wall / 2, 0));
    b.addShape(new CANNON.Box(v3(iw / 2, wall / 2, hz)), v3(0, -o + wall / 2, 0));
    if (handle) b.addShape(new CANNON.Box(v3(handle.t / 2, handle.len / 2, handle.h / 2)), v3(0, -o - handle.len / 2, hz - handle.h / 2));
    b.quaternion.setFromEuler(0, 0, yaw);
    b.linearDamping = 0.02; b.angularDamping = 0.05;
    world.addBody(b);
    containers[name] = { body: b, inner: iw, floorZ: -hz + floor, rimZ: hz };
    return (objects[name] = { name, body: b, kind: handle ? 'jug' : 'cup', w: outer, h: height, inner: iw, wall, floor, handle });
  }
  function addBin(name, x, y, inner, wall, h) {
    const o = inner / 2 + wall / 2;
    staticBox(x, y, bench + 1.5, inner + 2 * wall, inner + 2 * wall, 3);
    staticBox(x - o, y, bench + h / 2, wall, inner + 2 * wall, h);
    staticBox(x + o, y, bench + h / 2, wall, inner + 2 * wall, h);
    staticBox(x, y - o, bench + h / 2, inner, wall, h);
    staticBox(x, y + o, bench + h / 2, inner, wall, h);
    containers[name] = { x, y, z: bench, inner, floorZ: 3, rimZ: h };
  }
  // fill a cup with n water particles in a loose grid; call settle() afterwards
  function fillCup(name, n) {
    const c = objects[name], cols = Math.floor((c.inner - 1) / (2 * WATER_R + 0.6));
    const pitch = (c.inner - 2 * WATER_R - 0.5) / Math.max(cols - 1, 1);
    for (let i = 0; i < n; i++) {
      const layer = Math.floor(i / (cols * cols)), r = i % (cols * cols);
      const lx = -c.inner / 2 + WATER_R + 0.25 + (r % cols) * pitch + (layer % 2) * 0.7;
      const ly = -c.inner / 2 + WATER_R + 0.25 + Math.floor(r / cols) * pitch;
      const lz = -c.h / 2 + c.floor + WATER_R + 0.3 + layer * (2 * WATER_R + 0.3);
      const b = new CANNON.Body({ mass: 4 / 3 * Math.PI * (WATER_R * K) ** 3 * 1000, material: wet,
        position: c.body.pointToWorldFrame(new CANNON.Vec3(lx * K, ly * K, lz * K)) });
      b.addShape(new CANNON.Sphere(WATER_R * K));
      b.linearDamping = 0.15; b.angularDamping = 0.6;
      world.addBody(b); water.push(b);
    }
  }
  function settle(seconds) { for (let i = 0, n = Math.round(seconds / STEP); i < n; i++) world.step(STEP); }

  // kinematic bodies follow a pose given in mm + quaternion {x,y,z,w}
  function makeKinematicBox(w, d, h) {
    const b = new CANNON.Body({ mass: 0, type: CANNON.Body.KINEMATIC, material: solid });
    b.addShape(new CANNON.Box(v3(w / 2, d / 2, h / 2)));
    b.collisionResponse = true;
    return b;
  }
  const drives = new Map();   // body -> {tp, tq}
  function drive(body, pmm, q, T, teleport) {
    const tp = v3(pmm[0], pmm[1], pmm[2]), tq = new CANNON.Quaternion(q.x, q.y, q.z, q.w);
    if (teleport || !(T > 0)) {
      body.position.copy(tp); body.quaternion.copy(tq); body.previousPosition.copy(tp);
      body.velocity.setZero(); body.angularVelocity.setZero();
    } else {
      body.velocity.set((tp.x - body.position.x) / T, (tp.y - body.position.y) / T, (tp.z - body.position.z) / T);
      const dq = tq.mult(body.quaternion.conjugate());
      if (dq.w < 0) { dq.x = -dq.x; dq.y = -dq.y; dq.z = -dq.z; dq.w = -dq.w; }
      const s = Math.sqrt(Math.max(0, 1 - dq.w * dq.w)), ang = 2 * Math.acos(Math.min(1, dq.w));
      if (s < 1e-9) body.angularVelocity.setZero();
      else body.angularVelocity.set(dq.x / s * ang / T, dq.y / s * ang / T, dq.z / s * ang / T);
    }
    drives.set(body, { tp, tq });
  }
  function step(n) {
    for (let i = 0; i < n; i++) world.step(STEP);
    for (const [b, d] of drives) { b.position.copy(d.tp); b.quaternion.copy(d.tq); b.velocity.setZero(); b.angularVelocity.setZero(); }
    drives.clear();
  }
  function setHeld(name, held) {
    const b = objects[name].body;
    if (held) { b.type = CANNON.Body.KINEMATIC; b.mass = 0; b.updateMassProperties(); b.velocity.setZero(); b.angularVelocity.setZero(); }
    else { b.type = CANNON.Body.DYNAMIC; b.mass = objects[name].mass0; b.updateMassProperties(); b.wakeUp(); }
  }
  for (const o of Object.values(objects)) o.mass0 = o.body.mass;

  // what is under (x, y)? highest top surface in mm, ignoring the given bodies and all water
  function supportTop(x, y, ignore = []) {
    let top = bench;
    const px = x * K, py = y * K;
    for (const b of world.bodies) {
      if (b === ground || b.material === wet || ignore.includes(b) || b.type === CANNON.Body.KINEMATIC) continue;
      b.updateAABB();
      const a = b.aabb;
      if (px > a.lowerBound.x - 0.006 && px < a.upperBound.x + 0.006 && py > a.lowerBound.y - 0.006 && py < a.upperBound.y + 0.006) top = Math.max(top, a.upperBound.z / K);
    }
    return top;
  }
  // how many water particles are inside a container's interior
  const tmp = new CANNON.Vec3();
  function waterIn(name) {
    const c = containers[name]; if (!c) return 0;
    let n = 0;
    for (const w of water) {
      let lx, ly, lz;
      if (c.body) { c.body.pointToLocalFrame(w.position, tmp); lx = tmp.x / K; ly = tmp.y / K; lz = tmp.z / K; }
      else { lx = w.position.x / K - c.x; ly = w.position.y / K - c.y; lz = w.position.z / K - c.z; }
      if (Math.abs(lx) < c.inner / 2 + 0.5 && Math.abs(ly) < c.inner / 2 + 0.5 && lz > c.floorZ - 1 && lz < c.rimZ + 4) n++;
    }
    return n;
  }
  const pose = b => ({ p: [b.position.x / K, b.position.y / K, b.position.z / K], q: { x: b.quaternion.x, y: b.quaternion.y, z: b.quaternion.z, w: b.quaternion.w } });
  return { world, CANNON, K, objects, containers, water, WATER_R, addBlock, addBall, addCup, addBin, staticBox, fillCup, settle,
    makeKinematicBox, drive, step, setHeld, supportTop, waterIn, pose,
    finalize() { for (const o of Object.values(objects)) o.mass0 = o.body.mass; } };
}
