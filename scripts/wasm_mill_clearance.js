#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Moves the browser machine through its travel and reports parts that would hit
// each other, by the corners of one link inside the solid blocks of another.
// Usage: node scripts/wasm_mill_clearance.js [travel | slides | skiving | change | arm | chain | pots | round]   (default all, side by side)
"use strict";
const PARTS = ["travel", "slides", "skiving", "change", "arm", "chain", "pots", "round"], part = process.argv[2];
if (!part) {
  Promise.all(PARTS.map((q) => new Promise((done) => require("child_process").execFile(process.execPath, [__filename, q], (bad, out, err) => { process.stdout.write(`${q}: ${out}${err}`); done(bad); }))))
    .then((all) => { process.exitCode = all.some(Boolean) ? 1 : 0; });
  return;
}
if (!PARTS.includes(part)) { console.error(`no part ${part}; there are ${PARTS.join(", ")}`); process.exit(2); }
const FINE = part === "pots" || part === "round", path = require("path");
const root = path.join(__dirname, "..");
global.THREE = require(path.join(root, "machines", "vendor", "three.min.js"));
const Mill = require(path.join(root, "machines", "sim_mill.js"));
const { CHANGER, SETTER, ZERO_LENGTH, library } = require(path.join(root, "machines", "sim_tools.js"));
const mill = Mill.build(new THREE.Scene(), null);
const cpr = 51200, state = {};
for (const a of ["x", "y", "y2", "z", "a", "c", "s", "chain", "arm"]) { state["cpr_" + a] = cpr; state["enc_" + a] = 0; }
state.tool_held = 1;
const pose = (x, y, z, a, c, arm = 0, pocket = 0) => {
  Object.assign(state, { enc_x: x / 5 * cpr, enc_y: y / 5 * cpr, enc_y2: y / 5 * cpr, enc_z: z / 5 * cpr, enc_a: a / 360 * cpr, enc_c: c / 360 * cpr,
    enc_arm: arm / 360 * CHANGER.gear * cpr, enc_chain: pocket * CHANGER.turns * cpr });
  mill.pose(state);
};
const linkOf = new Map(Object.entries(mill.links).map(([n, [g]]) => [g, n]));
const Solids = require(path.join(root, "machines", "sim_tools.js"));
const radius = (n) => { const q = Solids.pockets[n - 1], t = q && Solids.library[q.id]; return t ? Math.max(...Solids.solids(t, q.ext).filter((s) => s.from < t.length + q.ext).map((s) => s.r)) : 0; };
const parts = {};                                            // link -> meshes, without rows of screws and chain links
const screws = new Set(Object.values(mill.screws).map((q) => q.group));
const screwed = (o) => { for (; o; o = o.parent) if (screws.has(o)) return true; return false; };   // the nuts are on them
const collect = () => { for (const [name, [group]] of [...Object.entries(mill.links), ["magazine", [mill.magazine]], ["shutter", [mill.shutter]]]) {
  parts[name] = [];
  (function walk(o) {
    if ((o !== group && (linkOf.has(o) || o === mill.magazine || o === mill.shutter)) || !o.visible) return;
    if (o.isMesh && !o.isInstancedMesh && o !== mill.block.mesh && !screwed(o)) { o.geometry.computeBoundingBox(); parts[name].push(o); }
    o.children.forEach(walk);
  })(group);
} };
collect();
const ray = new THREE.Raycaster(), p = new THREE.Vector3(), up = new THREE.Vector3(0.0123, 0.0217, 1).normalize();
const world = new THREE.Box3(), other = new THREE.Box3();
// Inside when a ray leaves through an odd number of faces.
// A ray can slip through the seam of two triangles, so a second one has to agree.
const aside = new THREE.Vector3(0.6131, -0.4177, -0.6703).normalize();
const inside = (m, v) => [up, aside].every((d) => { ray.set(v, d); return ray.intersectObject(m, false).length % 2 === 1; });
mill.root.traverse((o) => { if (o.isMesh) o.material = new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }); });
const hits = new Set();
// Corners, and points along the long edges of large faces.
const points = new Map();
const pointsOf = (g) => {
  if (points.has(g)) return points.get(g);
  const pos = g.attributes.position, idx = g.index, n = idx ? idx.count : pos.count, out = [], seen = new Set();
  const put = (v) => { const k = v.toArray().map((q) => q.toFixed(1)).join(); if (!seen.has(k)) { seen.add(k); out.push(v); } };
  const corner = (i) => new THREE.Vector3().fromBufferAttribute(pos, idx ? idx.getX(i) : i);
  for (let i = 0; i < n; i += 3) {
    const t = [0, 1, 2].map((k) => corner(i + k));
    t.forEach((v, k) => {
      const w = t[(k + 1) % 3], parts = Math.ceil(v.distanceTo(w) / (FINE ? 6 : 40));
      for (let q = 0; q < parts; ++q) put(v.clone().lerp(w, q / parts));
    });
  }
  const most = FINE ? 6000 : 600, step = Math.max(1, out.length / most);
  const some = out.length <= most ? out : Array.from({ length: most }, (_, i) => out[Math.floor(i * step)]);
  points.set(g, some);
  return some;
};
const check = (a, b, at) => {
  for (const m of parts[a]) for (const n of parts[b]) {
    world.setFromObject(m); other.setFromObject(n);
    if (!world.intersectsBox(other)) continue;
    for (const [s, t] of [[m, n], [n, m]]) {
      const box = new THREE.Box3().setFromObject(t).expandByScalar(-0.5);
      for (const q of pointsOf(s.geometry)) {
        p.copy(q).applyMatrix4(s.matrixWorld);
        // The shaft of the arm stands in its bearing, its wheel and its cylinder, and a still rod in the shaft.
        if (a === "arm" && b === "base" && Math.hypot(p.x, p.y - CHANGER.pivot) < 17) continue;
        // The Ø80 journal and bearing ID are coincident cylindrical surfaces.
        // A rotating faceted bore is polygonal. Only exempt this fitted land.
        if (a === "A" && b === "base" && m.userData.tiltRole === "shaft" && n.userData.tiltRole === "bearing" &&
            Math.abs(p.x) >= 293.99 && Math.abs(p.x) <= (p.x > 0 ? 338.01 : 316.01) &&
            Math.abs(Math.hypot(p.y, p.z - 25) - 40) < 0.25) continue;
        // The lever hangs on its pin.
        if ((a === "magazine" || a === "lever") && b === "base" && Math.abs(p.x) < 60 && Math.hypot(p.y - CHANGER.hinge[0], p.z - CHANGER.hinge[1]) < 9.2) continue;
        if (box.containsPoint(p) && inside(t, p)) { hits.add(`${a} and ${b} at ${at}: ${p.toArray().map((v) => v.toFixed(0)).join(", ")}`); return; }
      }
    }
  }
};
if (part === "travel") {
for (let a = -110; a <= 30; a += 5) for (const c of [0, 45]) { pose(-120, 120, 300, a, c); check("A", "base", `A${a}`); check("C", "base", `A${a} C${c}`); }
// The largest part, 350 mm across and 400 high, swings behind the closed door.
{
  const part = new THREE.Mesh(new THREE.CylinderGeometry(175, 175, 400, 48, 8).rotateX(Math.PI / 2)); part.position.z = 202; mill.table.add(part);
  parts.part = [part];
  for (let a = -90; a <= 30; a += 5) { pose(0, 240, 326, a, 0); check("part", "base", `A${a}, the largest part`); }
  mill.table.remove(part);
}
// Tool at table height: only over the table, as the A drive stands beside it.
for (const x of [-100, 100]) { pose(x, 0, 0, 0, 0); check("spindle", "base", `X${x} Y0 Z0`); check("Z", "base", `X${x} Y0 Z0`); }
for (const x of [-165, 0, 165]) for (const y of [-200, 0, 240]) for (const z of [126, 326]) {
  pose(x, y, z, 0, 0);
  const at = `X${x} Y${y} Z${z}`;
  for (const l of ["Y", "Z", "X", "spindle"]) check(l, "base", at);
  for (const l of ["Z", "spindle"]) { check(l, "A", at); check(l, "C", at); }
  for (const l of ["Y", "Z", "X", "spindle"]) for (const k of ["arm", "magazine", "shutter"]) check(l, k, `${at}, arm parked`);
}
}
if (part === "slides") {
// The slides against each other, to the ends of their travel.
for (let x = -165; x <= 165; x += 15) { pose(x, 0, 200, 0, 0); check("X", "Y", `X${x}`); check("Z", "Y", `X${x}`); }
for (const z of [-44, -20, 0, 50, 100, 150, 200, 250, 300, 326]) { pose(0, 0, z, 0, 0); check("Z", "X", `Z${z}`); }
// At the laser: the spindle on both sides of the beam, with the shortest and the longest
// tool. Its noses in the walls belong to the base.
for (const dy of [-35, 0, 35]) for (const drop of [0, -5]) {
  pose(SETTER.x, SETTER.y + dy, SETTER.z + drop, 0, 0);
  for (const l of ["Z", "X", "Y"]) for (const k of ["base", "A", "C"]) check(l, k, `tool setter Y${dy} Z${drop}`);
}
for (const gauge of [70, 160]) {
  pose(SETTER.x, SETTER.y, SETTER.z - 5 + gauge - ZERO_LENGTH, 0, 0);
  for (const l of ["Z", "X"]) check(l, "base", `tool setter with a tool of ${gauge} mm`);
}
// The table never swings into the beam, nor does the head come down to it: only a tool can.
{
  const away = Math.hypot(SETTER.y, SETTER.z - 25), cradle = require(path.join(root, "machines", "sim_frame.js")).cradle.p;
  let sweep = 0;
  for (let i = 0; i < cradle.length; i += 3) sweep = Math.max(sweep, Math.hypot(cradle[i + 1] / 100, cradle[i + 2] / 100 - 25));
  if (away < sweep + 3) { console.log(`the cradle swings ${sweep.toFixed(0)} mm out, the beam is ${away.toFixed(0)} mm from the tilting axis`); process.exitCode = 1; }
  pose(0, SETTER.y, -44, 0, 0);
  let low = 1e9;
  for (const m of parts.Z) low = Math.min(low, new THREE.Box3().setFromObject(m).min.z);
  if (low < SETTER.z + 5) { console.log(`the head comes down to ${low.toFixed(0)} mm, the beam is at ${SETTER.z}`); process.exitCode = 1; }
}
}
// Skiving: the table tilted under a cutter beside the gear, down past its lower end.
if (part === "skiving") for (const n of [6, 7, 8]) for (const a of [-20, 20]) for (const x of [-62, -20, 20, 62]) for (const h of [50, 28]) {
  state.tool_held = n;
  const t = a * Math.PI / 180, r = 25;                       // table to tilting axis
  pose(x, -r * Math.sin(t) * -1, h + mill.tools[n].gauge - ZERO_LENGTH - r + r * Math.cos(t), a, 0);
  for (const l of ["Z", "X", "Y", "spindle"]) for (const k of ["base", "A", "C"]) check(l, k, `skiving, T${n} X${x} A${a} ${h} mm above the table`);
}
state.tool_held = 1;
if (part === "change" || part === "arm") {
// The change: the arm to the tools, down, half a turn round, up and away. The table may
// stand at any angle.
state.shutter = 1000;
// The longest that miniOS lets into the magazine.
const C = CHANGER, most = 80, longest = library.filter((t) => t.length + most <= C.longest).reduce((a, b) => (b.length > a.length ? b : a));
if (longest.length + most !== C.longest) throw new Error(`no tool of ${C.longest} mm to try`);
const change = (arm, low, held, a = 0) => {
  Object.assign(state, held);
  state.arm_low = low * 1000;
  pose(C.x, C.y, C.z, a, 0, arm);
  collect();
  const at = `change, arm ${arm} down ${low} A${a}`;
  for (const l of ["base", "Y", "X", "Z", "A", "C", "shutter"]) check("arm", l, at);
  for (const l of ["base", "Y", "shutter"]) check("magazine", l, at);
  if (low === 1) for (const l of ["spindle", "magazine"]) check("arm", l, at);
};
// The pot tips down and up with the longest tool it may hold, among the longest there are.
for (const n of [C.pockets - 2, C.pockets - 1, C.pockets, 1, 2, 3, 4]) mill.setTool(n, longest.id, most);
Object.assign(state, { tool_held: 9, jaw_0: 0, jaw_1: 0, pockets: Array.from({ length: C.pockets }, (_, i) => (i === 8 ? 0 : i + 1)) });
// On its way it passes the other tools and pots of the chain.
{
  const T = require(path.join(root, "machines", "sim_tools.js"));
  for (let n = 10; n <= C.pockets - 3; ++n) mill.setTool(n, longest.id, most);
  // Beside each other only tools that are not `wide`; those have empty pockets next to them (part chain).
  const size = (t) => 2 * Math.max(0, ...T.solids(t, most).filter((q) => q.from < t.length + most).map((q) => q.r));
  const thick = Math.max(...library.map(size).filter((d) => d <= C.wide));
  if (!(thick < C.pitch)) hits.add(`two tools of ${thick} mm side by side in pockets ${C.pitch} mm apart`);
  if (Math.max(...library.map(size)) > C.widest) hits.add(`a tool in the library is thicker than ${C.widest} mm`);
}
if (part === "change") for (let tip = 0; tip <= 1000; tip += 50) {
  state.pot_low = tip; if (tip % 100 === 0) change(0, 0, {}); else { pose(C.x, C.y, C.z, 0, 0, 0); collect(); }
  const own = new Set(); mill.tools[1].group.traverse((o) => own.add(o));
  parts.swinging = parts.magazine.filter((m) => own.has(m)); parts.chain = parts.magazine.filter((m) => !own.has(m) && !mill.lever.children.includes(m));
  if (!parts.swinging.length) throw new Error("the tool that swings down is not there");
  check("swinging", "chain", `the pot ${tip / 10} % down`);
}
if (part === "change") for (const p of [0, 0.25, 0.5, 0.75]) { state.pot_low = 0; pose(0, 0, 300, 0, 0, 0, p); collect(); for (const l of ["base", "Y"]) check("magazine", l, `chain ${p}`); }
if (part === "arm") {
state.pot_low = 1000;
for (let q = 0; q <= 90; q += 10) change(q, 0, {});
for (const low of [0.3, 0.6, 1]) change(90, low, { tool_held: 0, jaw_0: 9, jaw_1: 1, pockets: [0, ...Array.from({ length: C.pockets - 1 }, (_, i) => (i === 7 ? 0 : i + 2))] });
for (let q = 90; q <= 270; q += 10) change(q, 1, {}, [-110, -60, 0, 30][(q / 10) % 4]);
for (let q = 270; q >= 180; q -= 10) change(q, 0, { tool_held: 1, jaw_0: 0, jaw_1: 0 });
}
}
if (part === "chain") {
// The widest tool goes once round with the chain, past everything that stands still inside the magazine.
const n = Object.keys(mill.tools).map(Number).reduce((a, b) => (radius(b) > radius(a) ? b : a));
if (radius(n) * 2 !== CHANGER.widest) throw new Error(`the widest tool of the magazine is not ${CHANGER.widest} mm`);
Object.assign(state, { tool_held: 0, jaw_0: 0, jaw_1: 0, pot_low: 0, pockets: Array.from({ length: CHANGER.pockets }, (_, i) => (i + 1 === n ? n : 0)) });
for (let at = 0; at < CHANGER.pockets; at += 0.2) {
  pose(0, 0, 300, 0, 0, 0, at); collect();
  const own = new Set(), tool = new Set(), g = mill.tools[n].group;
  g.traverse((o) => tool.add(o)); g.parent.parent.traverse((o) => own.add(o));
  parts.wide = parts.magazine.filter((m) => tool.has(m)); parts.rest = parts.magazine.filter((m) => !own.has(m));
  if (!parts.wide.length) throw new Error("the wide tool is not in its pot");
  for (const l of ["rest", "base", "Y"]) check("wide", l, `chain ${at.toFixed(1)}`);
}
}
if (part === "pots" || part === "round") {
// The pots, their carriers and what holds them. They are drawn many at once, which the other
// parts leave out: here each becomes a shape of its own.
const N = CHANGER.pockets, front = (at) => ((Math.round(at) % N) + N) % N;
const one = (list, i) => list.map((m) => {
  const q = new THREE.Mesh(m.geometry, new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }));
  m.getMatrixAt(i, q.matrix); m.updateWorldMatrix(true, false); q.matrix.premultiply(m.matrixWorld);
  q.matrixAutoUpdate = false; q.updateMatrixWorld(true); q.geometry.computeBoundingBox();
  return q;
});
const { pot, carrier } = mill.chainParts;
Object.assign(state, { tool_held: 0, jaw_0: 0, jaw_1: 0, shutter: 1000, pockets: Array.from({ length: N }, (_, i) => (Solids.pockets[i] ? i + 1 : 0)) });
const set = (at, tip, arm = 0, low = 0) => {
  state.pot_low = tip * 1000; state.arm_low = low * 1000;
  pose(CHANGER.x, CHANGER.y, CHANGER.z, 0, 0, arm, at); collect();
  parts.lever = parts.magazine.filter((m) => mill.lever.children.includes(m));
};
// One swings down between its neighbours and out of its carrier.
if (part === "pots") for (let tip = 0; tip <= 1.001; tip += 0.04) {
  set(0, tip);
  const at = `the pot ${Math.round(tip * 100)} % down`;
  parts.pot = one(pot, 0); parts.carrier = one(carrier, 0);
  parts.beside = [1, N - 1].flatMap((i) => [...one(pot, i), ...one(carrier, i)]);
  for (const l of ["carrier", "beside", "base", "lever", "Y"]) check("pot", l, at);
  for (const l of ["carrier", "beside", "base"]) check("lever", l, at);
}
// All of them go round: past the lever, through the guides, along the rail and round the wheels.
if (part === "round") for (let at = 0; at < 1; at += 0.2) {
  set(at, 0);
  const all = Array.from({ length: N }, (_, i) => ({ pot: one(pot, i), carrier: one(carrier, i) }));
  all.forEach((q, i) => {
    parts.pot = q.pot; parts.carrier = q.carrier; parts.next = [...all[(i + 1) % N].pot, ...all[(i + 1) % N].carrier];
    for (const l of ["base", "lever", "next"]) { check("pot", l, `pot ${i}, chain ${at.toFixed(1)}`); check("carrier", l, `carrier ${i}, chain ${at.toFixed(1)}`); }
  });
}
// The arm takes hold of the tool in the pot and pulls it out downwards.
if (part === "pots") for (let q = 0; q <= 90; q += 10) { set(0, 1, q); parts.pot = one(pot, 0); check("arm", "pot", `arm ${q}`); }
if (part === "pots") for (let low = 0; low <= 1; low += 0.2) { set(0, 1, 90, low); parts.pot = one(pot, 0); check("arm", "pot", `arm down ${low.toFixed(1)}`); }
}
for (const h of hits) console.log(`HIT ${h}`);
console.log(hits.size ? `${hits.size} collisions` : "clear");
if (hits.size) process.exitCode = 1;
