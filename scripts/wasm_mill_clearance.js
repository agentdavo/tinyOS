#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Moves the browser machine through its travel and reports parts that would hit
// each other, by the corners of one link inside the solid blocks of another.
"use strict";
const path = require("path");
const root = path.join(__dirname, "..");
global.THREE = require(path.join(root, "machines", "vendor", "three.min.js"));
const Mill = require(path.join(root, "machines", "sim_mill.js"));
const { CAROUSEL, SETTER, ZERO_LENGTH, library } = require(path.join(root, "machines", "sim_tools.js"));
const mill = Mill.build(new THREE.Scene(), null);
const cpr = 51200, state = {};
for (const a of ["x", "y", "y2", "z", "a", "c", "s", "slide", "disc"]) { state["cpr_" + a] = cpr; state["enc_" + a] = 0; }
state.tool_held = 1;
const pose = (x, y, z, a, c, out = 0, turn = 0) => {
  Object.assign(state, { enc_x: x / 5 * cpr, enc_y: y / 5 * cpr, enc_y2: y / 5 * cpr, enc_z: z / 5 * cpr, enc_a: a / 360 * cpr, enc_c: c / 360 * cpr,
    enc_slide: out / CAROUSEL.pitch * cpr, enc_disc: turn / 360 * 30 * cpr });
  mill.pose(state);
};
const linkOf = new Map(Object.entries(mill.links).map(([n, [g]]) => [g, n]));
const parts = {};                                            // link -> meshes, without rows of screws and chain links
const screws = new Set(Object.values(mill.screws).map((q) => q.group));
const screwed = (o) => { for (; o; o = o.parent) if (screws.has(o)) return true; return false; };   // the nuts are on them
const collect = () => { for (const [name, [group]] of Object.entries(mill.links)) {
  parts[name] = [];
  (function walk(o) {
    if ((o !== group && linkOf.has(o)) || !o.visible) return;
    if (o.isMesh && !o.isInstancedMesh && o !== mill.block.mesh && !screwed(o)) { o.geometry.computeBoundingBox(); parts[name].push(o); }
    o.children.forEach(walk);
  })(group);
} };
collect();
const ray = new THREE.Raycaster(), p = new THREE.Vector3(), up = new THREE.Vector3(0.0123, 0.0217, 1).normalize();
const world = new THREE.Box3(), other = new THREE.Box3();
// Inside when a ray leaves through an odd number of faces.
const inside = (m, v) => { ray.set(v, up); return ray.intersectObject(m, false).length % 2 === 1; };
Object.values(mill.links).forEach(([g]) => g.traverse((o) => { if (o.isMesh) o.material = new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }); }));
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
      const w = t[(k + 1) % 3], parts = Math.ceil(v.distanceTo(w) / 40);
      for (let q = 0; q < parts; ++q) put(v.clone().lerp(w, q / parts));
    });
  }
  const step = Math.max(1, out.length / 600);
  const some = out.length <= 600 ? out : Array.from({ length: 600 }, (_, i) => out[Math.floor(i * step)]);
  points.set(g, some);
  return some;
};
const check = (a, b, at) => {
  for (const m of parts[a]) for (const n of parts[b]) {
    if (m.userData.guide && n.userData.guide) continue;      // a block round its rail
    world.setFromObject(m); other.setFromObject(n);
    if (!world.intersectsBox(other)) continue;
    for (const [s, t] of [[m, n], [n, m]]) {
      const box = new THREE.Box3().setFromObject(t).expandByScalar(-0.5);
      for (const q of pointsOf(s.geometry)) {
        p.copy(q).applyMatrix4(s.matrixWorld);
        if (box.containsPoint(p) && inside(t, p)) { hits.add(`${a} and ${b} at ${at}: ${p.toArray().map((v) => v.toFixed(0)).join(", ")}`); return; }
      }
    }
  }
};
for (let a = -110; a <= 30; a += 5) for (const c of [0, 45]) { pose(-120, 120, 300, a, c); check("A", "base", `A${a}`); check("C", "base", `A${a} C${c}`); }
// Tool at table height: only over the table, as the A drive stands beside it.
for (const x of [-100, 100]) { pose(x, 0, 0, 0, 0); check("spindle", "base", `X${x} Y0 Z0`); check("Z", "base", `X${x} Y0 Z0`); }
for (const x of [-165, 0, 165]) for (const y of [-200, 0, 200]) for (const z of [150, 350]) {
  pose(x, y, z, 0, 0);
  const at = `X${x} Y${y} Z${z}`;
  for (const l of ["Y", "Z", "X", "spindle"]) check(l, "base", at);
  for (const l of ["Z", "spindle"]) { check(l, "A", at); check(l, "C", at); }
  for (const l of ["Y", "Z", "X", "spindle"]) for (const k of ["slide", "disc"]) check(l, k, `${at}, carousel in`);
}
// The slides against each other, to the ends of their travel.
for (let x = -165; x <= 165; x += 15) { pose(x, 0, 200, 0, 0); check("X", "Y", `X${x}`); check("Z", "Y", `X${x}`); }
for (const z of [-20, 0, 50, 100, 150, 200, 250, 300, 350]) { pose(0, 0, z, 0, 0); check("Z", "X", `Z${z}`); }
// At the laser: the spindle on both sides of the beam, with the shortest and the longest
// tool. Its noses in the walls belong to the base.
for (const dy of [-50, 0, 50]) for (const drop of [0, -5]) {
  pose(SETTER.x, SETTER.y + dy, SETTER.z + drop, 0, 0);
  for (const l of ["Z", "X", "Y"]) for (const k of ["base", "A", "C"]) check(l, k, `tool setter Y${dy} Z${drop}`);
}
for (const gauge of [70, 160]) {
  pose(SETTER.x, SETTER.y, SETTER.z - 5 + gauge - ZERO_LENGTH, 0, 0);
  for (const l of ["Z", "X"]) check(l, "base", `tool setter with a tool of ${gauge} mm`);
}
// The table never swings into the beam.
{
  const away = Math.hypot(SETTER.y, SETTER.z + 25);
  if (away < 240) { console.log(`the beam is only ${away.toFixed(0)} mm from the tilting axis`); process.exitCode = 1; }
}
// Skiving: the table tilted under a cutter beside the gear, down past its lower end.
for (const n of [6, 7, 8]) for (const a of [-20, 20]) for (const x of [-62, -20, 20, 62]) for (const h of [50, 28]) {
  state.tool_held = n;
  const t = a * Math.PI / 180, r = 25;                       // table to tilting axis
  pose(x, -r * Math.sin(t) * -1, h + mill.tools[n].gauge - ZERO_LENGTH - r + r * Math.cos(t), a, 0);
  for (const l of ["Z", "X", "Y", "spindle"]) for (const k of ["base", "A", "C"]) check(l, k, `skiving, T${n} X${x} A${a} ${h} mm above the table`);
}
state.tool_held = 1;
// The change: out over the table and back with the head at its place, then the head
// up and the disc round. The table may stand at any angle.
state.shutter = 1000;
const change = (z, out, turn, a) => {
  pose(CAROUSEL.x, CAROUSEL.y, z, a, 0, out, turn);
  const at = `change, Z${z} slide ${out} disc ${turn} A${a}`;
  for (const k of ["slide", "disc"]) {
    for (const l of ["base", "Y", "X", "Z", "A", "C"]) check(k, l, at);
    if (out < CAROUSEL.stroke || turn % 12 === 0) check("spindle", k, at);
  }
};
for (let out = 0; out <= CAROUSEL.stroke; out += 25) change(CAROUSEL.z, out, 0, 0);
// With the longest tool there is in the pockets that come near the table.
const longest = library.reduce((a, b) => (b.length > a.length ? b : a));
for (const n of [27, 28, 29, 30, 2, 3, 4, 5]) mill.setTool(n, longest.id, 80);
collect();
for (let a = -110; a <= 30; a += 10) change(CAROUSEL.z, CAROUSEL.stroke, 0, a);
state.tool_held = 0; mill.pose(state); collect();
for (const turn of [0, 6, 12, 90, 180, 270]) change(CAROUSEL.z + CAROUSEL.lift, CAROUSEL.stroke, turn, 0);
for (const h of hits) console.log(`HIT ${h}`);
console.log(hits.size ? `${hits.size} collisions` : "clear over the whole travel and the tool change");
process.exitCode = hits.size ? 1 : 0;
