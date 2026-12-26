#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Moves the browser machine through its travel and reports parts that would hit
// each other, by the corners of one link inside the solid blocks of another.
"use strict";
const path = require("path");
const root = path.join(__dirname, "..");
global.THREE = require(path.join(root, "machines", "vendor", "three.min.js"));
const Mill = require(path.join(root, "machines", "sim_mill.js"));
const mill = Mill.build(new THREE.Scene(), null);
const cpr = 51200, state = {};
for (const a of ["x", "y", "y2", "z", "a", "c", "s"]) { state["cpr_" + a] = cpr; state["enc_" + a] = 0; }
const pose = (x, y, z, a, c) => {
  Object.assign(state, { enc_x: x / 5 * cpr, enc_y: y / 5 * cpr, enc_y2: y / 5 * cpr, enc_z: z / 5 * cpr, enc_a: a / 4 * cpr, enc_c: c / 4 * cpr });
  mill.pose(state);
};
const linkOf = new Map(Object.entries(mill.links).map(([n, [g]]) => [g, n]));
const parts = {};                                            // link -> meshes
for (const [name, [group]] of Object.entries(mill.links)) {
  parts[name] = [];
  (function walk(o) {
    if (o !== group && linkOf.has(o)) return;
    if (o.isMesh && o !== mill.block.mesh) { o.geometry.computeBoundingBox(); parts[name].push(o); }
    o.children.forEach(walk);
  })(group);
}
const ray = new THREE.Raycaster(), p = new THREE.Vector3(), up = new THREE.Vector3(0.0123, 0.0217, 1).normalize();
const world = new THREE.Box3(), other = new THREE.Box3();
// Inside when a ray leaves through an odd number of faces.
const inside = (m, v) => { ray.set(v, up); return ray.intersectObject(m, false).length % 2 === 1; };
Object.values(mill.links).forEach(([g]) => g.traverse((o) => { if (o.isMesh) o.material = new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }); }));
const hits = new Set();
const check = (a, b, at) => {
  for (const m of parts[a]) for (const n of parts[b]) {
    world.setFromObject(m); other.setFromObject(n);
    if (!world.intersectsBox(other)) continue;
    for (const [s, t] of [[m, n], [n, m]]) {
      const pos = s.geometry.attributes.position, step = Math.max(1, Math.floor(pos.count / 400));
      const box = new THREE.Box3().setFromObject(t).expandByScalar(-0.5);
      for (let i = 0; i < pos.count; i += step) {
        p.fromBufferAttribute(pos, i).applyMatrix4(s.matrixWorld);
        if (box.containsPoint(p) && inside(t, p)) { hits.add(`${a} and ${b} at ${at}: ${p.toArray().map((v) => v.toFixed(0)).join(", ")}`); return; }
      }
    }
  }
};
for (let a = -110; a <= 30; a += 5) { pose(-120, 120, 300, a, 0); check("A", "base", `A${a}`); check("C", "base", `A${a}`); }
// Tool at table height: only over the table, as the A drive stands beside it.
for (const x of [-100, 100]) { pose(x, 0, 0, 0, 0); check("spindle", "base", `X${x} Y0 Z0`); check("Z", "base", `X${x} Y0 Z0`); }
for (const x of [-200, 0, 200]) for (const y of [-200, 0, 200]) for (const z of [150, 350]) {
  pose(x, y, z, 0, 0);
  const at = `X${x} Y${y} Z${z}`;
  for (const l of ["Z", "X", "spindle"]) check(l, "base", at);
  for (const l of ["Z", "spindle"]) { check(l, "A", at); check(l, "C", at); }
}
for (const h of hits) console.log(`HIT ${h}`);
console.log(hits.size ? `${hits.size} collisions` : "clear over the whole travel");
process.exitCode = hits.size ? 1 : 0;
