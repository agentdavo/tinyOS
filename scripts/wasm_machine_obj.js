#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Exports the moving parts of the browser machine (machines/sim_mill.js) as the
// meshes miniOS draws on its own screen, one per link of hal/wasm/kinematic.tsv.
// Usage: node scripts/wasm_machine_obj.js [OUT_DIR]   (default hal/wasm/mesh)
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const out = path.resolve(process.argv[2] || path.join(root, "hal", "wasm", "mesh"));
global.THREE = require(path.join(root, "machines", "vendor", "three.min.js"));
const Mill = require(path.join(root, "machines", "sim_mill.js"));

// Points per file: render/obj_importer.hpp. Corners: render/machine_model.cpp.
const MAX_POINTS = 1024, MAX_CORNERS = 16384;
const mill = Mill.build(new THREE.Scene(), null);
mill.hold(0);                                              // every tool in its pocket; the spindle has a plain one
mill.root.updateMatrixWorld(true);
const linkOf = new Map(Object.values(mill.links).map(([g, name]) => [g, name]));

fs.mkdirSync(out, { recursive: true });
for (const [link, [group, name]] of Object.entries(mill.links)) {
  const toLink = group.matrixWorld.clone().invert();
  const index = new Map(), v = [], f = [];
  const p = new THREE.Vector3();
  const walk = (o) => {
    if (o !== group && linkOf.has(o)) return;                // a link of its own
    if (o.isMesh && o.userData.os !== false) {
      const g = o.userData.os || o.geometry, at = g.attributes.position;
      const m = toLink.clone().multiply(o.matrixWorld);
      const id = (i) => {
        p.fromBufferAttribute(at, i).applyMatrix4(m);
        const key = [p.x, p.y, p.z].map((c) => (Math.abs(c) < 0.005 ? 0 : c).toFixed(2)).join(" ");
        if (!index.has(key)) { index.set(key, v.length + 1); v.push(key); }
        return index.get(key);
      };
      const n = g.index ? g.index.count : at.count;
      for (let i = 0; i < n; i += 3) {
        const t = [0, 1, 2].map((k) => id(g.index ? g.index.getX(i + k) : i + k));
        if (t[0] !== t[1] && t[1] !== t[2] && t[2] !== t[0]) f.push(t.join(" "));
      }
    }
    o.children.forEach(walk);
  };
  walk(group);
  if (v.length > MAX_POINTS || f.length * 3 > MAX_CORNERS) {
    console.error(`${link}: ${v.length} points and ${f.length} triangles are too many for miniOS`);
    process.exit(1);
  }
  const text = `# SPDX-License-Identifier: MIT OR Apache-2.0\n# Link ${link} of the browser machine; exported by scripts/wasm_machine_obj.js, do not edit.\n` +
    v.map((s) => `v ${s}\n`).join("") + f.map((s) => `f ${s}\n`).join("");
  fs.writeFileSync(path.join(out, `${name}.obj`), text);
  console.log(`${link.padEnd(8)}${String(v.length).padStart(5)} points ${String(f.length).padStart(5)} triangles`);
}
