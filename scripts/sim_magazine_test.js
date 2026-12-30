// SPDX-License-Identifier: MIT OR Apache-2.0
// Sweep the actual chain meshes. See mill_magazine_check.py for the full cutter cylinder.
const path = require("path");
const root = path.join(__dirname, "..");
global.THREE = require(path.join(root, "machines", "vendor", "three.min.js"));
const Mill = require(path.join(root, "machines", "sim_mill.js"));
const Solids = require(path.join(root, "machines", "sim_tools.js"));
const { CHANGER, library } = Solids;
const mill = Mill.build(new THREE.Scene(), null);
const cpr = 51200,
  state = {};
for (const a of ["x", "y", "y2", "z", "a", "c", "s", "chain", "arm"]) {
  state["cpr_" + a] = cpr;
  state["enc_" + a] = 0;
}
const pose = (x, y, z, a, c, arm = 0, pocket = 0) => {
  Object.assign(state, {
    enc_x: (x / 5) * cpr,
    enc_y: (y / 5) * cpr,
    enc_y2: (y / 5) * cpr,
    enc_z: (z / 5) * cpr,
    enc_a: (a / 360) * cpr,
    enc_c: (c / 360) * cpr,
    enc_arm: (arm / 360) * CHANGER.gear * cpr,
    enc_chain: pocket * CHANGER.turns * cpr,
  });
  mill.pose(state);
};

const radius = (n) => {
  const q = Solids.pockets[n - 1],
    t = q && Solids.library[q.id];
  return t
    ? Math.max(
        ...Solids.solids(t, q.ext)
          .filter((s) => s.from < t.length + q.ext)
          .map((s) => s.r),
      )
    : 0;
};

const assert = require("node:assert/strict");
const frame = require("../machines/sim_frame.js");
const [side, rear, base, top] = frame.chain.house;
assert.deepEqual(frame.chain.house, [360, 1014, 85, 604]);
const C = CHANGER;
const T = THREE,
  N = C.pockets;
// Minimum signed gap, pocket and pitch
const min = {},
  m = new T.Matrix4(),
  b = new T.Box3(),
  a = new T.Vector3(),
  t = new T.Vector3();
let at = 0;
const record = (s, n, i) => {
  if (!min[s] || n < min[s][0]) min[s] = [+n.toFixed(5), i, at];
};
const V = new Map();
function sample(g, mat, cat, i) {
  let verts = V.get(g);
  if (!verts) {
    verts = [];
    let p = g.attributes.position;
    for (let j = 0; j < p.count; j++) verts.push(new T.Vector3().fromBufferAttribute(p, j));
    V.set(g, verts);
  }
  b.makeEmpty();
  let floor = 1e3;
  for (let v of verts) {
    a.copy(v).applyMatrix4(mat);
    b.expandByPoint(a);
    floor = Math.min(floor, (a.z - (base + 14) + ((a.y - 713) * 11) / 295) / Math.hypot(1, 11 / 295));
  }
  record(cat + " floor", floor, i);
  record(cat + " roof", top - 2 - b.max.z, i);
  record(cat + " sides", side - Math.max(b.max.x, -b.min.x), i);
  record(cat + " rear frame", rear - 5 - b.max.y, i);
  const X = Math.max(0, 318 - Math.max(b.max.x, -b.min.x)),
    Z = Math.max(0, 326 - b.max.z, b.min.z - 454),
    Y = Math.max(0, b.min.y - 734);
  record(cat + " motor pocket box", Math.hypot(X, Y, Z), i);
  const xx = Math.max(0, 325.57 - Math.max(b.max.x, -b.min.x)),
    zz = Math.max(0, 334.57 - b.max.z, b.min.z - 443.2),
    yy = Math.max(0, b.min.y - 725.2);
  record(cat + " motor box", Math.hypot(xx, yy, zz), i);
}
Object.assign(state, {
  tool_held: 0,
  jaw_0: 0,
  jaw_1: 0,
  pot_low: 0,
  pockets: Array.from({ length: N }, (_, i) => (Solids.pockets[i] ? i + 1 : 0)),
});
const n = Object.keys(mill.tools)
  .map(Number)
  .reduce((a, b) => (radius(b) > radius(a) ? b : a));
assert.equal(state.pockets.filter(Boolean).length, 26);
assert.equal(radius(n), C.widest / 2);
function tool(i, label) {
  mill.tools[i].group.traverse((o) => {
    if (o.isMesh && o.visible) sample(o.geometry, o.matrixWorld, label, i);
  });
}
for (let j = 0; j < N * 40; j++) {
  at = j / 40;
  pose(0, 0, 300, 0, 0, 0, at);
  mill.root.updateMatrixWorld(true);
  for (const cat of ["pot", "carrier"])
    for (let g of mill.chainParts[cat]) {
      g.getMatrixAt(0, m);
      m.premultiply(g.matrixWorld);
      sample(g.geometry, m, cat, 0);
    }
  tool(n, "widest");
  if (j % 5 === 0) for (let i of state.pockets) if (i) tool(i, "all");
}
const longest = library.filter((q) => q && q.length + 80 <= C.longest).reduce((a, b) => (b.length > a.length ? b : a));
mill.setTool(1, longest.id, 80);
for (let j = 0; j < N * 20; j++) {
  at = j / 20;
  pose(0, 0, 300, 0, 0, 0, at);
  mill.root.updateMatrixWorld(true);
  tool(1, "long");
}
// The Y cable carrier bends in the YZ plane. Compare its whole swept
// width to the furthest edge of the wall, including the ear under the servo.
let chain;
mill.root.traverse((o) => {
  if (o.isInstancedMesh && o.parent.position.x === 434 && o.parent.position.z === 288) chain = o;
});
assert.ok(chain);
const edge = Math.max(...frame.walls.p.filter((_, i) => i % 3 === 0)) / 100;
assert.equal(edge, 413);
chain.geometry.computeBoundingBox();
let margin = Infinity;
for (let y = -200; y <= 240; y += 2) {
  pose(0, y, 300, 0, 0);
  chain.updateWorldMatrix(true, false);
  for (let i = 0; i < chain.count; i++) {
    chain.getMatrixAt(i, m);
    b.copy(chain.geometry.boundingBox).applyMatrix4(m.premultiply(chain.matrixWorld));
    margin = Math.min(margin, b.min.x - edge);
  }
}
assert.ok(margin >= 3.999, "Y cable carrier too close to the rear ear");
console.log("Y cable carrier lateral reserve", margin, "mm");
console.log("Carousel clearances in mm (gap, pocket, pitch)", min);
assert.equal(mill.tools[1].gauge, C.longest);
for (const name of ["pot", "carrier", "widest", "long", "all"]) {
  for (const [where, limit] of Object.entries({
    floor: 7,
    roof: 5,
    sides: 16.8,
    "rear frame": 8.99,
    "motor pocket box": 5.9,
    "motor box": 5,
  })) {
    const [gap, i, turn] = min[name + " " + where];
    assert.ok(gap >= limit, `${name} ${i} to ${where} at pitch ${turn}: ${gap} mm`);
  }
}
