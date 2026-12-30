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
require("./sim_rear_tools_test");
require("./sim_rear_io_test");
const C = CHANGER, {pots,links,gates} = mill.chainParts;
assert.equal(pots.length,C.pockets);
assert.equal(links.length,112);
assert.equal(gates.filter(g=>g.name==="Front screen").length,8);
assert.equal(gates.filter(g=>g.name==="Rodless cylinder").length,1);
assert.equal(gates.filter(g=>g.name.endsWith("limit")).length,2);
assert.equal(C.pitch,4*C.duplex);
assert.equal(C.widest, Math.max(...Solids.pockets.map((_,i)=>radius(i+1)*2)));
assert.equal(frame.guides.y.screw,373);
assert.equal(C.y+2*C.reach,540);
const at = new THREE.Vector3();
let smallest = Infinity;
for (let step=0;step<28*8;step++){
  pose(C.x,C.y,C.z,0,0,90,step/8);
  for (const [i,p] of pots.entries()) {
    assert.equal(p.rotation.x,0);
    assert.equal(p.rotation.y,0);
    smallest=Math.min(smallest,p.position.distanceTo(pots[(i+1)%28].position));
    if(step===i*8){
      p.place.getWorldPosition(at);
      assert.ok(at.distanceTo(new THREE.Vector3(0,540,360))<1e-6);
    }
  }
}
assert.ok(smallest>63.49);
for(const travel of [0,.25,.5,.75,1]){
  state.shutter=travel*1000;
  pose(0,0,0,0,0);
  for(const gate of gates) assert.equal(gate.m.position.x,travel*gate.dx);
}
const chip=(x,y)=>mill.keepIn([x,y+8,250],[0,100,0],0,x,y);
state.shutter=500;
pose(0,0,0,0,0);
assert.equal(chip(0,323),false);
assert.equal(chip(105,323),true);
assert.equal(chip(0,480),false);
console.log("28 upright pockets, minimum spacing",smallest,"mm, single linked front screen");
