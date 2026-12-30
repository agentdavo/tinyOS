// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert = require("node:assert/strict");
const V = require("../machines/voxel.js");
const parts = Function(require("node:fs").readFileSync(require.resolve("../machines/sim_parts.js"),"utf8")+";return Parts;")();
for (const h of [5,2.5]) {
  const m = V.mesh("bar",h);
  const field = V.field(m,V.cpu(m,undefined,1e-8));
  assert.ok(Math.abs(1400*field.flex-1)<1e-7);
  assert.ok(field.stress.every(s=>Math.abs(s*400-1)<1e-5));
  for(const name of ["backer","floor","ram"]) {
    const q = V.mesh(name,h,parts,0);
    assert.ok(q.cells.length>5000);
    assert.ok(Math.abs(q.F.reduce((a,b)=>a+b,0)-1)<1e-8);
    assert.ok(q.F.every((a,i)=>!a||q.inv[i]>0));
    if(h===5 && name!=="ram"){
      const f=V.field(q,V.cpu(q));
      assert.ok(f.peak>0 && f.flex>0);
      console.log(name, q.cells.length, f.flex, f.norm);
    }
  }
}
console.log("Voxel fixtures and uniform tension pass at both pitches");
