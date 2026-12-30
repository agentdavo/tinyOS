// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert = require("node:assert/strict");
const V = require("../machines/voxel.js");
const parts = Function(require("node:fs").readFileSync(require.resolve("../machines/sim_parts.js"),"utf8")+";return Parts;")();
for (const h of [5,2.5,2]) {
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
const beds=require("../machines/voxel_bed.js");
for(const [key,local,full] of [["original",182718,741038],["revised",185448,724206],["reinforced",199148,729582]]) {
  const source={base:beds[key]};
  assert.throws(()=>V.mesh("bed",2.5,source),/seat bay/);
  for (const [kind,h,axis] of [["bed-bay",2.5,1],["bed-bay",5,0],["bed",5,1]]) {
    const m=V.mesh(kind,h,source,axis);
    if(axis===1)assert.equal(m.cells.length,kind==="bed"?full:local);
    let force=0,vertical=0,couple=0;
    for(let i=1;i<m.N;i++){
      const z=m.F[4*i+2], k=m.info[2*i];
      force+=m.F[4*i+axis]; vertical+=z;
      couple-=z*(axis?m.Y(k):m.X(k));
    }
    assert.ok(Math.abs(force-1)+Math.abs(vertical)+Math.abs(couple-210)<1e-7);
    assert.ok(m.F.every((a,i)=>!a||m.inv[i]>0));
    console.log(key,kind,h,m.cells.length);
  }
}
console.log("Voxel fixtures and uniform tension pass at all pitches");

const materials=require("../machines/voxel_materials.js");
for(const bad of [{rho:-1},{nu:.5},{delta:NaN}])
  assert.throws(()=>materials.validate({...materials.steel,...bad}),/material input/);
function specimen(fill,thermal=true,force=0){
  const m=V.mesh("coupon",5,null,0,{fill,thermal,force});
  return V.field(m,V.cpu(m,undefined,1e-8));
}
const uniform=specimen(materials.steel);
assert.ok(Math.abs(uniform.flex-23)<.0001 && uniform.peak<.001);
assert.ok(Math.abs(1/specimen(materials.steel,false).flex-3780)<.01);
const near=specimen(materials.fill.mineral),far=specimen(materials.fill.epoxy);
assert.ok(Math.abs(near.flex-23.237)<.002 && Math.abs(near.peak-.935)<.005);
assert.ok(far.peak>10*near.peak);
const combined=specimen(materials.fill.mineral,true,500);
assert.ok(Math.abs(combined.flex-near.flex-500*specimen(materials.fill.mineral,false).flex)<1e-4);
console.log("Uniform expansion, mixed interfaces and load superposition pass");
