// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert=require("node:assert/strict");
const Hob=require("../machines/sim_hob.js");
const {MATERIAL}=require("../machines/sim_physics.js");
for(const helix of [false,true]){
  const j=Hob.study(helix,MATERIAL.steel);
  for(const [p,pass] of j.passes.entries()){
    let integral=0;
    for(let i=0;i<3800;i++)integral+=j.cuttingTorque(p,-19+.01*(i+.5));
    assert(Math.abs(integral/3800-pass.torque)<1e-8);
    assert.equal(j.cuttingTorque(p,19),0);
    assert.equal(j.cuttingTorque(p,-19),0);
  }
  const at=t=>Hob.state(j,t);
  const edge=j.passes[0].minutes;
  assert(j.bore===22 && j.od===50 && j.minimumHeight<50 && j.travel===38 && j.w.m===2);
  assert(j.tilt>=-110 && j.tilt<=30 && j.base===10.8 && j.gashes===14);
  assert(Math.abs(at(edge).axial-19)<1e-9 && Math.abs(at(j.minutes).axial+19)<1e-9);
  assert(Math.abs(at(edge).c-at(edge-1e-9).c-38*j.w.twist)<1e-6);
  for(let i=0;i<=500;i++){
    const s=at(j.minutes*i/500);
    assert(Math.abs((s.c-s.axial*j.w.twist)*20-s.spindle)<1e-8);
    assert(Math.abs(s.axial)<=19.000001);
  }
  assert.throws(()=>Hob.study(helix,MATERIAL.steel,{starts:14}));
  const dual=Hob.study(helix,MATERIAL.steel,{teeth:24,starts:2});
  assert.equal(dual.base,18);
  assert(Hob.program(dual).includes("M81 I24 K2")&&Hob.program(dual).includes("P2 Q10"));
  assert.equal(require("node:fs").readFileSync("machines/demo_hob"+(helix?"_helix":"")+".ngc","utf8").replace(/\r/g,""),Hob.program(Hob.study(helix,MATERIAL.steel,Hob.demo)));
  for(const module of [2.01,4,.49,NaN]) assert.throws(()=>Hob.study(helix,MATERIAL.steel,{module}));
  for(const module of [.5,1,1.5,2]){
    const a=Hob.study(helix,MATERIAL.steel,{module});
    assert(Math.abs(a.volume/j.volume-(module/2)**2)<1e-9);
    assert.equal(a.pitch,25-1.25*module);
    assert(Hob.program(a).includes("T18 M6"));
  }
  console.log({helix,tilt:j.tilt,time:j.minutes,force:j.force,torque:j.torque,height:j.minimumHeight});
}
