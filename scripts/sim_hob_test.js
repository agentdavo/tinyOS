// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert=require("node:assert/strict");
const Hob=require("../machines/sim_hob.js"),Shape=require("../machines/sim_shape.js");
const {MATERIAL}=require("../machines/sim_physics.js");
for(const helix of [false,true]){
  const job=Shape.plan(helix), loads=Shape.loads(job,MATERIAL.steel);
  const j=Hob.study(helix,MATERIAL.steel,loads.volume);
  const at=t=>Hob.state(j,t);
  const edge=j.passes[0].minutes;
  assert(j.bore!==22 && j.minimumHeight>50);
  assert(j.tilt>=-110 && j.tilt<=30 && j.base===6 && j.gashes===14);
  assert(Math.abs(at(edge).axial-31)<1e-9 && Math.abs(at(j.minutes).axial+31)<1e-9);
  assert(Math.abs(at(edge).c-at(edge-1e-9).c-62*j.w.twist)<1e-6);
  for(let i=0;i<=500;i++){
    const s=at(j.minutes*i/500);
    assert(Math.abs((s.c-s.axial*j.w.twist)*20-s.spindle)<1e-8);
    assert(Math.abs(s.axial)<=31.000001);
  }
  assert.throws(()=>Hob.study(helix,MATERIAL.steel,loads.volume,{starts:14}));
  const dual=Hob.study(helix,MATERIAL.steel,loads.volume,{teeth:24,starts:2});
  assert.equal(dual.base,10);
  assert(Hob.program(dual).includes("M81 I24 K4")&&Hob.program(dual).includes("P2 Q10"));
  console.log({helix,tilt:j.tilt,time:j.minutes,force:j.force,torque:j.torque,height:j.minimumHeight});
}
