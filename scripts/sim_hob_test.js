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
  const gap=Hob.clearance(j), slides=Hob.strokeGaps(j);
  assert.equal(Hob.fixture.height-Hob.fixture.shoulder,50);
  assert(Math.min(...Object.values(gap))>=5 && Math.min(...Object.values(slides))>=5);
  assert(slides.rail>(helix?8:25));
  if(helix){
    // The lower left rail used to cut through the rim. This point is inside
    // the rail end and inside the old Ø340 × 30 platter at the low endpoint.
    const c=Math.cos(j.delta), s=Math.sin(j.delta), offset=100-25-j.travel/2;
    const x=j.w.r+j.pitch-64, y=77-c*offset, dz=167+5+s*offset-25;
    const axial=25-c*y+s*dz;
    assert(axial<0 && axial>-30 && Math.hypot(x,s*y+c*dz)<170);
    assert(Hob.strokeGaps(j,100,170).rail<0 && Hob.strokeGaps(j,100,125).rail>15);
    const drop=Hob.strokeGaps(j,100,170,64);
    assert(drop.rail>34 && drop.nose>13 && drop.flange>17);
  }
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

// A single annular friction face, conditional on the residual clamp load.
// Cutting model only. This does not bound dynamic loads or set bolt torque.
for (const helix of [false,true]) {
  const j=Hob.study(helix,MATERIAL.steel,Hob.demo);
  let peak=0;
  for (const p of j.passes.keys()) for (let i=0;i<=3800;i++)
    peak=Math.max(peak,j.cuttingTorque(p,-19+i/100)*j.w.tip/(j.od/2));
  const effective=(2/3)*(11**3-8**3)/(11**2-8**2);
  const capacity=mu=>16000*mu*effective/1000;
  console.log("Blank torque estimate, wet and dry sensitivity (N m)",peak,capacity(.03),capacity(.08));
  assert(peak<5.85 && peak>capacity(.03) && 2*peak<capacity(.08));
  const {flat,pin}=Hob.fixture;
  const force=peak*1000/pin;
  const arm2=8**2-(flat/2)**2;
  // Nominal projections only, with the whole torque borne by the drive features.
  assert(force/(Math.PI*2**2)<30 && force/(4*5)<19);
  assert(peak*1000/(3*arm2)<106);
}

// Complete 38 mm feed at the square setup, then the actual demo angles.
const lift=Hob.projection.lift;
assert.deepEqual(Hob.headBounds(lift).rail,[62,78,242,1002]);
for(const [rise,rail,minimum] of [[0,19,19],[lift,52,35]]){
  const g=Hob.platterGaps(-90,-91,5,19,170,rise);
  assert(Math.abs(g.rail-rail)<1e-6 && Math.abs(Math.min(...Object.values(g))-minimum)<1e-6);
}
for(const helix of [false,true]){
  const j=Hob.study(helix,MATERIAL.steel,Hob.demo);
  const g=Hob.strokeGaps(j,116,170,lift);
  assert(Math.floor(g.rail*100)===(helix?4689:5647));
  assert(Math.floor(Math.min(...Object.values(g))*100)===(helix?2908:4412));
}
// A clearance claim for all positions would be false. At X=-64 the right
// rail contains (0,0,199) for Y=-70, Z=-44. The same point is in the platter.
const theta=108*Math.PI/180;
assert(Math.abs(174*Math.sin(theta))<170);
assert(174*Math.cos(theta)<-25 && 174*Math.cos(theta)>-55);
assert(Hob.platterGaps(-108,-70,-44,0,170,lift).rail<0);
assert.equal(Hob.platterGaps(-90,-30,-44,0,170,lift).rail,3);

for (const [radius,square,helical,short] of [[125,21,1603,1132],[130,19,1103,1102]]) {
  const j=Hob.study(true,MATERIAL.steel,Hob.demo);
  const gap=h=>Math.min(...Object.values(Hob.strokeGaps(j,h,radius)));
  assert(Math.abs(Hob.platterGaps(-90,-91,5,19,radius).rail-square)<1e-6);
  assert.equal(Math.floor(100*gap(116)),helical);
  assert.equal(Math.floor(100*gap(100)),short);
  // The encoder projects further behind the face than a solid 30 mm disc.
  // At A -90 the shaft starts at Y119. The ring ends at Y71, the disc at Y55.
  const end=Hob.platterGaps(-90,145,0,0,radius);
  assert(Math.abs(end.shaft-48)<1e-6);
  assert(Math.abs(end.seal-40)<1e-6);
}
