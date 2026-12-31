// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert=require("node:assert/strict");
const A=require("../machines/assembly"),G=require("../machines/assembly_grid");
const study=require("../machines/assembly_data"),shaft=study.reference.psc40;
const H=require("../machines/sim_harmonics"),chassis=require("../machines/sim_response");
const staticResults=require("../machines/trunnion_results.json");
const approx=(v,expected,tol=1e-5)=>assert.ok(Math.abs(v-expected)<=tol, v+" expected "+expected);
assert.deepEqual(study.rows.map(r=>r.case),["mounted","free","full","released","upper","lower","empty","r15","fine","raised","trial","solid","even"]);
for(const r of study.rows){
  if(["solid","even"].includes(r.case))assert.ok(r.quadratic?.length===3 && r.quadratic.every(k=>Number.isFinite(k)&&k>0));
  assert.equal(r.modes.length,36);
  if(r.field)assert.ok(require("node:fs").statSync(require.resolve("../machines/assembly_"+r.case+".js")).size>1000);
  for(const [i,m] of r.modes.entries()){
    assert.ok(m.hz>(i?r.modes[i-1].hz:0));
    approx(Object.values(m.energy).reduce((a,b)=>a+b),1);
    assert.ok(Math.min(...Object.values(m.energy))>=-1e-5);
  }
  for(const axis of [0,1,2]){
    const model=A.model(r,axis,shaft);
    if(r.case==="mounted"||r.case==="free"){
      const indexed=r.case==="mounted", fit=indexed?chassis:chassis.released;
      assert.equal(r.bed,"pad500");
      assert.equal(fit.bed,r.bed);
      assert.equal(fit.state,r.case);
      assert.equal(fit.height,120);
      assert.equal(fit.frequency.length,36);
      assert.deepEqual(fit.quadratic,staticResults[indexed?"clamped":"released"]["120"]);
      const frame=A.model(r,axis,{along:Infinity,side:Infinity});
      const [hz,k]=fit.peaks[axis];
      for(const f of [0,fit.frequency[0],hz,fit.limitHz]){
        approx(1000*H.compliance(fit,f,axis),frame.at(f).value,1e-6);
      }
      approx(k,1000/frame.sweep().peak.value);
      approx(H.compliance(fit,0,axis,2),1/fit.frame["xyz"[axis]],1e-9);
      assert.equal(H.compliance(fit,fit.limitHz+1,axis),null);
    }
    const staticValue=r.static[axis][axis]+1/(axis===2?shaft.along:shaft.side);
    approx(model.at(0).value,1000*staticValue);
    const {peak}=model.sweep();
    assert.ok(peak.f<=model.limit&&peak.value>model.at(0).value);
    assert.ok(model.modes.every(m=>m.z>0&&m.decay>0));
    const f=peak.f,load=17,w=model.weights(f,load,[0,0,0,0,0]);
    for(let j=0;j<3;j++){
      let re=model.at(0).re[j]*load,im=0;
      for(const [i,m] of r.modes.entries()){
        re+=w[16+2*i]*m.p[j]*1000;im+=w[17+2*i]*m.p[j]*1000;
      }
      approx(re/load,model.at(f).re[j]);approx(im/load,model.at(f).im[j]);
    }
  }
}
const mesh={xyz:[0,0,0,40,0,0,0,40,0,0,0,40],tets:[0,1,2,3],tags:[0],names:["ram"]};
const grid=G.raster(mesh,10);
assert.ok(G.raster(mesh,2,"ram").elements.length>1000);
assert.equal(grid.elements.length,10);
assert.throws(()=>G.raster(mesh,2.5),/Select a part/);
const shift=Array(4).fill([.1,.2,0]).flat();
const rigid=G.project(mesh,grid,A.combine(4,shift,[1,0]));
approx(rigid[3],0);approx(rigid[7],Math.hypot(100,200),.0001);
const uniaxial=mesh.xyz.map((x,j)=>x*(j%3?-.3:1)*1e-4);
const response=A.combine(4,uniaxial,[3,4]);
const out=G.project(mesh,grid,response);
for(let i=0;i<grid.elements.length;i++)approx(out[8*i+3],105,.001);
console.log("Assembly response, static recovery, energy, voxel interpolation and complex stress pass",study.rows.length);
