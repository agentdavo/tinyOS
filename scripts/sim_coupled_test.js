// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert=require("node:assert/strict");
const {rows,shaft,ports}=require("../machines/coupled_data");
const flex=require("../machines/coupled_view");
const near=(a,b,tol=1e-7)=>assert.ok(Math.abs(a-b)<tol,a+" versus "+b);
const base=rows.current2;
const paired=rows.pair2, control=paired.xComparison;
const drive=require("../machines/x_drive_data.js");
assert.deepEqual(paired.shaft,rows.deep2.shaft);
assert.equal(paired.ports.length,5);
assert.ok(paired.directError<1e-6 && control.residual<1e-7);
near(drive.totals.current[1],control.newUm);
near(drive.totals.previous[1],control.oldUm);
for(const i of [0,1]) near(control.savedUm[i],1000/control.oldFrame[i]-1000/paired.frame[i]);
assert.ok(control.savedUm[0]>.5 && Math.abs(control.savedUm[1])<.01);
assert.ok(paired.withShaft[0]>rows.deep2.withShaft[0]);
assert.ok(paired.quadratic[0]>rows.deep2.quadratic[0]);
const neck=rows.neck2;
const span=rows.span2, xl=rows.spanXL2;
assert.equal(span.state,"span");
assert.equal(xl.case,"yrtc");
assert.deepEqual(span.shaft,neck.shaft);
assert.deepEqual(xl.ports,span.ports);
assert.equal(span.cells,39120);
assert.ok(span.directError<1e-6);
assert.ok(span.quadratic[0]>neck.quadratic[0]);
assert.ok(span.withShaft[0]>neck.withShaft[0]);
for (const i of [0,1]) {
  assert.ok(span.dynamic[i]>neck.dynamic[i]);
  assert.ok(xl.frame[i]>span.frame[i]);
  assert.ok(span.withShaft[i]>.995*neck.withShaft[i]);
}
assert.deepEqual(neck.shaft,shaft);
assert.equal(neck.state,"neck");
assert.equal(neck.ports.length,5);
assert.ok(neck.directError<1e-6 && shaft.side>paired.shaft.side);
for (const axis of [0,1]) {
  assert.ok(neck.withShaft[axis]>paired.withShaft[axis]);
  assert.ok(1/neck.quadratic[axis]+1/shaft.side < 1/paired.quadratic[axis]+1/paired.shaft.side);
}
assert.equal(rows.deep2.state,"deep");
assert.equal(rows.deep2.ports.length,5);
assert.ok(rows.deep2.directError<1e-6);
assert.ok(rows.deep2.shaft.side>rows.precision2.shaft.side);
for(const i of [0,1])assert.ok(rows.deep2.withShaft[i]>rows.precision2.withShaft[i]);
assert.ok(rows.precision2.directError<1e-6);
assert.ok(rows.precision2.shaft.side>rows.lateral2.shaft.side);
assert.ok(rows.slow2.frame[0]>rows.precision2.frame[0]);
assert.equal(rows.precision2.state,"precision");
assert.equal(rows.precision2.ports.length,5);
for(const key of ["quadratic","withShaft"])for(const i of [0,1])
  assert.ok(rows.precision2[key][i]>rows.lateral2[key][i]);
assert.equal(rows.lateral2.state,"lateral");
assert.ok(rows.lateral2.directError<1e-6);
assert.equal(rows.lateral2.ports.length,5);
for(const key of ["frame","quadratic","withShaft"])for(const i of [0,1])
  assert.ok(rows.lateral2[key][i]>rows.feed2[key][i]);
assert.equal(rows.feed2.state,"feed");
assert.ok(rows.feed2.quadratic[1]>base.quadratic[1]);
assert.ok(rows.feed2.frame[1]>base.frame[1]);
assert.ok(base.directError<1e-6);
assert.equal(ports.length,5);
for(const [name,row] of Object.entries(rows)){
  const cells=(row.ports||ports).reduce((s,[,lo,hi])=>s+hi.reduce((v,x,i)=>v*(x-lo[i])/row.pitch,1),0);
  assert.equal(row.cells,cells);
  assert.ok(row.dofs>row.outer&&row.residual<1e-5&&row.extensionResidual<2e-9);
  for(let i=0;i<3;i++){
    const k=row.frame[i],shaftK=i===2?row.shaft.along:row.shaft.side;
    near(k*row.compliance[i][i],.001);
    near(1/row.withShaft[i],1/k+1/shaftK);
    for(let j=0;j<3;j++)near(row.compliance[i][j],row.compliance[j][i],1e-12);
    if(name==="local2")continue;
    assert.equal(row.hz.length,36);
    assert.ok(row.hz.every((f,j)=>f>(row.hz[j-1]||0)&&row.damping[j]>0));
    assert.ok(row.modalResidual<1e-4&&row.returnResidual<1e-5);
    near(flex(row,i,0),1000/k);
    near(1000/flex(row,i,row.peak[i]),row.dynamic[i]);
    assert.ok(row.limit>=row.peak[i]);
  }
}
for(const i of [0,1]){
  const r=rows.carrier2, c=r.carrier;
  near(c.scale,(c.other+c.baseline)/(c.other+c.trial));
  near(c.trial,c.baseline*Math.max(...c.ratios));
  assert.ok(c.scale>1 && c.scale<c.baseline/c.trial && c.extraKg>0);
  assert.ok(r.quadratic[i]>base.quadratic[i] && r.withShaft[i]>base.withShaft[i]);
  assert.ok(rows.local2.frame[i]>base.frame[i]);
  assert.ok(rows.bearing2.frame[i]>rows.local2.frame[i]);
  assert.ok(rows.drives2.frame[i]>rows.bearing2.frame[i]);
  assert.ok(rows.released.frame[i]<base.frame[i]);
  near(rows.current4.frame[i]/base.frame[i],1,.002);
  assert.ok(base.quadratic[i]<base.frame[i]);
}
console.log("Coupled solid equilibrium, reciprocity, pitch, modal and transfer checks passed");
