// SPDX-License-Identifier: MIT OR Apache-2.0
// Expand the two simulation posts. Use --check for the geometry and force audit.
"use strict";
const fs=require("node:fs"), path=require("node:path"), assert=require("node:assert/strict");
const Shape=require("../machines/sim_shape.js"), {MATERIAL}=require("../machines/sim_physics.js");
const at=f=>path.resolve(__dirname,"../machines",f);
function generate(helix,selection) {
  const name=helix?"demo_shape_helix.ngc":"demo_shape.ngc";
  return Shape.post(Shape.plan(helix),fs.readFileSync(at(name),"utf8"),selection);
}
// Recover tooth-local coordinates from every rounded G1 vertex. This catches
// an incorrect table sign, pivot, space index or missing return in the post.
function verifyPost(job,text){
  const rad=Math.PI/180, n=job.path.length;
  let strokes=0,segment=-1,ready=false;
  for(const line of text.split("\n")){
    if(line==="M85") ready=true;
    if(line.endsWith(" F360")){
      assert(ready && segment===-1);
      ready=false; segment=0; strokes++;
    }
    if(segment===-1) continue;
    if(line.endsWith(" F900")){
      assert.equal(segment,job.helix?10:3);
      segment=-1; continue;
    }
    const [,X,Y,Z,A=0,C=0]=line.split(" ").map(v=>Number(v.slice(1)));
    const a=A*rad, u=Y*Math.cos(a)-(Z+25)*Math.sin(a);
    const h=Y*Math.sin(a)+(Z+25)*Math.cos(a)-25;
    const phi=Math.floor((strokes-1)/n)*2*Math.PI/job.w.z+h*job.w.twist-C*rad;
    const q=Shape.centre(job.path[(strokes-1)%n],h);
    const miss=Math.hypot(X*Math.cos(phi)+u*Math.sin(phi)-q.x,
      u*Math.cos(phi)-X*Math.sin(phi)-q.y);
    const depth=job.helix?(segment===9?5:segment*.5):[0,4,5][segment];
    assert(miss<.00003 && Math.abs(h+depth)<.00003);
    segment++;
  }
  assert.equal(strokes,job.total);
  assert.equal(segment,-1);
}
function verify(helix) {
  const j=Shape.plan(helix), w=j.w, L=j.path.length, steel=Shape.loads(j,MATERIAL.steel);
  const aluminium=Shape.loads(j,MATERIAL.aluminium);
  assert(j.curve.end.maxStep<.02000001 && j.curve.mid.maxStep<.02000001);
  const text=generate(helix);
  assert.equal(text.match(/^M85$/gm).length,j.total+1);
  assert.equal(text.match(/^G1 .* F360$/gm).length,j.total);
  assert.equal(text.match(/^M85 P1$/gm).length,1);
  assert(!text.includes("NaN") && !text.includes(Shape.marker));
  assert.equal(text.match(/^M30/gm).length,1);
  assert(text.trimEnd().endsWith("M30"));
  verifyPost(j,text);
  // Check 13 swept transverse sections against the analytical involute.
  // Distance on the base circle is the transverse normal flank error.
  let error=0,vol=0;
  for(let l=0;l<=12;l++) {
    const h=-4*l/12, s=Shape.section(j,1800);
    assert(s.lo.every(v=>v===0) && s.hi.every(v=>v===0) && s.floor===w.tip);
    let area=0;
    for(const p of j.path) area+=Shape.cut(s,Shape.centre(p,h));
    const extra=j.crown*(1-(1+2*h/4)**2);
    assert(Math.abs(s.floor-w.root-extra)<.000001);
    for(let i=0;i<=s.n;i++) {
      const r=w.tip-i*s.dr, half=w.half(r);
      if(half===null) continue;
      for(const a of [s.hi[i],-s.lo[i]]) error=Math.max(error,Math.abs((half-a)*w.rb-extra));
    }
    vol+=area*w.z*(l===0||l===12?.5:1)/3;
  }
  console.log(helix?"Helix":"Spur",{L,total:j.total,bytes:text.length,error,vol,hours:Shape.seconds(j)/3600,
    edgeVolume:steel.volume,peakSteel:steel.peak,meanSteel:steel.mean,peakAluminium:aluminium.peak,meanAluminium:aluminium.mean});
  assert(error<.0002);
  assert(Math.abs(vol-steel.volume)/vol<.01);
  const fine=Shape.engagement(j,0,.25,1440);
  assert(Math.abs(fine.peak/j.curve.end.peak-1)<.002);
}
if(require.main===module) for(const h of [false,true]) {
  if(process.argv.includes("--check")) verify(h);
  else {
    const folder=path.resolve(__dirname,"../build");
    fs.mkdirSync(folder,{recursive:true});
    fs.writeFileSync(path.join(folder,h?"demo_shape_helix.ngc":"demo_shape.ngc"),generate(h));
  }
}
module.exports=generate;
