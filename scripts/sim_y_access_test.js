// SPDX-License-Identifier: MIT OR Apache-2.0
// Install the bridge before the X saddle, drives, covers and shutter. No cut torque is specified here.
// Run from the repository with node scripts/sim_y_access_test.js [output.csv].
"use strict";
const fs = require("node:fs"), assert = require("node:assert/strict");
const T = require("../machines/vendor/three.min.js"), frame = require("../machines/sim_frame.js");
const parts = JSON.parse(fs.readFileSync(require.resolve("../machines/sim_parts.js"), "utf8").split("const Parts = ")[1].trim().slice(0,-1));
const y = frame.guides.y, plate = name => parts.lines.find(q => q.part === "bridge" && q.name === name);
const foot = plate("Foot"), ear = plate("Nut plate"), relief = parts.design.nut_relief;
assert.deepEqual([foot.n,foot.t,ear.n,ear.t,plate("Web of the leg").t,relief],[2,35,2,26,20,8]);
assert.deepEqual([y.at,y.foot,y.recess,y.nut,y.size.B,y.size.C,y.size.C1],[286,400,20,231,47,120,40]);
assert.deepEqual(y.bolts,[82,122,162,202,284,324,364,404]);
assert.equal(25-(foot.t-y.recess),10); // Check usable depth on the actual blocks.
const vec = (...p) => new T.Vector3(...p);
const box = (x,y,z,X,Y,Z) => new T.Box3(vec(Math.min(x,X),Math.min(y,Y),z),vec(Math.max(x,X),Math.max(y,Y),Z));
const triangles = [], toes = [];
// The wall weldments finish at Z334. The removable drive housings merged into
// frame.walls project above it and must be installed after torquing the feet.
assert(y.base<374);
for (const name of ["bridge","base"]) {
  const {p,t} = frame[name], v=[];
  for(let i=0;i<p.length;i+=3) v.push(vec(p[i]/100,p[i+1]/100,p[i+2]/100));
  for(let i=0;i<t.length;i+=3) {
    const tri = new T.Triangle(v[t[i]],v[t[i+1]],v[t[i+2]]);
    const bounds = new T.Box3().setFromPoints([tri.a,tri.b,tri.c]);
    if (bounds.max.z >= 400 && bounds.min.z <= 470) triangles.push({bounds,tri,name});
  }
}
// 4 mm square exclusion strips bound trial fillets, including web returns at the box.
// No weld across the free edge of the step. No sizing or weld strength credit.
for (const s of [-1,1]) {
  const add = (a,b,c,d,e,f) => toes.push(box(s*a,b,c,s*d,e,f));
  add(272,61.95,400,300,424.05,404);
  add(272,205,434,300,350,438);
  add(296,215,400,322,235,404);
  add(296,215,434,322,235,438);
  add(322,207,434,401,235,438);
  add(342,201,434,401,207,438);
  // The relief must be present in both the assembly mesh and the parts view.
  for (const m of [frame.bridge, ...parts.shapes.filter(q => q.i===parts.lines.indexOf(ear))].filter((q,i) => !i || q.p[0]*s>0)) {
    const scale = m === frame.bridge ? 100 : 10;
    const has = (x,v,z) => m.p.some((a,i)=>i%3===0 && a===x*s*scale && m.p[i+1]===v*scale && m.p[i+2]===z*scale);
    assert.ok(has(322,219,400) || has(322,219,438), "missing ear step "+s);
    assert.ok(has(342,205,438) || has(342,205,337), "missing second step "+s);
  }
}
const output=["side,row,X_mm,Y_mm,bolt,bit,ring_and_handle,hand,web_to_recess_after_4mm_toe_mm"];
let checks=0;
for(const sign of [-1,1]) for(const [x0,v,r] of foot.holes) {
  const x=sign*Math.abs(x0), outer=Math.abs(x)>y.at;
  assert.equal(r,4.5); assert.equal(Math.abs(Math.abs(x)-y.at),23.5); assert(y.bolts.includes(v));
  const dx=outer?sign:-sign, dy=v<211?-1:1;
  function prove(label,b) {
    ++checks;
    const clash=triangles.find(q=>b.intersectsBox(q.bounds)&&b.intersectsTriangle(q.tri));
    if (clash || toes.some(w=>b.intersectsBox(w))) throw Error(JSON.stringify({x,v,label,b,obstacle:clash?.name||"weld"}));
  }
  // Every angle in 38..70 degrees from the appropriate X direction, aimed away
  // from the nut. Interval bounds include sliding the tool in along its handle.
  function sweep(label,start,end,width,z0,z1,circle=false) {
    // Split long sweeps for a tight bound at the outside corner of the step.
    if (end-start>2) {
      const mid=(start+end)/2;
      sweep(label,start,mid,width,z0,z1,circle);
      sweep(label,mid,end,width,z0,z1,circle);
      return;
    }
    const lo=38*Math.PI/180,hi=70*Math.PI/180;
    const a=start*Math.cos(hi)-width*(circle?1:Math.sin(hi));
    const b=start*Math.sin(lo)-width*(circle?1:Math.cos(lo));
    const c=end*Math.cos(lo)+width, d=end*Math.sin(hi)+width;
    prove(label,box(x+dx*a,v+dy*b,z0,x+dx*c,v+dy*d,z1));
  }
  // Tip at Z401, between bare side walls. Check the parallel drop to Z400
  // and the recessed portion separately. A 6 mm hex reaches a seated socket at Z384.
  sweep("M8 shank",0,172,4,400.01,426,true);
  sweep("M8 head",0,172,6.635,425,434,true);
  sweep("drop",0,0,6.635,400.01,434,true);
  sweep("loose 35 mm bit",0,172,5.51,400.01,436,true);
  assert(6.635<7.5 && 4<r && 5.51<7.5);
  // 732a/10 3/8 ring on a seated, hand-run bit. Lift the ring clear
  // at centre Z424.5, lower it to Z414.5. Check the full insertion and reset.
  sweep("ring",0,172,8.6,410,429,true);
  sweep("neck",0,189.5,8.6,409.5,429.5);
  sweep("730 Quick 4",17.5,413,13.75,402.7,436.3);
  sweep("grip",170,407,30,374,465);
  output.push([sign<0?"left":"right",outer?"outer":"inner",x,v,"clear","clear","clear","clear",23.5-10-7.5-4].join(","));
}
assert.equal(new Set(output).size,33);
if(process.argv[2]) fs.writeFileSync(process.argv[2],output.join("\n")+"\n");
console.log("PASS 32 bolt paths, 32 degree wrench sector, "+checks+" swept volumes, 4 mm trial toes.");
