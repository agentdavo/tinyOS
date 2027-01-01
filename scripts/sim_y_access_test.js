// SPDX-License-Identifier: MIT OR Apache-2.0
// Install the bridge before the X saddle, drives, covers and shutter. No cut torque is specified here.
// Run from the repository with node scripts/sim_y_access_test.js [output.csv].
"use strict";
const fs = require("node:fs"), assert = require("node:assert/strict");
const T = require("../machines/vendor/three.min.js"), frame = require("../machines/sim_frame.js");
const parts = JSON.parse(fs.readFileSync(require.resolve("../machines/sim_parts.js"), "utf8").split("const Parts = ")[1].trim().slice(0,-1));
const y = frame.guides.y, plate = name => parts.lines.find(q => q.part === "bridge" && q.name === name);
const foot = {holes:[262.5,309.5].flatMap(x=>y.bolts.map(v=>[x,v,4.5]))};
assert.deepEqual([plate("Foot").n,plate("Foot").t,plate("Nut housing").n,plate("Carrier pad").t,plate("Foot spine").t],[2,24,2,26,20]);
assert.deepEqual([y.at,y.foot,y.recess,y.nut,y.size.B,y.size.C,y.size.C1],[286,389,9,231,47,120,40]);
assert.deepEqual(y.bolts,[82,122,162,202,284,324,364,404]);
assert.equal(25-(plate("Foot").t-y.recess),10);
const chunks = name => parts.shapes.filter(q=>parts.lines[q.i]===plate(name));
for (const q of chunks("Foot")){
  const ys=q.p.filter((_,i)=>i%3===1).map(a=>a/10);
  assert.deepEqual([Math.min(...ys),Math.max(...ys)],[46,440]);
  assert.equal(Math.round((y.blocks[0]-y.size.L/2-Math.min(...ys))*100),595);
  assert.equal(Math.round((Math.max(...ys)-y.blocks[1]-y.size.L/2)*100),595);
  // At full X the moving ram extends to 247. The inner edge steps out beyond it.
  assert(Math.min(...q.p.filter((x,i)=>i%3===0&&q.p[i+1]<1040).map(x=>Math.abs(x)/10))>=165+frame.guides.z.width/2+5);
}
assert.equal(chunks("Foot spine").length,2);
for (const q of chunks("Foot spine")){
  const xs=q.p.filter((_,i)=>i%3===0).map(x=>Math.abs(x)/10);
  assert.deepEqual([Math.min(...xs),Math.max(...xs)],[276,296]);
}
const vec = (...p) => new T.Vector3(...p);
const box = (x,y,z,X,Y,Z) => new T.Box3(vec(Math.min(x,X),Math.min(y,Y),z),vec(Math.max(x,X),Math.max(y,Y),Z));
const triangles = [], toes = [];let failed=[];
// The wall weldments finish at Z334. The removable drive housings merged into
// frame.walls project above it and must be installed after torquing the feet.
assert(y.base<374);
// Use the exploded CAD solids so the bolted-on Y nut carriers can be
// tested separately. The welded carrier pads stay in the wrench sweep.
const removable=[],blockedAfter=new Set();
assert.equal(chunks("Nut housing").length,2);
assert.equal(chunks("Housing screw").length,8);
assert.equal(chunks("Carrier pad").length,2);
for (const {p,t,i:part} of parts.shapes) {
  const {name,part:group}=parts.lines[part];
  if(group!=="bridge")continue;
  const list=["Nut housing","Housing screw"].includes(name)?removable:triangles;
  const v=[];
  for(let i=0;i<p.length;i+=3) v.push(vec(p[i]/10,p[i+1]/10,p[i+2]/10));
  for(let i=0;i<t.length;i+=3) {
    const tri = new T.Triangle(v[t[i]],v[t[i+1]],v[t[i+2]]);
    const bounds = new T.Box3().setFromPoints([tri.a,tri.b,tri.c]);
    if (bounds.max.z >= 388 && bounds.min.z <= 470) list.push({bounds,tri,name});
  }
}

for(let k of [-1,1]){
 const add=(x,y,z,X,Y,Z)=>toes.push(box(k*x,y,z,k*X,Y,Z));
 add(272,62,389,300,440,393);
 add(230,216,389,322,276,393);add(230,420,389,322,440,393);
 add(272,205,434,300,440,438);
}
const output=["side,row,X_mm,Y_mm,bolt,bit,ring_and_handle,hand,reach,from_deg,to_deg,dx,dy"];
let checks=0;
for(const sign of [-1,1]) for(const [x0,v,r] of foot.holes) {
  const x=sign*Math.abs(x0), outer=Math.abs(x)>y.at;
  assert.equal(r,4.5); assert.equal(Math.abs(Math.abs(x)-y.at),23.5); assert(y.bolts.includes(v));
  const back=v>220,dx=outer?sign:-sign,dy=back?(v<=364?1:-1):-1;
  const angle=back?(v===284?12:!outer&&v===404?-13:0):outer&&v===202?57:38,arc=32,reach=back?236:outer&&v===202?210:180;
  function prove(label,b) {
    ++checks;
    const hits=q=>b.intersectsBox(q.bounds)&&b.intersectsTriangle(q.tri);
    const clash=triangles.find(hits);
    if (removable.some(hits)) blockedAfter.add([x,v].join(","));
    if (clash || toes.some(w=>b.intersectsBox(w))) failed.push([x,v,label,b.min.toArray(),b.max.toArray()]);
  }
  // Every angle in the selected sector from the appropriate X direction, aimed away
  // from the nut. Interval bounds include sliding the tool in along its handle.
  function sweep(label,start,end,width,z0,z1,circle=false) {
    // Split long sweeps for a tight bound at the outside corner of the step.
    if (end-start>(outer&&v===202?.25:2)) {
      const mid=(start+end)/2;
      sweep(label,start,mid,width,z0,z1,circle);
      sweep(label,mid,end,width,z0,z1,circle);
      return;
    }
    // At Y404 the inner handle crosses zero. The high angle has the largest absolute value.
    const lo=angle*Math.PI/180,hi=(angle+arc)*Math.PI/180;
    const a=start*Math.cos(hi)-width*(circle?1:Math.sin(hi));
    const b=(lo<0?end:start)*Math.sin(lo)-width*(circle||lo<0?1:Math.cos(lo));
    const c=end*(lo<0?1:Math.cos(lo))+width, d=end*Math.sin(hi)+width;
    prove(label,box(x+dx*a,v+dy*b,z0,x+dx*c,v+dy*d,z1));
  }
  // M8x25, head height 8. Seat Z380, projection 10 into block.
  sweep("M8 shank",0,172,4,390,415,true);
  sweep("head",0,172,6.635,415,423,true);
  sweep("drop",0,0,6.635,390,423,true);
  sweep("bit",0,172,5.5,390,421,true);
  sweep("head of wrench",0,172,8.6,402,423,true);
  sweep("neck",0,185,8.6,401,423);
  // Rear inboard access requires a slim 56 mm neck and a shallow grip below the chord.
  sweep("handle",back&&!outer?56:17.5,410,13.75,393.5,424.5);
  sweep("grip",reach,407,30,back&&!outer?365:374,back&&!outer?433:465);
  output.push([sign<0?"left":"right",outer?"outer":"inner",x,v,"clear","clear","clear","clear",reach,angle,angle+arc,dx,dy].join(","));
}
assert.equal(new Set(output).size,33);
if(failed.length){console.log(failed.slice(0,3));console.log("Blocked locations",Array.from(new Set(failed.map(x=>x.slice(0,2).join(',')))));process.exit(1)}
assert.deepEqual([...blockedAfter].sort(),["-309.5,202","309.5,202"]);
console.log("Torque the Y blocks before installing the two nut carriers. Remove carriers to access outer bolts at Y202.");
if(process.argv[2]) fs.writeFileSync(process.argv[2],output.join("\n")+"\n");
console.log("PASS 32 bolt paths, 32 degree wrench sector, "+checks+" swept volumes, 4 mm trial toes.");
