// SPDX-License-Identifier: MIT OR Apache-2.0
// Straight ballistic paths only. No claim for splash, mist or worn wipers.
"use strict";
const assert=require("node:assert/strict");
const data=require("../machines/carousel_data");
const screen=data.filter(([,k])=>k==="shield" || /^F-?\d+$/.test(k)).map(([name,k,p])=>{
  const n=k==="shield"?0:+k.slice(1);
  const points=i=>p.map(q=>q[i]/100);
  const lo=[0,1,2].map(i=>Math.min(...points(i))),hi=[0,1,2].map(i=>Math.max(...points(i)));
  assert.equal(p.length,8,name+" needs a box or an explicit ray model");
  return {name,lo,hi,dx:Math.sign(n)*(5-Math.abs(n))*49};
});
function intersects(a,b,box,open){
  let start=0,end=1;
  for(let i=0;i<3;i++){
    const shift=i===0?box.dx*open:0;
    const x=box.lo[i]+shift-a[i],y=box.hi[i]+shift-a[i],d=b[i]-a[i];
    if(!d){if(x>0||y<0)return false;continue;}
    start=Math.max(start,Math.min(x/d,y/d));end=Math.min(end,Math.max(x/d,y/d));
    if(start>end)return false;
  }
  return true;
}
// The parts viewer stores tenths of a millimetre, the exchange viewer hundredths.
const fs=require("node:fs"),vm=require("node:vm");
const parts=vm.runInNewContext(fs.readFileSync("machines/sim_parts.js","utf8")+";Parts");
const frame=parts.shapes.filter(b=>parts.lines[b.i].part==="shutter");
assert.equal(frame.length,screen.length);
for(const [j,{name,lo,hi}] of screen.entries()){
  const b=frame[j];
  assert.equal(parts.lines[b.i].name,name);
  for(let k=0;k<3;k++){
    const v=b.p.filter((_,i)=>i%3===k);
    assert(Math.abs(Math.min(...v)/10-lo[k])<.101 && Math.abs(Math.max(...v)/10-hi[k])<.101,name);
  }
}
const leaves=screen.filter(b=>b.name==="Front screen");
assert.equal(leaves.length,8);
for(let i=0;i<=100;i++){
  const f=i/100;
  for(const [j,a] of screen.entries())for(const b of screen.slice(j+1)){
    const overlap=a.lo.every((v,k)=>Math.min(a.hi[k]+(k?0:f*a.dx),b.hi[k]+(k?0:f*b.dx))-
      Math.max(v+(k?0:f*a.dx),b.lo[k]+(k?0:f*b.dx))>1e-6);
    assert(!overlap,a.name+" vs "+b.name+" at "+i+"%");
  }
}
assert(screen.find(b=>b.name==="Screen header").lo[2]-356>=5);
assert(screen.find(b=>b.name==="Rodless cylinder").lo[2]-356>=5);
const radius=152+40;
const gap=Math.min(...screen.filter(b=>b.lo[2]<350 && b.hi[2]>85).map(b=>
  Math.hypot(Math.max(0,b.lo[0]+b.dx,-b.hi[0]-b.dx),388-b.hi[1])-radius));
console.log("Open screen vs swept Ø80 mm tool",gap.toFixed(2),"mm");
assert(gap>=5);
const target=[];
for(const y of [345,388,430])for(let x=-180;x<=180;x+=12)for(let z=308;z<=356;z+=12)target.push([x,y,z]);
const sockets=data.filter(([n])=>n==="C4 socket");
assert.equal(sockets.length,28);
for(const [,,p] of sockets){
  const c=[0,1].map(i=>p.reduce((s,q)=>s+q[i],0)/p.length/100);
  for(const z of [175,260,345,360,385])target.push([...c,z]);
}
let tested=0,miss=0;
for(const x of [-165,-80,0,80,165])for(const y of [-200,0,120,200,240])for(const z of [0,50,150,250,330]){
  const a=[x,y,z];
  for(const b of target){
    tested++;
    if(!screen.some(q=>intersects(a,b,q,0))){
      if(miss<4)console.log("Unblocked",a,b);
      miss++;
    }
  }
}
console.log(miss,"direct paths through closed screen out of",tested);
assert(!screen.some(q=>intersects([0,200,200],[0,540,260],q,1)));
assert.equal(miss,0);
