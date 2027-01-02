// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const chassis = require("../machines/sim_response.js");
const harmonic = require("../machines/sim_harmonics.js");
const physics = require("../machines/sim_physics.js");
const { guides: g } = require("../machines/sim_frame.js");
const parts = JSON.parse(fs.readFileSync(require.resolve("../machines/sim_parts.js"), "utf8").split("const Parts = ")[1].trim().slice(0,-1));
const stock = require("../machines/plate_stock.js");
for (const plate of parts.lines.filter(q => q.kind === "plate")) {
  const dims = stock.layout(plate);
  dims.stock.forEach((x,i) => assert.ok(x % 2 === 0 && x >= dims.finish[i] && x - dims.finish[i] < 2));
  assert.match(stock.dxf(plate, parts.design), /CUT\r\n/);
}
assert.equal(parts.design.ram,26);
assert.equal(parts.design.front_extent,154);
assert.equal(parts.design.ram_front,24);
assert.equal(parts.design.yside,24);
assert.equal(parts.design.cradle,60);
assert.equal(parts.design.flange_extra,6);
assert.equal(parts.design.back,24);
const ports=parts.lines.filter(q=>q.part==="ram"&&["Side","Front"].includes(q.name));
assert.equal(ports.reduce((n,p)=>n+p.holes.length*p.n,0),6);
for(const q of ports)assert.deepEqual(q.holes.map(h=>h[2]),q.name==="Side"?[34,34]:[50,50]);
const mandrel=require("../machines/sim_frame.js").mandrel;
assert.deepEqual(parts.lines.find(q=>q.part==="mandrel").size,[mandrel.height+5,mandrel.base]);
assert.equal(parts.design.ram_head,12);
assert.equal(parts.design.joint_mount,true);
const endPlate=parts.lines.find(q=>q.part==="ram"&&q.name==="Nose");
assert.equal(endPlate.t,30);
const bounds=require("../machines/sim_hob").headBounds();
assert.equal(bounds.rail[2],166);
assert.equal(bounds.flange[3],bounds.rail[2]+parts.design.flange_extra);
assert.equal(bounds.ram[2],bounds.flange[3]);
assert.ok(endPlate.note.includes("Z"+bounds.ram[2]+" "));
assert.equal(parts.lines.find(q=>q.part==="spindle"&&q.name==="Screw M8 x 35, 12.9").n,12);
assert.equal(stock.dxf(endPlate,parts.design).match(/TAP_M8_REFERENCE/g).length,12);
assert.equal(parts.design.nine,true);
assert.equal(parts.design.web_radius,30);
for(const name of ["Lower rail plate","Upper rail plate"]){
  const plate=parts.lines.find(q=>q.name===name);
  assert.equal(plate.t,30);
  assert.equal(plate.size[0],776);
  assert.equal(plate.size[0]/2-g.x.ends[1],8);
}
assert.equal(g.x.upper-g.x.base,70);
assert.deepEqual(g.x.blocks, [-118,118]);
assert.equal(parts.design.apart,g.x.blocks[1]);
assert.equal(parts.design.floor_land,154);
assert.ok(Math.abs(g.x.ends[1]-165-g.x.blocks[1]-g.y.size.L/2-6.95)<1e-8);
assert.equal(parts.design.guide, "SPS20LR");
const sum = name => parts.lines.filter(p => p.name === name).reduce((s,p) => s + p.n,0);
assert.equal(parts.design.stock_bed, "pad500");
assert.equal(parts.lines.filter(q => q.part === "base").reduce((n,q) => n + q.n, 0), 41);
for (const [group, name, count] of [
  ["base","Pocket roof",2], ["base","Inboard web",2], ["base","Outer bearer",2], ["base","Foot rail",2],
  ["feet","Upper shoe",6], ["feet","Levelling spindle and pad",6], ["feet","Lock ring",6],
  ["conveyor","Load rubber tyre",12], ["conveyor","Side rubber tyre",8]]) {
  assert.equal(parts.lines.filter(q => q.part === group && q.name === name)
    .reduce((n,q) => n+q.n,0), count, name);
}
for (const q of parts.lines.filter(q => q.name === "Foot rail")) {
  assert.equal(q.t,31.75);
  assert.deepEqual(q.holes.map(([x,y,r])=>[Math.abs(x),y,r]).sort((a,b)=>a[1]-b[1]),
    [-260,185,630].map(y=>[340,y,13]));
  const drawing = stock.dxf(q, parts.design);
  assert.equal(drawing.match(/CIRCLE\r\n8\r\nMACHINE_REFERENCE/g)?.length,3);
  assert.doesNotMatch(drawing,/CIRCLE\r\n8\r\nCUT/);
}
assert.equal(sum("Nut screw, Y"),12);
assert.equal(sum("Block, Z"),4);
assert.equal(sum("Rail, Z"),2);
assert.equal(sum("Nut housing"),2);
assert.equal(sum("Housing screw"),8);
assert.deepEqual(g.z.blocks,[573,861]);
assert.equal(sum("Z saddle backing rail"), 2);
assert.equal(sum("Tower plate"), 0);
assert.equal(parts.design.carriage,30);
assert.equal(g.z.blocks[0] - g.size.L/2 - (g.z.ends[0]+326), 5.75);
assert.equal(g.z.ends[1]-44 - (g.z.blocks[1]+g.size.L/2), 5.75);
assert.equal(2*g.z.at,128);
assert.equal(g.size.W,60);
assert.equal(g.size.L,150.5);
assert.equal(g.size.G,20);
assert.equal(g.z.ends[1]-g.z.ends[0],2*g.size.G+26*g.size.F);
assert.equal(g.z.at-g.size.W/2-27,7);
assert.deepEqual(g.y.thread,[-30,517]);
assert.equal(g.y.recess,9);
assert.equal(parts.design.carrier,"spread36");
assert.equal(parts.design.y_outboard,"rib");
assert.equal(parts.design.feed_v2,true);
assert.equal(g.y.chainX,444);
assert.deepEqual(g.y.anchors,[[335,535],[411,535],[335,583],[411,583]]);
assert.deepEqual(g.x.anchors,[[107,519],[107,573],[208,513],[208,579]]);
assert.equal(sum("Motor anchor, X"),4);
assert.equal(sum("Motor anchor, Y"),8);
assert.equal(sum("Nut screw, X"),6);
assert.equal(sum("Bearing cover screw, X"),4);
assert.equal(sum("Floating anchor, X"),2);
assert.equal(sum("Nut screw, Y"),12);
assert.ok(parts.lines.some(q=>q.name==="X nut boss" && q.t===46));
assert.equal(g.x.nut,-94);
assert.deepEqual(g.screws.x,[204,546,-328,116]);
assert.deepEqual(g.screws.fixed.x,[26,56,19,20,10]);
assert.equal(g.screws.fixed.y[1],28);
assert.equal(g.screws.motor.x+g.screws.x[3],250);
assert.equal(g.screws.motor.x-g.screws.coupling.x-g.screws.seat.x-56-20,7);
assert.equal(g.x.nut-61-165-g.screws.x[2],8);
assert.equal(97-(g.x.nut+12+165),14);
assert.ok(parts.lines.some(q=>q.name==="Fixed bearing of the screw, X" && q.stock.includes("2RS-2AP")));
assert.ok(parts.lines.some(q=>q.name==="Locknut, X" && q.stock.includes("ZMA20/38")));
assert.equal(g.z.front,-parts.design.front_extent);
assert.deepEqual(parts.pack, require("../machines/bearing_study.json").neck);
const setter=require("../machines/sim_tools.js").SETTER;
const pod=fs.readFileSync("hal/wasm/toolpods.tsv","utf8").split(/\r?\n/).find(r=>r.startsWith("setter\t"));
assert.ok(pod.includes("\ty="+setter.y+"\tz="+setter.z+"\t"));
for(const name of ["Setter adapter","Setter optical head"])
  assert.equal(parts.lines.find(p=>p.name===name).n,2);
// Signed normal clearance to the sloping front at the worst travel corner.
// Allow 6 mm for front hardware and 2 mm for the skin. The lamp is lower.
const room=require("../machines/sim_frame.js").room;
const [zc,yc]=room.chamfer,dy=yc-room.front,dz=room.top-zc;
const high=g.z.ends[1]+4+326, front=-200+g.z.front-6;
const roofGap=((front-room.front)*dz-(high-zc)*dy)/Math.hypot(dy,dz)-2;
assert.ok(roofGap>=10 && high+10<=room.top-2);
console.log("Front slope allowance",roofGap.toFixed(2),"mm");
assert.equal(g.z.width,164);
assert.equal(parts.design.flange,106);
assert.ok(parts.design.solid_backer);
assert.equal(sum("Nut toe"),2);
assert.equal(parts.design.outer_bar,26);
assert.equal(parts.design.x_boss_um,.313);
assert.deepEqual(parts.pack.rows,[54.9,67.9,80.9,99.9,292,306]);
assert.ok(parts.pack.oilAir>=15000);
assert.equal(parts.lines.find(q=>q.name==="SKF 71912 ACE/HCP4A").n,4);
assert.equal(parts.lines.find(q=>q.name==="SKF 71908 CE/HCP4A").n,2);
for (const t of [22,26])
  assert.equal(parts.lines.find(q=>q.name==="C seat compression bar"&&q.t===t).n,2);
assert.ok(parts.lines.some(q=>q.name==="Nut, X"&&q.stock.includes("DIK3205-8")));
assert.ok(parts.lines.some(q=>q.name==="Nut screw, X"&&q.stock.includes("M6")));
assert.equal(g.z.nut,602);
assert.equal(2*g.z.blocks.length,4);
assert.equal(chassis.frequency.length,36);
assert.deepEqual(chassis.frame,require("./mill_modal_reference.json").stiffness);
assert.deepEqual(parts.result,require("../machines/trunnion_results.json"));
const base = require("./mill_baseline.json");
for (const [i,a] of ["x","y","z"].entries()) {
  assert.ok(Math.abs(harmonic.compliance(chassis,0,i)*chassis.frame[a]-1)<1e-7);
  if (i<2) assert.ok(chassis.frame[a]>base.stiffness[a]);
  assert.ok(Math.abs(physics.FRAME[a]-chassis.frame[a])<.01);
  const [hz,k] = chassis.peaks[i];
  assert.ok(Math.abs(k*harmonic.compliance(chassis,hz,i)-1)<.005);
  assert.equal(harmonic.compliance(chassis,chassis.limitHz+1,i),null);
}
assert.equal(harmonic.orders(0,4).size,0);
assert.equal(harmonic.orders(-2400,4).get("Tooth pass"),160);
assert.equal(harmonic.orders(2400,4).get("2× tooth"),320);
assert.equal(harmonic.orders(2400,0).size,3);
console.log("Chassis, guide layout, parts list, static flexibility and harmonic response agree.");

// Every simulator plate has one paint tint. The panel retains the welded envelope.
global.THREE = require("../machines/vendor/three.min.js");
const frameMesh = require("../machines/sim_frame.js");
const bedMesh = require("../machines/sim_mill.js").build(new THREE.Scene(), null).root.getObjectByName("Base plates");
for (const m of [frameMesh.feet, frameMesh.conveyorGuides]) assert.ok(m.t.length && m.p.length);
const paint = bedMesh.geometry.attributes.color;
const shades = new Set();
let start = 0;
assert.equal(bedMesh.userData.os.attributes.position.count, frameMesh.base.t.length);
assert.equal(paint.count, bedMesh.geometry.attributes.position.count);
for (const [name, end] of frameMesh.basePlates.spans) {
  assert.ok(end > start && end % 3 === 0, name);
  const colour = new THREE.Color().fromBufferAttribute(paint, start);
  assert.ok(colour.r > new THREE.Color(0x868d8b).convertSRGBToLinear().r);
  shades.add(colour.getHex());
  for (; start < end; ++start) assert.ok(new THREE.Color().fromBufferAttribute(paint, start).equals(colour), name);
}
assert.equal(start, paint.count);
assert.ok(shades.size >= 5);
console.log(frameMesh.basePlates.spans.length, "base plates in", shades.size, "grey finishes.");
