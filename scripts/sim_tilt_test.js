// SPDX-License-Identifier: MIT OR Apache-2.0
// node scripts/sim_tilt_test.js
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs"), path = require("node:path");
const tilt = require("../machines/sim_tilt.js"), frame = require("../machines/sim_frame.js");
const read = f => fs.readFileSync(path.join(__dirname, "../machines", f), "utf8");
const parts = Function(read("sim_parts.js") + "\nreturn Parts;")();
const fe = JSON.parse(read("trunnion_results.json"));
assert.deepEqual(parts.result, fe);
const assembly = parts.lines.filter(q => q.part === "trunnion");
assert.equal(assembly.reduce((n,q) => n + q.n, 0), frame.tilt.parts.length);
for(const name of ["QTR stator","QTR rotor","Wheel support","A cooling jacket","Brake and feedback reserve"])
  assert.equal(assembly.find(q => q.name === name).n,2);
assert.equal(assembly.find(q=>q.name==="Pinion support").n,4);
assert.equal(assembly.find(q=>q.name==="Wheel support").kg,.39);
assert.equal(assembly.find(q=>q.name==="A cooling jacket").kg,.47);
assert.ok(!assembly.some(q=>["Servo and fan","Motor shelf","Motor coupling"].includes(q.name)));
const limits = q => Math.max(...q.p.filter((_,i)=>i%3===0).map(Math.abs))/100;
assert.equal(Math.max(...frame.tilt.parts.map(limits)),570);
assert.equal(frame.tilt.parts.filter(q=>q.role==="bearing" && limits(q)===436).length,2);
assert.equal(frame.tilt.parts.filter(q=>q.role==="pinion" && limits(q)===428).length,2);
assert.equal(assembly.find(q => q.name === "Flange screw").n, 16);
for (const name of ["Foot stud","Foot washer","Foot nut"]) assert.equal(assembly.find(q=>q.name===name).n,8);
assert.equal(assembly.find(q=>q.name==="Retainer tie").n,16);
assert.equal(frame.tilt.table,130);
assert.equal(frame.tilt.cparts.filter(q=>q.name==="Scale screw, C").length,12);
for (const name of ["Readhead, C","Reader pedestal, C","QTR stator, C","Jacket sleeve, C"]) {
  assert.ok(frame.tilt.cparts.some(q=>q.name===name && q.role==="stationary"));
}
assert.equal(frame.tilt.cparts.filter(q=>q.name==="Water tail, C").length,2);
assert.ok(frame.tilt.cparts.some(q=>q.name==="QTR rotor, C" && q.role==="rotating"));
const CAxis=require("../machines/c_axis.js");
const atSpeed=CAxis.speed(3000);
assert.equal(atSpeed.hz,900);
assert.ok(atSpeed.within && !CAxis.speed(3000,false).within && !CAxis.speed(-3001).within);
assert.equal(Math.floor(CAxis.speed(0,false).ceiling),1996);
assert.equal(CAxis.clamp(0,.1,300).hold,0);
const milling=CAxis.clamp(12,.1,300);
assert.equal(milling.demand,39);
assert.ok(Math.abs(milling.hold-103.856)<.001 && milling.margin>2);
assert.ok(CAxis.clamp(12,.03,300).margin<1);
for(const [name,n] of [["Readhead",2],["Reader pedestal",2],["Lock return",6],["Lock guide screw",8],
    ["Lock travel stop",2],["Lock piston",1],["Lock facing",1]]) {
  const matches=frame.tilt.cparts.filter(q=>q.name===name+", C");
  assert.equal(matches.length,n);
  assert.ok(matches.every(q=>q.role==="stationary"));
}
for (const name of ["sim","frame"]) {
  const html=read(name+".html");
  assert.ok(html.includes(CAxis.spec.drive) && html.includes("QTR-A-160-34Z"));
  assert.ok(html.includes('src="c_axis.js"') && html.includes('id="cLockStudy"'));
}
const cartridge=parts.lines.filter(q=>q.part==="cstage");
assert.equal(cartridge.reduce((n,q)=>n+q.n,0),frame.tilt.cparts.length);
for(const [name,n] of [["Inner ring screw",22],["Outer ring screw",21],["Seat tie",8],["Platen screw",8]]) {
  assert.equal(cartridge.find(q=>q.name===name+", C").n,n);
}
assert.ok(frame.tilt.cparts.some(q=>q.role==="rotating" && q.name==="Platen, C"));
assert.equal(frame.tilt.parts.filter(q => q.role === "belt").length, 2);
assert.equal(frame.tilt.parts.filter(q => q.role === "servo").length, 4);
assert.ok(Math.abs(tilt.continuous(0,1)-156.89)<0.02);
assert.ok(Math.abs(tilt.continuous(100)-125.52)<0.02);
assert.throws(() => tilt.continuous(101), RangeError);
const cut = tilt.screen(100,300,.16);
assert.equal(cut.rpm,600);
assert.ok(cut.loose !== null && cut.transient < cut.peak && Math.abs(cut.transient-181.27)<.01);
assert.ok(Math.abs(cut.moving-122.72)<.01 && Math.abs(cut.motor-11.97)<.01);
assert.ok(Math.abs(cut.loss-270)<1 && Math.abs(cut.rise-1.94)<.01);
assert.equal(tilt.screen(100,300,.16,95,.75).loose,null);
assert.equal(tilt.screen(100,300,.16,95,.8,0).loose,null);
assert.equal(tilt.screen(100,300,.16,95,.8,1).cooled,false);
assert.throws(()=>tilt.screen(100,-1,.16),RangeError);
assert.ok(cut.loose > 11 && cut.locked < 0.54);
assert.ok(cut.hold > 930 && cut.hold < 934);
assert.ok(Math.abs(cut.locked - 0.27075) < 1e-6);
assert.equal(tilt.screen(100,500,.16).loose,null);
assert.equal(tilt.screen(0,4200,.08).locked,null);
assert.ok(fe.clamped[120][1] > fe.released[120][1]);
assert.ok(fe.released[120][1] < fe.released[70][1]);
const sim = read("sim.html");
const raw = sim.match(/id="aRates" type="application\/json">([^<]+)/)[1];
const rates = JSON.parse(raw);
const frameBudget = JSON.parse(read("frame.html").match(/id="flexData">([^<]+)/)[1]);
const study = JSON.parse(read("clamp_study.html").match(/id="results">([^<]+)/)[1]);
assert.deepEqual(frameBudget,study.combined.budget);
for (const state of ["released", "clamped"]) {
  const xy = rates[state];
  assert.equal(xy.length, 2);
  const row = study[state === "clamped" ? "combined" : state];
  for (const [i, value] of xy.entries()) {
    const k = 1/(1/fe[state][120][i] + 1/fe.psc40.side);
    assert.ok(Math.abs(k-value)<.000001);
    assert.ok(Math.abs(1000/row.motion[i]-k)<.003);
  }
}
const fields = {};
tilt.panel({getElementById(id) {
  assert.ok(sim.includes('id="' + id + '"'));
  return fields[id] ||= {addEventListener(_, fn) { this.input = fn; },
    value: ({aSpeed: 50, aLoad: 300, aMu: .16, aRating: 80, aFlow: 2})[id], textContent: id === "aRates" ? raw : ""};
}});
assert.ok(fields.aStiffness.textContent.includes(rates.clamped[0].toFixed(2)));
assert.ok(fields.aHeat.textContent.includes("270 W"));
assert.ok(fields.aFree.textContent.includes("2.8 N·m margin"));
fields.aFlow.value = 0;
fields.aFlow.input();
assert.ok(fields.aHeat.textContent.includes("Cooling limit"));
fields.aLoad.value = 500;
fields.aLoad.input();
assert.ok(fields.aMotion.textContent.includes((500/rates.clamped[1]).toFixed(2)));
assert.ok(sim.indexOf("sim_tilt.js") < sim.indexOf('src="sim.js"'));
global.THREE = require("../machines/vendor/three.min.js");
const mill = require("../machines/sim_mill.js").build(new THREE.Scene(), null);
for (const closed of [true,false]) {
  mill.indexClamp(closed);
  const counts = {};
  mill.root.traverse(mesh => {
    const role = mesh.userData.tiltRole;
    if (!["padIn","padOut","yoke","piston","lock"].includes(role)) return;
    mesh.geometry.computeBoundingBox();
    const side = Math.sign(mesh.geometry.boundingBox.min.x);
    counts[role] = (counts[role] || 0) + 1;
    const offset = role === "padIn" || role === "yoke" ? .2 : -.2;
    assert.equal(mesh.position.x, closed && role !== "lock" ? side * offset : 0);
  });
  assert.deepEqual(counts, {padIn:2, padOut:2, yoke:4, piston:2, lock:2});
}
console.log("PASS twin A geometry, parts, FE data, drive curve, clamp slip and load panel");
