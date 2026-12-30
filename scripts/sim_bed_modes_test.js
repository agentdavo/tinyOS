// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const assert=require("node:assert/strict");
const rows=require("../machines/bed_modes_data");
const solve=require("../machines/bed_modes");
assert.equal(rows.length,19);
for(const r of rows){
  assert.equal(r.modes.length,28);
  assert.ok(r.modes.at(-1).hz>1250);
  for(const [i,m] of r.modes.entries()){
    assert.ok(i===0||m.hz>r.modes[i-1].hz);
    assert.ok(Math.abs(m.steel+m.fill+m.foot-1)<1e-6);
    assert.ok(r.fill||!m.fill);
  }
  for(const i of [0,1]){
    const res=solve(r,i,.002,.012);
    assert.ok(Math.abs(res.at(0).value-r.static[i])<1e-8);
    assert.ok(res.modes.reduce((sum,m)=>sum+m.r,0)<=r.static[i]);
    assert.ok(res.peak.f<=1000 && res.peak.value>r.static[i]);
    assert.ok(res.points.every(p=>Number.isFinite(p.value)));
  }
}
for(const h of [36,46])for(const i of [0,1]){
  const response=k=>solve(rows.find(r=>r.maxh===h&&r.case===k),i,.002,.012);
  const empty=response("empty-dry"),full=response("all-all");
  assert.ok(full.peak.value<empty.peak.value);
  assert.ok(full.staticValue<empty.staticValue);
  if(!i)assert.ok(full.at(500).value>empty.at(500).value);
}
console.log("19 pour and mesh cases pass, including static recovery and 500 Hz crossover");
