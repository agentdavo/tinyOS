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
assert.equal(assembly.find(q => q.name === "Servo and fan").n, 2);
assert.equal(assembly.find(q => q.name === "Flange screw").n, 16);
assert.equal(assembly.find(q => q.name === "Foot screw").n, 8);
assert.equal(frame.tilt.parts.filter(q => q.role === "belt").length, 2);
assert.equal(frame.tilt.parts.filter(q => q.role === "servo").length, 2);
assert.ok(Math.abs(tilt.continuous(0)-150.61)<0.02);
assert.ok(Math.abs(tilt.continuous(100)-136.35)<0.02);
assert.throws(() => tilt.continuous(101), RangeError);
const cut = tilt.screen(100,300,.16);
assert.equal(cut.rpm,600);
assert.ok(cut.loose > 11 && cut.locked < 0.54);
assert.ok(cut.hold > 465 && cut.hold < 467);
assert.equal(tilt.screen(100,500,.16).loose,null);
assert.equal(tilt.screen(0,1800,.08).locked,null);
assert.ok(fe.clamped[120][1] > fe.released[120][1]);
assert.ok(fe.released[120][1] < fe.released[70][1]);
const sim = read("sim.html");
tilt.panel({getElementById(id) {
  assert.ok(sim.includes('id="' + id + '"'));
  return {addEventListener() {}, value: 0};
}});
assert.ok(sim.indexOf("sim_tilt.js") < sim.indexOf('src="sim.js"'));
console.log("PASS twin A geometry, parts, FE data, drive curve, clamp slip and load panel");
