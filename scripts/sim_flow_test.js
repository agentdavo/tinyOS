#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Follows every drop of coolant and every chip through the browser machine: with the door of the
// enclosure shut nothing may reach the shop floor, and nearly all of it has to end in the trough
// of the conveyor. Usage: node scripts/sim_flow_test.js [case]
"use strict";
const path = require("path"), root = path.join(__dirname, ".."), page = (f) => path.join(root, "machines", f);
global.THREE = require(page("vendor/three.min.js"));
const Mill = require(page("sim_mill.js")), Physics = require(page("sim_physics.js"));
let failed = 0;
const check = (name, ok, detail) => { if (!ok) ++failed; console.log(`${ok ? "PASS" : "FAIL"}  ${name}  ${detail}`); };

const CPR = 51200, STEP = 1 / 60;
function run({ x = 0, y = 0, z = 60, a = 0, spindle = 0, table = 0, door = 0 }) {
  const mill = Mill.build(new THREE.Scene(), null), s = { tool_held: 1, mains: 1, coolant: 9, spindle_rpm: spindle, table_rpm: table };
  for (const q of ["x", "y", "y2", "z", "a", "c", "s", "chain", "arm"]) { s["cpr_" + q] = CPR; s["enc_" + q] = 0; }
  Object.assign(s, { enc_x: x / 5 * CPR, enc_y: y / 5 * CPR, enc_y2: y / 5 * CPR, enc_z: z / 5 * CPR, enc_a: a / 360 * CPR });
  mill.pose(s); mill.openDoor(door, false);
  const f = new Physics.Flying(mill), cut = { rate: 20, out: { onTable: table > 0, chip: 60, z: 0 }, material: "alu", wetten() {} };
  const rnd = f.rnd, add = f.add, n = { drops: 0, chips: 0, trough: 0, belt: 0, floor: 0 };
  f.rnd = () => 0.031 + 0.969 * rnd();                       // no drop dries up on its way
  f.add = function (k, ...q) { ++n[k === this.drops ? "drops" : "chips"]; return add.call(this, k, ...q); };
  for (let t = 0; t < 9; t += STEP) {
    if (t > 3) cut.rate = 0;
    if (t > 6) s.coolant = 8;
    for (let i = 0; i < f.drops.n; ++i) if (f.drops.state[i] > 1) f.drops.age[i] = 0.5;
    const was = f.chips.state.slice();
    f.step(STEP, s, cut);
    for (const k of [f.drops, f.chips]) for (let i = 0; i < k.n; ++i) {
      const at = k.state[i], [X, Y, Z] = k.p.subarray(3 * i, 3 * i + 3);
      if (k === f.chips && at >= 9) { if (was[i] > 0 && was[i] < 9) ++n.belt; continue; }
      if (!at || at >= 9) continue;
      if (k === f.drops && Y < -190 && Y > -315 && Math.abs(X) < 118 && Z < mill.conveyor.top + 4) { k.state[i] = 0; ++n.trough; }
      else if (Z < mill.floor + 90) { k.state[i] = 0; ++n.floor; }
    }
  }
  return { ...n, water: n.trough / n.drops, swarf: n.belt / n.chips };
}

const CASES = {
  milling: { x: 60, y: -60, spindle: 8000 },
  tilted: { a: -90, spindle: 3000 },
  turning: { x: 40, table: 600 },
  edge: { x: 120, table: 300 },
};
for (const name of process.argv[2] ? [process.argv[2]] : Object.keys(CASES)) {
  const r = run(CASES[name]), said = `${r.drops} drops, ${(100 * r.water).toFixed(1)} % in the trough; ${r.chips} chips, ${(100 * r.swarf).toFixed(1)} % on the belt; ${r.floor} on the floor`;
  check(`${name}, door shut: nothing gets out`, r.floor === 0 && r.drops > 5000 && r.chips > 50, said);
  check(`${name}: it runs to the conveyor`, r.water > 0.97 && r.swarf > 0.95, said);
}
if (!process.argv[2] || process.argv[2] === "turning") {
  const r = run({ ...CASES.turning, door: 1 });
  check("turning with the door open: that is what it is for", r.floor > 50, `${r.floor} on the floor`);
}
if (failed) { console.log(`${failed} FAILED`); process.exit(1); }
