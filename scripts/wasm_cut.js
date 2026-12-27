#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Runs a demo of the browser machine without a browser: miniOS drives it, the model
// of the page cuts the work, and any collision or wrong size is an error.
// Usage: node scripts/wasm_cut.js [demo_5axis | demo_millturn | demo_gear | demo_ring | demo_gear_both | bad]   (default all)
"use strict";
const fs = require("fs");
const path = require("path");
const at = (...p) => path.join(__dirname, "..", "machines", ...p);
global.THREE = require(at("vendor", "three.min.js"));
const Mill = require(at("sim_mill.js")), Tools = require(at("sim_tools.js")), MiniOS = require(at("minios.js"));

// Height of the finished work, in the frame of the work: [x, y, z, tolerance].
const WANT = {
  demo_5axis: { stock: "block", points: [[0, 0, 45], [30, 30, 50]] },
  demo_millturn: { stock: "round", points: [[0, 0, 49], [20, 0, 49], [29, 0, 48, 0.6], [46, 0, 33, 1.3], [-46, 0, 33, 1.3],
    [31.5, 18.2, 34], [38, 0, 24, 0.6], [19, 32.91, 24, 0.6], [-19, -32.91, 24, 0.6], [32.91, 19, 34, 0.1],
    [24.7, 14.25, 42], [0, 28.5, 42], [22.08, 12.75, 49]] },
  demo_gear: { stock: "gear", teeth: 40, crown: 0.008 },
  demo_ring: { stock: "ring", teeth: -61, crown: 0.005 },
  demo_gear_both: { stock: "both", gears: [{ teeth: 40, crown: 0.008 }, { teeth: -61, crown: 0.005 }] },
};

// Short programs that must go wrong, and what the page has to say about it.
const BAD = {
  "turning tool, table still": ["round", "T21 M6\nM19\nG43 H21\nG0 X40 Y0\nG0 Z-5\nM30\n", "while the table stood still"],
  "table the wrong way": ["round", "T21 M6\nM19\nG43 H21\nM4 S300 P2\nG0 X52 Y0\nG0 Z-5\nG95 G1 X45 F0.3\nM5\nM30\n", "wrong way"],
  "left hand, the other way": ["round", "T22 M6\nM19\nG43 H22\nM4 S300 P2\nG0 X52 Y0\nG0 Z-5\nG95 G1 X45 F0.3\nM5\nG0 X52\nM30\n", ""],
  "holder into the work": ["block", "T1 M6\nG43 H1\nS3000 M3\nG0 X-60 Y0\nG0 Z-48\nG1 X-20 F3000\nM5\nM30\n", "holder ran into"],
  "mill not turning": ["block", "T1 M6\nG43 H1\nG0 X-60 Y0\nG0 Z-5\nG1 X-30 F3000\nM30\n", "not turning"],
  "skiving a block": ["block", "T8 M6\nM86 I20 K2\nM87 Z-12 R0 S600 F0.4 P2\nM88\nM30\n", "needs a gear blank"],
  "a mill in a gear blank": ["gear", "T1 M6\nG43 H1\nS3000 M3\nG0 X-70 Y0\nG0 Z-6\nG1 X-38 F3000\nM5\nM30\n", "holder ran into"],
  "drill down the middle": ["block", "T13 M6\nG43 H13\nS3000 M3\nG0 X0 Y0\nG0 Z3\nG1 Z-20 F800\nG0 Z20\nM5\nM30\n", ""],
};
async function bad() {
  for (const [name, [stock, text, want]] of Object.entries(BAD)) {
    const os = await MiniOS.load(fs.readFileSync(at("..", "build", "wasm", "miniOS.wasm")), () => {});
    const mill = Mill.build(new THREE.Scene(), null);
    mill.stock(stock);
    os.reset(); os.step(500);
    os.loadProgram(`G90 G17 G54 G94\n${text}`); os.start();
    let s, said = "";
    for (let ms = 0; ms < 60000; ms += 4) { os.step(4); s = os.state(); said = mill.run(s) || said; if (s.program_state > 5) break; }
    const ok = s.program_state === 6 && (want ? said.includes(want) : said === "" && mill.block.removed > 0);
    console.log(`${ok ? "ok" : "FAILED"}: ${name}: ${said || "nothing wrong"}${s.program_state === 6 ? "" : ` (state ${s.program_state}: ${os.faultText()})`}`);
    if (!ok) process.exitCode = 1;
  }
}

/** Every layer cut to depth, a little more towards the ends (the crown), its spaces where the program says, along the helix. */
function gear(b, want, fail) {
  if (b.want.teeth !== want.teeth) fail(`the blank is for ${b.want.teeth} teeth`);
  const pitch = 2 * Math.PI / b.w.z;
  let deep = 0, off = 0;
  for (let l = 0; l < b.layers; ++l) {
    if (!b.known[l]) { fail(`layer ${l} was never cut`); return; }
    const h = b.layerZ(l) - b.top, crown = want.crown * (2 * h / b.width + 1) ** 2 / Math.sin(b.w.an);
    deep = Math.max(deep, Math.abs(b.left[l] + crown));
    let d = b.phase[l] - h * b.w.twist;
    d -= Math.round(d / pitch) * pitch;
    off = Math.max(off, Math.abs(d) * b.w.r);
  }
  if (deep > 0.03) fail(`the depth is wrong by ${deep.toFixed(3)} mm`);
  if (off > 0.03) fail(`the spaces are ${off.toFixed(3)} mm beside their place`);
  // The same from the vertices that are drawn: the root of each space.
  let least = Infinity, most = 0;
  for (let v = 0; v < b.layers * b.w.z * b.per; ++v) { const r = Math.hypot(b.pos.array[3 * v], b.pos.array[3 * v + 1]); least = Math.min(least, r); most = Math.max(most, r); }
  const lo = Math.min(b.w.root, b.w.tip), hi = Math.max(b.w.root, b.w.tip);
  if (Math.abs(least - lo) > 0.05 || Math.abs(most - hi) > 0.05) fail(`drawn from ${least.toFixed(2)} to ${most.toFixed(2)}, not ${lo.toFixed(2)} to ${hi.toFixed(2)}`);
  console.log(`  depth within ${(deep * 1000).toFixed(1)} um, spaces within ${(off * 1000).toFixed(1)} um`);
}

async function run(name) {
  const say = [], fail = (t) => { say.push(`  FAILED: ${t}`); process.exitCode = 1; };
  const os = await MiniOS.load(fs.readFileSync(at("..", "build", "wasm", "miniOS.wasm")), () => {});
  const mill = Mill.build(new THREE.Scene(), null);
  mill.stock(WANT[name].stock);
  for (let n = 1; n < mill.tools.length; ++n) {
    const t = os.tool(n, Tools.ZERO_LENGTH);
    mill.setTool(n, t.id, t.ext); mill.tune(n, t.length, t.side);
  }
  os.reset(); os.step(500);
  if (!os.loadProgram(fs.readFileSync(at(`${name}.ngc`), "utf8"))) throw new Error("not loaded");
  os.start();
  let s, ms = 0;
  const wrong = new Set();
  for (; ms < 900000; ms += 4) {
    os.step(4); s = os.state();
    const w = mill.run(s);
    if (w && !wrong.has(w)) { wrong.add(w); fail(`${w} T${s.tool_held}, line ${s.program_line}, ${(ms / 1000).toFixed(1)} s, X${s.pos_x / 1e4} Y${s.pos_y / 1e4} Z${s.pos_z / 1e4}`); }
    if (s.changer_crash) { fail(`tool changer, code ${s.changer_crash}`); break; }
    if (s.program_state === 6 || s.program_state === 7) break;
  }
  if (s.program_state !== 6) fail(`state ${s.program_state} in line ${s.program_line}: ${os.faultText()}`);
  for (const g of WANT[name].gears || (WANT[name].teeth ? [WANT[name]] : [])) gear(mill.block.part(g.teeth), g, fail);
  const h = mill.block.gear ? null : mill.block.pos.array;
  for (const [x, y, z, tol = 0.06] of WANT[name].points || []) {
    let best = 0, d = 1e9;
    for (let v = 0; v < mill.block.cells; ++v) { const q = Math.hypot(h[3 * v] - x, h[3 * v + 1] - y); if (q < d) { d = q; best = h[3 * v + 2]; } }
    if (Math.abs(best - z) > tol) fail(`height at ${x}, ${y} is ${best.toFixed(3)}, not ${z}`);
  }
  say.unshift(`${name}: ${(ms / 1000).toFixed(0)} s on the machine, ${(mill.block.removed / 1000).toFixed(1)} cm3 of chips`);
  console.log(say.join("\n"));
}
(async () => { for (const n of process.argv[2] ? [process.argv[2]] : [...Object.keys(WANT), "bad"]) await (n === "bad" ? bad() : run(n)); })();
