#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Runs a demo of the browser machine without a browser: miniOS drives it, the model
// of the page cuts the work, and any collision or wrong size is an error.
// Usage: node scripts/wasm_cut.js [demo_5axis | demo_millturn | demo_gear | demo_ring | demo_gear_both | demo_probe | demo_probe_cal | demo_tools | demo_ball | bad | after1 | after2 | after3]   (default all)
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
  // Heights in the frame of the block, which stands crooked: the pocket is in its middle.
  demo_probe: { stock: "block", at: { x: 1.3, y: -0.9, turn: -1.4 }, points: [[0, 0, 42], [14.75, 0, 42], [-14.75, 0, 42], [0, 15.25, 50], [35.75, 0, 50], [-35.75, 20, 50], [36.25, 0, 44], [0, -36.25, 44]] },
  demo_probe_cal: { stock: "gauge" },
  demo_tools: { stock: "block", points: [[0, 0, 45], [28, 0, 49, 0.12], [32, 0, 47.5, 0.12], [26, 26, 36, 0.3]] },
  demo_ball: { stock: "ball", truth: [0.018, -0.012, 60e-6, -45e-6, -0.015, 0.022, -70e-6, 55e-6, 90e-6, -60e-6, 40e-6, 0.005, -0.002, -0.004, 0.0015, 0.006, 0.002, -0.005, 0.002, 0.004, -0.0015, -0.003, 0.002, 40e-6, -30e-6, -35e-6, 25e-6, 45e-6, 50e-6, -40e-6, -4.2e-6, 0, 0.00024] },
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
    // The rectangular stock has no gear tooth load. Isolate the geometry
    // diagnostic here and exercise the loaded phase trip in wasm_gear_load_test.
    if (name === "skiving a block" && !os.x.sim_gear_model(1700, 0, 160, 80, 15))
      throw new Error("could not set unloaded skiving baseline");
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

// Every program must bring its own tool, coordinates and speed: run after others that
// leave a wrong tool, a tilted table and other modes behind, it removes what it always
// does. Chips in cm3. In the air it would remove nothing.
const CHIPS = { FACING: 5.76, POCKET: 3.07, DRILL: 1.11, demo_5axis: 14.74, demo_gear: 7.29, demo_ring: 2.44, demo_millturn: 79.74, demo_gear_both: 9.76 };
const MESS = "T12 M6\nG43 H12\nG0 A-45 C30\nG91 G18 G55 G95 G20\nG0 Z-1\nM3 S500\nM30\n";
const AFTER = {
  after1: ["MESS", "FACING", "MESS", "POCKET", "MESS", "DRILL", "MESS", "demo_5axis"],
  after2: ["demo_gear", "demo_5axis", "FACING", "MESS", "demo_gear", "demo_ring", "DRILL"],
  after3: ["MESS", "demo_millturn", "POCKET", "MESS", "demo_gear_both"],
};
function text(name) {
  if (name === "MESS") return MESS;
  if (name.startsWith("demo")) return fs.readFileSync(at(`${name}.ngc`), "utf8");
  const c = fs.readFileSync(at("..", "cnc", "programs.cpp"), "utf8"), from = c.indexOf(`add_seed("${name}.NGC"`);
  if (from < 0) throw new Error(`${name} is not in cnc/programs.cpp`);
  return [...c.slice(from, c.indexOf(");\n", from)).matchAll(/^ +"(.*)\\n"/gm)].map((m) => m[1]).join("\n") + "\n";
}
async function after(list) {
  const { os, mill } = await machine();
  for (const name of list) {
    mill.stock(WANT[name] ? WANT[name].stock : "block"); mill.forget();
    if (!os.loadProgram(text(name))) throw new Error(`${name} is not loaded`);
    os.start();
    let s, said = "";
    for (let ms = 0; ms < 1500000; ms += 4) { os.step(4); s = os.state(); said = mill.run(s) || said; if (s.program_state === 6 || s.program_state === 7) break; }
    const cm3 = mill.block.removed / 1000, ok = s.program_state === 6 && !said && !s.changer_crash && (name === "MESS" || Math.abs(cm3 / CHIPS[name] - 1) < 0.01);
    if (name !== "MESS" || !ok) console.log(`${ok ? "ok" : "FAILED"}: ${name} after the others: ${cm3.toFixed(2)} cm3 of chips with T${s.tool_held}${said && ` (${said})`}${s.program_state === 6 ? "" : `, line ${s.program_line}: ${os.faultText()}`}`);
    if (!ok) process.exitCode = 1;
  }
}

/** miniOS and the page's model of the machine, with the drives on. */
async function machine() {
  const os = await MiniOS.load(fs.readFileSync(at("..", "build", "wasm", "miniOS.wasm")), () => {});
  const mill = Mill.build(new THREE.Scene(), null);
  for (let n = 1; n < mill.tools.length; ++n) {
    const t = os.tool(n, Tools.ZERO_LENGTH);
    if (!t) continue;                                      // an empty pocket
    mill.setTool(n, t.id, t.ext); mill.tune(n, t.length, t.side);
  }
  os.reset(); os.step(500);
  return { os, mill };
}

async function run(name) {
  const say = [], fail = (t) => { say.push(`  FAILED: ${t}`); process.exitCode = 1; };
  const { os, mill } = await machine();
  mill.stock(WANT[name].stock, WANT[name].at); mill.forget();
  const truth = WANT[name].truth;
  if (truth) { mill.spoil(truth); os.truth(truth); }
  if (!os.loadProgram(fs.readFileSync(at(`${name}.ngc`), "utf8"))) throw new Error("not loaded");
  os.start();
  let s, ms = 0;
  // Use the panel's aluminium chip model at the same 4 ms cadence.
  // Thermal diffusion has no feedback to the torque calculation.
  const physics = require(at("sim_physics.js"));
  const turning = name === "demo_millturn" && new physics.Cutting({
    cell: 2, high: 2, asleep: true, stats: {mean: 0, top: 0}, reset(){}, add(){}, source(){}
  });
  let peak = 0, squares = 0, samples = 0;
  const wrong = new Set();
  for (; ms < 1500000; ms += 4) {
    os.step(4); s = os.state();
    const w = mill.run(s);
    mill.feel(os, s);
    if (turning && s.table_turning) {
      const c = turning.step(.004, s, mill.block, mill.held, mill.tip);
      os.cutLoad(0, c.onTable ? c.torque : 0, c.f);
      const nm = Math.abs(s.trq_c) * physics.C_DRIVE.peak / 1000;
      peak = Math.max(peak, nm);
      squares += nm*nm;
      ++samples;
    }
    if (w && !wrong.has(w)) { wrong.add(w); fail(`${w} T${s.tool_held}, line ${s.program_line}, ${(ms / 1000).toFixed(1)} s, X${s.pos_x / 1e4} Y${s.pos_y / 1e4} Z${s.pos_z / 1e4}`); }
    if (s.changer_crash) { fail(`tool changer, code ${s.changer_crash}`); break; }
    if (s.program_state === 6 || s.program_state === 7) break;
  }
  if (s.program_state !== 6) fail(`state ${s.program_state} in line ${s.program_line}: ${os.faultText()}`);
  if (turning) {
    const rms = Math.sqrt(squares / samples);
    say.push("C turning motor, Nm peak / RMS: " + peak.toFixed(3) + " / " + rms.toFixed(3));
    if (!(peak > 0 && peak < physics.C_DRIVE.peak && rms < physics.C_DRIVE.plan)) fail("C motor duty");
  }
  for (const g of WANT[name].gears || (WANT[name].teeth ? [WANT[name]] : [])) gear(mill.block.part(g.teeth), g, fail);
  const h = mill.block.gear || !mill.block.pos ? null : mill.block.pos.array;
  for (const [x, y, z, tol = 0.06] of WANT[name].points || []) {
    let best = 0, d = 1e9;
    for (let v = 0; v < mill.block.cells; ++v) { const q = Math.hypot(h[3 * v] - x, h[3 * v + 1] - y); if (q < d) { d = q; best = h[3 * v + 2]; } }
    if (Math.abs(best - z) > tol) fail(`height at ${x}, ${y} is ${best.toFixed(3)}, not ${z}`);
  }
  if (truth) {
    // With bent rails a line and a bend are not told apart to the last micrometre, but the
    // ball has to be where the result says, at the places that only check it too.
    const line = (i) => i < 8 && !(i & 2), off = truth.slice(0, 11).map((v, i) => os.x.sim_axis_error(i, 0) / 1e3 - v * (line(i) ? 1e3 : 1e6)), um = (i) => os.x.sim_axis_result(i) / 100;
    if (off.some((d, i) => Math.abs(d) > (line(i) ? 6 : 30))) fail(`the errors of the axes are found wrong by ${off.map((d) => d.toFixed(1)).join(" ")}`);
    if (os.x.sim_axis_result(7) !== 1 || um(1) > 2 || um(2) > 2.5) fail(`the result leaves ${um(1)} um, ${um(2)} um where it was only checked`);
    else say.push(`  the ball was off by up to ${um(0)} um; the result explains it within ${um(1)} um, and ${um(2)} um where it was only checked`);
  }
  say.unshift(`${name}: ${(ms / 1000).toFixed(0)} s on the machine, ${(mill.block.removed / 1000).toFixed(1)} cm3 of chips`);
  console.log(say.join("\n"));
}
(async () => { for (const n of process.argv[2] ? [process.argv[2]] : [...Object.keys(WANT), "bad", ...Object.keys(AFTER)]) await (n === "bad" ? bad() : AFTER[n] ? after(AFTER[n]) : run(n)); })();
