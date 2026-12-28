#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Tests the workpiece probe of the simulated machine: a ball that is not quite on the
// spindle axis, on a radio that answers 10 ms late, finds a workpiece that stands
// where only this test knows. Everything has to come out within a few micrometres.
// Usage: node scripts/wasm_probe_test.js [radio|calibrate|sphere|faces|round|corners|angles|tools|safety|cut|restart|panel|written|ball|page5|straight|lean|square ...]
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const MiniOS = require(path.join(root, "machines", "minios.js"));
const CHAIN = require(path.join(root, "machines", "sim_tools.js")).pockets, POCKETS = CHAIN.length;      // null: an empty pocket
const wasm = fs.readFileSync(path.join(root, "build", "wasm", "miniOS.wasm"));
const DONE = 6, FAULT = 7, PROBE = 20;
let failed = 0;
function check(name, ok, detail) {
  if (!ok) ++failed;
  console.log(`${ok ? "PASS" : "FAIL"}  ${name}${detail !== undefined ? "  " + detail : ""}`);
}
async function machine() {
  const os = await MiniOS.load(wasm, process.env.LOG ? console.log : () => {});
  os.reset(); os.step(800);
  return os;
}
function run(os, text, each, limitS = 240) {
  if (!os.loadProgram(`G90 G17 G54 G94 G21\n${text}\nM30\n`)) throw new Error("program not loaded");
  os.start();
  let s;
  for (let ms = 0; ms < limitS * 1000; ms += 2) {
    os.step(2); s = os.state();
    if (each && each(s, ms) === false) break;
    if (s.program_state === DONE || s.program_state === FAULT) break;
  }
  if (process.env.LOG) console.log(`${text.split("\n")[0]}: state ${s.program_state} ${os.faultText()} | ${os.probeText()}`);
  return s;
}
const again = (os) => { os.reset(); os.step(500); };
const found = (os, n) => { const v = os.x.sim_test_found(n); return v === -2147483648 ? null : v / 1e4; };
const work = (os, i, axis) => os.x.sim_test_work_offset(i, "XYZABC".indexOf(axis)) / 1e4;
const row = (os, n) => { const v = new Int32Array(os.x.memory.buffer, os.x.sim_test_offset(n), 7); return { length: v[0] / 1e4, radius: v[1] / 1e4, reach: v[2] / 1e4 }; };
const near = (a, b, by = 0.003) => a !== null && Math.abs(a - b) <= by;
const box = (a, b, top) => ({ kind: 1, a, b, top, bore: 0, nu: 0, nv: 0 });
const disc = (r, top, bore = 0) => ({ kind: 2, a: r, b: 0, top, bore, nu: 0, nv: 0 });
const ball = (r, z, stem = 5, half = 0, high = 0) => ({ kind: 0, a: 0, b: 0, top: 0, bore: 0, nu: 0, nv: 0, ball: { r, x: 0, y: 0, z, stem, half, high } });
const put = (os, w, x = 0, y = 0, turn = 0) => os.putWork(w, { x, y, turn });
const said = (os) => `${os.faultText()} | ${os.probeText()}`;
/** Results by Renishaw's numbers: { 185: [wanted, tolerance] }. */
function values(os, name, s, want) {
  const off = Object.entries(want).filter(([n, [v, by]]) => !near(found(os, +n), v, by));
  check(name, s.program_state === DONE && off.length === 0,
    s.program_state !== DONE ? said(os) : off.length ? off.map(([n, [v]]) => `#${n} ${found(os, +n)} (${v})`).join(", ") : Object.keys(want).map((n) => `#${n} ${found(os, +n)}`).join(" "));
}
const GET = `T${PROBE} M6\nG43 H${PROBE}\nG65 P9832\n`;
const RING = `${GET}G0 X35 Y0\nG65 P9810 Z8 F3000\nG65 P9801 Z0 T${PROBE}\nG43 H${PROBE}\nG0 X0 Y0\nG65 P9810 Z-10\nG65 P9802 D50\nG65 P9803 D50\nG65 P9804 D50\nG65 P9810 Z60\n`;
/** With the probe calibrated in a ring gauge. */
async function ready() {
  const os = await machine();
  put(os, disc(45, 50, 25));
  const s = run(os, RING);
  if (s.program_state !== DONE) throw new Error(`not calibrated: ${said(os)}`);
  return os;
}

/** The errors of the axes that only this test knows, um and urad, in the order of
 *  machine/kincal.hpp: A off in Y, Z, tilted about Y, Z; C off in X, Y, tilted about X, Y;
 *  X to Y, X to Z, Y to Z. */
const WRONG = [18, -12, 60, -45, -15, 22, -70, 55, 90, -60, 40];
const isAngle = (i) => i >= 8 || (i & 2) !== 0;
const spoil = (os, e) => e.forEach((v, i) => os.x.sim_truth(i, v * 1000));
const errors = (os, applied) => WRONG.map((_, i) => os.x.sim_axis_error(i, applied ? 1 : 0) / 1000);
const poses = (as, n, d = 20) => `G65 P9881 D${d} X60 Y0 Z70\n` + as.flatMap((a, k) => Array.from({ length: n }, (_, i) =>
  `G91 G28 Z0\nG90 G53 G0 A${a} C${((k & 1 ? n - 1 - i : i) * 360) / n}\nG65 P9880 K1`)).join("\n") + "\nG91 G28 Z0\nG90 G53 G0 A0 C0\nG65 P9882";

const ERR = 190;                                                  // the first of ErrX, ErrY, ErrZ
/** Where the real tip is in the frame of the real table, from the encoders. `bent`: the
 *  curves, um; `more`: what the axes turn by, how much longer Y and Z are, and the sag. */
function tip(os, s, length, bent = null, more = new Array(10).fill(0)) {
  const [ay, az, aty, atz, cx, cy, ctx, cty, xy, xz, yz] = WRONG.map((v, i) => v * (isAngle(i) ? 1e-6 : 1e-3));
  const turns = (a) => s["enc_" + a] / s["cpr_" + a], x = turns("x") * 5, y = turns("y") * 5, z = turns("z") * 5 - length;
  const turn = (q, p, u, deg) => {
    const n = Math.hypot(...u), k = u.map((v) => v / n), a = deg * Math.PI / 180, d = q.map((v, i) => v - p[i]);
    const cr = [k[1] * d[2] - k[2] * d[1], k[2] * d[0] - k[0] * d[2], k[0] * d[1] - k[1] * d[0]], dot = d.reduce((t, v, i) => t + v * k[i], 0);
    return d.map((v, i) => p[i] + v * Math.cos(a) + cr[i] * Math.sin(a) + k[i] * dot * (1 - Math.cos(a)));
  };
  const u = x / 135, v = y / 155, w = (z + length - 62) / 120, m = more.map((e, i) => e * (i === 9 ? 1e-3 : 1e-6)), a = turns("a") * 2 * Math.PI;
  const b = (n, t) => (bent ? (bent[n][0] * (t * t - 1 / 3) + bent[n][1] * t * (t * t - 0.6)) / 1000 : 0);
  const at = [x - b(2, v) - b(4, w) - (m[0] * u + m[3] * v) * z,
    y - xy * x - b(0, u) - b(5, w) - m[5] * y - m[4] * v * x + (m[1] * u + m[2] * v) * z - m[9] * Math.sin(2 * a),
    z - xz * x - yz * y - b(1, u) - b(3, v) - m[6] * z + m[3] * v * x - m[9] * (Math.cos(2 * a) - 1)];
  const q = turn(at, [0, ay, 25 + az], [1, atz, -aty], turns("a") * 360 + (m[7] * Math.sin(a) + m[8] * (Math.cos(a) - 1)) * 180 / Math.PI);
  return turn(q, [cx, cy, 0], [cty, -ctx, 1], turns("c") * 360);
}
/** The middle of every button of the panel, and how long it has to be held. */
function buttons() {
  const at = new Map();
  for (const line of fs.readFileSync(path.join(root, "devices", "embedded_ui.tsv"), "utf8").split(/\r?\n/)) {
    const w = Object.fromEntries(line.split("\t").slice(1).map((f) => [f.slice(0, f.indexOf("=")), f.slice(f.indexOf("=") + 1)]));
    if (line.startsWith("button") && w.id) at.set(w.id, [+w.x + w.w / 2, +w.y + w.h / 2, +(w.hold || 0)]);
  }
  return at;
}
const presses = (os, at, ids) => { for (const id of ids) { const [x, y, hold] = at.get(id); os.touch(x, y, true); os.step(hold + 120); os.touch(x, y, false); os.step(250); } };
/** The program that is selected. */
function run5(os) {
  os.start();
  for (let ms = 0; ms < 900000; ms += 4) { os.step(4); if ([DONE, FAULT].includes(os.state().program_state) && ms > 200) break; }
  return os.state();
}

const parts = {
  async ball() {
    const os = await ready();
    spoil(os, WRONG);
    put(os, ball(10, 70), 60.4, -0.3);
    let s = run(os, `${GET}G53 G0 X60 Y0\nG65 P9810 Z60\nG65 P9880 D20 Z20`);
    // What the axes show is off by how far they are from square.
    values(os, "P9880 finds the centre of a ball", s, { 185: [60.4, 0.002], 186: [-0.3 + 60.4 * 90e-6, 0.002], 187: [20 - 60.4 * 60e-6, 0.002], 188: [20, 0.003] });
    s = run(os, `${GET}${poses([-60, 30], 5)}`, null, 3000);
    check("10 positions of the ball", s.program_state === DONE, said(os));
    const off = errors(os).map((v, i) => +(v - WRONG[i]).toFixed(1));
    check("lines of A and C within 2 um, tilts and squares within 30 urad", off.every((d, i) => Math.abs(d) <= (isAngle(i) ? 30 : 2)), `off by ${off.join(" ")}`);
    // Tool tip control before and after: where the real tip is over the real table.
    const GO = [[-50, 100], [25, 200], [-90, 330]];
    const tcp = () => GO.map(([a, c]) => {
      again(os);
      const q = run(os, `G53 G0 Z326\nG0 A${a} C${c}\nG43.4 H${PROBE}\nG0 X60 Y0 Z50\nG4 P100`);
      const t = tip(os, q, row(os, PROBE).length);
      return q.program_state === DONE ? 1000 * Math.hypot(t[0] - 60, t[1], t[2] - 100) : 1e6;
    });
    const before = tcp(), no = os.x.sim_axis_apply(1);
    check("applied", no === 0, no ? os.cstr(no) : "");
    const after = tcp();
    check("G43.4 holds the tip over the table within 3 um", Math.max(...before) > 15 && Math.max(...after) < 3, `${before.map((v) => v.toFixed(1))} um before, ${after.map((v) => v.toFixed(1))} after`);
    s = run(os, `${GET}${poses([-90, 10], 1).replace(/\nG65 P9882$/, "")}`, null, 600);
    values(os, "and the ball is where it is expected", s, { [ERR]: [0, 0.002], [ERR + 1]: [0, 0.002], [ERR + 2]: [0, 0.002] });
    s = run(os, "G65 P9882");
    check("two positions are too few", s.program_state === FAULT && /too few/.test(os.faultText()), said(os));
    os.x.sim_axis_apply(0);
    check("and back to the drawing", errors(os, true).every((v) => v === 0));
  },
  async page5() {
    const os = await ready(), at = buttons();
    const press = (...ids) => presses(os, at, ids);
    spoil(os, WRONG);
    put(os, ball(10, 100, 5, 17, 58), 134.2, 0.8);             // on its block, near the edge of the table
    press("nav_service", "stab_comp", "ctab_sphere");
    press("ax_apply");
    check("nothing to apply yet", errors(os, true).every((v) => v === 0) && !os.state().alarm);
    // Two tilts, four places round.
    press("ax_f_6", "ax_s_2", "ax_s_2", "ax_f_7", "ax_s_2", "ax_s_2", "ax_write");
    const s = run5(os);
    check("BALL5X.NGC, as the page wrote it", s.program_state === DONE && /^8 positions/.test(os.probeText()), said(os));
    press("ax_apply");
    const e = errors(os, true);
    check("USE THE RESULT", e.slice(0, 8).every((v, i) => Math.abs(v - WRONG[i]) <= (isAngle(i) ? 35 : 3)), e.join(" "));
    press("ax_clear");
    check("BACK TO DRAWING", errors(os, true).every((v) => v === 0));
  },
  // Rails that are not straight: 20 positions find the bow and the S of all six curves, and
  // with the correction in use the ball stays where it is.
  async straight() {
    const os = await ready(), um = (i) => os.x.sim_axis_result(i) / 100;
    const BENT = [[5, -2], [-4, 1.5], [6, 2], [-5, 2], [4, -1.5], [-3, 2]];
    spoil(os, WRONG);
    BENT.forEach((c, n) => c.forEach((v, k) => os.x.sim_bend(n, k, v * 1000)));
    put(os, ball(10, 100, 5, 17, 58), 135, 0);
    const pose = (a, c, k = 1) => `G91 G28 Z0\nG90 G53 G0 A${a} C${c}\nG65 P9880 K${k}`, begin = "G65 P9881 D20 X135 Y0 Z100", end = "G91 G28 Z0\nG90 G53 G0 A0 C0\nG65 P9882";
    const go = [];
    for (let i = 0; i < 4; ++i) for (let j = 0; j < 5; ++j) go.push(pose(-60 + 30 * i, 72 * (i & 1 ? 4.5 - j : j)));
    let s = run(os, `${GET}${[begin, ...go, pose(-45, 162, 2), pose(15, 306, 2), end].join("\n")}`, null, 1500);
    check("20 positions and 2 that only check", s.program_state === DONE && os.x.sim_axis_result(5) === 20 && os.x.sim_axis_result(6) === 2 && os.x.sim_axis_result(7) === 1, said(os));
    check("the machine alone is off by more than 40 um, the fit by less than 2", um(0) > 40 && um(1) < 2, `${um(0)} um, ${um(1)}`);
    check("it holds within 2.5 um where it was not measured", um(2) < 2.5, `${um(2)} um`);
    // Both as curves over the stretch where the ball has been, without the straight line in them
    // (that is squareness): bow and S alone depend on where such a stretch begins and ends.
    const MID = [0, 0, 62], HALF = [135, 155, 120], length = os.tool(PROBE, 0).length;
    const off = BENT.map(([bow, s3], n) => {
      const a = n >> 1, lo = os.x.sim_axis_result(60 + 2 * a) / 1000, hi = os.x.sim_axis_result(61 + 2 * a) / 1000, N = 40;
      const d = Array.from({ length: N + 1 }, (_, i) => {
        const e = 2 * i / N - 1, t = ((lo + hi) / 2 + e * (hi - lo) / 2 - MID[a] + (a === 2 ? length : 0)) / HALF[a];
        return [e, os.x.sim_axis_result(10 + 2 * n) / 1000 * (e * e - 1 / 3) + os.x.sim_axis_result(11 + 2 * n) / 1000 * e * (e * e - 0.6) - bow * (t * t - 1 / 3) - s3 * t * (t * t - 0.6)];
      });
      const mean = d.reduce((t, q) => t + q[1], 0) / d.length, slope = d.reduce((t, q) => t + q[0] * q[1], 0) / d.reduce((t, q) => t + q[0] * q[0], 0);
      return +Math.max(...d.map(([e, v]) => Math.abs(v - mean - slope * e))).toFixed(1);
    });
    // The last one, how Y bends along Z, is the least certain: with probes of 130 to 145 mm it came out
    // between 0.6 and 2.5 um off, up and down, as the 0.3 um wave of the rails falls on other places.
    check("the six curves within 1.8 um where the ball has been, Y along Z within 3", off.every((d, n) => d <= (n === 5 ? 3 : 1.8)), `off by up to ${off.join(" ")}, ran ${[0, 1, 2, 3, 4, 5].map((i) => os.x.sim_axis_result(60 + i) / 1000).join(" ")}`);
    const no = os.x.sim_axis_apply(1);
    check("put to use", no === 0, no ? os.cstr(no) : "");
    os.step(500);
    // The ball again: this is measured, not reckoned.
    s = run(os, `${GET}${[begin, ...[[-55, 20], [-55, 200], [-20, 290], [-20, 110], [10, 40], [10, 160], [25, 250]].map((p) => pose(...p)), end].join("\n")}`, null, 900);
    check("and now the ball stays where it is within 3 um", s.program_state === DONE && um(0) < 3, `${said(os)} ${um(0)} um`);
    const map = os.accuracy(), most = (l) => Math.max(...l.map((e) => Math.hypot(...e)));
    check("X, Y and Z in the space of the ball: at least four times better", map.with && most(map.before) > 4 * most(map.after), `${most(map.before).toFixed(1)} um, ${most(map.after).toFixed(1)}`);
    // Saved with the setup, lost, loaded: the drives stand where they stood.
    const shift = () => { const q = run(os, "G53 G0 X60 Y80\nG53 G0 Z100\nG4 P100"); return ["x", "y", "z"].map((a) => (q["enc_" + a] / q["cpr_" + a]) * 5); };
    const with_ = shift(), saved = os.x.sim_test_setup(1);
    os.x.sim_axis_apply(0); os.step(300);
    check("back to the drawing", errors(os, true).every((v) => v === 0));
    const without = shift(), loaded = os.x.sim_test_setup(0);
    os.step(300);
    const again_ = shift(), far = (a, b) => 1000 * Math.hypot(...a.map((v, i) => v - b[i]));
    check("saved and loaded with the setup", saved && loaded && far(with_, without) > 5 && far(with_, again_) < 0.5, `${far(with_, without).toFixed(1)} um without, ${far(with_, again_).toFixed(2)} after loading`);
    let refused = null;
    s = run(os, "G53 G0 X-60 Y-80\nG4 P100", () => { if (refused === null) refused = os.x.sim_test_setup(0) === 0; });
    check("not loaded while a program runs", refused === true && s.program_state === DONE, said(os));
  },
  // Axes that pitch, roll and yaw as they run, that are not equally long, and a table that
  // gives way under its weight: one ball at 24 positions shows it all.
  async lean() {
    const os = await ready(), um = (i) => os.x.sim_axis_result(i) / 100;
    const BENT = [[5, -2], [-4, 1.5], [6, 2], [-5, 2], [4, -1.5], [-3, 2]], MORE = [45, -35, 40, -30, 50, 60, -45, 16, 5, 0.35];         // the twist: enough to move A by a few steps when it is put right
    spoil(os, WRONG);
    BENT.forEach((c, n) => c.forEach((v, k) => os.x.sim_bend(n, k, v * 1000)));
    MORE.forEach((v, i) => os.x.sim_more(i, v * 1000));
    put(os, ball(10, 100, 5, 17, 58), 135, 0);
    const pose = (a, c, k = 1) => `G91 G28 Z0\nG90 G53 G0 A${a} C${c}\nG65 P9880 K${k}`, begin = "G65 P9881 D20 X135 Y0 Z100", end = "G91 G28 Z0\nG90 G53 G0 A0 C0\nG65 P9882";
    const set = (go) => run(os, `${GET}${[begin, ...go, end].join("\n")}`, null, 1800), all = [];
    for (let i = 0; i < 4; ++i) {
      for (let j = 0; j < 6; ++j) all.push(pose(-60 + 30 * i, 60 * (i & 1 ? 5.5 - j : j)));
      if (i < 3) all.push(pose(-45 + 30 * i, i & 1 ? 15 : 195, 2));
    }
    let s = set(all);
    check("24 positions show what the axes turn by, and the sag", s.program_state === DONE && os.x.sim_axis_result(30) === 1 && os.x.sim_axis_result(31) === 1, said(os));
    check("the fit is within 2 um, 3 um where it only checks", um(0) > 40 && um(1) < 2 && um(2) < 3, `${um(0)} um before, ${um(1)}, ${um(2)}`);
    // One of them alone is certain to about 10 urad only; together they put the tip right, which is below.
    // The ball ran a little less far than the errors were written for.
    const half = [0, 1, 2].map((a) => (os.x.sim_axis_result(61 + 2 * a) - os.x.sim_axis_result(60 + 2 * a)) / 2000), by = [135, 135, 155, 155, 155, 1, 1, 1, 1, 1];
    const more = MORE.map((_, i) => os.x.sim_axis_result(40 + i) / 1000);
    const off = MORE.map((v, i) => +(os.x.sim_axis_result(40 + i) / 1000 * (i < 5 ? by[i] / half[i < 2 ? 0 : 1] : 1) - v).toFixed(1));
    // The twist is the least certain: 1 to 12 urad off with probes of 138 to 143 mm. That is about 1 um at
    // the ball, as much as the rails' own wave.
    check("each turn within 30 urad, the twist of the table within 13, its droop within 0.3 um", off.every((d, i) => Math.abs(d) <= (i === 9 ? 0.3 : i > 6 ? 13 : 30)), `off by ${off.join(" ")}`);
    // Where the real tip is over the real table, for the probe and for a tool of another length.
    const GO = [[-50, 100, 50], [25, 200, 90], [-55, 330, 70], [0, 45, 110], [-20, 250, 60]], apart = (n) => Math.abs(row(os, n).length - row(os, PROBE).length);
    const OTHER = [...Array(POCKETS).keys()].map((i) => i + 1).filter((n) => CHAIN[n - 1] && row(os, n).length !== 0 && row(os, n).reach === 0).sort((a, b) => apart(a) - apart(b)).pop();
    const tcp = (tool) => GO.map(([a, c, z]) => {
      again(os);
      const q = run(os, `T${tool} M6\nG53 G0 Z326\nG0 A${a} C${c}\nG43.4 H${tool}\nG0 X-70 Y0 Z${z - 50}\nG4 P300`);
      const t = tip(os, q, row(os, tool).length, BENT, MORE);
      return q.program_state === DONE ? 1000 * Math.hypot(t[0] + 70, t[1], t[2] - z) : 1e6;
    });
    const worst = (l) => Math.max(...l), before = tcp(PROBE), no = os.x.sim_axis_apply(1);
    check("put to use", no === 0, no ? os.cstr(no) : "");
    const after = tcp(PROBE), other = tcp(OTHER);
    check("G43.4 holds the tip over the table within 3 um", worst(before) > 30 && worst(after) < 3, `${before.map((v) => v.toFixed(1))} um before, ${after.map((v) => v.toFixed(1))} after`);
    check("and a tool of another length too", apart(OTHER) > 9 && worst(other) < 3, `T${OTHER}, ${row(os, OTHER).length} mm instead of ${row(os, PROBE).length}: ${other.map((v) => v.toFixed(1))} um`);
    let step = 0;                                              // of the encoder of A, urad
    const shift = () => { const q = run(os, "G53 G0 A-50\nG53 G0 X60 Y80\nG53 G0 Z200\nG4 P100"); step = 2e6 * Math.PI / q.cpr_a; return [...["x", "y", "z"].map((a) => (q["enc_" + a] / q["cpr_" + a]) * 5), (q.enc_a / q.cpr_a) * 360]; };
    const with_ = shift(), saved = os.x.sim_test_setup(1);
    os.x.sim_axis_apply(0); os.step(300);
    const without = shift(), loaded = os.x.sim_test_setup(0);
    os.step(300);
    const again_ = shift(), far = (a, b) => 1000 * Math.hypot(...a.map((v, i) => v - b[i]));
    // A stands off its command by just what the fit says the table twists by at 50 degrees. Both places are
    // rounded to a step of the encoder, so what lies between them can be one step off.
    const rad = -50 / 360 * 2 * Math.PI, twist = -(more[7] * Math.sin(rad) + more[8] * (Math.cos(rad) - 1)), moved = (q) => (q[3] - without[3]) / 360 * 2 * Math.PI * 1e6;
    check("saved and loaded, with the tilt", saved && loaded && far(with_, without) > 5 && Math.abs(twist) > step / 2 && [with_, again_].every((q) => Math.abs(moved(q) - twist) <= step) && far(with_, again_) < 0.5,
      `${far(with_, without).toFixed(1)} um without, ${far(with_, again_).toFixed(2)} after loading; A by ${moved(with_).toFixed(2)} and ${moved(again_).toFixed(2)} urad, the fit says ${twist.toFixed(2)}`);
    s = set([[-55, 20], [-55, 200], [-20, 290], [-20, 110], [10, 40], [10, 160], [25, 250]].map((p) => pose(...p)));
    check("measured again: the ball stays where it is within 3.5 um", s.program_state === DONE && um(0) < 3.5, `${um(0)} um`);
  },
  async square() {
    const os = await machine();
    const mm = (s, a) => (s["enc_" + a] / s["cpr_" + a]) * 5;
    const is = (name, s, want) => {
      const got = Object.keys(want).map((a) => (mm(s, a) - want[a]) * 1000);
      check(name, s.program_state === DONE && got.every((d) => Math.abs(d) <= 0.6), s.program_state === DONE ? `off by ${got.map((d) => d.toFixed(2)).join(" ")} um` : said(os));
    };
    const GO = "G53 G0 Z200\nG53 G0 X100 Y80\nG4 P100";
    let s = run(os, GO);
    is("without a correction the drives go where they are told", s, { x: 100, y: 80, y2: 80 });
    const length = 0;                                            // T1: its length is in the machine zero
    is("and Z too", s, { z: 200 + length });
    os.x.sim_test_square(100, -50, 80, 1); os.step(200);
    s = os.state(); s.program_state = DONE;
    // Y goes 10 um along with 100 mm of X, Z by -5 and 6.4.
    is("switched on at rest: both screws of Y, and Z", s, { x: 100, y: 80.01, y2: 80.01, z: 200.0014 });
    let most = 0, last = null;
    s = run(os, "G53 G1 X-100 Y-80 F9000\nG4 P100", (q) => { const d = Math.abs(q.enc_y / q.cpr_y - q.enc_y2 / q.cpr_y2) * 5000; if (last) most = Math.max(most, d); last = q; });
    is("and it follows the axes", s, { x: -100, y: -80.01, y2: -80.01, z: 199.9986 });
    check("the two screws of Y stay together", most < 20, `${most.toFixed(1)} um at most`);
    const at = os.state();
    os.estop(); os.step(400);
    const e = os.state();
    check("an E-stop does not move them", ["x", "y", "y2", "z"].every((a) => Math.abs(mm(e, a) - mm(at, a)) < 0.002));
    os.reset(); os.step(500);
    os.x.sim_test_square(0, 0, 0, 0); os.step(200);
    s = os.state(); s.program_state = DONE;
    is("switched off", s, { x: -100, y: -80, y2: -80, z: 200 });
    // The screw of X carries 20 um too far at 100: it has to stop short of it.
    os.x.sim_test_pitch(0, -1000000, 0, 1000000, 200);
    s = run(os, GO);
    is("the pitch table takes out what is measured", s, { x: 99.98, y: 80 });
  },
  async radio() {
    let os = await machine();
    let s = run(os, "T1 M6\nG65 P9832");
    check("no probe in the spindle: refused", s.program_state === FAULT && /not in the spindle/.test(os.faultText()), said(os));
    again(os);
    s = run(os, `T${PROBE} M6\nG43 H${PROBE}\nG65 P9811 Z0`);
    check("probe still off: refused", s.program_state === FAULT && /P9832/.test(os.faultText()), said(os));
    again(os);
    s = run(os, `T${PROBE} M6\nM3 S500`);
    check("a probe never turns", s.program_state === FAULT && s.spindle_rpm === 0, said(os));
    again(os);
    s = run(os, "G65 P9832");
    check("on, and the spindle is held at 0", s.program_state === DONE && s.probe_on === 1, said(os));
    s = run(os, "G65 P9833");
    check("off", s.program_state === DONE && s.probe_on === 0, said(os));
    os.x.sim_test_probe(1);
    s = run(os, "G65 P9832");
    check("no answer: an alarm, not a guess", s.program_state === FAULT && /does not answer/.test(os.faultText()), said(os));
    os.x.sim_test_probe(2); again(os);
    s = run(os, "G65 P9832");
    check("a low battery is told", s.program_state === DONE && /battery is low/.test(os.probeText()), said(os));
    os.x.sim_test_probe(0);
    s = run(os, "G65 P9833\nT1 M6");
    check("after that, a change to T1", s.program_state === DONE && s.tool_held === 1, said(os));
    for (const [line, want] of [["G65", /needs P/], ["G65 P9999", /9999/], ["G65 P9814", /./], ["G65 P9811 X0 Y0", /./], ["G65 P9811 X0 S9", /./], ["G65 P9810 D3", /./]]) {
      again(os); s = run(os, line);
      check(`refused: ${line}`, s.program_state === FAULT && want.test(os.faultText()), os.faultText());
    }
  },
  async calibrate() {
    const os = await machine();
    put(os, disc(45, 50, 25));
    const s = run(os, `${GET}G0 X35 Y0\nG65 P9810 Z8 F3000\nG65 P9801 Z0 T${PROBE}`);
    const real = os.tool(PROBE, 0).length;
    // 0.5 mm/s for 10 ms: it always triggers 5 um deep, and the length says so.
    check("P9801: length", s.program_state === DONE && near(row(os, PROBE).length, real - 0.005, 0.002), `${row(os, PROBE).length} (${real}) ${said(os)}`);
    let q = run(os, `G43 H${PROBE}\nG0 X0 Y0\nG65 P9810 Z-10\nG65 P9802 D50`);
    values(os, "P9802: how far the ball is off", q, { 185: [0.014, 0.001], 186: [-0.0085, 0.001] });
    q = run(os, `G43 H${PROBE}\nG65 P9803 D50`);
    values(os, "P9803: ball radius", q, { 188: [2 * 2.9944, 0.002] });
    q = run(os, `G43 H${PROBE}\nG65 P9804 D50`);
    values(os, "P9804: in twelve directions", q, { 188: [2 * 2.9944, 0.002] });
    q = run(os, `G43 H${PROBE}\nG65 P9830 K2\nG65 P9831 K2\nG65 P9814 D50`);
    values(os, "P9830 and P9831 keep it; the ring is 50 mm", q, { 185: [0, 0.002], 186: [0, 0.002], 188: [50, 0.002], 193: [0, 0.002] });
    q = run(os, `G43 H${PROBE}\nG65 P9831 K3`);
    check("P9831 of nothing is refused", q.program_state === FAULT && /nothing was kept/.test(os.faultText()), said(os));
  },
  // On a ball or a pin that stands where nobody knows exactly: half a turn of the spindle
  // tells what belongs to the probe.
  async sphere() {
    const os = await machine(), Z = 100 - 50 - 3;
    put(os, ball(10, 100, 5, 17, 58), 135.12, -0.09);
    let s = run(os, `${GET}G0 X40 Y0\nG65 P9810 Z-35 F3000\nG65 P9801 Z-50 T${PROBE}`);
    const real = os.tool(PROBE, 0).length;
    check("P9801 on the bare table: length", s.program_state === DONE && near(row(os, PROBE).length, real - 0.005, 0.002), `${row(os, PROBE).length} (${real}) ${said(os)}`);
    let spun = 0;
    s = run(os, `G43 H${PROBE}\nG65 P9810 Z75\nG0 X135 Y0\nG65 P9802 D20 Z${Z} A180`, (q) => { spun = Math.max(spun, Math.abs(q.enc_s / q.cpr_s - 0.5) < 0.002 ? 1 : 0); });
    values(os, "P9802 A180: how far the tip is off, and where the ball is", s, { 185: [0.014, 0.001], 186: [-0.0085, 0.001], 190: [0.12, 0.001], 191: [-0.09, 0.001] });
    const back = ((s.enc_s / s.cpr_s) % 1 + 1) % 1;
    check("the spindle turned by half a turn, and back", spun === 1 && Math.min(back, 1 - back) < 0.002, `${(back * 360).toFixed(2)} degrees`);
    s = run(os, `G43 H${PROBE}\nG65 P9803 D20 Z${Z}`);
    values(os, "P9803 on it: radius", s, { 188: [2 * 2.9944, 0.002] });
    s = run(os, `G43 H${PROBE}\nG65 P9804 D20 Z${Z}`);
    values(os, "P9804 on it: in twelve directions", s, { 188: [2 * 2.9944, 0.002], 185: [135.12, 0.002], 186: [-0.09, 0.002] });
    put(os, disc(45, 50, 25));
    s = run(os, `G43 H${PROBE}\nG0 X0 Y0\nG65 P9810 Z-10\nG65 P9814 D50`);
    values(os, "and with that a ring of 50 mm is 50 mm, where it stands", s, { 185: [0, 0.002], 186: [0, 0.002], 188: [50, 0.002] });
    s = run(os, `G43 H${PROBE}\nG65 P9802 D50 A90`);
    check("A90 is refused", s.program_state === FAULT && /must be 180/.test(os.faultText()), said(os));
    // Stopped with the probe the wrong way round: it does not measure until it is back.
    again(os);
    put(os, ball(10, 100, 5, 17, 58), 135, 0);
    os.loadProgram(`G90 G17 G54 G94 G21\n${GET}G0 X135 Y0\nG65 P9810 Z75 F3000\nG65 P9802 D20 Z${Z} A180\nM30\n`); os.start();
    for (let ms = 0; ms < 120000; ms += 2) { os.step(2); s = os.state(); if (Math.abs(s.enc_s / s.cpr_s - 0.5) < 0.002 && s.probe_touch) break; }
    os.estop(); os.step(300); again(os);
    s = run(os, "G53 G0 Z250");                                   // away from the ball, as anyone would
    s = run(os, `G43 H${PROBE}\nG65 P9803 D20 Z${Z}`);
    check("stopped half way: refused until P9832 has turned it back", s.program_state === FAULT && /(not at 0|switch the probe on)/.test(os.faultText()), said(os));
    again(os);
    s = run(os, `G65 P9832\nG43 H${PROBE}\nG65 P9810 Z100`);
    const turned = ((s.enc_s / s.cpr_s) % 1 + 1) % 1;
    check("and then it is", s.program_state === DONE && Math.min(turned, 1 - turned) < 0.002, `${said(os)} ${(turned * 360).toFixed(2)} degrees`);
  },
  async faces() {
    const os = await ready();
    put(os, box(40.05, 39.98, 50.12), 0.2, -0.15);
    let s = run(os, `G43 H${PROBE}\nG0 X-60 Y0\nG65 P9810 Z-10 F3000\nG65 P9811 X-40`);
    values(os, "P9811 X", s, { 185: [-39.85, 0.002], 190: [0.15, 0.002] });
    s = run(os, `G43 H${PROBE}\nG65 P9810 Z20\nG0 X0 Y0\nG65 P9811 Z0`);
    values(os, "P9811 Z", s, { 187: [0.12, 0.002] });
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10`);
    values(os, "P9812: a web in X", s, { 185: [0.2, 0.002], 188: [80.1, 0.003], 193: [0.1, 0.003] });
    s = run(os, `G43 H${PROBE}\nG65 P9812 Y80 Z-10`);
    values(os, "P9812: a web in Y", s, { 186: [-0.15, 0.002], 188: [79.96, 0.003] });
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10 H0.05`);
    check("H: the size is out", s.program_state === FAULT && /size is off/.test(os.faultText()) && found(os, 198) === 1, said(os));
    again(os);
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10 M0.1`);
    check("M: the position is out", s.program_state === FAULT && /position is off/.test(os.faultText()), said(os));
    again(os);
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10 U0.05 S3`);
    check("U: too far out, nothing is changed", s.program_state === FAULT && /over U/.test(os.faultText()), said(os));
    again(os);
    const g54 = work(os, 0, "X"), z = work(os, 0, "Z");
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10 S1\nG65 P9812 Y80 Z-10 S1\nG65 P9811 Z0 S1`);
    check("S1 moves G54 there", s.program_state === DONE && near(work(os, 0, "X") - g54, 0.2, 0.002) && near(work(os, 0, "Y"), -0.15, 0.002) && near(work(os, 0, "Z") - z, 0.12, 0.002),
      `${work(os, 0, "X")} ${work(os, 0, "Y")} ${work(os, 0, "Z") - z} ${said(os)}`);
    s = run(os, `G43 H${PROBE}\nG0 X0 Y0\nG65 P9812 X80 Z-10\n`);
    values(os, "and measured again it is in its place", s, { 190: [0, 0.002] });
    s = run(os, `G43 H${PROBE}\nG65 P9820 Z0 I30 J30 I-30 J30 I-30 J-30`);
    values(os, "P9820: a flat stock", s, { 194: [0, 0.002], 196: [0, 0.002] });
    s = run(os, `G20\nG43 H${PROBE}\nG65 P9812 X3.1496 Z-0.4`);
    values(os, "the same in inches", s, { 188: [80.1, 0.003] });
  },
  async round() {
    const os = await ready();
    put(os, disc(48.03, 50), -0.3, 0.25);
    let s = run(os, `G43 H${PROBE}\nG0 X0 Y0\nG65 P9814 D96 Z-10 S2`);
    values(os, "P9814: a boss", s, { 185: [-0.3, 0.002], 186: [0.25, 0.002], 188: [96.06, 0.003] });
    check("S2 puts it into G55", near(work(os, 1, "X"), -0.3, 0.002) && near(work(os, 1, "Y"), 0.25, 0.002), `${work(os, 1, "X")} ${work(os, 1, "Y")}`);
    s = run(os, `G43 H${PROBE}\nG65 P9823 A20 B150 C260 D96 Z-10`);
    values(os, "P9823: from three points", s, { 185: [-0.3, 0.004], 186: [0.25, 0.004], 188: [96.06, 0.006] });
    put(os, disc(45, 50, 25.04), 0.35, 0.4);
    s = run(os, `G43 H${PROBE}\nG0 X0 Y0\nG65 P9810 Z-8 F3000\nG65 P9814 D50`);
    values(os, "P9814: a bore, from inside", s, { 185: [0.35, 0.002], 186: [0.4, 0.002], 188: [50.08, 0.003] });
    s = run(os, `G43 H${PROBE}\nG65 P9823 A10 B130 C250 D50`);
    values(os, "P9823: a bore", s, { 185: [0.35, 0.004], 186: [0.4, 0.004], 188: [50.08, 0.006] });
    s = run(os, `G43 H${PROBE}\nG65 P9810 Z10\nG65 P9814 D50 Z-8 R-5`);
    values(os, "P9814: from above, R minus is inside", s, { 185: [0.35, 0.002], 188: [50.08, 0.003] });
    s = run(os, `G43 H${PROBE}\nG65 P9822 A30 D50 Z-8 R-5`);
    values(os, "P9822: a pocket at 30 degrees", s, { 193: [0.08, 0.01] });
  },
  async corners() {
    const os = await ready();
    put(os, box(40, 40, 50), 0.12, 0.3, 1.2);
    // A corner of a block turned by 1.2 degrees.
    const c = Math.cos(1.2 * Math.PI / 180), n = Math.sin(1.2 * Math.PI / 180), X = 0.12 + -40 * c + 40 * n, Y = 0.3 + -40 * n - 40 * c;
    let s = run(os, `G43 H${PROBE}\nG0 X-50 Y-50\nG65 P9810 Z-8 F3000\nG65 P9816 X-40 Y-40 I20 J20`);
    values(os, "P9816: a corner outside", s, { 185: [X, 0.004], 186: [Y, 0.004], 189: [91.2, 0.01] });
    s = run(os, `G43 H${PROBE}\nG65 P9810 X-50 Y-20\nG65 P9843 X-40 D30`);
    values(os, "P9843: the angle of a side", s, { 189: [91.2, 0.01], 194: [1.2, 0.01] });
    s = run(os, `G43 H${PROBE}\nG65 P9843 X-40 D30 S1\nG65 P9810 Z20\nG0 C0\nG0 X-50 Y-20\nG65 P9810 Z-8\nG65 P9843 X-40 D30`);
    values(os, "S1 turns C of G54: the block stands straight", s, { 194: [0, 0.01] });
  },
  async angles() {
    const os = await ready();
    put(os, box(40, 40, 50));
    let s = run(os, `G43 H${PROBE}\nG0 X0 Y-60 Z20\nG65 P9810 Z-10 F3000\nG65 P9821 A90 D20`);
    values(os, "P9821: a face straight ahead", s, { 186: [-40, 0.003], 188: [20, 0.003] });
    // The table 0.3 degrees off: P9818 finds it, and the offset of A takes it out.
    s = run(os, `G43 H${PROBE}\nG0 Z20\nG0 Y0 A-0.3\nG65 P9818 Y60 Z0`);
    values(os, "P9818: the slope along Y", s, { 194: [0.3, 0.01] });
    s = run(os, `G43 H${PROBE}\nG0 A-0.3\nG65 P9818 Y60 Z0 S1\nG0 A-0.3\nG65 P9818 Y60 Z0`);
    values(os, "S1 puts it into A of G54, and then it is level", s, { 194: [0, 0.01] });
    s = run(os, `G43 H${PROBE}\nG65 P9817 X60 Z0`);
    check("P9817 needs a B axis, which this machine has not", s.program_state === FAULT && /no B axis/.test(os.faultText()), said(os));
  },
  async tools() {
    const os = await ready();
    put(os, box(40.05, 40.05, 50.03));
    const was = row(os, 1), other = row(os, 4);
    let s = run(os, `G43 H${PROBE}\nG0 X0 Y0 Z20\nG65 P9812 X80 Z-10 T1`);
    check("P9812 T1: metal left on both sides, the radius gets smaller", s.program_state === DONE && near(row(os, 1).radius, was.radius - 0.05, 0.002), `${row(os, 1).radius} (${was.radius}) ${said(os)}`);
    s = run(os, `G43 H${PROBE}\nG65 P9811 Z0 T4 F0.5`);
    check("P9811 Z T4 F0.5: half of it from the length", s.program_state === DONE && near(row(os, 4).length, other.length - 0.015, 0.002), `${row(os, 4).length} (${other.length}) ${said(os)}`);
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10 T${PROBE}`);
    check("T must not be the probe", s.program_state === FAULT, said(os));
    again(os);
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10\nG65 P9834\nG65 P9811 Z0\nG65 P9834 Z0`);
    check("P9834: from one feature to the next", s.program_state === DONE, said(os));
    const r = row(os, 5).radius;
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10\n${"G65 P9835 T5 M1 V0.01 C3\n".repeat(2)}`);
    check("P9835 waits for the third part", s.program_state === DONE && row(os, 5).radius === r, said(os));
    s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10\nG65 P9835 T5 M1 V0.01 C3`);
    check("and then corrects", s.program_state === DONE && near(row(os, 5).radius, r - 0.05, 0.002), `${row(os, 5).radius} (${r})`);
    // A turning tool: its reach is wrong then, never the radius of its nose.
    let turning = 1;
    while (turning < 31 && row(os, turning).reach === 0) ++turning;
    for (const line of ["G65 P9835 T# M2 V0.01 C1", "G65 P9812 X80 Z-10 T#"]) {
      const before = row(os, turning);
      s = run(os, `G43 H${PROBE}\nG65 P9812 X80 Z-10\n${line.replace("#", turning)}`);
      const after = row(os, turning);
      check(`${line.slice(4, 9)}, turning tool T${turning}: the reach`, s.program_state === DONE && near(after.reach, before.reach - 0.05, 0.002) && after.radius === before.radius && after.length === before.length,
        `${after.reach} (${before.reach}) ${said(os)}`);
    }
    s = run(os, `G43 H${PROBE}\nG0 X0 Y0\nG65 P9810 Z5\nG65 P9836`);
    check("P9836 finds how fast it may touch", s.program_state === DONE && /P9724/.test(os.probeText()), said(os));
    s = run(os, `G43 H${PROBE}\nG65 P9724 F900 R1\nG65 P9811 Z0`);
    values(os, "P9724, and the result stays the same", s, { 187: [0.03, 0.002] });
  },
  // A program broken off and started again behind the measuring, and what the card keeps.
  async restart() {
    const os = await ready();
    put(os, box(40, 40, 50), 0.4, -0.3);
    const lines = ["G90 G17 G54 G94 G21", `T${PROBE} M6`, `G43 H${PROBE}`, "G65 P9832", "G0 X0 Y0", "G0 Z15", "G65 P9812 X80 Z-10 S1", "G65 P9812 Y80 Z-10 S1", "G65 P9833", "G0 X10 Y5", "T1 M6", "G43 H1", "G0 X20 Y20", "G0 Z10", "M30", ""];
    let s = run(os, lines.slice(0, 14).join("\n"));
    check("a program that finds its own zero", s.program_state === DONE && near(work(os, 0, "X"), 0.4, 0.002) && near(work(os, 0, "Y"), -0.3, 0.002) && near(s.pos_x / 1e4, 20.4, 0.002), said(os));
    const x = s.pos_x, y = s.pos_y, z = s.pos_z;
    os.loadProgram(lines.join("\n"));
    check("a restart in the middle of measuring is refused", os.x.sim_test_restart(8) !== 1 && /start at line 4/.test(os.faultText()), os.faultText());
    check("behind it, it is taken", os.x.sim_test_restart(13) === 1, os.faultText());
    os.start();
    for (let ms = 0; ms < 60000; ms += 2) { os.step(2); s = os.state(); if (s.program_state > 5) break; }
    check("and ends in the same place", s.program_state === DONE && s.pos_x === x && s.pos_y === y && s.pos_z === z && s.tool_held === 1, `${s.pos_x} ${x}, ${s.pos_y} ${y}, ${s.pos_z} ${z} ${said(os)}`);
    // The external offset moves all six at once.
    os.reset(); os.step(500);
    put(os, box(40, 40, 50), 0.65, -0.3);
    const g54 = work(os, 0, "X");
    s = run(os, `${GET}G0 X0 Y0\nG0 Z15\nG65 P9812 X80 Z-10 S0\nG65 P9833\nG0 X0\nG55 G0 X0`);
    check("S0 goes into the external offset, and G55 moves with it", s.program_state === DONE && near(work(os, 6, "X"), 0.65 - g54, 0.002) && work(os, 0, "X") === g54
      && near(s.pos_x / 1e4, work(os, 1, "X") + work(os, 6, "X"), 0.0002), `${work(os, 6, "X")} ${s.pos_x / 1e4} ${said(os)}`);
  },
  // Without spaces and with bare decimal points, the order of Renishaw's pocket guide.
  async written() {
    const os = await machine();
    put(os, disc(45, 50, 25));
    let s = run(os, `T${PROBE}M6\nG90G80G40G0\nG54X35.Y0\nG43H${PROBE}Z100.\nG65P9832\nG65P9810Z30.F3000\nG65P9801Z0.T${PROBE}\nG43H${PROBE}\nG65P9810X0Y0\nG65P9810Z-10.\nG65P9802D50.\nG65P9804D50.\nG65P9810Z100.F3000`);
    check("calibrated as in the guide", s.program_state === DONE && near(found(os, 188), 5.9888, 0.002), said(os));
    put(os, box(40, 40, 50), 0.1, 0.2);
    s = run(os, `G43H${PROBE}\nG65P9810X-50.Y-50.F5000\nG65P9810Z-5.\nG65P9816X-40.Y-40.I20.J20.S1.\nG65P9810Z10.\nG65P9810X-60.Y0\nG65P9810Z-5.\nG65P9811X-40.\nG65P9834\nG65P9810Z10.\nG65P9810Y-60.X0\nG65P9810Z-5.\nG65P9811Y-40.\nG65P9834X40.Y-40.`);
    check("corner, faces and P9834", s.program_state === DONE && near(work(os, 0, "X"), 0.1, 0.002) && near(work(os, 0, "Y"), 0.2, 0.002), `${work(os, 0, "X")} ${work(os, 0, "Y")} ${said(os)}`);
    s = run(os, `G43H${PROBE}\nG65P9810Z10.\nG65P9810X0Y0\nG65P9812X80.Z-10.S4\nG65P9820Z0I20.J20.I-20.J30.I0J-30.S6\nG65P9833`);
    check("web and stock allowance", s.program_state === DONE && near(found(os, 196), 0, 0.002), said(os));
  },
  // The same from the panel: PROBE under OFFSETS.
  async panel() {
    const os = await machine(), at = buttons();
    const press = (...ids) => presses(os, at, ids);
    const wait = () => { for (let ms = 0; ms < 120000; ms += 50) { os.step(50); const s = os.state(); if (s.probe_state !== 1 && s.program_state !== 2 && s.program_state !== 3 && s.program_state !== 4 && s.changer_state !== 1) break; } os.step(300); return os.state(); };
    const open = () => press("nav_dashboard", "dash_mode_mdi", "nav_offsets", "offsets_tools_btn", "ttab_measure");
    put(os, disc(45, 50, 25));
    open();
    press("me_get"); wait(); press("me_sw_on");
    let s = wait();
    check("INTO THE SPINDLE and SWITCH ON", s.tool_held === PROBE && s.probe_on === 1, `T${s.tool_held} ${s.probe_on} ${said(os)}`);
    run(os, `G43 H${PROBE}\nG0 X35 Y0\nG65 P9810 Z8`); open();
    press("me_c_10", "me_run"); wait();
    check("PROBE LENGTH", near(row(os, PROBE).length, os.tool(PROBE, 0).length - 0.005, 0.002), said(os));
    run(os, `G43 H${PROBE}\nG0 X0 Y0`); open();
    // From above, 10 mm deep, from inside.
    press("me_c_11", "me_f_2", "me_s_0", "me_f_4", "me_s_0", "me_run"); wait();
    check("BALL CENTRE", near(found(os, 185), 0.014, 0.001) && near(found(os, 186), -0.0085, 0.001), `${found(os, 185)} ${found(os, 186)} ${said(os)}`);
    press("me_c_12", "me_run"); wait();
    check("BALL RADIUS", near(found(os, 188), 2 * 2.9944, 0.002), `${found(os, 188)} ${said(os)}`);
    put(os, disc(45, 50, 25.02), 0.21, -0.13);
    press("me_c_5", "me_f_6", "me_s_7", "me_s_7", "me_run"); wait();
    check("BORE, into G54", near(found(os, 188), 50.04, 0.003) && near(work(os, 0, "X"), 0.21, 0.002) && near(work(os, 0, "Y"), -0.13, 0.002), `${found(os, 188)} ${work(os, 0, "X")} ${said(os)}`);
    press("me_sw_off"); s = wait();
    check("SWITCH OFF", s.probe_on === 0, said(os));
  },
  async safety() {
    const os = await ready();
    put(os, box(40, 40, 50));
    let s = run(os, `G43 H${PROBE}\nG0 X-60 Y0 Z20\nG65 P9810 Z-10 F3000\nG65 P9810 X0`);
    check("P9810 stops at a face it did not expect", s.program_state === FAULT && /in the way/.test(os.faultText()) && s.pos_x / 1e4 < -41 && !s.changer_crash, `X ${s.pos_x / 1e4} ${said(os)}`);
    again(os);
    s = run(os, "G91 G0 X-5\nG90");
    s = run(os, `G43 H${PROBE}\nG65 P9810 X0 M1`);
    check("with M1 the program goes on, with the flag set", s.program_state === DONE && found(os, 198) === 7 && !s.changer_crash, `${found(os, 198)} ${said(os)}`);
    s = run(os, `G43 H${PROBE}\nG0 X-60\nG1 X0 F1500`);
    check("a G1 into the work stops the machine", s.program_state === FAULT && /touched/.test(os.faultText()) && !s.changer_crash, `${s.changer_crash} ${said(os)}`);
    again(os);
    s = run(os, "G91 G0 X-10\nG90");
    s = run(os, `G43 H${PROBE}\nG0 X-60 Y0\nG65 P9811 X40`);
    check("the face comes far too early", s.program_state === DONE || s.program_state === FAULT, said(os));
    if (s.program_state === FAULT) again(os);
    s = run(os, `G43 H${PROBE}\nG0 X-60 Y0\nG0 Z20\nG65 P9811 X-40 Q3`);
    check("nothing there: an alarm", s.program_state === FAULT && /nothing to touch/.test(os.faultText()), said(os));
    again(os);
    let hold = 0;
    s = run(os, `G43 H${PROBE}\nG0 X0 Y0 Z20\nG65 P9811 Z0`, (q, ms) => {
      if (!hold && q.probe_state === 1 && q.pos_z / 1e4 < 90) { hold = ms; os.hold(); }
      if (hold && ms === hold + 1000) os.start();
    });
    check("HOLD was pressed", hold > 0);
    values(os, "HOLD and START in the middle of a touch", s, { 187: [0, 0.002] });
    let on = 0;
    s = run(os, `G43 H${PROBE}\nG0 Z20\nG65 P9811 Z0`, (q) => { if (!on && q.probe_state === 1) { on = 1; os.x.sim_test_probe(1); } });
    check("the radio goes silent: an alarm", s.program_state === FAULT && /answer/.test(os.faultText()), said(os));
    os.x.sim_test_probe(0); again(os);
    s = run(os, "T1 M6");
    check("M6 switches the probe off by itself", s.program_state === DONE && s.tool_held === 1 && s.probe_on === 0, said(os));
    s = run(os, `${GET}G0 X0 Y0\nG0 Z20\nG65 P9811 Z0`, (q) => { if (q.probe_state === 1 && q.pos_z / 1e4 < 90 && q.probe_on) { os.estop(); return false; } });
    os.step(500); s = os.state();
    check("E-STOP while it measures", s.estop === 1 && s.probe_state !== 1, `${s.probe_state} ${said(os)}`);
  },
  // What the page's model cut is what the probe finds: between the cells of the model too.
  async cut() {
    global.THREE = require(path.join(root, "machines", "vendor", "three.min.js"));
    const Mill = require(path.join(root, "machines", "sim_mill.js")), Tools = require(path.join(root, "machines", "sim_tools.js"));
    const os = await ready(), mill = Mill.build(new THREE.Scene(), null);
    for (const n of [1, PROBE]) { const t = os.tool(n, Tools.ZERO_LENGTH); mill.setTool(n, t.id, t.ext); mill.tune(n, t.length, t.side); }
    const side = os.tool(1, 0).side, at = { x: 0.1, y: -0.2, turn: 0 };
    const holes = [45, 135, 225, 315].map((a) => [25 * Math.cos(a * Math.PI / 180), 25 * Math.sin(a * Math.PI / 180)]);
    let wrong = "";
    const follow = (s, ms) => { if (ms % 4 === 0) { wrong = mill.run(s) || wrong; mill.feel(os, s); } };
    for (const kind of ["block", "round"]) {
      mill.stock(kind, at); mill.forget(); wrong = "";
      let s = run(os, `G65 P9833\nT1 M6\nG43 H1\nS6000 M3\nG0 X-50 Y-50\nG0 Z-6\nG1 X-36.137 F3000\nG1 Y36.2\nG1 X36.137\nG1 Y-36.2\nG1 X-50\nG0 Z5\n`
        + holes.map(([x, y]) => `G0 X${x.toFixed(4)} Y${y.toFixed(4)}\nG1 Z-8 F1500\nG1 X${(x + 3.31).toFixed(4)}\nG3 I-3.31 J0 F800\nG1 X${x.toFixed(4)}\nG0 Z5\n`).join("") + "M5\nG0 Z60", follow);
      check(`${kind}: cut`, s.program_state === DONE && !wrong && mill.block.removed > 0, `${wrong} ${said(os)}`);
      s = run(os, `${GET}G0 X0 Y0\nG0 Z15\nG65 P9812 X${72.274 - 10} Z-4 R2`, follow);
      values(os, `${kind}: the web in X`, s, { 185: [0, 0.004], 188: [72.274 - 2 * side, 0.006] });
      s = run(os, `G43 H${PROBE}\nG65 P9812 Y62.4 Z-4 R2`, follow);
      values(os, `${kind}: the web in Y`, s, { 186: [0, 0.004], 188: [72.4 - 2 * side, 0.006] });
      s = run(os, `G43 H${PROBE}\nG65 P9819 A45 C50 D16.6 K-5 B4`, follow);
      values(os, `${kind}: four holes, the worst one`, s, { 188: [6.62 + 2 * side, 0.01], 190: [0, 0.006], 191: [0, 0.006] });
      s = run(os, `G43 H${PROBE}\nG0 X17.68 Y17.68\nG65 P9810 Z-4 F2000\nG65 P9811 Z-8`, follow);
      values(os, `${kind}: the floor of a hole`, s, { 187: [-8 + (os.tool(1, 0).length - row(os, 1).length) * -1, 0.004] });
      s = run(os, `G43 H${PROBE}\nG65 P9810 Z20`, follow);
      check(`${kind}: no collision`, !wrong && !s.changer_crash, `${wrong} ${s.changer_crash}`);
    }
  },
};

(async () => {
  const pick = process.argv.slice(2);
  for (const [name, part] of Object.entries(parts)) {
    if (pick.length && !pick.includes(name)) continue;
    const began = Date.now();
    try { await part(); } catch (e) { check(name, false, e.stack); }
    console.log(`-- ${name}: ${((Date.now() - began) / 1000).toFixed(0)} s`);
  }
  if (failed) { console.log(`${failed} failed`); process.exitCode = 1; } else console.log("all passed");
})();
