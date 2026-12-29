#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Skives gears on the simulated machine and measures them. Only the encoders are used:
// the edge of an ideal cutter is moved as they say the machine moved, every 250 us, and
// what it leaves is compared with the gear that was asked for. So this measures the
// control and the lock between spindle and table. It knows no bending, heat, runout,
// cutting force or cutter error: a real gear has to be measured.
// Usage: node scripts/wasm_gear_test.js [spur|helix|wobble|left|ring|ringhelix|alarms|page|hobpage ...]
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const MiniOS = require(path.join(root, "machines", "minios.js"));
const Gear = require(path.join(root, "machines", "sim_gear.js"));
const Tools = require(path.join(root, "machines", "sim_tools.js"));
const wasm = fs.readFileSync(path.join(root, "build", "wasm", "miniOS.wasm"));
const TAU = 2 * Math.PI, DEG = Math.PI / 180;
let failed = 0;
function check(name, ok, detail) {
  if (!ok) ++failed;
  console.log(`${ok ? "PASS" : "FAIL"}  ${name}${detail !== undefined ? "  " + detail : ""}`);
}
async function machine() {
  const os = await MiniOS.load(wasm, () => {});
  os.reset(); os.step(800);
  // Isolate geometric accuracy and deliberately injected encoder errors.
  // Full load and overload are checked by wasm_gear_load_test.js.
  if(!os.x.sim_gear_model(1700,0,160,80,15)) throw Error("no unloaded baseline");
  return os;
}
function run(os, text, each, limitS = 200, step = 2) {
  if (!os.loadProgram(`G90 G17 G54 G94\n${text}\nM30\n`)) throw new Error("program not loaded");
  os.start();
  let s;
  for (let ms = 0; ms < limitS * 1000; ms += step) {
    os.step(step); s = os.state();
    if (each && each(s, ms) === false) break;
    if (s.program_state === 6 || s.program_state === 7) break;
  }
  return s;
}
// ISO 1328-1 (1995), grade 5, um; as in cnc/gear.cpp and just as unchecked.
const grade5 = (m, d, b) => ({ pitch: 0.3 * (m + 0.4 * Math.sqrt(d)) + 4, total: 0.3 * m + 1.25 * Math.sqrt(d) + 7,
  profile: 3.2 * Math.sqrt(m) + 0.22 * Math.sqrt(d) + 0.7, lead: 0.1 * Math.sqrt(d) + 0.63 * Math.sqrt(b) + 4.2 });

const B = 12;                                                // width of the gears, mm
async function cut(name, { teeth, helix = 0, tool, rpm, feed, crown = 0, wobble = 0 }) {
  const os = await machine(), t = Tools.library[Tools.pockets[tool - 1].id];
  // Rough first with the real program, so that only its last pass has to be followed.
  const text = `T${tool} M6\nM37\nM86 I${teeth} K${t.module} J${helix}\nM87 Z${-B} R0 S${rpm} F${feed} P2 I0.1 Q${crown}\nM88`;
  let limit = 0, real;
  const w = Gear.gear({ teeth, module: t.module, helix: helix * DEG });
  const trace = [];
  let side = 0, worst = 0, peak = 0, last = null;
  const read = (s) => {
    const mm = (a, k) => s["enc_" + a] / s["cpr_" + a] * k;
    return { x: mm("x", 5), y: mm("y", 5), z: mm("z", 5), a: mm("a", 360) * DEG, c: s.enc_c / s.cpr_c, s: s.enc_s / s.cpr_s };
  };
  // In steps of a cycle where the cutter is at depth and going down, longer elsewhere.
  if (!os.loadProgram(`G90 G17 G54 G94\n${text}\nM30\n`)) throw new Error("program not loaded");
  os.start();
  let s = os.state(), passes = 0, down = false;
  for (let us = 0; us < 300e6;) {
    const fine = s.sync_on && down;
    os.step(fine ? 0.25 : 2); us += fine ? 250 : 2000;
    s = os.state();
    if (s.program_state === 6 || s.program_state === 7) break;
    if (!s.sync_on) continue;
    const p = read(s);
    const feeding = last && p.z < last.z - 1e-6 && Math.abs(p.x) < 200 && s.gear_step === 6 | s.gear_step === 5;
    if (feeding && !down) { ++passes; trace.length = 0; }
    down = !!feeding || (down && s.gear_step >= 5 && s.gear_step <= 6);
    if (down) { trace.push(p); worst = Math.max(worst, Math.abs(s.sync_error)); peak = s.sync_peak; limit = s.sync_limit; }
    last = p;
  }
  // The cutter as it is, not as the catalogue has it: M37 has measured its radius. One
  // that was ground again is smaller over the tips and its flanks go back with them.
  real = os.tool(tool, 0);
  const c = Gear.cutter({ teeth: t.teeth, module: t.module, helix: t.helix * DEG, radius: real.side });
  check(`${name}: the program runs through`, s.program_state === 6 && passes === 2 && !s.sync_on && !s.table_turning, `${os.faultText()} ${passes} passes, ${trace.length} cycles in the last`);
  if (!trace.length) return;
  // A table that errs once a turn by `wobble` um at the pitch circle.
  if (wobble) for (const p of trace) p.c += wobble / 1000 / w.r / TAU * Math.sin(p.c * TAU);
  side = trace[0].x > 0 ? 1 : -1;
  const um = (v) => v * 6e-6 * DEG * w.r * 1000;             // sync error to um at the pitch circle
  check(`${name}: what the control saw`, um(worst) < 1.0 && peak >= 0, `${um(worst).toFixed(3)} um at worst, limit ${um(limit).toFixed(1)}`);

  const edge = Gear.edges(w, c, side, 25).filter((p) => p.where[0] !== undefined && (w.internal ? p.where[0] > w.tip + 0.05 * w.m : p.where[0] < w.tip - 0.05 * w.m));
  const bins = B, stock = [0, 1].map(() => Array.from({ length: w.z }, () => edge.map(() => new Float64Array(bins).fill(Infinity))));
  const towards = (side > 0) !== w.internal ? Math.PI : 0;
  const SUB = 8, half = B;
  for (let i = 1; i < trace.length; ++i) {
    const p = trace[i - 1], q = trace[i];
    let dc = q.c - p.c, ds = q.s - p.s;                      // the drives' 32 bits roll over
    dc -= Math.round(dc / 512) * 512; ds -= Math.round(ds / 512) * 512;
    for (let k = 0; k < SUB; ++k) {
      const u = k / SUB, mix = (n) => p[n] + (q[n] - p[n]) * u, a = mix("a");
      const ca = Math.cos(a), sa = Math.sin(a);
      // The work's zero is 25 mm above the axis that tilts it, that one 25 above the table.
      const e = { x: mix("x"), y: mix("y") - 25 * sa, z: mix("z") - real.length - 25 - 25 * ca, ca, sa, c: (p.c + dc * u) * TAU };
      const turn = (p.s + ds * u) * TAU;
      for (let j = 0; j < c.z; ++j) {
        let f = j / c.z * TAU - turn - towards;
        f -= Math.round(f / TAU) * TAU;
        if (f > 0.62 || f < -0.62) continue;
        // Which space it is in, from the middle of the tooth.
        const at = Gear.place(e, c.r, towards + f);
        const g = Math.round((at[1] - at[2] * w.twist) / TAU * w.z), gap = g / w.z * TAU, n = ((g % w.z) + w.z) % w.z;
        for (let r = 0; r < edge.length; ++r) {
          for (const sign of [1, -1]) {
            const hit = Gear.clear(w, e, edge[r].r, towards + f + sign * (sign > 0 ? edge[r].left : edge[r].right), gap, sign);
            if (!hit) continue;
            const h = Math.floor((hit[2] + half) / B * bins);
            if (h < 0 || h >= bins) continue;
            const row = stock[sign > 0 ? 0 : 1][n][r];
            if (hit[0] < row[h]) row[h] = hit[0];
          }
        }
      }
    }
  }
  const mid = edge.reduce((b, p, i) => (Math.abs(p.where[0] - w.r) < Math.abs(edge[b].where[0] - w.r) ? i : b), 0);
  const inner = (list) => Math.max(...list) - Math.min(...list), mean = (l) => l.reduce((x, y) => x + y, 0) / l.length;
  const tol = grade5(w.m, 2 * w.r, B);
  const got = { pitch: 0, total: 0, profile: 0, lead: 0 }, off = [];
  for (const flank of stock) {
    const at = flank.map((g) => mean(g[mid].slice(1, -1)) * 1000);
    off.push(mean(at));
    at.forEach((v, i) => { got.pitch = Math.max(got.pitch, Math.abs(v - at[(i + 1) % at.length])); });
    got.total = Math.max(got.total, inner(at));
    for (const g of flank) {
      got.profile = Math.max(got.profile, inner(g.map((row) => mean([...row].slice(1, -1)) * 1000)));
      // The crown that was asked for: less at the ends, as a parabola.
      const lead = [...g[mid]].map((v, h) => v * 1000 + crown * ((2 * (h + 0.5) / bins - 1) ** 2));
      got.lead = Math.max(got.lead, inner(lead));
    }
  }
  if (wobble) {
    check(`${name}: the measuring finds it`, Math.abs(got.total - 2 * wobble) < 1, `total pitch ${got.total.toFixed(2)} um, ${2 * wobble} expected`);
    return;
  }
  for (const [k, title] of [["pitch", "single pitch"], ["total", "total pitch"], ["profile", "profile"], ["lead", crown ? `lead, against a crown of ${crown} um` : "lead"]]) {
    check(`${name}: ${title}`, got[k] <= tol[k] * 0.5, `${got[k].toFixed(2)} um, grade 5 allows ${tol[k].toFixed(1)}`);
  }
  check(`${name}: the spaces are where P says`, Math.max(...off.map(Math.abs)) < 3, `flanks ${off.map((v) => v.toFixed(2)).join(" and ")} um of stock`);
}

// Presses buttons of the panel, by their names in the screen file.
function panel(os) {
  const at = new Map();
  for (const line of fs.readFileSync(path.join(root, "devices", "embedded_ui.tsv"), "utf8").split(/\r?\n/)) {
    const w = Object.fromEntries(line.split("\t").slice(1).map((f) => [f.slice(0, f.indexOf("=")), f.slice(f.indexOf("=") + 1)]));
    if (line.startsWith("button") && w.id) at.set(w.id, [+w.x + w.w / 2, +w.y + w.h / 2]);
  }
  const tap = (x, y) => { os.touch(Math.round(x), Math.round(y), true); os.step(120); os.touch(Math.round(x), Math.round(y), false); os.step(250); };
  tap(840, 1846); tap(540, 1660); tap(...at.get("ttab_gear"));   // OFFSETS, the pages with the tabs, GEAR
  return (...ids) => { for (const id of ids) { if (!at.has(id)) throw new Error(`no button ${id}`); tap(...at.get(id)); } };
}

const parts = {
  async hobpage() {
    const os = await machine(), press = panel(os);
    press("ttab_hob", "ho_write");
    const read = () => os.readProgram().replace(/\r/g, "");
    check("T18 hob and calculated RPM", /M85 P1[^]*T18 M6\nM18\nM81 I20 K2\.00 J0\.00 R20 P1 Q10\.0\nM82 Z-2 R2 S216 F0\.50 J0\.30 I0\.020\nM83/.test(read()), read());
    press("ho_helix", "ho_f_1", "ho_s_5", "ho_f_3", "ho_s_3", "ho_f_4", "ho_s_4", "ho_write");
    check("module capped, two starts and recomputed speed", /M81 I20 K2\.00 J6\.00 R20 P2[^]*S223/.test(read()), read());
    press("ho_f_1", "ho_s_0", "ho_write");
    check("smaller module", /M81 I20 K1\.00/.test(read()), read());
    press("ttab_gear", "ge_write");
    check("back to power skiving", /M86 I40 K2/.test(read()) && !/M81/.test(read()));
  },
  // The page GEAR writes the program for both sets of teeth, and it runs.
  async page() {
    const read = (os) => os.readProgram().replace(/\r/g, "");
    let os = await machine(), press = panel(os);
    press("ge_write");
    let text = read(os);
    check("the page writes the teeth outside", /M86 I40 K2\.000 J20\.0000 R20\.000\nM8\nM87 Z-12\.000 R0\.000 S1200 F0\.060 P10 I0\.100 Q8\.0\nM88/.test(text) && !/I-61/.test(text), text.split("\n").filter((l) => /M8[67]/.test(l)).join(" / "));
    // Straight teeth do not cross the straight cutter T6; T8 does, and the page finds it.
    press("ge_f_1", "ge_s_2", "ge_write");
    check("a cutter that does not suit is refused", read(os) === text);
    press("ge_find", "ge_write");
    text = read(os);
    check("FIND A CUTTER takes T8 for straight teeth", /T8 M6/.test(text) && /J0\.0000/.test(text), text.split("\n").filter((l) => /M6|M86/.test(l)).join(" / "));
    // Left, 21 degrees, and the teeth inside too.
    press("ge_f_1", "ge_s_2", "ge_f_5", "ge_s_2", "ge_s_2", "ge_use_1", "ge_write");
    text = read(os);
    check("left-handed outside and right-handed inside in one program", /T6 M6[^]*J-20\.0000[^]*T7 M6[^]*M86 I-61 K1\.000 J8\.0000/.test(text), text.split("\n").filter((l) => /M6|M86/.test(l)).join(" / "));
    // The cutter's own data: one tooth more, and its diameter follows. M86 has to take it.
    const was = os.tool(7, 0).side;
    press("ge_f_14", "ge_s_3", "ge_write");
    text = read(os);
    check("an own cutter is accepted", /T7 M6/.test(text) && was > 0);
    os = await machine(); press = panel(os);
    press("ge_f_10", "ge_s_2", "ge_s_2", "ge_s_2", "ge_s_2", "ge_use_1", "ge_f_10", "ge_s_2", "ge_s_2", "ge_s_2", "ge_write");
    // Speed up the dual-program smoke test via the feed fields.
    for (const set of [0,1]) {
      press("ge_set_"+set, "ge_f_9", "ge_s_4", "ge_s_4", "ge_s_4");
    }
    press("ge_write");
    os.start();
    let s, locks = 0, on = false, ms = 0;
    for (; ms < 300000; ms += 5) { os.step(5); s = os.state(); if (s.sync_on && !on) ++locks; on = !!s.sync_on; if (s.program_state > 5) break; }
    check("the written program cuts both and ends", s.program_state === 6 && locks === 2 && !s.sync_on, `${(ms / 1000).toFixed(0)} s, ${locks} gears ${os.faultText()}`);
  },
  spur: () => cut("spur Z40 M2", { teeth: 40, tool: 8, rpm: 1500, feed: 0.4 }),
  helix: () => cut("Z40 M2 20R, crown", { teeth: 40, helix: 20, tool: 6, rpm: 1500, feed: 0.4, crown: 8 }),
  wobble: () => cut("a table that errs by 5 um", { teeth: 40, tool: 8, rpm: 1500, feed: 0.4, wobble: 5 }),
  left: () => cut("Z37 M2 15L", { teeth: 37, helix: -15, tool: 6, rpm: 1500, feed: 0.4 }),
  ring: () => cut("ring Z61 M1, crown", { teeth: -61, tool: 7, rpm: 3000, feed: 0.4, crown: 5 }),
  ringhelix: () => cut("ring Z67 M1 10L", { teeth: -67, helix: -10, tool: 7, rpm: 3000, feed: 0.4 }),
  async alarms() {
    const gear = "T8 M6\nM86 I40 K2\nM87 Z-12 R0 S600 F0.4 P2\nM88";
    for (const [name, text, want] of [
      ["M87 without M86", "T8 M6\nM87 Z-12 R0 S600 F0.4", "M86 first"],
      ["a mill for a cutter", "T1 M6\nM86 I40 K2", "no skiving cutter"],
      ["another module", "T8 M6\nM86 I40 K1", "another module"],
      ["cutter and gear with no angle between them", "T6 M6\nM86 I40 K2", "cross at"],
      ["too fast for the table", "T8 M6\nM86 I20 K2\nM87 Z-12 R0 S4000 F0.4", "table can follow"],
      ["a tool change while locked", "T8 M6\nM86 I40 K2\nT1 M6", "M88 first"],
      ["C while locked", "T8 M6\nM86 I40 K2\nG0 C10", "C is turning"],
    ]) {
      const os = await machine(), s = run(os, text);
      const said = os.faultText();
      os.step(3000);
      const t = os.state();
      check(name, s.program_state === 7 && said.includes(want), said);
      check(`  and the table is free again`, !t.sync_on && !t.table_turning && !t.changer_crash);
    }
    for (const [name, spoil, want] of [
      ["the table hangs behind", (os) => os.x.sim_test_table_lag(4000), "out of step"],
      ["the table's encoder is silent", (os) => os.x.sim_test_ring(0), "encoder does not answer"],
      ["E-STOP in the cut", (os) => os.estop(), "E-STOP"],
    ]) {
      const os = await machine();
      let since = -1, worst = 0, at = 0;
      const s = run(os, gear, (q, ms) => {
        if (since < 0 && q.gear_step >= 5 && q.sync_on && Math.abs(q.spindle_rpm) === 600) { if (++at > 200) { since = ms; spoil(os); } }
      });
      const said = name.startsWith("E-STOP") ? (s.estop ? "E-STOP" : "") : os.faultText();
      // They brake: do the encoders still show the ratio of the teeth, 17 to 40?
      const angle = (q) => q.enc_c / q.cpr_c + q.enc_s / q.cpr_s * 17 / 40, from = angle(s);
      for (let i = 0; i < 6000; ++i) { os.step(0.5); worst = Math.max(worst, Math.abs(angle(os.state()) - from) * 360); }
      const t = os.state();
      check(name, since > 0 && s.program_state >= 6 && said.includes(want), said);
      check("  everything stands, the lock is off", !t.sync_on && t.spindle_rpm === 0 && t.table_rpm === 0);
      check("  and the two stayed together until they stood", worst < (name.includes("hangs") ? 0.12 : 0.05), `${worst.toFixed(4)} degrees apart at most`);
    }
  },
};
(async () => {
  const names = process.argv.slice(2);
  for (const n of names.length ? names : Object.keys(parts)) await parts[n]();
  console.log(failed ? `${failed} failed` : "all passed");
  process.exitCode = failed ? 1 : 0;
})().catch((e) => { console.error(e); process.exitCode = 1; });
