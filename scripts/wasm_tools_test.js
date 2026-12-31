#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Tests the tool changer, the tool setter and the table as a lathe spindle of the
// simulated machine. Its chain, arm, clamp and setter know nothing of the control's
// plans: a step in the wrong order is a crash code. Parts run on their own:
// Usage: node scripts/wasm_tools_test.js [change|arm|wide|picked|teach|by_hand|pot|jaws|life|stops|stops2|measure1|measure2|measure3|laser|pin|cycles1|cycles2|turning|lock|alarms|health|health2 ...]
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const MiniOS = require(path.join(root, "machines", "minios.js"));
const Tools = require(path.join(root, "machines", "sim_tools.js"));
const wasm = fs.readFileSync(path.join(root, "build", "wasm", "miniOS.wasm"));
let failed = 0;
function check(name, ok, detail) {
  if (!ok) ++failed;
  console.log(`${ok ? "PASS" : "FAIL"}  ${name}${detail !== undefined ? "  " + detail : ""}`);
}
async function machine() {
  const os = await MiniOS.load(wasm, () => {});
  os.reset(); os.step(800);
  return os;
}
/** Runs a program to its end, or until each(state) returns false. */
function run(os, text, each, limitS = 90) {
  if (!os.loadProgram(`G90 G17 G54 G94\n${text}\nM30\n`)) throw new Error("program not loaded");
  os.start();
  let s;
  for (let ms = 0; ms < limitS * 1000; ms += 2) {
    os.step(2); s = os.state();
    if (each && each(s, ms) === false) break;
    if (s.program_state === 6 || s.program_state === 7) break;
  }
  return s;
}
const row = (os, n) => {                                     // the tool table, mm
  const [length, radius, reach, measured, corner, width, wear] = new Int32Array(os.x.memory.buffer, os.x.sim_test_offset(n), 7);
  return { length: length / 1e4, radius: radius / 1e4, reach: reach / 1e4, measured, corner: corner / 1e4, width: width / 1e4, wear: wear / 1e4 };
};

/** Presses buttons of the panel by their names, as long as each wants. */
function panel(os) {
  const at = new Map();
  for (const line of fs.readFileSync(path.join(root, "devices", "embedded_ui.tsv"), "utf8").split(/\r?\n/)) {
    const w = Object.fromEntries(line.split("\t").slice(1).map((f) => [f.slice(0, f.indexOf("=")), f.slice(f.indexOf("=") + 1)]));
    if (line.startsWith("button") && w.id) at.set(w.id, [+w.x + w.w / 2, +w.y + w.h / 2, +(w.hold || 0)]);
  }
  let crash = 0;
  const tap = (x, y, hold = 0) => { os.touch(Math.round(x), Math.round(y), true); os.step(hold + 120); os.touch(Math.round(x), Math.round(y), false); os.step(250); };
  tap(840, 1846); tap(540, 1660);                            // OFFSETS, then the pages with the tabs
  return (...ids) => { for (const id of ids) { if (!at.has(id)) throw new Error(`no button ${id}`); tap(...at.get(id)); const c = os.state().changer_crash; if (c !== crash) check(`crash ${c} after ${id}`, false, `arm ${angle(os).toFixed(2)}`); crash = c; } };
}
const angle = (os) => { const s = os.state(); return s.enc_arm / s.cpr_arm * 360 / Tools.CHANGER.gear; };
const POCKETS = Tools.CHANGER.pockets, pocketAt = (s) => ((Math.round(s.enc_chain / s.cpr_chain / Tools.CHANGER.turns) % POCKETS) + POCKETS) % POCKETS + 1;

const WIDE = Tools.pockets.findIndex((q) => q && Tools.library[q.id].radius * 2 > Tools.CHANGER.wide) + 1;

const parts = {
  // The beam: coolant in it, calibrating it, and a cutter that is not what the table says.
  async laser() {
    let os = await machine();
    let wet = false;
    let s = run(os, "M7\nM8\nT17 M6\nM37", q => { if (q.shutter && (q.coolant & 3)) wet = true; });
    check("M6 cancels mist and flood before screen travel", !wet && s.program_state === 6 && row(os,17).measured, os.faultText());
    os = await machine();
    s = run(os, "T17 M6\nM8\nM37");
    check("coolant blocks the beam: M37 is refused", s.program_state === 7 && /M9 first/.test(os.faultText()), os.faultText());
    os = await machine();
    s = run(os, "M8\nM9\nT17 M6\nM37\nM38");
    check("after M9 it measures, and M38 agrees", s.program_state === 6 && row(os, 17).measured, os.faultText());
    os = await machine();
    s = run(os, "T15 M6\nM37 P3\nT4 M6\nM37");
    const real = os.tool(4, 0), got = row(os, 4);
    check("calibrated with the pin, T4 is still right", s.program_state === 6 && Math.abs(got.length - real.length) < 0.003 && Math.abs(got.radius - real.side) < 0.003,
      `length ${got.length} (${real.length}), radius ${got.radius} (${real.side}) ${os.faultText()}`);
  },
  // The beam is not where the drawing has it: the pin of 6.0000 mm finds it, nothing else may.
  async pin() {
    const os = await machine(), PIN = 15, close = (a, b, d = 0.002) => Math.abs(a - b) < d;
    const off = (t) => { const real = os.tool(t, 0), got = row(os, t); return { length: got.length - real.length, radius: got.radius - real.side }; };
    const said = (s) => `state ${s.program_state} ${os.faultText()}`, mm = (o) => `length ${o.length.toFixed(4)}, radius ${o.radius.toFixed(4)} off`;
    check("the pin has the sizes of its certificate", row(os, PIN).radius === 3 && row(os, PIN).measured && os.tool(PIN, 0).side === 3);
    os.x.sim_setter(35, -48);
    let s = run(os, "T4 M6\nM37");
    check("a beam that moved spoils a length by as much", s.program_state === 6 && close(off(4).length, -0.048), mm(off(4)));
    s = run(os, "M37 P3");
    check("an end mill may not calibrate it", s.program_state === 7 && /calibration pin/.test(os.faultText()), said(s));
    s = run(os, `T${PIN} M6\nM37`);
    check("and the pin is not measured like a tool", s.program_state === 7 && /P3 or P7/.test(os.faultText()), said(s));
    s = run(os, "M38 P3");
    check("M38 P3 says that the beam moved, and leaves it", s.program_state === 7 && /off by -0.04/.test(os.faultText()), said(s));
    s = run(os, "M37 P3\nM38 P3 Q0.002");
    check("M37 P3 finds it, and M38 P3 agrees", s.program_state === 6 && !s.changer_crash, said(s));
    s = run(os, "T4 M6\nM37");
    check("then T4 is right in length and diameter", s.program_state === 6 && close(off(4).length, 0) && close(off(4).radius, 0), mm(off(4)));
    // Warm: the spindle grew by 20 um, which looks like a beam that rose.
    os.x.sim_setter(35, -28);
    s = run(os, `T${PIN} M6\nM38 P7`);
    check("M38 P7 sees 20 um more", s.program_state === 7 && /off by 0.0[12]/.test(os.faultText()), said(s));
    s = run(os, "M37 P7\nM38 P7 Q0.002\nT4 M6\nM37");
    check("M37 P7 puts the height right", s.program_state === 6 && close(off(4).length, 0) && close(off(4).radius, 0), `${mm(off(4))} ${said(s)}`);
    // On the panel: one button brings the pin and does it.
    os.x.sim_setter(35, 12);
    const press = panel(os);
    press("nav_dashboard", "dash_mode_mdi", "nav_offsets", "offsets_tools_btn", "ttab_changer", "ac_height");
    for (let ms = 0, idle = 0; ms < 90000 && idle < 40; ms += 50) { os.step(50); const q = os.state(); idle = q.tool_held === PIN && q.setter_state === 0 && !q.changer_state && q.spindle_rpm === 0 && q.pos_z > 3250000 ? idle + 1 : 0; }
    s = run(os, "M38 P7 Q0.002");
    check("HEIGHT ONLY on the panel does the same", s.program_state === 6 && s.tool_held === PIN && !s.changer_crash, said(s));
  },
  // One size at a time, for tools that only cut turning round.
  async cycles1() {
    const os = await machine(), named = (n) => Tools.library.findIndex((t) => t.name === n);
    const near = (a, b, by = 0.003) => Math.abs(a - b) < by, said = () => os.faultText() || undefined;
    let s = run(os, "T4 M6\nM37 P2");
    check("M37 P2 asks for the length first", s.program_state === 7 && /length first/.test(os.faultText()), said());
    os.reset(); os.step(500);
    s = run(os, "M37 P1\nM37 P2\nM38 P2 Q0.01");
    check("P1 then P2 give length and radius", s.program_state === 6 && near(row(os, 4).length, os.tool(4, 0).length) && near(row(os, 4).radius, os.tool(4, 0).side), said());
    s = run(os, "M37 P4\nM38 P4");
    check("P4 finds an end mill sharp", s.program_state === 6 && row(os, 4).corner === 0, said() || row(os, 4).corner);
    s = run(os, "T5 M6\nM37 P4\nM38 P4 Q0.01");
    check("P4 finds the corner of an insert mill", s.program_state === 6 && near(row(os, 5).corner, os.tool(5, 0).corner, 0.01), `${row(os, 5).corner} (${os.tool(5, 0).corner}) ${os.faultText()}`);
    s = run(os, "T11 M6\nM37 P4");
    check("P4 finds the ball of a ball mill", s.program_state === 6 && near(row(os, 11).corner, os.tool(11, 0).corner, 0.01) && near(row(os, 11).radius, os.tool(11, 0).side), `${row(os, 11).corner} (${os.tool(11, 0).corner}) ${os.faultText()}`);
    s = run(os, "T16 M6\nM37 P1\nM37 P2");
    check("P2 finds the diameter of a drill", s.program_state === 6 && near(row(os, 16).radius, os.tool(16, 0).side), `${row(os, 16).radius} (${os.tool(16, 0).side}) ${os.faultText()}`);
    s = run(os, "M37 P4");
    check("a drill has no end radius", s.program_state === 7 && /no end radius/.test(os.faultText()), said());
    os.reset(); os.step(500);
    // Shorter than the table says: worn, then broken off.
    let from = 0, took = 0;
    s = run(os, "M38 P1", (q, ms) => { took = ms; });
    check("M38 P1 is content with a whole drill", s.program_state === 6 && took < 5000, `${took / 1000} s ${os.faultText()}`);
    os.x.sim_test_wear(16, 300);
    s = run(os, "M37 P5 Q0.1");
    check("M37 P5 finds 0.03 mm of wear", s.program_state === 6 && near(row(os, 16).wear, 0.03) && near(row(os, 16).length, os.tool(16, 0).length), `${row(os, 16).wear} ${os.faultText()}`);
    os.x.sim_test_wear(16, 900);
    s = run(os, "M37 P5 Q0.1");
    check("and stops when it is more than Q", s.program_state === 7 && /worn by 0.12/.test(os.faultText()), said());
    os.reset(); os.step(500);
    os.x.sim_test_wear(16, 80000);
    s = run(os, "M38 P1");
    check("M38 P1 finds a drill broken off", s.program_state === 7 && /broken/.test(os.faultText()), said());
    os.reset(); os.step(500);
    s = run(os, "M38 P3");
    check("M38 P3 is refused with a drill", s.program_state === 7 && /only with the calibration pin/.test(os.faultText()), said());
  },
  // The same for tools that stand still.
  async cycles2() {
    const os = await machine(), named = (n) => Tools.library.findIndex((t) => t.name === n);
    const near = (a, b, by = 0.003) => Math.abs(a - b) < by, said = () => os.faultText() || undefined;
    for (const [t, what] of [[21, "0.8 nose"], [23, "35 degree insert"], [28, "round insert"], [22, "boring bar"]]) {
      if (t === 22) { run(os, "T1 M6"); os.x.sim_test_load(22, Tools.library.findIndex((i) => i.code === "C4SCLCR11070-09"), 0); os.step(5); }
      if (t === 23) { os.x.sim_test_load(23, Tools.library.findIndex((i) => i.code === "C4SVJCR27050-16N"), 60); os.step(5); }
      const s = run(os, `T${t} M6\nM37 P4\nM38 P4 Q0.01`), got = row(os, t), real = os.tool(t, 0);
      check(`P4: ${what}`, s.program_state === 6 && near(got.radius, real.corner, 0.01) && near(got.reach, real.side) && near(got.length, real.length), `${got.radius} (${real.corner}), reach ${got.reach} (${real.side}) ${os.faultText()}`);
      if (s.program_state === 7) { os.reset(); os.step(500); }
    }
    run(os, "T1 M6"); os.x.sim_test_load(24, Tools.library.findIndex((i) => i.code === "C4-PSSNR-27042-12"), 60); os.step(5);
    let s = run(os, "T24 M6\nM37 P4");
    check("P4 is refused for a square insert on its corner", s.program_state === 7 && /not with this insert/.test(os.faultText()), said());
    os.reset(); os.step(500);
    for (const [name, what] of [["GROOVE 3", "width of a grooving insert"], ["THREAD E60", "point of a threading insert"], ["COPY D55", ""]]) {
      s = run(os, "T1 M6");
      os.x.sim_test_load(24, named(name), 60); os.step(5);
      s = run(os, what ? "T24 M6\nM37 P6\nM38 P6 Q0.01" : "T24 M6\nM37\nM38 P1");
      const got = row(os, 24), real = os.tool(24, 0);
      check(what ? `P6: ${what}` : "a tool with its tip on the axis", s.program_state === 6 && near(got.width, real.width, 0.005) && near(got.length, real.length), `${got.width} (${real.width}), length ${got.length} (${real.length}) ${os.faultText()}`);
      if (s.program_state === 7) { os.reset(); os.step(500); }
    }
  },
  async change() {
    const os = await machine();
    for (const [n, held] of [[2, 2], [28, 28], [0, 0], [15, 15], [15, 15], [1, 1]]) {
      const initial = os.state();
      let armTravel = 0, feedback = true;
      const s = run(os, `T${n} M6`, q => {
        feedback &&= q.cia_chain === 4 && q.cia_arm === 4 && q.al_chain === 8 && q.al_arm === 8 &&
          !q.bus_fault && q.lrw_wkc === q.lrw_expected && q.lrw_expected === 33;
        armTravel = Math.max(armTravel, Math.abs(q.enc_arm - initial.enc_arm) / q.cpr_arm);
      });
      check(`T${n} magazine drives stay enabled with full WKC`, feedback);
      if (n === 2) {
        const turns = Math.abs(s.enc_chain - initial.enc_chain) / s.cpr_chain;
        const park = Math.abs(s.enc_arm - initial.enc_arm) / s.cpr_arm;
        check("one pocket is three motor turns", Math.abs(turns - 3) < .001, turns.toFixed(5));
        check("arm reaches 270 degrees then parks at 180", Math.abs(armTravel - 15) < .001 && Math.abs(park - 10) < .001);
      }
      check(`T${n} M6`, s.program_state === 6 && s.tool_held === held && !s.changer_crash && !s.clamp_open && !s.shutter, `${s.tool_held} in the spindle, crash ${s.changer_crash}`);
    }
    let s = run(os, "T1 M6\nS3000 M3\nG4 P1000\nT5 M6");
    check("a change stops the spindle first", s.program_state === 6 && s.tool_held === 5 && !s.changer_crash && s.spindle_rpm === 0);
    // From the library into the pocket, but not into the one whose tool is out.
    const id = Tools.library.findIndex((t) => t.code === "C4SVQBR15080-11");
    check("no other tool for the one in the spindle", !os.x.sim_test_load(5, id, 0));
    check("a tool too long for the magazine is refused", !os.x.sim_test_load(9, Tools.library.findIndex((t) => t.name === "RMP400 PROBE"), 60));
    check("a library tool goes into a pocket", !!os.x.sim_test_load(9, id, 40) && Math.abs(row(os, 9).length - (80 + 40 - 120)) < 1e-3 && Math.abs(row(os, 9).reach - 15) < 1e-3);
    s = run(os, "T9 M6\nM37");
    const real = os.tool(9, 0);
    check("and is measured there", s.program_state === 6 && real.id === id && Math.abs(row(os, 9).length - real.length) < 0.003 && Math.abs(row(os, 9).reach - real.side) < 0.003,
      `${row(os, 9).length} ${row(os, 9).reach}, really ${real.length} ${real.side}`);
  },
  // Tools change places in the chain, and the next one comes round while the machine cuts.
  async arm() {
    const os = await machine();
    let s = os.state(), now = 1, bad = [], seed = 7;
    const there = Tools.pockets.flatMap((q, i) => (q ? [i + 1] : [])), home = WIDE;
    for (let i = 0; i < 14; ++i) {
      seed = (seed * 1103515245 + 12345) % 2147483648;
      const to = i === 6 ? 0 : i === 9 ? WIDE : there[(seed >> 8) % there.length], at = [...s.pockets].indexOf(to) + 1;
      s = run(os, `T${to} M6`);
      const all = [...s.pockets, s.tool_held].filter((t) => t).sort((p, q) => p - q);
      if (s.program_state !== 6 || s.tool_held !== to || s.changer_crash || String(all) !== String(there)) bad.push(`T${to}: ${s.tool_held}, crash ${s.changer_crash}, ${os.faultText()}`);
      // The old tool is in the pocket of the new one, unless one of the two is too wide for that.
      if (s.pockets[home - 2] || s.pockets[home] || (to !== WIDE && s.pockets[home - 1] !== WIDE)) bad.push(`after T${to} the wide tool has a neighbour, or no pocket of its own`);
      if (to && now && to !== now && to !== WIDE && now !== WIDE && s.pockets[at - 1] !== now) bad.push(`T${now} is not in pocket ${at}`);
      now = to;
    }
    check("14 changes at random: every tool is where the list says", !bad.length, bad.join("; ") || undefined);
    let from = 0, whole = 0;
    s = run(os, "T3 M6"); 
    const want = [...s.pockets].indexOf(18) + 1;
    let came = 0;
    s = run(os, "T3 M6\nG0 Z100\nT18\nG4 P4000\nM6", (q, ms) => {
      if (q.program_line < 6 || q.changer_state !== 1) return;
      if (!from) { from = ms; came = pocketAt(q); }
      whole = ms - from;
    });
    check("a T on its own brings the pocket round while the program goes on", came === want, `pocket ${came} of ${want}`);
    check("and the M6 after it takes that tool", s.program_state === 6 && s.tool_held === 18 && !s.changer_crash, `change took ${(whole / 1000).toFixed(1)} s ${os.faultText()}`);
  },
  // The face mill of 80 mm: nothing stands beside it, and it only ever goes back into its own pocket.
  async wide() {
    const os = await machine(), mill = Tools.pockets[WIDE - 1].id;
    let s = run(os, "T4 M6");
    const home = [...s.pockets].indexOf(0) + 1, own = s.pockets[3] === 1 && home === 1;
    let steps = 0, last = -1, took = 0;
    s = run(os, `T${WIDE} M6`, (q, ms) => { if (q.changer_state === 1) { took = ms; if (q.changer_step !== last) { last = q.changer_step; ++steps; } } });
    check("the face mill comes in, the old tool went to its own pocket first", own && s.program_state === 6 && s.tool_held === WIDE && s.pockets[home - 1] === 4 && !s.pockets[WIDE - 1] && !s.changer_crash,
      `${steps} steps, ${(took / 1000).toFixed(1)} s, crash ${s.changer_crash} ${os.faultText()}`);
    // Y ends before it is past the beam, so only the front is measured: the beam's place counts.
    os.x.sim_setter(20, 0);
    s = run(os, `T15 M6\nM37 P3\nT${WIDE} M6\nM37`);
    const real = os.tool(WIDE, 0);
    check("M37 measures it from one side, once the beam's place is known", s.program_state === 6 && !s.changer_crash && Math.abs(row(os, WIDE).radius - real.side) < 0.005 && Math.abs(row(os, WIDE).length - real.length) < 0.003, `radius ${row(os, WIDE).radius} (${real.side}) ${os.faultText()}`);
    s = run(os, "M38\nM37 P4\nM38 P1");
    check("M38, its end radius, and the quick look for breakage", s.program_state === 6 && Math.abs(row(os, WIDE).corner - real.corner) < 0.01, `${row(os, WIDE).corner} (${real.corner}) ${os.faultText()}`);
    s = run(os, "T7 M6");
    check("and goes back between its two empty pockets", s.program_state === 6 && s.tool_held === 7 && s.pockets[WIDE - 1] === WIDE && !s.pockets[WIDE - 2] && !s.pockets[WIDE] && !s.changer_crash, os.faultText() || undefined);
    // Preloading it brings the pocket of the tool that has to go away first.
    let came = 0;
    s = run(os, `T${WIDE}\nG4 P5000\nM6`, (q) => { if (!came && q.changer_state === 1) came = pocketAt(q); });
    check("its T alone turns the chain to the old tool's pocket", came === 7 && s.program_state === 6 && s.tool_held === WIDE && !s.changer_crash, `pocket ${came} ${os.faultText()}`);
    // Stopped while the new tool is on its way, after the old one is gone.
    s = run(os, "T7 M6");
    let away = false, bad = [];
    for (const step of [2, 5, 8]) {
      const to = os.state().tool_held === 7 ? WIDE : 7;
      away = false; let half = false;
      run(os, `T${to} M6`, (q) => { if (q.changer_step === 12) half = true; if (half && q.changer_step === step) { away = true; return false; } });
      os.estop(); os.step(700); os.reset(); os.step(600);
      const on = os.x.sim_carry_on();
      for (let ms = 0; ms < 20000; ms += 5) { os.step(5); s = os.state(); if (s.changer_state !== 1) break; }
      if (!away || on !== 1 || s.tool_held !== to || s.changer_state !== 0 || s.changer_crash) bad.push(`step ${step}: holds ${s.tool_held} for ${to}, crash ${s.changer_crash}`);
    }
    check("an E-STOP in its second half, and on with it", !bad.length, bad.join("; ") || undefined);
    s = run(os, `T${WIDE - 1} M6`);
    check("there is no tool in the pocket beside it", s.program_state === 7 && /in no pocket/.test(os.faultText()), os.faultText());
    os.reset(); os.step(500);
    // Another one only where the operator has made room.
    run(os, "T1 M6");
    check("a second one is refused beside other tools", !os.x.sim_test_load(10, mill, 0) && Math.abs(row(os, 10).radius - 3) < 0.1);
    // CHANGER page: pocket 9 and pocket 11 at the change place, target T0, the pocket holds nothing.
    const press = panel(os);
    press("ttab_changer");
    for (const n of [9, 11]) {
      press("ac_teach"); for (let k = 0; k < 40 && pocketAt(os.state()) !== n; ++k) { press("ar_hand_1"); os.step(500); }
      press("ar_back"); for (let k = 0; k < 40 && n === 9 && k < 2; ++k) press("ac_minus_1");
      press("ac_teach", "ar_holds", "ar_back");
    }
    s = os.state();
    check("two pockets emptied on the panel", !s.pockets[8] && !s.pockets[10] && s.pockets[9] === 10, `${[...s.pockets].slice(8, 11)}`);
    check("then it goes between them", !!os.x.sim_test_load(10, mill, 0));
    s = run(os, "T10 M6\nT1 M6");
    check("and is changed there", s.program_state === 6 && s.tool_held === 1 && s.pockets[9] === 10 && !s.changer_crash, `crash ${s.changer_crash} ${os.faultText()}`);
    // A probe is no wider than others, but nothing at all may stand there.
    s = run(os, "T9 M6");
    check("a tool taken out of the magazine is not to be had", s.program_state === 7 && /in no pocket/.test(os.faultText()), os.faultText());
  },
  // Picking a line of the table on the panel is for editing: the tool in the spindle counts.
  async picked() {
    const os = await machine();
    let s = run(os, "T5 M6");
    os.touch(840, 1846, true); os.step(120); os.touch(840, 1846, false); os.step(250);
    os.touch(120, 1035, true); os.step(120); os.touch(120, 1035, false); os.step(250);        // the line of T3
    s = run(os, "G43\nG0 Z100");
    check("G43 takes the tool in the spindle, not the line picked", s.program_state === 6 && Math.abs(s.pos_z / 1e4 - 150 - row(os, 5).length) < 0.001 && row(os, 5).length !== row(os, 3).length, `Z ${s.pos_z / 1e4} ${os.faultText()}`);
  },
  // Setting up the arm from the panel: to the tools, a small step, take the angle.
  async teach() {
    const os = await machine(), press = panel(os), C = Tools.CHANGER;
    run(os, "G0 Y0");                                        // out of the arm's way
    press("ttab_changer", "ac_teach", "ar_hand_5");
    check("ARM TO TOOLS is refused with the shutter shut", Math.abs(angle(os)) < 0.05);
    press("ar_hand_8"); os.step(600);
    press("ar_hand_5"); os.step(1500);
    check("then it goes there", Math.abs(angle(os) - C.grip) < 0.01, angle(os).toFixed(3));
    const y = os.state().pos_y;
    let s = run(os, "G0 Y50", null, 3);
    check("no program starts while the arm is out", s.pos_y === y && /not parked/.test(os.faultText()), os.faultText());
    os.reset(); os.step(500);
    press("ar_nudge_4", "ar_teach_1"); os.step(300);
    check("+0.1 moves it by a tenth", Math.abs(angle(os) - C.grip - 0.1) < 0.005, angle(os).toFixed(3));
    for (let i = 0; i < 5; ++i) press("ar_nudge_4", "ar_nudge_5");
    check("no step pushes the tool in the jaw aside", angle(os) < C.grip + 0.26 && !os.state().changer_crash, angle(os).toFixed(3));
    for (let i = 0; i < 12; ++i) press("ar_nudge_0");
    os.step(300);
    const far = angle(os);
    check("back, small steps end 10 degrees from the taught place", far < C.grip - 8 && far >= C.grip - 10.2, far.toFixed(2));
    press("ar_hand_6");
    check("ARM DOWN is refused away from the tools", os.state().arm_low === 0);
    press("ar_hand_4"); os.step(1500);
    check("ARM TO PARK takes it back", Math.abs(angle(os)) < 0.05, angle(os).toFixed(3));
    press("ar_hand_9"); os.step(600);
    let at = 0;
    s = run(os, "T3 M6", (q) => { if (q.changer_step === 6) at = q.enc_arm / q.cpr_arm * 18; });
    check("the next change uses the taught angle", s.program_state === 6 && s.tool_held === 3 && !s.changer_crash && Math.abs(at - C.grip - 0.1) < 0.01, `${at.toFixed(3)} ${os.faultText()}`);
  },
  // A change given up in the middle of the swap, and finished by hand.
  async by_hand() {
    const os = await machine(), press = panel(os);
    const pick = (...ids) => press(...ids);
    let since = -1, s = run(os, "T17 M6", (q, ms) => { if (q.changer_step === 8 && since < 0) since = ms; return since < 0 || ms < since + 150; });
    os.estop(); os.step(700); os.reset(); os.step(600);
    check("stopped half way round with both tools in the arm", s.arm_low === 1000 && os.state().jaw_0 + os.state().jaw_1 === 18, `${angle(os).toFixed(1)} degrees`);
    press("ttab_changer", "ac_give_up", "ac_teach");
    s = run(os, "G0 X10", null, 2);
    check("given up: nothing starts while the arm is out", s.pos_x === s.cmd_x && /not parked/.test(os.faultText()), os.faultText());
    os.reset(); os.step(500);
    press("ar_hand_5"); os.step(1500);
    check("ARM TO TOOLS goes on round", Math.abs(angle(os) - Tools.CHANGER.swap) < 0.01, angle(os).toFixed(3));
    press("ar_hand_7"); os.step(500); press("ar_hand_10"); os.step(400);
    press("ar_hand_4"); os.step(1500); press("ar_hand_9"); os.step(600);
    s = os.state();
    check("up, clamp, park: T17 is in, T1 in its pocket", s.tool_held === 17 && s.pockets[16] === 1 && !s.changer_crash && !s.shutter, `T${s.tool_held}, crash ${s.changer_crash}`);
    // The list still has T17 in that pocket. The number starts at T1.
    press("ar_holds", "ar_back", "ac_plus_1", "ac_plus_0", "ac_plus_0", "ac_plus_0", "ac_plus_0", "ac_plus_0", "ac_plus_0", "ac_declare");
    s = run(os, "T1 M6");
    check("with the list put right, T1 comes back out of it", s.program_state === 6 && s.tool_held === 1 && s.pockets[16] === 17 && !s.changer_crash, `T${s.tool_held} ${os.faultText()}`);
  },
  // What can go wrong with screen feedback or chain alignment.
  async pot() {
    const said = (os) => os.faultText();
    for (const code of ["M7","M8"]) {
      const os = await machine();
      os.x.sim_test_screen(3);
      os.step(20);
      const s = run(os,code);
      check(code+" needs closed feedback",s.program_state===7 && !(s.coolant&3) && /front screen/.test(said(os)),said(os));
    }
    {
      const os = await machine();
      let wet=false;
      const s = run(os,"M7\nM8\nG4 P1000",q=>{
        if((q.coolant&3)===3){wet=true;os.x.sim_test_screen(3);}
      });
      check("lost shut proof cancels wet cut",wet && s.program_state===7 && !(s.coolant&3) && /shut feedback lost/.test(said(os)),said(os));
    }
    for (const [name, how, from, want] of [
      ["front screen stuck", 1, 0, /magazine_open/],
      ["open switch dead", 4, 0, /magazine_open/],
      ["closed switch dead", 3, 0, /front screen must be shut/],
      ["belt skipped", 5, 0, /pocket_in_line/],
      ["open feedback lost during swap", 4, 9, /screen open feedback lost/],
      ["stuck open", 1, 13, /magazine_shut/],
    ]) {
      const os = await machine();
      if (!from) os.x.sim_test_screen(how);
      let s = run(os, "T9 M6", (q) => { if (from && q.changer_step === from - 1) os.x.sim_test_screen(how); }, 25);
      const why = said(os), stopped = s.changer_state === 2 || how === 3;
      check(name, s.program_state === 7 && want.test(why) && stopped && !s.changer_crash, why || `state ${s.program_state}`);
      // Put right, the same change goes on where it was.
      if (how === 3) continue;
      os.x.sim_test_screen(0); os.reset(); os.step(500);
      const on = os.x.sim_carry_on();
      for (let ms = 0; ms < 20000; ms += 5) { os.step(5); if (os.state().changer_state !== 1) break; }
      s = os.state();
      check("  put right, it is finished", on === 1 && s.changer_state === 0 && s.tool_held === 9 && !s.changer_crash, `state ${s.changer_state}, T${s.tool_held}, crash ${s.changer_crash}`);
    }
    // A T on its own turns the chain while the machine works. Screen feedback disagrees: the chain must stop.
    const os = await machine();
    let at = -1, last = 0, still = 0;
    os.loadProgram("G90 G54\nT16\nG4 P6000\nM30\n"); os.start();
    for (let ms = 0; ms < 5000; ms += 2) {
      os.step(2); const s = os.state();
      if (ms === 300) os.x.sim_test_screen(2);
      if (s.enc_chain === last && ms > 600) ++still;
      if (still > 50 && at < 0) at = pocketAt(s);
      last = s.enc_chain;
    }
    check("contradictory screen feedback stops the chain", at > 0 && at !== 16 && !os.state().changer_crash, `stood at pocket ${at}, crash ${os.state().changer_crash}`);
    // Without power the valve stays where it is.
    const b = await machine();
    let since = -1;
    run(b, "T9 M6", (q, ms) => { if (q.changer_step === 7 && since < 0) since = ms; return since < 0 || ms < since + 50; });
    b.estop(); b.step(3000);
    check("E-STOP leaves front screen open with the arm at it", b.state().shutter === 1000 && !b.state().changer_crash, `${b.state().shutter}`);
  },
  // The bolts across the jaws of the arm, and how gently it swings what they hold.
  async jaws() {
    for (const [name, how, from, want] of [
      ["a bolt jams: the arm does not swing", 1, 0, /no arm_locked/],
      ["the switch for the bolts is always on", 3, 0, /arm_locked is on with the arm up/],
      ["the switch goes dead while the arm swaps: it stops", 2, 9, /not locked: no arm_locked/],
      ["conflicting arm limits during swap", 4, 9, /contradictory arm switches/],
      ["loss of withdrawal proof during swap", 5, 9, /arm down feedback lost/],
    ]) {
      const os = await machine();
      if (!from) os.x.sim_test_arm(how);
      let s = run(os, "T9 M6", (q) => { if (from && q.changer_step === from - 1 && angle(os) > 120) os.x.sim_test_arm(how); }, 25);
      const at = angle(os), held = from ? at > 121 && at < 260 : Math.abs(at - Tools.CHANGER.grip) < 0.05;
      check(name, s.program_state === 7 && want.test(os.faultText()) && s.changer_state === 2 && held && !s.changer_crash, `${os.faultText()}, arm at ${at.toFixed(1)}`);
      os.x.sim_test_arm(0); os.reset(); os.step(500);
      const on = os.x.sim_carry_on();
      for (let ms = 0; ms < 20000; ms += 5) { os.step(5); if (os.state().changer_state !== 1) break; }
      s = os.state();
      check("  put right, it is finished", on === 1 && s.changer_state === 0 && s.tool_held === 9 && !s.changer_crash, `state ${s.changer_state}, T${s.tool_held}, crash ${s.changer_crash}`);
    }
    // Every cycle of the half turn: from rest to rest, never over the limits, slow at the end.
    const U = 10000, DT = 0.25e-3;
    const swing = (os, each) => {
      os.loadProgram("G90 G54\nT9 M6\nM30\n"); os.start();
      while (os.state().changer_step !== 8) os.step(1);
      const at = [os.state().cmd_arm / U];
      for (let n = 0; n < 40000 && os.state().changer_step === 8; ++n) { if (each) each(n, at); os.step(0.25); at.push(os.state().cmd_arm / U); }
      const v = at.slice(1).map((q, i) => (q - at[i]) / DT), a = v.slice(40).map((q, i) => (q - v[i]) / DT / 40);    // over 10 ms: one count more or less in a cycle is 1600 degrees/s2
      return { at, v, top: Math.max(...v), up: Math.max(...a), down: Math.min(...a), back: Math.min(...v), time: v.filter((q) => q > 0).length * DT };
    };
    let os = await machine(), m = swing(os);
    const last = m.v.length - 1 - [...m.v].reverse().findIndex((q) => q > 0), slow = m.at.findIndex((q) => q > 269);
    check("the half turn keeps to its speed and acceleration", m.top <= 601 && m.up < 3080 && m.down > -3080 && m.back >= 0, `${m.time.toFixed(3)} s, ${m.top.toFixed(0)} degrees/s, ${m.up.toFixed(0)} and ${m.down.toFixed(0)} degrees/s2`);
    check("the last degree takes its time", (last - slow) * DT > 0.05 && m.v[last - 40] < 1.5, `${((last - slow) * DT * 1000).toFixed(0)} ms, ${m.v[last - 40].toFixed(2)} degrees/s 10 ms before the end`);
    // HOLD in the middle: it comes to rest within its limits, and the rest of the curve follows.
    os = await machine(); let rest = 0;
    m = swing(os, (n, at) => { if (n === 1200) os.hold(); if (n === 4000) { rest = at[at.length - 1]; } if (n === 4400) { check("HOLD stops the arm on its way", at[at.length - 1] === rest && rest > 95 && rest < 265, rest.toFixed(1)); os.start(); } });
    check("and lets it go on", Math.abs(m.at[m.at.length - 1] - 270) < 0.01 && m.back >= 0 && m.down > -3300 && m.up < 3300 && !os.state().changer_crash, `${m.up.toFixed(0)} and ${m.down.toFixed(0)} degrees/s2`);
    // An E-STOP in the first moments, before the arm has any speed: the move must not come back later.
    const woke = [];
    for (const wait of [0, 0.25, 0.5, 1, 2, 4]) {
      os = await machine();
      run(os, "T9 M6", (q) => q.changer_step !== 7);
      while (os.state().changer_step !== 8) os.step(0.25);
      os.step(wait); os.estop(); os.step(1500); os.reset(); os.step(2000);
      if (Math.abs(angle(os) - Tools.CHANGER.grip) > 0.2) woke.push(`${wait} ms: ${angle(os).toFixed(1)}`);
    }
    check("E-STOP as the swing begins: it does not go on by itself after RESET", woke.length === 0, woke.join(", "));
    // E-STOP while it swings two tools: it stands, holds them, and the change goes on.
    os = await machine();
    run(os, "T9 M6", (q) => q.changer_step !== 8 || angle(os) < 170);
    os.estop(); os.step(2000);
    const s = os.state(), a1 = angle(os);
    check("E-STOP in the swing: the tools stay in their jaws", s.jaw_0 && s.jaw_1 && s.arm_bolts === 1000 && !s.changer_crash && a1 < 268, `stood at ${a1.toFixed(1)}`);
  },
  // The third switch of the drawbar: closed on nothing.
  // The sensors of the spindle: what a healthy one says, and what each fault does.
  async health() {
    const os = await machine();
    const more = () => { const [clamps, spring, fresh, turned, fast, peak, place, samples] = new Int32Array(os.x.memory.buffer, os.x.sim_test_health(), 8); return { clamps, spring, fresh, turned, fast, peak, place, samples }; };
    let s = os.state();
    check("a cold spindle has the temperature of its water", [s.spin_front, s.spin_rear, s.spin_winding].every((v) => Math.abs(v - 220) < 10) && !s.spin_held, `${s.spin_front} ${s.spin_rear} ${s.spin_winding}`);
    check("its springs are not known before the clamp has opened", s.spin_springs === 0);
    s = run(os, "T5 M6");
    check("a tool change measures them", s.program_state === 6 && s.spin_springs > 980 && s.spin_springs < 1030, `${s.spin_springs / 10} % at ${more().spring / 10} bar`);
    check("and counts the clamping", more().clamps === 1, `${more().clamps}`);
    check("the drawbar ends where it should on a tool", Math.abs(more().place - 620) <= 10, `${more().place / 100} mm`);
    os.x.sim_test_warm(42, 38, 60);
    let worst = 0;
    s = run(os, "M3 S15000\nG4 P12000", (q) => { worst = Math.max(worst, q.spin_shake); });
    check("at 15,000 rpm it runs quietly and warns of nothing", s.program_state === 6 && worst > 60 && worst < 150 && os.spindleText() === "", `${worst / 100} mm/s, "${os.spindleText()}"`);
    check("the hours count, those over 10,000 rpm too", more().turned >= 11 && more().fast >= 10 && more().fast <= more().turned, `${more().turned} s, ${more().fast} s`);

    // Too hot: held like an open door, and free again when it is cool.
    let at = -1;
    s = run(os, "M3 S6000\nG91 G1 X60 F900", (q, ms) => { if (ms === 2000) os.x.sim_test_warm(75, 40, 60); if (q.spin_held && at < 0) at = ms; return at < 0 || ms < at + 4000; }, 30);
    const x = os.state().enc_x; os.step(1000); s = os.state();
    check("a bearing of 75 degrees stops the axes and the spindle", at > 2000 && at < 4500 && s.hold === 1 && Math.abs(s.enc_x - x) < 100 && Math.abs(s.spindle_rpm) < 3, `${at} ms, ${os.spindleText()}`);
    check("and says why", /FRONT BEARINGS TOO HOT/.test(os.spindleText()));
    os.start(); os.step(1000);
    check("START is refused while it is hot", os.state().hold === 1);
    os.x.sim_test_warm(58, 40, 60); os.step(1500);
    check("just below the warning it is still held", os.state().spin_held === 1);
    os.x.sim_test_warm(45, 40, 60); os.step(1500);
    check("cool, it is free, but nothing moves by itself", os.state().spin_held === 0 && os.state().hold === 1);
    os.start();
    for (let i = 0; i < 40 && os.state().program_state !== 6; ++i) os.step(500);
    check("START goes on to the end", os.state().program_state === 6, `state ${os.state().program_state} ${os.faultText()}`);

    // Hot before the program begins.
    os.x.sim_test_warm(30, 30, 165); os.step(1500);
    s = run(os, "T9 M6", null, 5);
    check("nothing starts with a hot motor", s.program_state !== 6 && os.state().tool_held === 5 && /MOTOR TOO HOT/.test(os.spindleText()), os.spindleText());
  },
  async health2() {
    let os = await machine();
    os.spindleFault(3);
    let s = run(os, "M3 S6000\nG4 P2000\nS12000\nG91 G1 X60 F900", (q, ms) => !q.spin_held, 30);
    const rpm = Math.abs(s.spindle_rpm);
    os.step(4000); s = os.state();
    check("out of balance: it stops on its way to 12,000 rpm", s.spin_held === 1 && rpm > 6000 && s.spindle_rpm === 0 && /SHOOK/.test(os.spindleText()), `${rpm} rpm, ${os.spindleText()}`);
    os.start(); os.step(1000);
    check("standing still is no proof that it is well", os.state().spin_held === 1);
    os.reset(); os.step(1500);
    check("after RESET it may be tried again", os.state().spin_held === 0 && !/SHOOK/.test(os.spindleText()), os.spindleText());
    os.spindleFault(0);
    s = run(os, "M3 S12000\nG4 P4000");
    check("and runs when it is balanced", s.program_state === 6 && !s.spin_held, os.faultText());

    os = await machine();
    os.spindleFault(4);
    s = run(os, "T5 M6");
    check("weak springs warn and do not stop", s.program_state === 6 && s.spin_springs < 800 && !s.spin_held && /SPRINGS AT 7\d %/.test(os.spindleText()), os.spindleText());
    os.spindleFault(0);
    const press = panel(os);
    press("nav_service", "stab_spindle", "sph_springs");
    s = run(os, "T9 M6");
    check("NEW SPRINGS: the next change is their 100 %", s.program_state === 6 && s.spin_springs === 1000 && os.spindleText() === "", `${s.spin_springs / 10} % ${os.spindleText()}`);
    check("and their clampings count from zero", new Int32Array(os.x.memory.buffer, os.x.sim_test_health(), 1)[0] === 1);
    run(os, "M3 S3000\nG4 P3000");
    const turned = () => new Int32Array(os.x.memory.buffer, os.x.sim_test_health(), 8)[3], some = turned();
    press("sph_bearings", "sph_peaks");
    check("NEW BEARINGS sets the hours to zero", some >= 3 && turned() === 0, `${some} s, ${turned()} s`);

    os.spindleFault(5); os.step(1000);
    check("a drawbar that stops short is seen", /DRAWBAR STOPS SHORT/.test(os.spindleText()) && !os.state().spin_held, os.spindleText());
    os.spindleFault(6); os.step(1000);
    s = run(os, "M3 S3000\nG4 P1500");
    check("a broken sensor warns and does not stop", s.program_state === 6 && /FRONT BEARINGS: THE SENSOR GIVES NO SENSE/.test(os.spindleText()), os.spindleText());
    os.spindleFault(1); os.step(100); os.x.sim_test_warm(59, 40, 60);
    s = run(os, "M3 S12000\nG4 P60000");
    check("without water it warns while the program goes on", s.program_state === 6 && /WARM/.test(os.spindleText()), os.spindleText());
  },
  async clamp() {
    const os = await machine();
    let s = run(os, "T5 M6");
    check("a change with a tool in the pocket", s.program_state === 6 && s.tool_held === 5 && s.tool_known === 1 && !s.clamp_open, os.faultText());
    os.x.sim_test_lose(9);
    s = run(os, "T9 M6");
    check("an empty pocket: the change stops at the clamp", s.program_state === 7 && /there is no tool/.test(os.faultText()) && !s.changer_crash, os.faultText() || `state ${s.program_state}`);
    const b = await machine();
    s = run(b, "M3 S2000\nG91 G1 X60 F600", (q, ms) => { if (ms === 1500) b.x.sim_test_lose(0); }, 25);
    const x = s.enc_x; b.step(3000); const after = b.state();
    check("a tool that comes out stops spindle and axes", s.program_state === 7 && /T1 is gone/.test(b.faultText()) && after.spindle_rpm === 0 && Math.abs(after.enc_x - x) < 2e6, b.faultText() || `state ${s.program_state}`);
    check("and nobody pretends to know what is in it", after.tool_known === 0);
    b.reset(); b.step(500);
    s = run(b, "T5 M6");
    check("so M6 waits until somebody says so", s.program_state === 7 && !s.changer_crash, b.faultText());
  },
  // Hours, the limit, and the wear that comes off the size between cuts.
  async life() {
    const near = (a, b, by = 0.0001) => Math.abs(a - b) < by;
    let os = await machine(), s = run(os, "T4 M6\nG43 H4\nG0 X-50 Y0\nG0 Z150\nM3 S3000\nG1 X50 F1000\nG0 X-50\nG1 X50 F1000\nM5\nG1 X-50 F1000\nG4 P3000");
    const used = os.x.sim_test_used(4);
    check("only feeding with the spindle on counts", s.program_state === 6 && used >= 11 && used <= 13, `${used} s of two cuts of 6 s ${os.faultText()}`);
    s = run(os, "T21 M6\nM19\nM3 S300 P2\nG0 X40\nG1 X10 F300\nM5 P2");
    check("a turning tool counts while the table turns", s.program_state === 6 && os.x.sim_test_used(21) >= 5 && os.x.sim_test_used(21) <= 7, `${os.x.sim_test_used(21)} s ${os.faultText()}`);
    // Half of 100 h, 10 um less by then: 5 um, and only when no program runs.
    os = await machine();
    const before = row(os, 4), turn = row(os, 21);
    os.x.sim_test_life(4, 50 * 3600, 100, -10, -20);
    os.x.sim_test_life(21, 50 * 3600, 100, -10, 0);
    os.step(1500);
    let now = row(os, 4);
    check("after half the hours half the wear is off", near(now.radius, before.radius - 0.005) && near(now.length, before.length - 0.01), `radius ${before.radius} to ${now.radius}, length ${before.length} to ${now.length}`);
    check("of a turning tool it is the reach", near(row(os, 21).reach, turn.reach - 0.005) && row(os, 21).radius === turn.radius, `${turn.reach} to ${row(os, 21).reach}`);
    os.step(5000);
    check("and it is taken off once", near(row(os, 4).radius, now.radius));
    // Not while a program cuts with it; at the next change.
    s = run(os, "T4 M6\nG4 P500\nT5 M6\nT4 M6", (q, ms) => {
      if (q.program_line === 3 && ms % 100 === 0) os.x.sim_test_life(4, 100 * 3600, 100, -10, -20);
    });
    now = row(os, 4);
    check("the next change of tools takes the rest", s.program_state === 6 && near(now.radius, before.radius - 0.01), `${now.radius} ${os.faultText()}`);
    // The laser says what is true: from there the wear starts at nothing.
    s = run(os, "T4 M6\nM37");
    const real = os.tool(4, 0);
    os.step(3000); now = row(os, 4);
    check("measured, the size is the measured one", s.program_state === 6 && near(now.radius, real.side, 0.003) && near(now.length, real.length, 0.003), `${now.radius} (${real.side}) ${os.faultText()}`);
    os.x.sim_test_life(4, 150 * 3600, 100, -10, -20); os.step(1500);
    check("and wears on from there", near(row(os, 4).radius, now.radius - 0.005, 0.00015) && near(row(os, 4).length, now.length - 0.01, 0.00015), `${now.radius} to ${row(os, 4).radius}`);
    // A saved setup must not take the wear off twice.
    const kept = row(os, 4);
    os.x.sim_test_setup(1); os.x.sim_test_setup(0); os.step(3000);
    check("saved and loaded, it is still the same size", near(row(os, 4).radius, kept.radius) && near(row(os, 4).length, kept.length), `${kept.radius} ${row(os, 4).radius}, ${kept.length} ${row(os, 4).length}`);
    const wasm_ = run(os, "T4 M6\nM37 P5");
    check("M37 P5 finds the wear, not what was expected of it", wasm_.program_state === 6 && Math.abs(row(os, 4).wear) < 0.004, `${row(os, 4).wear} ${os.faultText()}`);
    // From the panel: 100 hours, 10 um less on the radius.
    os = await machine();
    const press = panel(os), r5 = row(os, 5);
    press("ttab_pockets", "pk_pot_4", "pk_by_5", "pk_by_5", "pk_field_1", "pk_by_1");
    s = os.state();
    const life = () => new Int32Array(os.x.memory.buffer, os.x.sim_test_lifeline(5), 4);
    check("set on the page POCKETS", life()[1] === 100 && life()[2] === -10, [...life()].join(" "));
    os.x.sim_test_life(5, 100 * 3600, 100, -10, 0); os.step(1500);
    check("at its limit the size has lost all of it", near(row(os, 5).radius, r5.radius - 0.01), `${row(os, 5).radius}`);
    press("pk_do_3");
    check("NEW EDGE: 0 hours, the old size, not measured", life()[0] === 0 && near(row(os, 5).radius, r5.radius) && !row(os, 5).measured, `${life()[0]} s, ${row(os, 5).radius}`);
  },
  stops: () => stops(1, 7), stops2: () => stops(8, 14),
  measure1: () => measure(0), measure2: () => measure(1), measure3: () => measure(2),
  async turning() {
    const os = await machine();
    let s = run(os, "T21 M6"), bad = [];
    for (let k = 0; k < 16; ++k) {
      s = run(os, `M19 R${k * 22.5}`);
      const turns = os.state().enc_s / os.state().cpr_s, deg = ((turns % 1) + 1) % 1 * 360, off = Math.abs(((deg - k * 22.5 + 540) % 360) - 180);
      if (s.program_state !== 6 || s.lock_mdeg !== k * 22500 || off > 0.05) bad.push(`${k * 22.5}: ${deg.toFixed(3)}`);
    }
    check("M19 locks at each of the 16 positions", bad.length === 0, bad.join(" ") || undefined);
    // A one-rpm minimum every 250 us would turn this into a 0.75 s ramp.
    let start, full, enc, measured = 0, peak = 0;
    s = run(os, "M19\nG97 M3 P2 S3000\nG4 P1000\nM5 P2", (q, ms) => {
      if (!q.table_turning || q.table_rpm < 1) return;
      start ??= ms;
      if (q.table_rpm === 3000 && full === undefined) { full = ms; enc = q.enc_c; }
      if (ms === full + 200) measured = ((q.enc_c - enc) | 0) * 300 / q.cpr_c;
      peak = Math.max(peak, Math.abs(q.trq_c) * .0142);
    });
    check("C reaches 3000 rpm at 250 rpm/s", s.program_state === 6 && Math.abs(full-start-12000) < 20 &&
      Math.abs(measured-3000) < 1, (full-start)+" ms, "+measured+" rpm at encoder");
    check("C acceleration fits QTR planning torque", peak > 6.5 && peak < 7, peak.toFixed(2)+" Nm");
    // 120 m/min at the edge, 0.2 mm per turn, no faster than 500 rpm.
    let worst = 0, feed = 0, n = 0, top = 0, last = null;
    s = run(os, "M19\nG43 H21\nG50 S500\nG96 S120 M3 P2\nG0 X60 Y0\nG0 Z20\nG95 G1 X10 F0.2\nG97 S200\nM5", (q) => {
      top = Math.max(top, Math.abs(q.table_rpm));
      const x = (q.cmd_x / 1e4) - row(os, 21).reach;
      if (last && q.program_line === 8 && x < 58 && x > 45 && q.queued <= 1) {
        const want = 120000 / (2 * Math.PI * x);
        worst = Math.max(worst, Math.abs(q.table_rpm - want) / want);
        feed += (last - x) / 0.002 * 60 / q.table_rpm; ++n;
      }
      last = x;
    });
    check("G96 keeps the speed at the edge", s.program_state === 6 && n > 100 && worst < 0.02, `${(worst * 100).toFixed(2)} % off at worst, ${n} samples`);
    check("G95 feeds per turn of the table", Math.abs(feed / n - 0.2) < 0.004, `${(feed / n).toFixed(4)} mm`);
    check("G50 limits the speed", top <= 501 && top >= 495, `${top} rpm`);
    check("M5 makes the table an axis again", !s.table_turning && s.table_rpm === 0);
    s = run(os, "G49 G94\nG0 C90");
    const c = os.state().pos_c / 1e4;
    check("C positions after turning", s.program_state === 6 && Math.abs(((c - 90 + 540) % 360) - 180) < 0.001, `${c}`);
    s = run(os, "T21 M6\nM19\nM4 S300 P2\nG4 P500", (q) => q.program_line < 6 || q.table_rpm > -299);
    os.estop(); os.step(1500); s = os.state();
    check("E-STOP stops the table", s.table_rpm === 0 && s.estop === 1);
    os.reset(); os.step(500);
  },
  // The ring that holds the spindle for turning: down for M19, up before anything turns.
  async lock() {
    const os = await machine(), said = () => os.faultText() || undefined;
    const settle = (ms) => { os.step(ms); return os.state(); };
    const again = () => { os.reset(); return settle(2500); };
    const turns = "T21 M6\nM19\nG43 H21\nM3 S300 P2\nG0 X60 Y0\nG0 Z20\nG1 X50 F200\nG1 X20 F60\n";
    let s = os.state();
    check("the lock is open after switching on", s.lock_state === 0 && s.lock_ring === 0);
    let early = false;
    s = run(os, "T21 M6\nM19 R45", (q) => { early = early || (q.program_state === 6 && q.lock_ring < 1000); });
    check("M19 ends with the ring right down", s.program_state === 6 && s.lock_ring === 1000 && s.lock_state === 3 && !early, said());
    const pull = Math.abs((s.cmd_s - s.pos_s));
    check("the motor does not pull at the teeth", pull <= 1 && !settle(1000).changer_crash, `${pull}`);
    s = run(os, "M19 R90");
    check("another angle: up, round and down again", s.program_state === 6 && s.lock_mdeg === 90000 && s.lock_ring === 1000 && !s.changer_crash, said());
    s = run(os, "M18");
    check("M18 lifts it", s.program_state === 6 && s.lock_ring === 0 && s.lock_state === 0, said());
    let turned = false;
    s = run(os, "M19\nT1 M6\nM19\nM3 S2000\nG4 P500\nM5", (q) => { turned = turned || (Math.abs(q.spindle_rpm) > 1 && q.lock_ring > 0); });
    check("M6 and M3 lift it first", s.program_state === 6 && !turned && !s.changer_crash && settle(3000).spindle_rpm === 0, said() || `${s.program_state} ${turned} ${s.changer_crash}`);
    s = run(os, "M3 S3000\nG4 P300\nM19\nM18");
    check("M19 stops a spindle that turns, then locks", s.program_state === 6 && !s.changer_crash, said());
    s = run(os, "T21 M6\nM37\nT17 M6\nM37");
    check("the tool setter locks and unlocks by itself", s.program_state === 6 && !s.changer_crash && s.lock_ring === 0, said());

    s = run(os, "T21 M6\nM18\nG43 H21\nM3 S300 P2\nG0 X60 Y0\nG0 Z20\nG1 X50 F200");
    check("no turning without the lock", s.program_state === 7 && /M19/.test(os.faultText()), said());
    again();
    // The oil goes while the tool cuts.
    s = run(os, turns, (q) => { if (q.program_line >= 9 && q.queued === 0) { os.x.sim_test_lock(2); return q.program_state !== 7; } });
    const x = s.pos_x; s = settle(1500);
    check("the lock lets go in the cut: everything stops", s.program_state === 7 && /let go/.test(os.faultText()) && s.table_rpm === 0 && Math.abs(s.pos_x - x) < 20000, said());
    os.x.sim_test_lock(0); s = again();
    check("after RESET it is open and the spindle may turn", s.lock_state === 0 && run(os, "T1 M6\nM3 S500\nG4 P200").program_state === 6, said());
    // Stuck, up and down.
    os.x.sim_test_lock(1);
    s = run(os, "M19 R0");
    check("a ring that does not come down is an alarm", s.program_state === 7 && /M19: no spindle_locked/.test(os.faultText()), said());
    os.x.sim_test_lock(0); again();
    s = run(os, "M19 R0"); os.x.sim_test_lock(1);
    s = run(os, "M3 S500\nG4 P300");
    check("a ring that stays down keeps the spindle still", s.program_state === 7 && /M3: no spindle_unlocked/.test(os.faultText()) && s.spindle_rpm === 0 && !s.changer_crash, said());
    s = again();
    check("and still after a RESET", s.lock_state === 5 && run(os, "M3 S500\nG4 P300").spindle_rpm === 0 && !os.state().changer_crash, said());
    os.x.sim_test_lock(0); s = again();
    check("until it is free", s.lock_state === 0, `${s.lock_state}`);
    // E-STOP in the cut: the tool is held until the table stands.
    let least = 1000;
    run(os, turns, (q) => q.program_line < 9);
    os.estop();
    for (let i = 0; i < 1500; ++i) { os.step(1); s = os.state(); if (Math.abs(s.table_rpm) > 0) least = Math.min(least, s.lock_ring); }
    check("E-STOP keeps the tool locked", least === 1000 && s.lock_ring === 1000 && s.estop === 1);
    s = again();
    check("and so does RESET", s.lock_ring === 1000 && !s.changer_crash);
    s = run(os, turns + "M5");
    check("M19 locks it anew", s.program_state === 6 && !s.changer_crash, said());
  },
  async alarms() {
    const os = await machine();
    for (const [name, text, want] of [
      ["M19 between positions", "M19 R10", "multiple of 22.5"],
      ["a tool in no pocket", "T31 M6", "pocket"],
      ["M3 with a turning tool", "T21 M6\nM3 S500", "turning tool"],
      ["faster than the table can", "T21 M6\nM19\nM3 S3100 P2", "at most"],
      ["C while the table turns", "T21 M6\nM19\nM3 S100 P2\nG0 C10", "C is turning"],
      ["a tool change while the table turns", "T21 M6\nM19\nM3 S100 P2\nT1 M6", "table"],
      ["M38 finds a wrong length", "T4 M6\nM38 Q0.01", "broken"],
      ["and is content after M37", "T4 M6\nM37\nM38 Q0.01", ""],
    ]) {
      const s = run(os, text), said = os.faultText();
      check(name, want ? s.program_state === 7 && said.includes(want) : s.program_state === 6, said || undefined);
      if (s.program_state === 7) { os.reset(); os.step(1500); }
      check(`  nothing hit, table at rest after ${name}`, !s.changer_crash && os.state().table_rpm === 0);
    }
  },
};
/** E-STOP in the middle of every step, RESET, and on with it. */
async function stops(first, last) {
  const os = await machine();
  let to = 1, done = 0;
  for (let step = first; step <= last; ++step) {
    to = to === 1 ? 17 : 1;
    let since = -1, s = run(os, `T${to} M6`, (q, ms) => {
      if (q.changer_state === 1 && q.changer_step === step - 1 && since < 0) since = ms;
      return since < 0 || ms < since + 60;
    });
    const at = s.changer_step;
    os.estop(); os.step(700); os.reset(); os.step(600);
    const stopped = os.state();
    const on = os.x.sim_carry_on();
    for (let ms = 0; ms < 20000; ms += 5) { os.step(5); s = os.state(); if (s.changer_state !== 1) break; }
    const ok = stopped.changer_state === 2 && on === 1 && s.changer_state === 0 && s.tool_held === to && !s.changer_crash;
    if (ok) ++done; else check(`E-STOP in step ${at + 1}`, false, `stopped ${stopped.changer_state}, went on ${on}, state ${s.changer_state} step ${s.changer_step}, holds ${s.tool_held} for ${to}, crash ${s.changer_crash}`);
  }
  check(`a change survives an E-STOP in steps ${first} to ${last}`, done === last - first + 1, `${done} of ${last - first + 1}`);
}
async function measure(third) {
  const os = await machine(), bad = [];
  let n = 0;
  for (let t = 1 + third; t <= POCKETS; t += 3) {
    if (!Tools.pockets[t - 1]) continue;
    if (Tools.library[Tools.pockets[t - 1].id].kind === "probe" || Tools.library[Tools.pockets[t - 1].id].kind === "master") continue;
    const s = run(os, `T${t} M6\nM37`);
    const real = os.tool(t, 0), got = row(os, t), kind = Tools.library[Tools.pockets[t - 1].id].kind;
    const side = kind === "turn" ? got.reach : kind === "drill" ? real.side : got.radius;
    ++n;
    if (s.program_state !== 6 || s.changer_crash || !got.measured || Math.abs(got.length - real.length) > 0.003 || Math.abs(side - real.side) > (t === WIDE ? 0.005 : 0.003))      // that one from the front only
      bad.push(`T${t} ${kind}: length ${got.length} (${real.length}), side ${side} (${real.side}) ${os.faultText()}`);
  }
  check(`M37 measures T${1 + third}, T${4 + third}... to 3 um`, bad.length === 0, bad.join("; ") || `${n} tools`);
}
(async () => {
  const want = process.argv.slice(2);
  for (const n of want.length ? want : Object.keys(parts)) await parts[n]();
  if (failed) { console.log(`${failed} failed`); process.exitCode = 1; }
})();
