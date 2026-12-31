#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Tests M0, M1, G28 and starting again in the middle of a program. For the restart it
// runs a program with a pause after every line, starts another machine at that line, and
// wants both to be in the same state: modes, places, tool, spindle, lock, outputs.
// Usage: node scripts/wasm_restart_test.js [pause|home|refused|order|mill|mill2|cycles|turning|gear|demo|demo2|demo5|codes|five ...]
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const MiniOS = require(path.join(root, "machines", "minios.js"));
const wasm = fs.readFileSync(path.join(root, "build", "wasm", "miniOS.wasm"));
const COMPLETE = 6, FAULT = 7, PAUSED = 8;
let failed = 0;
function check(name, ok, detail) {
  if (!ok) ++failed;
  console.log(`${ok ? "PASS" : "FAIL"}  ${name}${detail !== undefined && detail !== "" ? "  " + detail : ""}`);
}
async function machine() {
  const os = await MiniOS.load(wasm, () => {});
  os.reset(); os.step(800);
  return os;
}
const buffer = (os) => new Uint8Array(os.x.memory.buffer);
const text = (os, s) => { const b = new TextEncoder().encode(s + "\0"); buffer(os).set(b, os.x.sim_text()); };
const signal = (os, name, set = -1) => { text(os, name); return os.x.sim_test_signal(set); };
function modes(os) {
  os.x.sim_test_modes();
  const at = os.x.sim_text(), all = buffer(os), end = all.indexOf(0, at);
  return Object.fromEntries(new TextDecoder().decode(all.slice(at, end)).trim().split("\n").map((l) => { const [k, v] = l.split("="); return [k, +v]; }));
}
/** Steps until the program waits, ends or stops, or each(state) returns false. */
function follow(os, each, limitS = 600, every = 2) {   // every = 0.25 ms sees each cycle
  let s;
  for (let ms = 0; ms < limitS * 1000; ms += every) {
    os.step(every); s = os.state();
    if (each && each(s, ms) === false) break;
    if (s.program_state >= COMPLETE) break;
  }
  return s;
}
function run(os, program, each, every) {
  if (!os.loadProgram(program + "\nM30\n")) throw new Error("program not loaded");
  os.start();
  return follow(os, each, 600, every);
}
const OUTPUTS = ["coolant_flood", "coolant_mist", "chuck_clamp", "aux_dout_0", "aux_dout_1", "aux_dout_3", "air_blast_cmd", "work_light"];
const AXES = ["x", "y", "z", "a", "c"];

// Runs `lines` with a pause behind line k, and again from line k + 1 on a machine that
// does something else. What differs, or "" if nothing does.
async function compare(lines, k, setup, before = "", reference = null) {
  const text = [...lines.slice(0, k), "M0", "M0", ...lines.slice(k)].join("\n") + "\nM30\n";
  const look = (os) => {
    const s = os.state(), got = { ...modes(os), tool_held: s.tool_held, lock_ring: s.lock_ring };
    if (s.lock_ring) got.lock_mdeg = s.lock_mdeg;
    for (const a of AXES) got["pos_" + a] = s["cmd_" + a];
    for (const o of OUTPUTS) got[o] = signal(os, o);
    return got;
  };
  // Both somewhere else first, but with the same tool.
  const a = reference || await machine();
  if (!reference) {
    if (setup) setup(a);
    run(a, "G90 G54 G0 X-50 Y60\nT2 M6");
    if (!a.loadProgram(text)) throw new Error("program not loaded");
  }
  a.start();
  let s = follow(a, null, reference ? 1300 : 600);
  if (s.program_state !== PAUSED) return `the run itself: state ${s.program_state} ${a.faultText()}`;
  a.step(200);
  const want = look(a);

  const b = await machine();
  if (setup) setup(b);
  run(b, before + "G90 G54 G0 X-50 Y60\nT2 M6\nG0 X33 Y-20 A5 C70\nZ200");
  if (!b.loadProgram(text)) throw new Error("program not loaded");
  if (setup) signal(b, "chuck_clamp", want.chuck_clamp);       // the operator does that
  if (b.x.sim_test_restart(k + 2) !== 1) return `refused: ${b.faultText()}`;
  const known = modes(b).known;
  b.start();
  let hit = 0;
  s = follow(b, (q) => { hit = hit || q.changer_crash; });
  if (s.program_state !== PAUSED || hit) return `after the restart: state ${s.program_state} ${b.faultText()} ${hit || ""}`;
  b.step(200);
  const got = look(b);
  const off = [];
  for (const key of Object.keys(want)) {
    if (key === "known") continue;
    // Nor does it say anything about the lock before its first M6 or M3.
    if (key === "lock_at" && !lines.slice(0, k).some((l) => /M(0?[346]|18|19|37|38|86)\b/.test(l))) continue;
    // An axis the program has not placed yet stays where it is.
    const axis = /^(?:pos|to|tip)_([xyzac])$/.exec(key);
    if (axis && !(known >> AXES.indexOf(axis[1]) & 1)) continue;
    if (Math.abs(want[key] - got[key]) > (/^(pos|to|tip|g92)_/.test(key) ? 2 : /length/.test(key) ? 1 : 1e-6)) off.push(`${key} ${want[key]} but ${got[key]}`);
  }
  // But the ones it names have to be known.
  const ran = lines.slice(0, k), named = AXES.filter((l) => ran.some((t) => new RegExp(l + "-?[.\\d]", "i").test(t.replace(/^M8\d.*|\(.*?\)/g, ""))));
  if (ran.some((l) => /M6\b/.test(l) && !/T2\b/.test(l))) named.push("x", "y", "z");
  for (const l of named) if (!(known >> AXES.indexOf(l) & 1)) off.push(`${l} is not known`);
  return off.join(", ");
}
async function everyLine(name, lines, setup, from = 1, to = lines.length) {
  for (let k = from; k <= to; ++k) {
    const off = await compare(lines, k, setup);
    check(`${name}, behind line ${k}: ${lines[k - 1]}`, off === "", off);
  }
}

const parts = {
  async pause() {
    const os = await machine(), said = () => os.faultText();
    const light = () => signal(os, "coolant_flood");
    let s = run(os, "G90 G54\nT1 M6\nM3 S2000\nM8\nG0 X10 Y0\nG4 P1500\nG1 X20 F2000 M0\nG1 X40\nM9");
    check("M0 waits behind the motion on its line", s.program_state === PAUSED && s.cmd_x === 200000, `${s.program_state} X${s.cmd_x} ${said()}`);
    os.step(2500); s = os.state();
    check("with spindle and coolant off", s.spindle_rpm === 0 && light() === 0 && s.program_state === PAUSED);
    check("the lock lets go of the door at M0", os.door(true) === null);
    os.step(1500); s = os.state();
    check("it opens, and miniOS sees its switch", s.door === 1000 && signal(os, "door_closed") === 0 && s.hold === 0);
    os.start(); os.step(300); s = os.state();
    check("START does nothing while it is open", s.program_state === PAUSED && s.cmd_x === 200000);
    os.door(false); os.step(1500);
    check("and closes again", os.state().door === 0 && signal(os, "door_closed") === 1);
    const door = signal(os, "door_closed");
    signal(os, "door_closed", 0); os.step(300); s = os.state();
    check("the door may be opened", s.program_state === PAUSED && s.hold === 0, `hold ${s.hold}`);
    os.start(); os.step(300); s = os.state();
    check("but START needs it shut", s.program_state === PAUSED && s.cmd_x === 200000);
    signal(os, "door_closed", door); os.step(100);
    os.start();
    let slow = 1e9;
    os.step(50);
    const locked = os.door(true) !== null && os.state().door === 0 && os.state().door_locked === 1;
    s = follow(os, (q) => { if (q.cmd_x > 200010) slow = Math.min(slow, Math.abs(q.spindle_rpm)); });
    check("the door is locked while a program runs", locked);
    check("START brings both back before it cuts", s.program_state === COMPLETE && s.cmd_x === 400000 && slow > 1950, `${slow} rpm ${said()}`);
    s = run(os, "G90\nG0 X0\nM1\nG0 X10");
    check("M1 does nothing with its switch off", s.program_state === COMPLETE && s.cmd_x === 100000);
    os.x.sim_test_optional_stop(1);
    s = run(os, "G90\nG0 X0\nM1\nG0 X10");
    check("and pauses with it on", s.program_state === PAUSED && s.cmd_x === 0);
    os.start(); s = follow(os);
    check("then goes on", s.program_state === COMPLETE && s.cmd_x === 100000);
    os.x.sim_test_optional_stop(0);
    s = run(os, "T21 M6\nM19\nG43 H21\nM3 P2 S300\nG0 X60 Y0\nZ60\nM0\nG1 X55 F200");
    os.step(3000); s = os.state();
    check("M0 stops the table and keeps the lock", s.program_state === PAUSED && s.table_rpm === 0 && s.lock_ring === 1000, said());
    os.start();
    let turned = 1e9;
    s = follow(os, (q) => { if (q.program_line >= 8 && q.queued) turned = Math.min(turned, Math.abs(q.table_rpm)); });
    check("START turns it again first", s.program_state === COMPLETE && turned > 290, `${turned} ${said()}`);
    s = run(os, "G90\nG0 X0\nM0\nG0 X10");
    os.estop(); os.step(300);
    check("E-STOP ends the pause", os.state().program_state !== PAUSED);
    os.reset(); os.step(1500); s = os.state();
    check("and RESET does not start anything", s.program_state !== PAUSED && s.cmd_x === 0);
    s = run(os, "G90\nG0 X5\nM0 M30\nG0 X10");
    os.start(); s = follow(os);
    check("M0 and M30 on one line: a pause, then the end", s.program_state === COMPLETE && s.cmd_x === 50000);
  },
  async home() {
    const os = await machine(), at = (s) => [s.cmd_x, s.cmd_y, s.cmd_z, s.cmd_a, s.cmd_c].map((v) => v / 1e4).join();
    let low = 1e9, s = run(os, "G90 G54\nG0 X20 Y30 Z100 A10 C20\nG91 G28 Z0\nG90");
    check("G91 G28 Z0: only Z, straight to its reference", s.program_state === COMPLETE && at(s) === "20,30,326,10,20", at(s) + os.faultText());
    s = run(os, "G90 G54\nG0 X20 Y30 Z100\nG28 X50 Y10\nG0 Z90", (q) => { if (q.cmd_x === 500000 && q.cmd_y === 100000) low = 0; }, 0.25);   // it is there for one cycle
    check("through the point on the line", s.program_state === COMPLETE && low === 0 && s.cmd_x === 0 && s.cmd_y === 1900000 && s.cmd_z === 1400000, at(s));
    let first = true;
    s = run(os, "G90 G54\nG0 X20 Y30 Z100 A10 C20\nG28", (q) => { if (q.program_line === 3 && q.cmd_z < 3260000 && (q.cmd_x !== 200000 || q.cmd_a !== 100000)) first = false; });
    check("G28 alone: Z first, then the rest", s.program_state === COMPLETE && first && at(s) === "0,190,326,0,0", at(s));
    s = run(os, "G90 G54\nG0 X20 Y30 Z100\nG43.4 H1\nG28 X0");
    check("not in G43.4", s.program_state === FAULT && /G49/.test(os.faultText()), os.faultText());
  },
  async refused() {
    const os = await machine();
    const bad = (name, lines, at, why) => {
      if (!os.loadProgram(lines.join("\n") + "\nM30\n")) throw new Error("program not loaded");
      const before = os.state().cmd_x, got = os.x.sim_test_restart(at), said = os.faultText();
      os.step(500);
      check(name, got === -1 && why.test(said) && os.state().cmd_x === before, said);
      os.reset(); os.step(600);
    };
    bad("behind the end", ["G90", "G0 X1", "M30", "G0 X2", "G0 X3"], 5, /ends in line 3/);
    bad("a line that is not there", ["G90", "G0 X1"], 9, /no such line|ends in line/);
    bad("G91 from an unknown place", ["G91", "G0 X1", "G90 Y1"], 3, /X: G91 in line 2/);
    bad("G92 at an unknown place", ["G92 X0", "G0 X1"], 2, /G92/);
    bad("inside gear cutting", ["G90 G54", "T6 M6", "G43 H6", "M86 I40 K2 J20", "G4 P1"], 5, /start at line 4/);
    bad("an error before the line", ["G90", "G84 X1", "G0 X1"], 3, /G84/);
    bad("G43.4 without a place for an axis", ["G90 G54", "T1 M6", "G43.4 H1", "G0 X0 Y0 Z50", "G0 X1"], 5, /G43.4 is on and A/);
    bad("waiting for another channel", ["G90", "M100 P5", "G0 X1"], 3, /other channel/);
    // The clamp is not moved for a restart.
    if (!os.loadProgram("G90\nM10\nG0 X5 Y5\nG0 X6\nM30\n")) throw new Error("program not loaded");
    signal(os, "chuck_clamp", 0);
    os.x.sim_test_restart(4); os.start(); os.step(1000);
    check("a clamp has to be set by hand", os.state().cmd_x !== 60000 && signal(os, "chuck_clamp") === 0, os.faultText());
  },
  // How the machine gets there, and that the line itself is run.
  async order() {
    const os = await machine();
    const program = ["G90 G54", "T1 M6", "G43 H1", "M3 S3000", "M8", "G0 X30 Y20", "G0 Z5", "G1 Z-2 F400", "G1 X50", "G1 X70", "G1 Y40"];
    run(os, "T2 M6\nG0 X-60 Y-60\nG0 Z80");
    os.loadProgram(program.join("\n") + "\nM30\n");
    check("asked", os.x.sim_test_restart(10) === 1, os.faultText());
    const z0 = os.state().cmd_z;
    os.step(500);
    check("nothing moves before START", os.state().cmd_z === z0);
    os.start();
    let over = true, turning = true, wet = true, slow = 0, last = null, seen = 0, line = 0;
    const s = follow(os, (q) => {
      const far = Math.hypot(q.cmd_x - 500000, q.cmd_y - 200000);
      if (q.changer_state === 0 && q.tool_held === 1 && far > 10 && q.program_line < 10 && q.cmd_z < 3000000 && !seen) over = false;
      if (q.tool_held === 1 && far <= 10 && q.cmd_z < 3000000) {
        seen = 1;
        if (Math.abs(q.spindle_rpm) < 2950) turning = false;
        if (signal(os, "coolant_flood") !== 1) wet = false;
        if (last !== null && q.cmd_z < last - 1) slow = Math.max(slow, (last - q.cmd_z) / 0.002 / 1e4 * 60 * (q.cmd_z < 300000 + 0 ? 1 : 0));
      }
      if (seen && far > 10 && !line) line = q.program_line;
      last = q.cmd_z;
    });
    check("the tool is changed, with no crash", s.program_state === COMPLETE && s.tool_held === 1 && !s.changer_crash, os.faultText());
    check("it goes across above everything", over);
    check("spindle and coolant are on before it goes down", seen === 1 && turning && wet);
    check("the line asked for is run", line === 10 && s.cmd_x === 700000 && s.cmd_y === 400000, `line ${line}, X${s.cmd_x / 1e4}`);
    // HOLD on the way, and E-STOP.
    os.x.sim_test_restart(10); os.start(); os.step(150); os.hold();
    os.step(800); let a = os.state(); os.step(500); let b = os.state();
    check("HOLD stops it on the way", a.cmd_z === b.cmd_z && a.cmd_x === b.cmd_x && b.hold === 1);
    os.start(); follow(os);
    check("and START goes on", os.state().program_state === COMPLETE && os.state().cmd_x === 700000, os.faultText());
    os.x.sim_test_restart(10); os.start(); os.step(300); os.estop(); os.step(500); a = os.state(); os.reset(); os.step(1500); b = os.state();
    check("E-STOP ends it", b.program_state !== 2 && Math.abs(a.cmd_x - b.cmd_x) < 100, `${b.program_state}`);
    // Where it stopped.
    run(os, program.join("\n"), (q) => q.program_line < 9 || q.program_state !== 2);
    os.estop(); os.step(300);
    check("the line it was stopped in is kept", os.x.sim_test_stopped_line() === 9, `${os.x.sim_test_stopped_line()}`);
    os.reset(); os.step(1500);
    check("also after RESET", os.x.sim_test_stopped_line() === 9);
    os.x.sim_test_restart(9); os.start(); follow(os);
    check("and the program can be finished from there", os.state().program_state === COMPLETE && os.x.sim_test_stopped_line() === 0, os.faultText());
  },
  async mill(from = 1, to = 14) {
    await everyLine("mill", ["G21 G90 G17 G54 G94", "T1 M6", "G43 H1", "M3 S1500", "M8", "G0 X10 Y5", "Z20 A0 C0", "G1 Z10 F600", "G2 X30 Y5 I10 J0 F1500",
      "G91 G3 X-10 Y10 R10", "G90 G20 G1 X0.5 F40", "G21 G92 X0 Y0", "G1 X12 F900", "G92.1", "T4", "G61 M49", "M64 P1 M7", "G55 G0 X20 Y0",
      "G64 M48 G54 M62 P3", "G05.1 Q1 R8", "S700", "G53 G0 Z300", "M6", "G43 H4 G0 Z60", "M4 S900 M65 P1", "G18 G2 X30 Z60 I15 K0 F800", "G49 M5", "G91 G28 Z0 M9", "G90 T0 M6"], null, from, to);
  },
  async mill2() {
    await parts.mill(15, 29);
    // Preserve coolant on a no-op M6, cancel both on exchange, then restore only the requested mode.
    await everyLine("coolant across M6", ["G90 G54", "T1 M6", "M7 M8", "T1 M6", "T4 M6", "M8"], null, 4);
  },
  async cycles() {
    await everyLine("cycles", ["G90 G54 G17", "T16 M6", "G43 H16 M3 S2000", "G0 X0 Y0 Z30", "G98 G81 X10 Y10 Z0 R12 F800", "X20", "G99 X30 R14", "Y20",
      "G82 X10 Z4 P200", "G83 X0 Z0 Q6 R15", "G98 X-10", "G80 M0", "G91 G81 X5 Z-8 R-10", "G90 G80 G0 X0"].filter((l) => !/M0$/.test(l)));
  },
  async turning() {
    await everyLine("turning", ["G90 G54 G18", "T21 M6", "M19", "G43 H21", "M8", "G50 S900", "M3 P2 S400", "G0 X60 Y0", "Z60", "G96 S150", "G95 G1 X50 F0.2",
      "G97", "G97 S300", "G94 G1 X58 F400", "M5 M9", "M18", "G49 G0 Z100", "T22 M6", "M19 R45"]);
  },
  async gear() {
    const lines = fs.readFileSync(path.join(root, "machines", "demo_gear.ngc"), "utf8").split(/\r?\n/).filter((l) => /^[A-Z]/i.test(l) && !/M0?2\b|M30/.test(l));
    const last = lines.findIndex((l) => /M88/.test(l));
    if (last < 0) throw new Error("no M88 in the demo");
    for (const k of [last + 1, Math.min(last + 2, lines.length)]) {
      // Its radius is measured in the program; the other machine has to know it too.
      const off = await compare(lines, k, null, "T6 M6\nM37\n");
      check(`gear, behind line ${k}: ${lines[k - 1]}`, off === "", off);
    }
  },
  // In the middle of the demos. The tools are measured there, so they are here as well.
  async demo(name = "demo_millturn.ngc", at = ["G0 X50 Y0", "G0 X33\nG1 Z-15.8", "G0 X26", "(--- six holes on the shoulder ---)"], before = [21, 24, 13, 4].map((t) => `T${t} M6\nM37\n`).join("")) {
    const lines = fs.readFileSync(path.join(root, "machines", name), "utf8").split(/\r?\n/);
    // Locate the original cut stages even if the number of roughing passes changes.
    // The light-duty cycle takes ~1100 s. Run one reference per group, pausing at
    // each checkpoint. Each restart still uses a fresh machine and original prefix.
    let reference = null;
    if (name === "demo_millturn.ngc") {
      const marked = [...lines];
      let last = 0;
      at = at.map((marker) => {
        const block = marker.split("\n");
        const i = lines.findIndex((_, j) => j >= last && block.every((line, offset) => lines[j + offset] === line));
        if (i < 0) throw new Error("Missing mill-turn checkpoint " + marker);
        last = i + block.length;
        marked[last - 1] += "\nM0";
        return last;
      });
      reference = await machine();
      run(reference, "G90 G54 G0 X-50 Y60\nT2 M6");
      if (!reference.loadProgram(marked.join("\n"))) throw new Error("program not loaded");
    }
    for (const k of at) {
      const off = await compare(lines, k, null, before, reference);
      check(`${name}, behind line ${k}: ${lines[k - 1]}`, off === "", off);
    }
  },
  demo2: () => parts.demo(undefined, ["G0 C60", "M9", "G0 C210"]),
  demo5: () => parts.demo("demo_5axis.ngc", [6, 14, 25, 40, 55, 70, 85], ""),
  async codes() {
    const setup = (os) => {
      text(os, ["number=70 does=on target=air_blast_cmd", "number=71 does=off target=air_blast_cmd when=after", "number=72 does=on target=work_light", "number=800 does=nothing"]
        .map((r) => "mcode\t" + r.split(" ").join("\t")).join("\n") + "\n");
      if (os.x.sim_test_mcodes() !== 4) throw new Error("M-codes not taken");
    };
    await everyLine("codes", ["G90 G54", "M70 G0 X0 Y0", "M10", "M72 M64 P0", "G0 X10 M71", "M800 M65 P0", "M70", "G4 X0.2"], setup);
  },
  async five() {
    await everyLine("five", ["G90 G54 G17", "T1 M6", "G0 X0 Y0 A0 C0", "G43.4 H1", "G0 Z60", "G1 X20 A-20 C30 F3000", "G1 X0 Y10 C60", "G91 G1 A5 X3", "G90 G49", "G0 Z100", "A0 C0"]);
  },
};
(async () => {
  const asked = process.argv.slice(2);
  for (const name of asked.length ? asked : Object.keys(parts)) {
    if (!parts[name]) throw new Error(`no part ${name}`);
    await parts[name]();
  }
  console.log(failed ? `${failed} FAILED` : "all passed");
  process.exit(failed ? 1 : 0);
})();
