#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Measures what the simulated machine does against what the G-code says, every
// 250 us: distance from the programmed line, speed, acceleration, look-ahead,
// the feed knob, what is refused, and programs too large for memory. Usage: node scripts/wasm_motion_test.js
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const MiniOS = require(path.join(root, "machines", "minios.js"));
const wasm = fs.readFileSync(path.join(root, "build", "wasm", "miniOS.wasm"));
const U = 10000, DT = 0.25e-3, RUNNING = 2, COMPLETE = 6, FAULT = 7;
const ACCEL = { x: 2000, y: 2000, z: 2000, a: 1000, c: 1000 };     // hal/wasm/sim.cpp
let failed = 0;
function check(name, ok, detail) {
  if (!ok) ++failed;
  console.log(`${ok ? "PASS" : "FAIL"}  ${name}${detail !== undefined ? "  " + detail : ""}`);
}
const um = (mm) => (mm * 1000).toFixed(2) + " um";

// Reads only the fields asked for: a full state() four times per ms is slow.
class Rig {
  constructor(os) { this.os = os; this.idx = Object.fromEntries(os.names.map((n, i) => [n, os.at + i])); }
  get(n) { return new Int32Array(this.os.x.memory.buffer)[this.idx[n]]; }
  // In program coordinates: zero is the top of the block, 50 mm up.
  pos() { const m = new Int32Array(this.os.x.memory.buffer); return ["x", "y", "z", "a", "c"].map((a) => (m[this.idx["cmd_" + a]] - (a === "z" ? 50 * U : 0)) / U); }
  /** Runs a program and calls each(position, speeds, rig) every cycle. */
  run(text, each, limitS = 120) {
    if (!this.os.loadProgram(text)) throw new Error("program not loaded");
    this.os.start();
    return this.follow(each, limitS);
  }
  follow(each, limitS = 120) {
    let last = this.pos(), lastV = last.map(() => 0);
    const out = { time: 0, accel: { x: 0, y: 0, z: 0, a: 0, c: 0 }, depth: 0 };
    for (let n = 0; n < limitS / DT; ++n) {
      this.os.step(0.25);
      const p = this.pos(), v = p.map((q, i) => (q - last[i]) / DT);
      ["x", "y", "z", "a", "c"].forEach((a, i) => { out.accel[a] = Math.max(out.accel[a], Math.abs(v[i] - lastV[i])); });
      out.depth = Math.max(out.depth, this.get("queued"));
      out.time += DT;
      if (each && each(p, v, this, out) === false) return out;
      last = p; lastV = v;
      const st = this.get("program_state");
      if (st === COMPLETE || st === FAULT) break;
    }
    out.state = this.get("program_state"); out.end = this.pos(); out.fault = this.os.faultText(); out.line = this.get("program_fault_line");
    return out;
  }
}
async function rig() {
  const os = await MiniOS.load(wasm, () => {});
  os.reset(); os.step(1000);
  const r = new Rig(os);
  r.run("G90\nG0 X0 Y0 Z100\nM30\n");
  return r;
}
const speed = (v) => Math.hypot(v[0], v[1], v[2]);
// One cycle of the largest allowed step in speed (kCornerCycles at R5) plus rounding.
const jumpOk = (r, cycles = 9.5) => Object.keys(ACCEL).every((a) => r.accel[a] <= ACCEL[a] * DT * cycles + 0.9);

const tests = {
  async numbers() {
    const m = await rig();
    let r = m.run("G90 G21\nG1 X12.3456 Y-7.0001 Z99.9999 F3000\nG91\nG1 X0.0001\nG1 X0.0001\nG1 Y0.0003 Z0.0001\nM30\n");
    check("moves of 0.0001 mm are made exactly", r.end.slice(0, 3).join() === "12.3458,-6.9998,100", r.end.slice(0, 3).join(" "));
    r = m.run("G90 G20\nG1 X1.23456 Y0 F40\nM30\n");
    check("inches are converted to 0.0001 mm", Math.abs(r.end[0] - 31.3578) < 0.00005, String(r.end[0]));
  },
  async feed() {
    const m = await rig();
    for (const f of [60, 1234.5, 6000]) {
      let lo = 1e9, hi = 0;
      const len = f < 100 ? 3 : 100;
      m.run(`G90\nG0 X0 Y0\nG4 P10\nG1 X${len * 0.8} Y${len * 0.6} F${f}\nM30\n`, (p, v, _, o) => {
        if (_.get("program_line") !== 4) return;
        const d = Math.hypot(p[0], p[1]);
        // Average over 8 ms, so that the 0.0001 mm steps do not count.
        (o.win = o.win || []).push(d);
        if (o.win.length > 33) o.win.shift();
        if (d > len * 0.3 && d < len * 0.7 && o.win[0] > len * 0.25) { const s = (d - o.win[0]) / (32 * DT) * 60; lo = Math.min(lo, s); hi = Math.max(hi, s); }
      });
      check(`F${f} runs at F${f}`, Math.abs(lo - f) < Math.max(2, f * 0.001) && Math.abs(hi - f) < Math.max(2, f * 0.001), `${lo.toFixed(1)} to ${hi.toFixed(1)} mm/min`);
    }
  },
  async arcs() {
    const m = await rig();
    for (const [r, f] of [[0.5, 600], [5, 3000], [25, 6000], [150, 9000]]) {
      let off = 0, top = 0;
      const o = m.run(`G90\nG0 X${r} Y0\nG4 P10\nG17 G3 I-${r} J0 F${f}\nM30\n`, (p, v, k) => {
        if (k.get("program_state") !== RUNNING || p[1] === 0) return;
        off = Math.max(off, Math.abs(Math.hypot(p[0], p[1]) - r)); top = Math.max(top, speed(v));
      });
      const limit = Math.sqrt(2000 * r) * 60;
      check(`a circle of R${r} is round`, o.state === COMPLETE && off <= 0.0052 && o.end[0] === r && o.end[1] === 0 && jumpOk(o),
        `${um(off)} off, up to ${(top * 60).toFixed(0)} of ${Math.min(f, limit).toFixed(0)} mm/min, speed step ${Math.max(o.accel.x, o.accel.y).toFixed(2)} mm/s`);
    }
    let off = 0;
    const h = m.run("G90\nG0 X10 Y0 Z100\nG4 P10\nG18 G2 X-10 Z100 I-10 K0 F3000\nG17\nM30\n", (p) => {
      if (p[2] > 100.01 || p[2] < 99.99) off = Math.max(off, Math.abs(Math.hypot(p[0], p[2] - 100) - 10));
    });
    check("a half circle in G18", h.state === COMPLETE && off < 0.0052 && Math.abs(h.end[0] + 10) < 1e-9, um(off));
    const bad = m.run("G90\nG0 X0 Y0\nG2 X50 Y0 I24 J0 F1000\nM30\n");
    check("an arc that misses its end is refused", bad.state === FAULT && bad.end[0] === 0 && bad.line === 3, `line ${bad.line}: ${bad.fault}`);
  },
  async lookahead() {
    const m = await rig();
    // A wave made of 0.1 mm lines, 1500 of them, as a CAM system writes it.
    const pts = [];
    for (let i = 0; i <= 1500; ++i) { const x = i * 0.1 - 75; pts.push([x, 10 * Math.sin(x / 12)]); }
    const near = (p) => {
      const i = Math.floor((p[0] + 75) / 0.1); let best = 1e9;
      for (let k = Math.max(0, i - 2); k < Math.min(1500, i + 3); ++k) {
        const [a, b] = [pts[k], pts[k + 1]], d = [b[0] - a[0], b[1] - a[1]];
        const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1])));
        best = Math.min(best, Math.hypot(p[0] - a[0] - t * d[0], p[1] - a[1] - t * d[1]));
      }
      return best;
    };
    const wave = (head) => `G90\n${head}\nG0 X-75 Y${pts[0][1].toFixed(4)}\nG4 P1500\nF9000\n` +
      pts.slice(1).map(([x, y]) => `G1 X${x.toFixed(4)} Y${y.toFixed(4)}`).join("\n") + "\nM30\n";
    const res = {};
    for (const head of ["G05.1 Q1 R1", "G05.1 Q1", "G05.1 Q1 R10", "G05.1 Q0"]) {
      let off = 0, top = 0, sum = 0, n = 0, moved = 0;
      const o = m.run(wave(head), (p, v, k) => {
        if (k.get("program_line") < 6 || p[0] <= -75) return;
        ++moved; off = Math.max(off, near(p));
        if (p[0] > -50 && p[0] < 50) { sum += speed(v); ++n; }
        top = Math.max(top, speed(v));
      });
      res[head] = { off, avg: sum / n * 60, o, s: moved * DT };
      check(`${head}: 1500 lines of 0.1 mm`, o.state === COMPLETE && off <= 0.0003, `${um(off)} off, ${(sum / n * 60).toFixed(0)} of 9000 mm/min, ${o.depth} moves ahead, speed step ${Math.max(o.accel.x, o.accel.y).toFixed(2)} mm/s`);
      check(`${head}: no axis is asked for too much`, jumpOk(o, { "G05.1 Q1 R1": 17.5, "G05.1 Q1 R10": 2.5 }[head] || 9.5));
    }
    check("it looks 1000 moves ahead", res["G05.1 Q1"].o.depth >= 1000, String(res["G05.1 Q1"].o.depth));
    check("Q0 looks 40 moves ahead", res["G05.1 Q0"].o.depth <= 41, String(res["G05.1 Q0"].o.depth));
    check("the feed is kept with contouring on", res["G05.1 Q1"].avg > 8900);
    check("R10 is slower than R1", res["G05.1 Q1 R10"].s >= res["G05.1 Q1 R1"].s, `${res["G05.1 Q1 R10"].s.toFixed(2)} s, ${res["G05.1 Q1 R1"].s.toFixed(2)} s`);
    // A sharp corner at the end of many tiny moves: it has to see it in time.
    const o = m.run("G90\nG05 P10000\nG0 X-150 Y0\nF15000\n" + Array.from({ length: 1400 }, (_, i) => `G1 X${(-150 + (i + 1) * 0.1).toFixed(2)}`).join("\n") + "\nG1 Y20\nG05 P0\nM30\n");
    check("full speed into a corner after 1400 short moves", o.state === COMPLETE && jumpOk(o), `speed step x ${o.accel.x.toFixed(2)} y ${o.accel.y.toFixed(2)} mm/s`);
  },
  async knob() {
    const m = await rig();
    const cruise = (pct) => {
      let v0 = -1, seen = 0;
      const o = m.run("G90\nG0 X-150 Y0\nG4 P10\nG1 X150 F6000\nM30\n", (p, v, k) => {
        if (k.get("program_line") === 4 && p[0] > -100 && !seen) { seen = 1; m.os.feedOverride(pct); k.t = 0; }
        if (seen && ++k.t === 1200) { v0 = v[0] * 60; return false; }
      });
      return [v0, o];
    };
    for (const pct of [50, 150, 10]) {
      const [v, o] = cruise(pct);
      check(`the feed knob at ${pct} % acts on the move being made`, Math.abs(v - 60 * pct) < 30 && jumpOk(o, 1.5), `${v.toFixed(0)} mm/min`);
      m.os.feedOverride(100); m.os.step(6000); if (m.get("program_state") === RUNNING) m.os.step(30000);
    }
    const [v, o] = cruise(0);
    const at = m.pos()[0]; m.os.step(500);
    check("0 % stops, and stays stopped", v === 0 && at === m.pos()[0] && m.get("program_state") === RUNNING && jumpOk(o, 1.5), `at X${at}`);
    m.os.feedOverride(100); m.os.step(10000);
    check("and goes on when it is turned up", m.get("program_state") === COMPLETE && m.pos()[0] === 150);
    m.os.feedOverride(0);
    const r = m.run("G90\nG1 X0 F1000\nM30\n", null, 2);
    check("at 0 % a cut does not start", r.end[0] === 150 && r.state === RUNNING);
    m.os.feedOverride(100); m.os.step(20000);
  },
  async refused() {
    const m = await rig();
    const bad = (name, line, why, keep = "") => {
      const r = m.run(`G90 G17 G21\nG0 X0 Y0 Z100\nG1 X20 F6000\n${line}\nG1 X0 Y0 F6000\nM30\n`);
      check(name, r.state === FAULT && why.test(r.fault) && r.line === 4 && Math.abs(r.end[0] - 20) < 1e-9 && r.end[1] === 0, `X${r.end[0]} line ${r.line}: ${r.fault}`);
    };
    bad("G05.1 Q2 is an alarm", "G05.1 Q2 X0 Y0 Z0", /G05/);
    bad("G05.1 Q3 is an alarm", "G05.1 Q3", /Q1 and Q0/);
    bad("G05.1 Q1 R11 is an alarm", "G05.1 Q1 R11", /1 to 10/);
    bad("G05 P2 is an alarm", "G05 P2", /P10000/);
    bad("F0 is an alarm", "G1 X30 F0", /feed rate/);
    bad("a move past the travel is an alarm", "G1 X165.0001", /soft limit: X goes past its \+ end/);
    bad("a rapid past the travel too", "G0 Y-201", /soft limit: Y goes past its - end/);
    bad("an arc that leaves the travel is not begun", "G2 X20 Y0 I0 J150 F6000", /soft limit/);
    bad("a drill cycle below the travel is not begun", "G81 X30 Y5 Z-95 R90 F500", /soft limit: Z/);
    for (const [line, why] of [
      ["G84 X30 Y5 Z90 R95 F500", /^G84 is not supported$/], ["G68 X0 Y0 R45", /^G68 /], ["G41 D1", /^G41 /], ["G76", /^G76 /],
      ["G54.1 P3", /^G54.1 /], ["G43.5 H1", /^G43.5 /], ["G90.1", /^G90.1 /], ["G5.2", /G05/], ["G-1", /^G-1 /], ["G1.05 X30", /^G1.05 /], ["G30 Z0", /^G30 /],
      ["G", /^G has no number$/], ["G1 X#100", /^X has no number$/], ["#100=5", /^#100=5 is not supported$/], ["G1 U5", /^U5 is not supported$/],
      ["G1 X[30]", /^X has no number$/], ["G1 X1,5", /^,5 is not supported$/], ["GOTO 10", /^G has no number$/], ["G1 V30", /^V30 /],
      ["G50 X0 Y0", /^G50 with/], ["G92 S2000", /^G92 needs/], ["T999", /^T999 is not in the tool table$/], ["G43 H999", /^H999 /],
      ["M89", /^M89 is not defined on this machine$/], ["M98 P1000", /^M98 is not supported$/], ["M8.5", /^M8.5 is not supported$/], ["M3 S100 M8 M7 M9 M5", /^more than 4 M-codes/],
      ["M62", /^M62 needs P0 to P7$/], ["M65 P9", /^M65 needs P0/], ["G1 X30 " + " ".repeat(260) + "Y5", /longer than 254/],
    ]) bad(`${line.replace(/ {9,}/, " ... ")} is an alarm`, line, why);
    const fine = m.run("\ufeff%\nO1234 (PART 7, #3 = [x])\nN10 G90 G94 G97 G69 G15 G67 G50 G91.1 G17 g21 ; G84 M88 #\n/G84\nG0 X 10 Y+.5\n(M88) G1 X20. F6000 M8\nM30\n%\n");
    check("comments, program numbers, spaces and codes for the normal state are not", fine.state === COMPLETE && fine.end[0] === 20 && fine.end[1] === 0.5, `X${fine.end[0]} Y${fine.end[1]} ${fine.fault}`);
    const r = m.run("G90\nG0 X0 Y0 Z100\nG1 X165 F9000\nG1 X-165\nG1 X0\nM30\n");
    check("the very end of the travel is allowed", r.state === COMPLETE && r.end[0] === 0);
    // After an alarm START begins at the top, not behind the bad line.
    m.run("G90\nG0 X0 Y0\nG05.1 Q2\nG0 X50\nM30\n"); m.os.start(); m.os.step(3000);
    check("START after an alarm does not go on behind the line", m.pos()[0] === 0 && m.get("program_state") === FAULT);
    const e = m.run("G90\nG0 X0 Y0\n" + Array.from({ length: 900 }, (_, i) => `G1 X${((i + 1) * 0.1).toFixed(1)} F1200`).join("\n") + "\nM30\n",
      (p, v, k) => { if (p[0] > 30) { k.shown = k.get("program_line"); m.os.estop(); return false; } });
    m.os.step(1000);
    check("the line shown is the one being cut", m.shown === 303 && m.get("program_line") === 303, `${m.shown}, after E-STOP ${m.get("program_line")}, ${e.depth} moves ahead`);
  },
  async mcodes() {
    const m = await rig();
    const text = (s) => { const b = new TextEncoder().encode(s + "\0"); new Uint8Array(m.os.x.memory.buffer, m.os.x.sim_text(), b.length).set(b); };
    const signal = (name, set = -1) => { text(name); return m.os.x.sim_test_signal(set); };
    const define = (...rows) => { text(rows.map((r) => "mcode\t" + r.split(" ").join("\t")).join("\n") + "\n"); return m.os.x.sim_test_mcodes(); };
    check("bad definitions are left out", define("number=8 does=on target=work_light", "number=98 does=nothing", "number=20 does=on target=nowhere", "number=21 does=on target=door_closed",
      "number=22 does=macro target=nowhere", "number=300 does=nothing", "number=23 does=nothing wait=nowhere", "number=24 does=dance", "number=1000 does=nothing",
      "number=25 does=nothing timeout_ms=60001", "number=26 does=nothing", "number=26 does=on target=work_light") === 1);
    check("a full table", define(...Array.from({ length: 70 }, (_, i) => `number=${400 + i} does=nothing`)) === 64);
    check("a machine's own codes", define("number=70 does=on target=air_blast_cmd", "number=71 does=off target=air_blast_cmd when=after", "number=800 does=nothing",
      "number=68 does=on target=chuck_clamp wait=chip_conveyor timeout_ms=2000", "number=69 does=off target=chuck_clamp wait=chip_conveyor wait_value=0 when=after timeout_ms=2000",
      "number=72 does=on target=work_light", "number=73 does=off target=work_light") === 7);
    // Where X was when each signal changed.
    const watch = (names, extra) => { const was = names.map((n) => signal(n)), at = {}; return [at, (p, v, k, o) => {
      names.forEach((n, i) => { const s = signal(n); if (s !== was[i]) { was[i] = s; (at[n] ||= []).push(+p[0].toFixed(4)); } });
      return extra && extra(p, v, k, o); }]; };
    let [at, each] = watch(["air_blast_cmd", "work_light"]);
    let r = m.run("G90\nG0 X0 Y0\nG1 X10 F3000\nG1 X20 M70\nG1 X30 M71 M72\nG1 X40\nM800 M73\nM30\n", each);
    check("outputs switch before or after the motion on their line", r.state === COMPLETE && at.air_blast_cmd.join() === "10,30" && at.work_light.join() === "20,40", JSON.stringify(at));
    signal("chip_conveyor", 0);
    let began = 0, waited = 0;
    r = m.run("G90\nG0 X0 Y0\nM68 G1 X10 F3000\nM30\n", (p, v, k, o) => {
      if (signal("chuck_clamp") === 1 && !began) began = o.time;
      if (began && o.time > began + 0.7) signal("chip_conveyor", 1);
      if (began && !waited && p[0] > 0) waited = o.time - began;
    });
    check("the motion on the line waits for the input", r.state === COMPLETE && r.end[0] === 10 && waited > 0.7 && waited < 0.72, `${waited.toFixed(4)} s`);
    r = m.run("G90\nG1 X20 F3000 M69\nG1 X30\nM30\n");
    check("an input that does not come is an alarm", r.state === FAULT && r.end[0] === 20 && r.line === 2 && r.fault === "M69: no chip_conveyor", `X${r.end[0]} line ${r.line}: ${r.fault}`);
    check("a code taken away is an alarm", define("number=70 does=on target=air_blast_cmd") === 1 && m.run("G90\nM72\nM30\n").fault === "M72 is not defined on this machine");
    // A macro in the middle of a line, and everything around it still happens.
    signal("drawer_closed_fb", 1); signal("hydraulic_ok", 1);
    r = m.run("G90\nG0 X0 Y0\nM8 M318 M9 G1 X10 F3000\nG91 G1 X1\nM30\n");
    check("a line goes on after its macro", r.state === COMPLETE && r.end[0] === 11 && signal("coolant_flood") === 0, `X${r.end[0]} ${r.fault}`);
  },
  async panel() {
    const m = await rig(), os = m.os;
    const tap = (x, y, ms = 150) => { os.touch(x, y, 1); os.step(ms); os.touch(x, y, 0); os.step(400); };
    const text = (s) => { const b = new TextEncoder().encode(s + "\0"); new Uint8Array(os.x.memory.buffer, os.x.sim_text(), b.length).set(b); };
    const signal = (name) => { text(name); return os.x.sim_test_signal(-1); };
    const code = (n) => { const r = m.run(`G90\nM${n}\nM30\n`); return r.state === COMPLETE ? "" : r.fault; };
    check("M20 is not there yet", /not defined/.test(code(20)));
    tap(990, 1846); tap(962, 643);                    // SERVICE, M-CODES
    tap(420, 1462);                                   // SAVE: the first output, on
    check("SAVE makes a new code", code(20) === "" && signal("coolant_flood") === 1);
    tap(340, 264); tap(520, 934); tap(420, 1462);     // pick it, SWITCHES OFF, SAVE
    check("and changes one", code(20) === "" && signal("coolant_flood") === 0);
    tap(666, 1462); check("DELETE has to be held", code(20) === "");
    tap(340, 264); tap(666, 1462, 1300);
    check("DELETE takes it away", /not defined/.test(code(20)));
  },
  async tcp() {
    const m = await rig();
    // The tip in the frame of the block, from the axis positions and the length of T1 alone.
    const long = new Int32Array(m.os.x.memory.buffer, m.os.x.sim_test_offset(1), 1)[0] / 1e4;
    const tip = ([x, y, z0, a0, c0]) => {
      const a = a0 * Math.PI / 180, c = c0 * Math.PI / 180, z = z0 - long + 50 - 25;
      const y1 = y * Math.cos(a) - z * Math.sin(a), z1 = y * Math.sin(a) + z * Math.cos(a);
      return [x * Math.cos(c) - y1 * Math.sin(c), x * Math.sin(c) + y1 * Math.cos(c), z1 - 25];
    };
    const line = (name, start, end, f, tol) => {
      const w = (q) => `X${q[0]} Y${q[1]} Z${q[2]} A${q[3]} C${q[4]}`;
      let off = 0, lo = 1e9, hi = 0, last = null, n = 0;
      const d = [0, 1, 2].map((i) => end[i] - start[i]), len = Math.hypot(...d);
      const o = m.run(`G90\nG0 Z200\nG0 A${start[3]} C${start[4]}\nG43.4 H1\nG0 ${w(start)}\nG4 P50\nG1 ${w(end)} F${f}\nG49\nM30\n`, (p, v, k) => {
        if (k.get("program_line") !== 7) return;
        const t = tip(p), q = [0, 1, 2].map((i) => t[i] - start[i]), s = len ? (q[0] * d[0] + q[1] * d[1] + q[2] * d[2]) / len : 0;
        off = Math.max(off, Math.hypot(...[0, 1, 2].map((i) => q[i] - (len ? s * d[i] / len : 0))));
        if (++n % 32 === 0) { if (last !== null && s > len * 0.3 && s < len * 0.7) { const sp = (s - last) / (32 * DT) * 60; lo = Math.min(lo, sp); hi = Math.max(hi, sp); } last = s; }
      });
      check(name, o.state === COMPLETE && n > 100 && off <= tol, `${um(off)} off${len ? `, tip at ${lo.toFixed(0)} to ${hi.toFixed(0)} of ${f} mm/min` : ""} ${o.fault}`);
      m.run("G90\nG0 Z250\nG0 A0 C0\nM30\n");
    };
    line("G43.4: tip on its line while A and C turn", [-20, 10, 20, 0, 0], [30, 25, 30, -40, 70], 1500, 0.0055);
    line("G43.4: from one tilt to another", [-20, 10, 20, -45, 30], [20, -15, 25, 10, -60], 1000, 0.0055);
    line("G43.4: tip stands still while C turns once", [15, 5, 20, -30, 0], [15, 5, 20, -30, 360], 3000, 0.0055);
    line("G43.4: a long line with a small turn", [-60, 0, 10, -20, 0], [60, 0, 10, -21, 3], 6000, 0.0055);
    // A circle on the tilted face, with C standing at an angle.
    let off = 0, n = 0;
    const o = m.run("G90\nG0 Z200\nG0 A-30 C40\nG43.4 H1\nG0 X10 Y0 Z20 A-30 C40\nG4 P50\nG17 G3 X10 Y0 I-10 J0 F1500\nG49\nM30\n", (p, v, k) => {
      if (k.get("program_line") !== 7) return;
      const t = tip(p); ++n;
      off = Math.max(off, Math.hypot(Math.hypot(t[0], t[1]) - 10, t[2] - 20));
    });
    check("G43.4: a circle is one of the tip", o.state === COMPLETE && n > 100 && off <= 0.0055, `${um(off)} off, ${n} samples ${o.fault}`);
  },
  async large() {
    const m = await rig(), os = m.os;
    // Every line has its own X, Y and feed-free text, so a wrong piece shows up.
    const lines = 60000, line = (i) => `N${i} G1 X${((i % 200) * 0.01).toFixed(4)} Y${((i % 7) * 0.001).toFixed(4)} (line ${i})\n`;
    let text = "G90\nF9000\n";
    for (let i = 3; i < lines; ++i) text += line(i);
    text += "G1 X7.7777 Y-3.3333\nM30\n";
    const run = async (each) => {
      for (let n = 0; n < 1e6; ++n) {
        os.step(4);
        await os.feedFile();
        if (each && each() === false) break;
        if (m.get("program_state") !== RUNNING) break;
      }
      return { state: m.get("program_state"), fault: os.faultText(), line: m.get("program_fault_line"), end: m.pos() };
    };
    const file = new Blob([text]);
    check("a 2.6 MB file is taken", await os.loadFile(file), `${file.size} bytes`);
    // Nothing is fed at first: it must wait at the end of what is in memory.
    os.start();
    let waited = 0, seen = 0, off = 0;
    os.step(60000);
    waited = m.get("program_line");
    check("it waits for the rest of the file, without an alarm", m.get("program_state") === RUNNING && waited > 1000 && waited < lines - 100, `line ${waited}`);
    let r = await run(() => {
      const at = m.get("program_line"), p = m.pos();
      if (at < 5 || at >= lines) return;
      ++seen;
      const [a, b] = [(at - 1) % 200 * 0.01, at % 200 * 0.01];
      off = Math.max(off, Math.min(a, b) - p[0], p[0] - Math.max(a, b));
    });
    check("it is on the line it shows, all through the file", seen > 5000 && off <= 0.0001, `${seen} looks, ${um(off)} off`);
    check("it runs to its last line", r.state === COMPLETE && r.end[0] === 7.7777 && r.end[1] === -3.3333, `${r.end[0]} ${r.end[1]} ${r.fault}`);
    // From the top again: the first pieces have to be fetched a second time.
    os.start(); os.step(1000);
    check("it starts again from the top", m.get("program_state") === RUNNING && m.get("program_line") < 5000, `line ${m.get("program_line")}`);
    os.reset(); os.step(1000); os.reset(); os.step(500);
    // Restart far inside.
    const restart = async (n) => {
      let got = 0, tries = 0;
      while ((got = os.x.sim_test_restart(n)) === 0 && ++tries < 100000) { os.step(1); await os.feedFile(); }
      return got;
    };
    check("restart at line 50000 finds it", await restart(50000) === 1);
    // Z goes up and comes down again before that line.
    os.start();
    for (let i = 0; i < 20000 && m.get("program_state") !== RUNNING; ++i) os.step(1);
    os.step(20); await os.feedFile();
    const first = m.get("program_line");
    r = await run();
    check("and runs on from there", first >= 50000 && first < 50400 && r.state === COMPLETE && r.end[0] === 7.7777, `first line ${first}`);
    check("a line the file does not have is refused", await restart(70000) === -1);
    // The file goes away while it runs.
    await os.loadFile(file);
    os.start();
    os.file = { slice: () => ({ arrayBuffer: () => Promise.reject(new Error("gone")) }) };
    r = await run();
    check("a file that cannot be read stops the program with an alarm", r.state === FAULT && r.fault.includes("cannot be read") && r.line > 1000, `line ${r.line}: ${r.fault}`);
    const big = { size: 1024 * 1048576 + 1, slice: () => new Blob(["G90\n"]) };
    check("a file over 1024 MB is refused", !(await os.loadFile(big)));
    // 1024 MB made up as it is read; run its first part and its last lines.
    const L = 32, total = 1024 * 1048576, n = total / L;
    const at = (i) => (i === n - 1 ? "G1 X1.2345 Y5.4321" : i === 0 ? "G90 F9000" : `G1 X${(i % 100 / 100).toFixed(2)} Y${(i % 10 / 10).toFixed(1)}`).padEnd(L - 1) + "\n";
    const huge = { size: total, slice: (a, b) => ({ arrayBuffer: async () => {
      b = Math.min(b, total);
      let s = ""; for (let i = Math.floor(a / L); i * L < b; ++i) s += at(i);
      return new TextEncoder().encode(s.slice(a % L, a % L + b - a)).buffer;
    } }) };
    check("a file of exactly 1024 MB is taken", await os.loadFile(huge), `${n} lines`);
    os.start();
    let looks = 0;
    await run(() => ++looks < 2000);
    check("and runs", m.get("program_state") === RUNNING && m.get("program_line") > 500, `line ${m.get("program_line")}`);
  },
};

(async () => {
  const pick = process.argv.slice(2);
  for (const [name, fn] of Object.entries(tests)) if (!pick.length || pick.includes(name)) await fn();
  console.log(failed ? `${failed} FAILED` : "all passed");
  process.exit(failed ? 1 : 0);
})().catch((e) => { console.error(String(e.stack).slice(0, 1500)); process.exit(1); });
