#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Boots build/wasm/miniOS.wasm in Node and runs the browser machine without a
// browser: nine drives, a 5-axis program, HOLD, E-STOP, the brake on Z, the two
// motors of Y, a drive fault, a lost bus and the touchscreen. Usage: node scripts/wasm_test.js [-v]
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const MiniOS = require(path.join(root, "machines", "minios.js"));
const verbose = process.argv.includes("-v");
const wasm = fs.readFileSync(path.join(root, "build", "wasm", "miniOS.wasm"));
const demo = fs.readFileSync(path.join(root, "machines", "demo_5axis.ngc"), "utf8");

let failed = 0;
function check(name, ok, detail) {
  if (!ok) ++failed;
  console.log(`${ok ? "PASS" : "FAIL"}  ${name}${detail !== undefined ? "  " + detail : ""}`);
}
const log = [];
const boot = () => MiniOS.load(wasm, (l) => { log.push(l); if (verbose) console.log("  |", l); });
const AXES = ["x", "y", "y2", "z", "a", "c", "s", "chain", "arm"];
const Y2 = 2, Z = 3;
const RUNNING = 2, COMPLETE = 6, FAULT = 7;
const U = 10000;                  // motion counts per mm and degree
const mm = (s) => [s.pos_x / U, s.pos_y / U, s.pos_z / U];
// 5 mm of travel is one turn of the screw, 51200 counts of its drive. `slack` is
// how far an axis goes while its position is on the wire.
const encoderAgrees = (s, slack = 0) => AXES.every(
  (a) => a === "s" || Math.abs(s["enc_" + a] - s["pos_" + a] * s["cpr_" + a] * (a === "chain" ? 7 : 1) / s["per_rev_" + a]) <= (129 + slack) * s["cpr_" + a] / 51200);
// Tool tip in the frame of the block, worked out here from the axis positions
// alone. A tilts about a line 25 mm above the table; the block is 50 mm high.
// `long` is how much longer T1 is than the tool that Z 0 was set with.
let long = 0;
function tip(s) {
  const rad = (a) => s["pos_" + a] / U * Math.PI / 180;
  const x = s.pos_x / U, y = s.pos_y / U, z = s.pos_z / U - long - 25, a = rad("a"), c = rad("c");
  const y1 = y * Math.cos(a) - z * Math.sin(a), z1 = y * Math.sin(a) + z * Math.cos(a);
  return [x * Math.cos(c) - y1 * Math.sin(c), x * Math.sin(c) + y1 * Math.cos(c), z1 + 25 - 50];
}
// Runs a long straight cut and stops in the middle of it, at X 50 or beyond.
function cutting(os, spindle = "") {
  os.loadProgram(`G90\n${spindle}G0 X0 Y0 Z50\nG1 X160 Y80 F6000\nM30\n`);
  os.start();
  until(os, 20000, (q) => Math.abs(q.cmd_x) < 5 * U && Math.abs(q.cmd_y) < 5 * U);
  if (until(os, 20000, (q) => q.cmd_x > 50 * U && q.cmd_z === 100 * U) < 0) throw new Error("the cut did not start");
}
const inTheCut = (p) => p[0] >= 50 && p[0] < 150 && Math.abs(p[1] - p[0] / 2) <= 0.03;
function until(os, ms, done) {
  for (let t = 0; t < ms; t += 5) { os.step(5); if (done(os.state())) return t + 5; }
  return -1;
}
async function ready() {
  const os = await boot();
  os.reset();
  until(os, 1000, (s) => AXES.every((a) => s["cia_" + a] === 4));
  return os;
}

(async () => {
  let os = await boot();
  let s = os.state();
  check("15 ec0 devices reach OP", os.ok && s.slaves === 15 && s.bus_state === 8);
  check("motion bus slot order", AXES.map(a=>s["slot_"+a]).join() === "6,7,12,8,9,10,11,13,14");
  check("EL5042 and all nine drives share SYNC0", s.period_us === 250 &&
    log.filter(l=>l.includes("grouped SYNC0 cycle=250000 ns phase=25000 ns (4/4 writes)")).length===10);
  check("Y2 follows Y and trips at 0.30 mm", s.max_skew===3000 && s.per_rev_y===50000 && s.per_rev_y2===50000);
  check("transmissions", s.per_rev_chain===300000 && s.per_rev_arm===180000);
  check("no drive is on before RESET", AXES.every((a) => s["cia_" + a] === 1));
  check("no garbled numbers in the log", !log.some((l) => /\d{12}/.test(l)));

  os.start(); os.step(500); s = os.state();
  check("START without RESET moves nothing", s.enc_x === -1228800,
    `state ${s.program_state}`);

  os = await ready(); s = os.state();
  check("RESET switches the drives on where they stand",
    AXES.every((a) => s["cia_" + a] === 4) && mm(s).join() === "-120,120,300", mm(s).join(" "));

  check("fresh ring pair and mixed-bus working counter", s.rings_paired &&
    !s.bus_fault && s.lrw_wkc===33 && s.lrw_expected===33);

  // A straight diagonal, looked at every millisecond.
  check("a program loads", os.loadProgram("G90\nG0 X0 Y0 Z50\nG1 X100 Y50 Z0 F6000\nM30\n"));
  os.start();
  let worst = 0, worstLag = 0, seen = 0, agrees = true;
  for (let i = 0; i < 20000; ++i) {
    os.step(1); s = os.state();
    agrees = agrees && encoderAgrees(s, 1300);
    if (s.program_line >= 3 && s.cmd_x > 0) {
      ++seen;
      worst = Math.max(worst, Math.abs(s.cmd_y - s.cmd_x / 2), Math.abs(100 * U - s.cmd_z - s.cmd_x / 2));
      worstLag = Math.max(worstLag, Math.abs(s.cmd_x - s.pos_x));
    }
    if (s.program_state === COMPLETE || s.program_state === FAULT) break;
  }
  check("it ends at its last point", s.program_state === COMPLETE && mm(s).join() === "100,50,50", mm(s).join(" "));
  check("all axes keep to one straight line", seen > 100 && worst <= 1.5, `${worst} counts off, lag ${worstLag}`);
  os.step(20);
  check("encoders read 51200 counts per 5 mm", agrees && encoderAgrees(os.state()));

  check("the demo program loads", os.loadProgram(demo));
  os.start();
  long = new Int32Array(os.x.memory.buffer, os.x.sim_test_offset(1), 1)[0] / U;
  let rpm = 0, turned = os.state().enc_s, outside = 0;
  const took = until(os, 200000, (q) => {
    rpm = Math.max(rpm, q.spindle_rpm);
    if (tip(q)[2] < -6.02) ++outside;
    return q.program_state === COMPLETE || q.program_state === FAULT;
  });
  s = os.state();
  const runDown = until(os, 5000, (q) => q.spindle_rpm === 0);
  check("the demo program finishes", s.program_state === COMPLETE,
    `${(took / 1000).toFixed(1)} s, line ${s.program_line}, fault line ${s.program_fault_line} ${os.faultText()}`);
  check("the spindle ran at 3000 rpm and stopped", rpm === 3000 && runDown > 0 && s.enc_s !== turned, `${rpm}, ${runDown} ms to stop`);
  check("nothing went below the deepest line", outside === 0);

  // HOLD on the way, then START goes on.
  cutting(os);
  os.hold(); os.step(1000);
  const h1 = mm(os.state()); os.step(1000);
  const h2 = mm(os.state());
  check("HOLD stops the machine on its line", h1.join() === h2.join() && inTheCut(h1), h1.join(" "));
  os.start();
  until(os, 20000, (q) => q.program_state === COMPLETE);
  check("START goes on to the end", mm(os.state()).join() === "160,80,100", mm(os.state()).join(" "));

  // E-STOP.
  cutting(os, "S2000 M3\n");
  os.estop(); os.step(1500);
  s = os.state(); const e1 = mm(s); os.step(500);
  check("E-STOP stops everything and removes drive power", s.estop === 1 && inTheCut(e1) && e1.join() === mm(os.state()).join() &&
    AXES.every((a) => s["cia_" + a] !== 4), `${e1.join(" ")} cia ${AXES.map((a) => s["cia_" + a])}`);
  os.start(); os.step(500);
  check("START does nothing while E-STOP is latched", mm(os.state()).join() === e1.join());
  os.reset(); os.step(500); s = os.state();
  check("RESET switches on again without moving", s.estop === 0 && AXES.every((a) => s["cia_" + a] === 4) &&
    mm(s).join() === e1.join());

  // A drive trips by itself, and the cable is pulled.
  cutting(os);
  os.driveFault(0); os.step(1500);
  s = os.state(); const f1 = mm(s); os.step(500);
  // X stops dead, the others slow down.
  check("a drive fault stops all axes", f1[0] >= 50 && f1[0] < 60 && Math.abs(f1[1] - f1[0] / 2) < 3 && f1.join() === mm(os.state()).join() && s.program_state !== RUNNING &&
    s.fault_x !== 0, `${f1.join(" ")} state ${s.program_state}`);

  os = await ready();
  cutting(os);
  os.x.sim_test_drop_frames(4000); os.step(1500);
  s = os.state(); const w1 = mm(s); os.step(500);
  check("losing the bus stops all axes", inTheCut(w1) && w1.join() === mm(os.state()).join() && s.program_state !== RUNNING,
    `${w1.join(" ")} bus ${s.bus_state} state ${s.program_state}`);

  // Tool tip control: tilt and turn with the tip on one straight line.
  os = await ready();
  os.loadProgram("G90\nG43.4 H1\nG0 X-20 Y10 Z20\nG1 X30 Y25 Z30 A-40 C70 F1500\nM30\n"); os.start();
  until(os, 20000, (q) => q.pos_a < 0);
  let offLine = 0, samples = 0;
  for (let i = 0; i < 10000; ++i) {
    os.step(1); s = os.state();
    const p = tip(s), d = [50, 15, 10], v = [p[0] + 20, p[1] - 10, p[2] - 20];
    const t = (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / (50 * 50 + 15 * 15 + 10 * 10);
    offLine = Math.max(offLine, Math.hypot(v[0] - t * d[0], v[1] - t * d[1], v[2] - t * d[2])); ++samples;
    if (s.program_state === COMPLETE || s.program_state === FAULT) break;
  }
  const end = tip(s);
  check("G43.4 ends with the tip on its point", Math.hypot(end[0] - 30, end[1] - 25, end[2] - 30) < 0.002 && s.pos_a === -40 * U, end.map((v) => v.toFixed(3)).join(" "));
  check("G43.4 keeps the tip on the line in between", offLine < 0.01, `${offLine.toFixed(4)} mm off, ${samples} samples`);

  // Two motors on Y.
  os = await ready();
  os.loadProgram("G90\nG0 Y-190\nG0 Y190\nM30\n"); os.start();
  let skew = 0, vmax = 0, was = os.state().pos_y;
  for (let i = 0; i < 20000; ++i) {
    os.step(1); s = os.state();
    skew = Math.max(skew, Math.abs(s.enc_y - s.enc_y2)); vmax = Math.max(vmax, Math.abs(s.pos_y - was)); was = s.pos_y;
    if (s.program_state === COMPLETE || s.program_state === FAULT) break;
  }
  check("both sides of Y keep step at full speed", s.program_state === COMPLETE && s.pos_y === 190 * U && vmax > 0.2 * U && skew <= 110,
    `${(skew / 10240).toFixed(3)} mm apart at ${(vmax / U * 1000).toFixed(0)} mm/s`);
  const crossing = async () => {
    os = await ready();
    os.loadProgram("G90\nG0 Y-190\nG1 Y190 F9000\nM30\n"); os.start();
    until(os, 20000, (q) => q.cmd_y < -150 * U);
    until(os, 20000, (q) => q.cmd_y > -100 * U);
  };
  const apart = (q) => (q.enc_y2 - q.enc_y) / 10240;
  for (const [name, side] of [["left", 1], ["right", 2]]) {
    await crossing();
    os.driveFault(side); os.step(1000); s = os.state(); const at = s.enc_y; os.step(500);
    check(`a fault of the ${name} Y drive stops both sides`, s.estop === 1 && s.enc_y === at && Math.abs(apart(s)) < 0.3 &&
      s.cia_y !== 4 && s.cia_y2 !== 4, `${apart(s).toFixed(3)} mm apart`);
  }
  os.reset(); os.step(500); s = os.state();
  check("RESET clears it without moving either side", s.estop === 0 && !s.fault_y && !s.fault_y2 && s.cia_y === 4 && s.cia_y2 === 4 &&
    Math.abs(s.enc_y - os.state().enc_y) === 0);
  os.start(); until(os, 20000, (q) => q.program_state === COMPLETE); s = os.state();
  check("the next move takes the skew out", Math.abs(apart(s)) < 0.011 && s.pos_y === 190 * U, `${apart(s).toFixed(3)} mm apart`);
  await crossing();
  os.x.sim_test_slip();
  until(os, 5000, (q) => q.estop === 1); os.step(500); s = os.state();
  check("a slipping side trips at the skew limit", s.estop === 1 && Math.abs(apart(s)) > 0.29 && Math.abs(apart(s)) < 0.6,
    `${apart(s).toFixed(3)} mm apart, limit 0.3`);
  const y0 = s.enc_y, y20 = s.enc_y2;
  os.reset(); os.step(1000); s = os.state();
  check("out of square: RESET holds both sides and keeps Y locked", s.enc_y === y0 && Math.abs(s.enc_y2 - y20) <= 103 && s.fault_y === 1 && s.cia_y2 === 4,
    `moved ${s.enc_y - y0} ${s.enc_y2 - y20}`);
  os.start(); os.step(500);
  check("a program cannot start Y then", os.state().enc_y === y0);
  check("squaring is accepted", os.x.sim_square_y() === 1);
  os.step(1000); os.reset(); os.step(500); s = os.state();
  check("squaring brings the second side back", Math.abs(apart(s)) < 0.011 && s.enc_y === y0 && !s.fault_y && !s.fault_y2, `${apart(s).toFixed(3)} mm apart`);

  // The head on the Z screw and its brake.
  os = await boot(); os.step(1000); s = os.state();
  check("the brake holds the head before RESET", s.brake_closed === 1 && !s.torque_z && s.enc_z === 3072000);
  os = await ready(); os.step(100); s = os.state();
  check("RESET opens the brake", s.brake_closed === 0 && s.torque_z === 1);
  // How far Z drops from where `stop` finds it, in encoder counts.
  async function drop(stop, brake) {
    os = await ready();
    os.loadProgram("G90\nG0 X0 Y0 Z50\nG4 P5000\nM30\n"); os.start();
    until(os, 20000, (q) => q.cmd_z === 100 * U); os.step(200);
    os.fitBrake(brake);
    const z = os.state().enc_z;
    let blind = false;     // neither torque nor brake at any moment
    stop(os);
    for (let t = 0; t < 3000; ++t) { os.step(1); const q = os.state(); blind = blind || (!q.torque_z && !q.brake_closed); }
    return { mm: (z - os.state().enc_z) / 10240, blind, s: os.state() };
  }
  let d = await drop((o) => o.estop(), true);
  check("E-STOP: the brake closes before the torque goes", !d.blind && d.mm === 0 && d.s.brake_closed === 1 && !d.s.torque_z, `dropped ${d.mm} mm`);
  os.reset(); os.step(500); s = os.state();
  check("RESET opens it again without moving Z", s.brake_closed === 0 && s.cia_z === 4 && s.enc_z === 1024000);
  d = await drop((o) => o.driveFault(Z), true);
  check("Z drive fault: the brake catches the head", d.s.brake_closed === 1 && d.mm > 0 && d.mm < 1.5, `dropped ${d.mm.toFixed(2)} mm`);
  d = await drop((o) => o.cutMains(), true);
  check("power cut: the brake catches the head", d.s.brake_closed === 1 && d.mm > 0 && d.mm < 1.5, `dropped ${d.mm.toFixed(2)} mm`);
  d = await drop((o) => o.x.sim_test_drop_frames(4000), true);
  check("bus lost: the brake holds the head", d.s.brake_closed === 1 && d.mm < 1.5, `dropped ${d.mm.toFixed(2)} mm`);
  d = await drop((o) => o.estop(), false);
  check("without a brake E-STOP lets the head fall", d.mm > 80, `fell ${d.mm.toFixed(0)} mm`);

  // The table hangs from A, which has a direct drive and a brake of its own.
  async function swing(stop) {
    os = await ready();
    os.loadProgram("G90\nG0 X0 Y0 Z50\nG0 A-60\nG4 P5000\nM30\n"); os.start();
    until(os, 20000, (q) => q.cmd_a === -60 * U); os.step(300);
    const at = (q) => q.enc_a / q.cpr_a * 360, from = at(os.state());
    let blind = false, far = 0;
    stop(os);
    for (let t = 0; t < 2000; ++t) { os.step(1); const q = os.state(); blind = blind || (!q.torque_a && !q.brake_a_closed); far = Math.max(far, Math.abs(at(q) - from)); }
    return { deg: far, blind, s: os.state() };
  }
  d = await swing((o) => o.estop());
  check("E-STOP: A's brake closes before the torque goes", !d.blind && d.deg < 0.001 && d.s.brake_a_closed === 1 && !d.s.torque_a, `${d.deg.toFixed(4)} degrees`);
  d = await swing((o) => o.cutMains());
  // 26 Nm on 0.45 kg m2 for the 25 ms that the brake takes: 1.03 degrees.
  check("power cut: the brake catches the tilted table", d.s.brake_a_closed === 1 && d.deg > 0 && d.deg < 1.1, `swung ${d.deg.toFixed(3)} degrees`);

  // Torque, from each drive's own process data. The head hangs on Z all the time.
  os = await ready();
  const trq = () => { const t = os.state(); return ["x", "y", "y2", "z", "a", "c", "s"].map((a) => t["trq_" + a]); };
  os.reset(); os.step(1000);
  let t = trq();
  // 75 kg on a screw of 5 mm: 0.59 Nm of the 4.38 that its motor has.
  check("at rest only Z has a load to hold", t[3] > 125 && t[3] < 145 && t.every((v, i) => i === 3 || Math.abs(v) < 10), t.join(" "));
  os.loadProgram("G90\nG1 Y-100 F15000\nM30\n"); os.start(); os.step(2);
  const peak = [0, 0, 0, 0, 0, 0, 0], low = [0, 0, 0, 0, 0, 0, 0];
  for (let i = 0; i < 1500 && os.state().program_state !== COMPLETE; ++i) { os.step(1); trq().forEach((v, k) => { peak[k] = Math.max(peak[k], v); low[k] = Math.min(low[k], v); }); }
  check("both Y motors work when Y moves, against it and then with it", low[1] < -100 && low[2] < -100 && peak[1] > 50 && peak[2] > 50 && peak[0] < 10, `${low[1]}..${peak[1]} and ${low[2]}..${peak[2]}`);
  // The spindle has 60 motion units per turn. It must still turn evenly.
  os.loadProgram("G90\nM3 S3000\nG4 P3000\nM30\n"); os.start(); os.step(1500);
  let enc = os.state().enc_s, least = 1e9, most = -1e9;
  for (let i = 0; i < 400; ++i) { os.step(0.25); const e = os.state().enc_s; least = Math.min(least, (e - enc) | 0); most = Math.max(most, (e - enc) | 0); enc = e; }
  check("the spindle turns evenly at 3000 rpm", least >= 104857 && most <= 104858, `${least}..${most} counts a cycle, torque ${os.state().trq_s / 10} %`);
  os.estop(); os.step(500); t = trq();
  check("no torque after E-STOP", t.every((v) => v === 0), t.join(" "));

  // Limits.
  os = await ready();
  os.loadProgram("G90\nG0 X900\nM30\n"); os.start(); os.step(5000);
  check("a program cannot leave the travel", mm(os.state()).join() === "-120,120,300" && os.state().program_state === FAULT && /soft limit: X/.test(os.faultText()),
    `X ${os.state().pos_x / U} state ${os.state().program_state}`);

  // The screen.
  os = await ready();
  const first = os.screen();
  check("the first picture is the whole screen", first && first.w === 1080 && first.h === 1920);
  const before = Buffer.from(first.pixels);
  let changed = 0;
  // Along the row of page tabs: some touch must change the page.
  for (let x = 60; x < 1080 && changed < 100000; x += 120) {
    os.touch(x, 1870, true); os.step(120); os.touch(x, 1870, false); os.step(300);
    const p = os.screen();
    if (!p) continue;
    changed = 0;
    for (let i = 0; i < before.length; i += 4) if (p.pixels[i] !== before[i] || p.pixels[i + 1] !== before[i + 1]) ++changed;
  }
  check("touching the screen changes the page", changed >= 100000, `${changed} pixels`);

  const t0 = process.hrtime.bigint();
  os.step(4000);
  const load = Number(process.hrtime.bigint() - t0) / 4e9 * 100;
  check("runs faster than real time", load < 60, `${load.toFixed(1)} % of real time`);

  console.log(failed ? `${failed} FAILED` : "all passed");
  process.exit(failed ? 1 : 0);
})().catch((e) => { console.error(String(e.stack).slice(0, 1500), "\nlast log:\n" + log.slice(-5).join("\n")); process.exit(1); });
