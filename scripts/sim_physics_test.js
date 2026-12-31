// SPDX-License-Identifier: MIT OR Apache-2.0
// Checks the cutting model of the browser machine against sums done by hand, and the heat
// in the work against what has to come out. Needs no wasm: node scripts/sim_physics_test.js
"use strict";
const fs = require("fs"), path = require("path"), machines = path.join(__dirname, "../machines");
global.THREE = require(`${machines}/vendor/three.min.js`);
const Heat = require(`${machines}/sim_heat.js`), Stock = require(`${machines}/sim_stock.js`), Tools = require(`${machines}/sim_tools.js`), P = require(`${machines}/sim_physics.js`);
let bad = 0;
const check = (what, ok, say) => { console.log(`${ok ? "PASS" : "FAIL"}  ${what}  ${say}`); if (!ok) ++bad; };
const near = (what, is, want, part) => check(what, Math.abs(is - want) <= Math.abs(want) * part, `${is.toPrecision(4)}, by hand ${want.toPrecision(4)}`);

// C motor. Check both profiles against the same motor used in the panel.
{
  const d=P.C_DRIVE, spec=P.cDuty(d.continuous,3000);
  for(const profile of ["hal/wasm/topology.tsv","devices/embedded_topology.tsv"]){
    const line=fs.readFileSync(path.join(__dirname,"..",profile),"utf8").split("\n").find(l=>l.includes("role=servo") && l.includes("axis_name=C\t"));
    check(profile,line.includes("turn_rpm="+d.rpm+"\tturn_accel="+d.ramp+"\t"),"C speed / ramp");
  }
  near("C nominal winding loss",spec.loss,323,1e-6);
  near("C electrical frequency",spec.hz,900,1e-6);
  near("C line back EMF RMS",spec.backEMF,114,1e-6);
  near("C regeneration energy J",spec.energy,8883,.001);
  near("C nominal water rise K including drag",spec.rise,4.55,.003);
  const ramp=d.drag+d.inertia*d.ramp*Math.PI/30;
  check("C unloaded ramp",ramp<d.plan,ramp+" Nm");
  for (const [key,depth,feed,expected] of [["aluminium",1,.06,6.07],["steel",.4,.06,5.96],["aluminium",4,.4,69.6]]) {
    const m=P.MATERIAL[key], torque=d.drag+.048*m.kc*depth*feed**(1-m.mc);
    near("C turning "+key+" at R48",torque,expected,.005);
    check("C overload indication",(P.cDuty(torque,600).loss===null)===(depth===4),P.cDuty(torque,600).status);
  }
  check("C flow loss",P.cDuty(7,600,2,0).rise===null,"no cooling estimate");
}

// ----- force. A full slot: the middle of one turn, from the integrals of cos a and h^-mc.
{
  const m = { kc: 1000, mc: 0, kr: 0.3, ka: 0.1 }, R = 5, z = 4, ap = 3, fz = 0.1, t = P.teeth(m, R, z, ap, fz, -R, R, 1), one = z * m.kc * ap * fz / (2 * Math.PI);
  near("slot: force round the axis", t.round, one * 2, 0.02);
  near("slot: force against the feed", -t.f, one * 0.3 * Math.PI / 2, 0.02);
  near("slot: force across the feed", Math.abs(t.l), one * Math.PI / 2, 0.02);
  const half = P.teeth(m, R, z, ap, fz, 0, R, 1), other = P.teeth(m, R, z, ap, fz, 0, R, -1);
  check("side milling: the other way round pushes the other way", half.f < 0 && other.f > 0, `${half.f.toFixed(0)} N and ${other.f.toFixed(0)} N in the feed`);
  near("the work of the teeth is the metal times kc", t.round * 2 * Math.PI * R, m.kc * ap * 2 * R * fz * z, 0.02);
}
// ----- the tool as a beam: one plain bar has a textbook answer.
{
  const L = 60, r = 5, b = P.beam({ gauge: L, solids: [{ r, from: 0, to: L }] }), I = Math.PI * r ** 4 / 4;
  near("bar: bends by F L^3 / 3 E I", b.flex, L ** 3 / (3 * 6e5 * I), 1e-6);
  const mu = 14.5e-9 * Math.PI * r * r;                      // t/mm
  near("bar: first frequency", b.hz, 3.516 / (2 * Math.PI) * Math.sqrt(6e5 * I / mu) / L ** 2, 0.12);
}
{
  // The modal fit and the static twin-belt study have distinct boundary conditions.
  const {stiffness: s, dynamic} = require("./mill_modal_reference.json");
  const text = fs.readFileSync(`${machines}/sim_parts.js`, "utf8");
  const {spindle} = JSON.parse(text.split("const Parts = ")[1].trim().slice(0,-1));
  check("cutting model matches the modal study and spindle", ["x", "y", "z"].every((k) => Math.abs(s[k] - P.FRAME[k]) < 0.1) && Math.abs(spindle.k_face - P.NOSE_K.side) < 1 && Math.abs(spindle.k_axial - P.NOSE_K.along) < 1, JSON.stringify(P.FRAME));
  check("and as easy to swing", Math.abs(Math.min(dynamic.x[0], dynamic.y[0]) - P.SWING) < 0.05, P.SWING + " N/um");
}
// ----- heat
const M = P.MATERIAL.aluminium, group = () => new THREE.Group();
{
  const h = new Heat.Cpu(), b = new Stock.Block(group(), false);
  h.reset(b, M);
  h.add(0.004, h.source({ x: 0, y: 0, z0: 40, z1: 51, r0: 0, r1: 8 }, 500), 0, 0);
  const T = Heat.TABLE; let sum = 0, asked = 0;
  for (let i = 0; i < 25; ++i) { h.add(0.004, null, 0, 0); }
  near("500 J into the block are still there after 0.1 s", h.stats.joules, 500, 0.002);
  for (let i = 0; i < 2500; ++i) h.add(0.004, null, 0, 0);
  const even = 500 / (80 * 80 * 50 * M.cap);
  check("after 10 s the heat has spread", h.stats.top < even * 1.25 && h.stats.mean > even * 0.85, `hottest ${h.stats.top.toFixed(2)} K, all of it even would be ${even.toFixed(2)} K`);
  const before = h.stats.joules, t0 = h.stats.mean; for (let i = 0; i < 2500; ++i) h.add(0.004, null, 0, 0);
  // The bottom is a little colder than the middle: 1 + h L / 3 k.
  near("the table takes h A dT", before - h.stats.joules, T * 6400 * (t0 + h.stats.mean) / 2 * 10 / (1 + T * 50 / (3 * M.alpha * M.cap)), 0.05);
  const dry = h.stats.joules; h.survey(new Float32Array(64 * 64).fill(1), 64); for (let i = 0; i < 2500; ++i) h.add(0.004, null, 2.5e-5, 8e-3);
  check("coolant takes it away faster", dry - h.stats.joules > 4 * (before - dry), `${(before - dry).toFixed(1)} J dry, ${(dry - h.stats.joules).toFixed(1)} J wet, in 10 s each`);
}
{
  // A wave through the depth has a known answer.
  const h = new Heat.Cpu(), b = new Stock.Block(group(), false); h.reset(b, M);
  const n = h.n; for (let l = 0; l < h.layers; ++l) for (let k = 0; k < n * n; ++k) h.T[l * n * n + k] = 100 * (1 + Math.cos(Math.PI * (l + 0.5) / h.layers));
  h.asleep = false; h.m = { ...M, cap: 1e6 };                // nothing gets out
  let t = 0; while (t < 1) { h.conduct(h.limit, 0, 0); t += h.limit; }
  near("a wave through the depth fades as exp(-a k^2 t)", (h.T[0] - h.T[(h.layers - 1) * n * n]) / (200 * Math.cos(Math.PI / 2 / h.layers)), Math.exp(-M.alpha * (Math.PI / 50) ** 2 * t), 0.02);
}
// ----- a whole cut: a 10 mm end mill, 5 mm deep, half its width, up one side of the block.
{
  const c = new P.Cutting(), b = new Stock.Block(group(), false), item = Tools.library.find((t) => t.name === "END MILL 10"), gauge = item.length + item.ext;
  const held = { item, gauge, slack: 0, solids: Tools.solids(item, item.ext), edge: null }, s = { tool_held: 1, spindle_rpm: 6000, table_rpm: 0, table_turning: 0, coolant: 0 };
  const pose = (y) => { const q = { p: [40, y, 45], u: [0, 0, 1], d: [1, 0, 0], n: [0, 1, 0] }; return { ...q, lathe: { p: q.p.slice(), u: q.u } }; };
  const F = 1800 / 60, dt = 0.004; let from = pose(-30), o;
  for (let i = 0; i < 400; ++i) { const to = pose(-30 + F * dt * (i + 1)); b.pass(from, to, true, held); o = c.step(dt, s, b, held, to); from = to; }
  near("depth of the cut", o.ap, 5, 0.03); near("width of the cut", o.ae, 5, 0.08);
  near("volume for each second", o.rate, 5 * 5 * F, 0.08);
  const fz = F / 100 / 4;                                    // half the width is a quarter turn, h between 0 and fz
  near("chip in the middle", o.h, fz * 2 / Math.PI, 0.08);
  near("torque is power over speed", o.torque, o.power / (100 * 2 * Math.PI), 1e-6);
  check("power", o.power > 0.85 * 750 * 700 * fz ** -0.25 / 1000 && o.power < 1.35 * 750 * 700 * fz ** -0.25 / 1000, `${o.power.toFixed(0)} W, with the thickest chip ${(750 * 700 * fz ** -0.25 / 1000).toFixed(0)} W`);
  check("the numbers make sense", o.peak >= o.force && o.bend > 1 && o.bend < 200 && o.limit > 0.05 && o.limit < 10 && o.edge < 660 && o.hot > 20, `force ${o.force.toFixed(0)} N, most ${o.peak.toFixed(0)} N, bends ${o.bend.toFixed(1)} um, chatter over ${o.limit.toFixed(2)} mm, edge ${o.edge.toFixed(0)}, chip ${o.chip.toFixed(0)}, ${(o.share * 100).toFixed(0)} % into the work, hottest ${o.hot.toFixed(1)}`);
  check("the work got what the model gave it, less what was cut away or cooled", c.heat.stats.joules < c.intoWork && c.heat.stats.joules > 0.3 * c.intoWork, `${c.heat.stats.joules.toFixed(1)} of ${c.intoWork.toFixed(1)} J`);
  for (let i = 0; i < 200; ++i) o = c.step(dt, s, b, held, from);
  check("nothing is cut: nothing pushes", o.power === 0 && o.force === 0 && o.bend === 0, `${o.power} W`);
}
if (bad) { console.log(`${bad} failed`); process.exit(1); }
