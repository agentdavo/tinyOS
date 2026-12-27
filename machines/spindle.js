// SPDX-License-Identifier: MIT OR Apache-2.0
// The page of the spindle: its section, from what scripts/mill_spindle.py --page writes to
// sim_spindle.js, and what moves in it when a tool is released or the shaft is locked.
"use strict";

(() => {
  const $ = (id) => document.getElementById(id), NS = "http://www.w3.org/2000/svg";
  const { figures: F, stroke, lift, push, springs, oil, weak, parts } = SpindleData;
  const el = (tag, at, into) => { const e = document.createElementNS(NS, tag); for (const k in at) e.setAttribute(k, at[k]); if (into) into.append(e); return e; };
  const f1 = (v) => v.toFixed(1), whole = (v) => Math.round(v).toLocaleString("en"), kN = (v) => `${f1(v / 1000)} kN`;

  // The holder is not a part of the spindle; only its outline, simplified, as sim_tools.js draws it.
  const half = [[0, -34], [6, -34], [6, -15], [14, -15], [14, -9], [16, -9], [16, -4], [14, -4], [14, 0], [10.7, 0], [10.2, 18.4], [9.6, 19], [8.85, 19], [8.25, 18], [8.25, 15.5], [9.15, 14.4], [9.15, 12.6], [8.25, 11.5],
    [8.25, 5], [5.2, 5], [5.2, 1], [0, 1]];
  const holder = { name: "Tool holder, Capto C3", note: "simplified: its polygon sits in the taper of the shaft, its face on the shaft's face", n: 1, loops: [[[...half, ...half.map(([x, z]) => [-x, z]).reverse()]]] };
  const all = [holder, ...parts];

  // Colour by what a part is for.
  const KIND = [[/^Tool holder/, "tool", "Tool"], [/Switch|Sensor|Temperature|Vibration|Readhead|Encoder ring|Target/, "sensor", "Sensors"], [/^SKF/, "bearing", "Bearings"], [/Cooling jacket/, "water", "Water"], [/^Siemens/, "motor", "Motor"],
    [/Disc spring/, "spring", "Springs"], [/Drawbar|segment/, "bar", "Tool clamp"], [/Locking ring|Release piston/, "oil", "Moved by oil"], [/^Shaft|Locknut|Sleeve|Plug|Claws|Seat of/, "shaft", "Turns with the shaft"], [/./, "housing", "Housing"]];
  const kindOf = (q) => KIND.find(([re]) => re.test(q.name));

  const STATES = {
    cut: { title: "Milling", ring: 0, bar: 0, seg: 0, piston: 0, tool: 0, lock: 0, release: 0,
      say: `The disc springs pull the drawbar up with ${kN(F.spring_force)}. Its cone spreads the six segments into the groove of the holder, which makes about ${whole(F.pull[1] / 1000)} kN of it. No oil pressure is needed, so the tool stays in when the power or the oil fails. Nothing that stands still touches the shaft but the bearings.` },
    lock: { title: "Locked for turning", ring: -lift, bar: 0, seg: 0, piston: 0, tool: 0, lock: 1, release: 0,
      say: `Oil presses the locking ring down by ${f1(lift)} mm. Its teeth grip the shaft and the housing at once, at any of 48 angles, 7.5° apart; M19 uses steps of 22.5°. The ring holds with ${kN(F.lock)}, ${F.lock_safety.toFixed(1)} times what 2,000 N at a turning tool needs, and the cutting force goes round the bearings and the motor.` },
    open: { title: "Tool released", ring: 0, bar: -stroke.tool, seg: -1, piston: -(stroke.tool + 1.5), tool: -push, lock: 0, release: 1,
      say: `Oil pushes the piston on the drawbar with up to ${kN(F.release)}. The cylinder hooks into the claws of the shaft, so the bearings do not feel that force. The cone lets the segments fall inwards, and the last ${f1(push)} mm push the holder out of its taper. Air through the drawbar keeps chips out.` },
    none: { title: "No tool", ring: 0, bar: stroke.release - stroke.tool, seg: 0.21, piston: 0, tool: null, lock: 0, release: 0,
      say: `Without a holder to pull on, the drawbar goes ${f1(stroke.release - stroke.tool)} mm further up. The sensor sees that, so the control knows that the clamp has closed on nothing.` },
  };

  // ----- the drawing: z from the face to the right, x up
  const TOP = 104, svg = el("svg", { viewBox: "-42 -112 446 224", role: "img", "aria-label": "Section through the spindle, its nose on the left" });
  $("stage").append(svg);
  el("line", { x1: -38, x2: 402, y1: 0, y2: 0, stroke: "#5d676b", "stroke-width": 0.25, "stroke-dasharray": "7 1.5 1 1.5" }, svg);
  const press = {}, body = el("g", {}, svg), over = el("g", {}, svg);
  const path = (loops) => loops.map((l) => "M" + l.map(([x, z]) => `${z} ${-x}`).join("L") + "Z").join("");
  // What is drawn first lies below: housings, then what is inside them.
  const layer = { housing: 0, water: 1, motor: 2, bearing: 3, shaft: 4, spring: 5, bar: 6, oil: 7, tool: 5.5, sensor: 8 };
  for (const q of all) q.kind = kindOf(q);
  for (const q of [...all].sort((a, b) => layer[a.kind[1]] - layer[b.kind[1]])) {
    q.g = el("g", { class: "part" }, body);
    el("title", {}, q.g).textContent = q.name;
    q.moving = [];
    for (const loops of q.loops) {
      // Segments go inwards, each on its own side; everything else as a whole.
      const g = el("g", { class: "moves" }, q.g), up = loops[0].reduce((s, [x]) => s + x, 0) > 0 ? 1 : -1;
      el("path", { d: path(loops), fill: `var(--${q.kind[1]})`, "fill-rule": "evenodd" }, g);
      q.moving.push({ g, up });
    }
    q.g.addEventListener("click", () => choose(q));
  }
  const chamber = (name, loops) => { press[name] = el("path", { class: "press", d: path(loops) }, body); };
  const both = (r0, r1, z0, z1) => [1, -1].map((s) => [[s * r0, z0], [s * r1, z0], [s * r1, z1], [s * r0, z1]]);
  const ring = parts.find((q) => q.name === "Locking ring").loops[0][0], ringTop = Math.max(...ring.map((p) => p[1]));
  chamber("lock", both(36, 47, ringTop - lift, ringTop + 0.5));
  const pist = parts.find((q) => q.name === "Release piston").loops[0][0], pistTop = Math.max(...pist.map((p) => p[1]));
  chamber("release", both(7, 20, pistTop - stroke.tool - 1.5, pistTop));

  // ----- numbers, in the order along the shaft: what is outside on top, what is inside below
  const span = (q) => { const p = q.loops.flat(2); return [Math.min(...p.map((v) => v[1])), Math.max(...p.map((v) => v[1])), Math.max(...p.map((v) => Math.abs(v[0])))]; };
  /** A point inside the part, on the side `s`, near the middle of its largest outline there. */
  function spot(q, s) {
    let best = null, size = 0;
    for (const l of q.loops.flat()) {
      const x = l.map((p) => p[0] * s), z = l.map((p) => p[1]);
      const area = (Math.max(...x) - Math.min(...x)) * (Math.max(...z) - Math.min(...z));
      if (area > size && Math.max(...x) > 0) { size = area; best = l; }
    }
    if (!best) return null;
    const inside = (x, z) => { let c = false; for (let i = 0, j = best.length - 1; i < best.length; j = i++) { const [a, b] = best[i], [d, e] = best[j]; if (b > z !== e > z && x < (d - a) * (z - b) / (e - b) + a) c = !c; } return c; };
    const zs = best.map((p) => p[1]), xs = best.map((p) => p[0]), z0 = Math.min(...zs), z1 = Math.max(...zs), x0 = Math.min(...xs), x1 = Math.max(...xs);
    let at = null, far = 1e9;
    for (let i = 1; i < 60; ++i) for (let k = 1; k < 30; ++k) {
      const z = z0 + (z1 - z0) * i / 60, x = x0 + (x1 - x0) * k / 30, d = Math.abs(i - 30) / 30 + Math.abs(k - 15) / 15 + (x * s <= 0 ? 9 : 0);
      if (d < far && inside(x, z)) { far = d; at = [x, z]; }
    }
    return at;
  }
  const outer = [], inner = [];
  for (const q of all) (/housing|Housing|Lantern|Cover|Switch|SKF|jacket|stator|Readhead|Sensor|Temperature|Vibration|Encoder ring|Locking|cylinder|Screw/.test(q.name) && spot(q, 1) ? outer : inner).push(q);
  const rows = [];
  for (const [set, s] of [[outer, 1], [inner, -1]]) {
    const list = set.map((q) => ({ q, at: spot(q, s) || spot(q, -s) })).filter((r) => r.at).sort((a, b) => a.at[1] - b.at[1]);
    // Side by side at least 13 mm apart, each as near to its part as that allows.
    const gap = 13, x = list.map((r) => r.at[1]);
    for (let pass = 0; pass < 200; ++pass) for (let i = 1; i < x.length; ++i) { const d = gap - (x[i] - x[i - 1]); if (d > 0) { x[i] += d / 2; x[i - 1] -= d / 2; } }
    const low = Math.max(0, -34 - x[0]), high = Math.max(0, x[x.length - 1] - 396);
    list.forEach((r, i) => rows.push({ ...r, s, x: x[i] + low - high }));
  }
  rows.sort((a, b) => b.s - a.s || a.x - b.x).forEach((r, i) => {
    const y = -r.s * TOP, q = r.q;
    q.no = i + 1;
    q.lead = el("polyline", { class: "lead", points: `${r.x},${y + r.s * 4.4} ${r.x},${y + r.s * 11} ${r.at[1]},${-r.at[0]}` }, over);
    q.dot = el("circle", { cx: r.at[1], cy: -r.at[0], r: 0.9, fill: "#1d2326" }, over);
    q.ball = el("circle", { class: "ball", cx: r.x, cy: y, r: 4.4 }, over);
    el("text", { class: "no", x: r.x, y }, over).textContent = q.no;
    q.ball.addEventListener("click", () => choose(q));
  });

  // ----- states
  let state = "cut", chosen = null;
  const buttons = {};
  for (const [k, s] of Object.entries(STATES)) {
    const b = buttons[k] = document.createElement("button");
    b.type = "button"; b.textContent = s.title;
    b.onclick = () => { state = k; chosen = null; show(); };
    $("states").append(b);
  }
  function show() {
    const s = STATES[state];
    for (const k in buttons) buttons[k].setAttribute("aria-pressed", String(k === state));
    for (const q of all) {
      const z = q === holder ? s.tool || 0 : /^Drawbar|^Target/.test(q.name) ? s.bar : q.name === "Locking ring" ? s.ring : q.name === "Release piston" ? s.piston : 0;
      for (const m of q.moving) {
        if (/^Disc spring/.test(q.name)) m.g.style.transform = `translate(${springs[0]}px,0) scale(${1 + s.bar / springs[1]},1) translate(${-springs[0]}px,0)`;
        else m.g.style.transform = `translate(${z}px,${q.name === "Clamping segment" ? -m.up * s.seg : 0}px)`;
      }
      q.g.classList.toggle("on", q === chosen); if (q.ball) { q.ball.classList.toggle("on", q === chosen); q.lead.classList.toggle("on", q === chosen); }
      if (q.row) q.row.classList.toggle("on", q === chosen);
    }
    holder.g.style.visibility = s.tool === null ? "hidden" : "visible";
    if (holder.lead) for (const e of [holder.lead, holder.dot]) e.style.visibility = holder.g.style.visibility;
    press.lock.classList.toggle("on", !!s.lock); press.release.classList.toggle("on", !!s.release);
    const say = $("say"); say.replaceChildren();
    const h = document.createElement("strong"), p = document.createElement("p");
    h.textContent = chosen ? `${chosen.no}. ${chosen.name}` : s.title;
    p.textContent = chosen ? (chosen.note ? chosen.note[0].toUpperCase() + chosen.note.slice(1) + "." : "") : s.say;
    say.append(h, p);
    const sees = [["Tool clamped", state === "cut" || state === "lock"], ["Tool released", state === "open"], ["Clamped, but no tool", state === "none"], ["Lock down: shaft held", state === "lock"], ["Lock up: shaft free", state !== "lock"]];
    $("sees").replaceChildren(...sees.map(([t, on]) => { const r = document.createElement("tr"), d = document.createElement("td"), l = document.createElement("span"), v = document.createElement("td"); l.className = "lamp" + (on ? " on" : ""); d.append(l, t); v.textContent = on ? "yes" : "no"; r.append(d, v); return r; }),
      ...[["Angle of the shaft", "26 bits a turn, from the ring on the shaft itself"], ["Place of the drawbar", "miniOS uses the three positions above. The sensor also gives it to 0.01 mm: on a tool it has to end at 6.2 mm, or there is a chip or a worn gripper"], ["Force of the springs", "from the pressure of the release oil at the moment when the drawbar begins to move, 62.5 bar when new. Measured at every tool change; miniOS warns below 80 %"], ["Temperature", "front and rear bearings, winding of the motor. miniOS warns at 60 °C in the bearings and stops at 70; 150 and 160 °C in the winding"], ["Vibration", "at the front bearings: imbalance, worn bearings, chatter, a crash. Warning at 2.8 mm/s, stop at 4.5. All of it is on miniOS's page SPINDLE, under SERVICE"]].map(row));
  }
  function row([a, b]) { const r = document.createElement("tr"); for (const t of [a, b]) { const d = document.createElement("td"); d.textContent = t; r.append(d); } return r; }
  function choose(q) { chosen = chosen === q ? null : q; show(); }

  // ----- tables
  $("facts").append(...[
    ["Stiffness at the face", `${whole(F.k_face)} N/µm sideways, ${whole(F.k_axial)} N/µm along the axis, at rest`],
    ["First bending", `${whole(F.hz[0])} Hz with a tool; it turns at ${whole(F.rpm / 60)} Hz`],
    ["Speed the front bearings allow", `${whole(F.oil[0])} rpm with oil and air, ${whole(F.grease[0])} rpm with grease. It needs oil and air.`],
    ["Motor", `${whole(F.motor)} Nm for good, ${whole(F.motor_burst)} Nm for 40 % of the time, ${f1(F.power)} kW`],
    ["Tool clamp", `${whole(F.pull[1] / 1000)} kN, between ${whole(F.pull[2] / 1000)} and ${whole(F.pull[0] / 1000)} kN depending on friction. Below ${whole(weak / 1000)} kN the springs should be changed.`],
    ["Springs", `${F.springs[0]} groups of ${F.springs[1]} disc springs, ${whole(F.springs[2])} mm long, inside the shaft`],
    ["Lock", `${kN(F.lock)} at ${whole(oil)} bar; 2,000 N at a turning tool needs ${kN(F.apart + F.tilt)}`],
    ["What turns", `${(F.inertia * 1000).toFixed(1)} g m² without a tool; the shaft is ${whole(F.length)} mm long`]].map(row));
  $("parts").append(...all.filter((q) => q.no).sort((a, b) => a.no - b.no).map((q) => {
    const r = document.createElement("tr"), [no, name, note] = [0, 1, 2].map(() => document.createElement("td")), sw = document.createElement("span");
    no.className = "no"; no.textContent = q.no; sw.className = "sw"; sw.style.background = `var(--${q.kind[1]})`; sw.title = q.kind[2];
    name.append(sw, q.n > 1 ? `${q.n} × ${q.name}` : q.name); note.textContent = q.note || ""; note.className = "note";
    r.append(no, name, note); r.onclick = () => choose(q); q.row = r;
    return r;
  }));
  show();
})();
