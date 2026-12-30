#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Writes miniOS's tool library and the tool file of the browser machine from
// machines/sim_tools.js.
// Usage: node scripts/wasm_tools.js [--check]
"use strict";
const fs = require("fs");
const path = require("path");
const root = path.join(__dirname, "..");
const { library, pockets, ZERO_LENGTH, CHANGER: C, SETTER: S, outline } = require(path.join(root, "machines", "sim_tools.js"));
const row = (kind, o) => [kind, ...Object.entries(o).map(([k, v]) => `${k}=${v}`)].join("\t") + "\n";
const head = "# SPDX-License-Identifier: MIT OR Apache-2.0\n# Written by scripts/wasm_tools.js from machines/sim_tools.js, do not edit.\n";

let lib = head + `# Tools with a PSC 40 shank (Capto C4, ISO 26623-1). length: from the face of the
# spindle to the tip, mm, without an extension; ext: the extension it usually has;
# reach: from the spindle axis to the edge of a turning tool; radius: of its nose, or
# of a cutter, whose end radius is corner. width: of a grooving insert, or how high the
# point of a threading one is. insert: its letter in ISO 1832. est=1: partly estimated.
`;
for (const t of library) {
  lib += row("item", { code: t.code, maker: t.maker, name: t.name, kind: t.kind, length: t.length, ext: t.ext, radius: t.radius,
    ...(t.kind === "turn" ? { reach: t.reach, insert: t.head.insert, ...(t.width ? { width: t.width } : {}) } : {}), ...(t.corner ? { corner: t.corner } : {}), ...(t.kind === "skive" ? { teeth: t.teeth, helix: t.helix, module: t.module } : {}), ...(t.est ? { est: 1 } : {}) });
}
let text = head + "# position: 0.0001 degrees of a round of the chain. The arm puts the old tool where the\n# new one was, so this is only where the tools begin.\n";
text += row("pod", { id: "magazine", title: "Magazine", axis: 6, motion: "rotary", clamp_required: 0, gauge_zero: ZERO_LENGTH, x: 0, y: C.pivot + C.reach, z: C.z + ZERO_LENGTH + C.pot });
pockets.forEach((p, i) => {
  const place = { pod: "magazine", index: i, position: Math.round(i * 3600000 / C.pockets) };
  text += row("station", !p ? { ...place, physical_tool: 0, virtual_tool: 0, name: "EMPTY" } : { ...place, physical_tool: i + 1, virtual_tool: i + 1,
    library: p.id, ext: p.ext, angle: p.angle, name: library[p.id].name });
});
text += row("changer", { pod: "magazine", arm_axis: 7, park: C.park, grip: C.grip, swap: C.swap, x: C.x, y: C.y, z: C.z, z_safe: C.safe, longest: C.longest, wide: C.wide, widest: C.widest, angle: C.angle,
  lower: "arm_lower", arm_up: "arm_is_up", arm_down: "arm_is_down", arm_locked: "arm_locked", rear: "rear_screen_open_cmd", rear_open: "rear_screen_is_open", rear_shut: "rear_screen_is_shut", in_line: "pocket_in_line",
  unclamp: "tool_unclamp", clamped: "tool_clamped", unclamped: "tool_unclamped", empty: "tool_missing", door: "magazine_door", door_opened: "magazine_open", door_shut: "magazine_shut" });
text += row("setter", { kind: "laser", x: S.x, y: S.y, z: S.z, radius: 0, z_safe: C.safe, signal: "tool_setter" });
text += row("probe", { output: "probe_on", signal: "probe_touch", error: "probe_error", battery: "probe_battery" });
text += row("lock", { output: "spindle_lock", locked: "spindle_locked", unlocked: "spindle_unlocked", teeth: 48 });
// The spindle's sensors and their limits. The motor's are those of Siemens for the 1FE1 (150 and 160 degrees, 4.5 mm/s);
// 60 and 70 degrees at the bearings and 2.8 mm/s are usual figures, not SKF's. The springs of the clamp move the drawbar at
// 61.5 bar when new (scripts/mill_spindle.py), 62.5 when it is seen to move; at 80 % of that the tool is held with 12 kN.
text += row("health", { front: "spindle_temp_front", rear: "spindle_temp_rear", winding: "spindle_temp_winding", vibration: "spindle_vibration", drawbar: "drawbar_place", oil: "release_oil",
  bearing_warn: 60, bearing_stop: 70, winding_warn: 150, winding_stop: 160, vibration_warn: 2.8, vibration_stop: 4.5, on_tool: 6.2, tolerance: 0.3, release_bar: 62.5, weak: 80 });
// The cradle under its own weight, by scripts/mill_sag.py: nanoradians and nanometres.
text += row("sag", { twist: 1500, twist_level: 0, droop: 240, twist_sure: 4000, droop_sure: 150 });
// Each insert must have the area that ISO 1832 gives its shape and inscribed circle, and
// end where the holder's reach and length say.
const cot = (deg) => 1 / Math.tan(deg * Math.PI / 180), AREA = { C: 1 / Math.sin(80 * Math.PI / 180), D: 1 / Math.sin(55 * Math.PI / 180), V: 1 / Math.sin(35 * Math.PI / 180),
  S: 1, T: 0.75 * Math.sqrt(3), W: 0.75 * (cot(40) + cot(80)), R: Math.PI / 4 };
for (const { code, head: h } of library) {
  if (!h) continue;
  const p = outline(h), area = Math.abs(p.reduce((n, q, i) => { const r = p[(i + 1) % p.length]; return n + q[0] * r[1] - r[0] * q[1]; }, 0) / 2);
  const wide = Math.max(...p.map((q) => q[0])), low = Math.min(...p.map((q) => q[1]));
  if ((AREA[h.insert] && Math.abs(area / h.ic ** 2 / AREA[h.insert] - 1) > 0.04) || (h.f && Math.abs(wide - h.f) > 0.02) || Math.abs(low) > 0.01) {
    console.error(`${code}: insert ${h.insert} of ${area.toFixed(1)} mm2 out to ${wide.toFixed(3)}, down to ${low.toFixed(3)}`); process.exitCode = 1;
  }
}
// Nothing may stand beside a wide tool, and none may be wider than the arm can swing past the walls.
const across = (p) => (p ? 2 * (library[p.id].kind === "turn" ? library[p.id].reach : library[p.id].radius) : 0);
pockets.forEach((p, i) => {
  if (across(p) > C.widest || (across(p) > C.wide && [1, C.pockets - 1].some((k) => pockets[(i + k) % C.pockets]))) { console.error(`T${i + 1} is ${across(p)} mm wide: too much, or a neighbour`); process.exitCode = 1; }
});
if (pockets.length !== C.pockets) { console.error(`${pockets.length} pockets listed, the chain has ${C.pockets}`); process.exitCode = 1; }
const files = { "hal/wasm/toolpods.tsv": text, "devices/embedded_tool_library.tsv": lib };
for (const [name, want] of Object.entries(files)) {
  const file = path.join(root, name);
  if (!process.argv.includes("--check")) { fs.writeFileSync(file, want); continue; }
  if (fs.existsSync(file) && fs.readFileSync(file, "utf8").replace(/\r/g, "") === want) continue;
  console.log(`${name} is old: run node scripts/wasm_tools.js`);
  process.exitCode = 1;
}
if (!process.exitCode) console.log(`${library.length} tools in the library, ${pockets.length} pockets`);
