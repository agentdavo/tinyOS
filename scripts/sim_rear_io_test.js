// SPDX-License-Identifier: MIT OR Apache-2.0
// Check the proposed schedule against the simulator's logical changer signals.
// The simulator uses writable bits even for feedback, so derive direction by role.
"use strict";
const fs = require("node:fs"), assert = require("node:assert/strict");
function rows(file) {
  return fs.readFileSync(require("node:path").join(__dirname, "..", file), "utf8")
    .split(/\r?\n/).filter(l => l && !l.startsWith("#")).map(l => l.split("\t"));
}
const [, ...io] = rows("machines/carousel_io.tsv");
const [, ...fields] = rows("hal/wasm/toolpods.tsv").find(r => r[0] === "changer");
const changer = Object.fromEntries(fields.map(f => f.split("=")));
const outputs = ["lower", "unclamp", "door"];
const inputs = ["arm_up", "arm_down", "arm_locked", "in_line",
                "clamped", "unclamped", "empty", "door_opened", "door_shut"];
const configured = new Map([...outputs, ...inputs].map(k => [changer[k], outputs.includes(k) ? "DO" : "DI"]));
const proposed = new Map();
for (const [group, dir, old, next] of io) {
  if (group === "Pocket tilt") assert.equal(next, "-");
  else {
    assert.ok(next && next !== "-" && !proposed.has(next), next);
    if (old !== "-") assert.equal(next, old);
    assert.equal(configured.get(next), dir, next);
    configured.delete(next);
    proposed.set(next, dir);
  }
}
assert.equal(configured.size, 0);
assert.equal(proposed.get("magazine_door"), "DO");
for(const s of ["magazine_open","magazine_shut"]) assert.equal(proposed.get(s),"DI");
assert.deepEqual(["DO", "DI"].map(d => [...proposed.values()].filter(x => x === d).length), [3, 9]);
const read = file => fs.readFileSync(require("node:path").join(__dirname,"..",file),"utf8").replace(/\r\n/g,"\n");
const ui = read("devices/embedded_ui.tsv");
const defaults = read("tools/ui_editor/index.html").split("const DEFAULT_UI_TSV = `")[1].split("`;")[0];
assert.equal(defaults.trim(),ui.trim(),"Run tools/ui_editor/sync_defaults.sh after changing the operator UI");
assert.doesNotMatch(ui,/text=POT (UP|DOWN)/i);
assert.doesNotMatch(read("machines/demo_tools.ngc"),/pot swings/i);
const signals = rows("hal/wasm/signals.tsv").map(([, ...fields])=>Object.fromEntries(fields.map(f=>f.split("="))));
assert.ok(!signals.some(s=>s.name.startsWith("rear_screen_")));
const addresses = new Set();
for(const name of proposed.keys()){
  const matches=signals.filter(s=>s.name===name);
  assert.equal(matches.length,1,name);
  const s=matches[0];
  addresses.add([s.master,s.slave,s.bit].join("/"));
}
assert.equal(addresses.size,proposed.size,"Each simulated changer signal needs its own bit");
for(const [group,,old] of io) if(group==="Pocket tilt")
  assert.ok(!signals.some(s=>s.name===old) && !Object.values(changer).includes(old),old);
console.log("Changer schedule verified. Legacy 5 DO / 11 DI. One front screen, 3 DO / 9 DI.");
