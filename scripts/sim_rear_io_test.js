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
const outputs = ["lower", "rear", "unclamp", "door"];
const inputs = ["arm_up", "arm_down", "arm_locked", "rear_open", "rear_shut", "in_line",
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
assert.equal(proposed.get("rear_screen_open_cmd"), "DO");
for (const p of ["open", "shut"]) assert.equal(proposed.get("rear_screen_is_" + p), "DI");
assert.deepEqual(["DO", "DI"].map(d => [...proposed.values()].filter(x => x === d).length), [4, 11]);
console.log("Changer schedule verified. Legacy 5 DO / 11 DI. Upright pockets and two screens 4 DO / 11 DI.");
