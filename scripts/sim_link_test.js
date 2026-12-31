#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// The address of sim.html: what is written comes back, and a wrong link does no harm.
"use strict";
const fs = require("fs"), path = require("path");
const Link = require("../machines/sim_link.js");
const html = fs.readFileSync(path.join(__dirname, "..", "machines", "sim.html"), "utf8");
const demos = [...html.matchAll(/<option value="(demo_[^"]+)"/g)].map((m) => m[1]);
const views = [...html.matchAll(/data-view="([^"]+)"/g)].map((m) => m[1]);
let failed = 0;
const check = (name, ok, detail = "") => { if (!ok) ++failed; console.log(`${ok ? "PASS" : "FAIL"}  ${name}  ${detail}`); };
const same = (a, b) => { const k = (o) => JSON.stringify(Object.entries(o).sort()); return k(a) === k(b); };

check("the page has demos and views", demos.length >= 9 && views.length >= 10, `${demos.length}, ${views.length}`);
for (const split of [true,false]) {
  const s = {demo:demos[0], view:"work", split, run:true};
  check("split screen " + split, same(Link.read(Link.write(s), demos, views), s));
}
let bad = "";
for (const demo of demos) for (const view of views) { const s = { demo, view }; if (!same(Link.read(Link.write(s), demos, views), s)) bad = Link.write(s); }
check("each demo in each view comes back", bad === "", bad);
const all = { demo: demos[0], view: "work", eye: [230, -420, 330], at: [0, 0, 20], run: true, speed: "4", enclosure: true, clear: true };
check("and so does everything at once", same(Link.read(Link.write(all), demos, views), all), Link.write(all));
check("the camera is whole millimetres, never -0", Link.write({ eye: [1.4, -0.2, 2.6], at: [0, 0, 0] }) === "#eye=1,0,3&at=0,0,0");
for (const wrong of ["", "#", "#demo=../../secret", "#demo=https://example.com/x", "#view=constructor", "#eye=1,2&at=0,0,0", "#eye=1,,3&at=0,0,0", "#eye=NaN,0,1&at=0,0,0",
  "#eye=1e9,0,0&at=0,0,0", "#eye=5,5,5&at=5,5,5", "#eye=1,2,3", "#speed=1000&run=yes&enclosure=2&castings=x", "#%E0%A4%A"])
  check(`nothing comes of "${wrong}"`, same(Link.read(wrong, demos, views), {}));
if (failed) console.log(`${failed} failed`);
process.exitCode = failed ? 1 : 0;
