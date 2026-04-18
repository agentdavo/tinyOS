#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Round-trip verifier for the machine editor's TSV parsers.
//
// We extract the <script> block from index.html, stub out the parts that
// assume a browser, and evaluate the result in a fresh Function() scope so
// we're testing the exact code that ships in the editor. Expect byte-
// identical output for the two shipped kinematic TSVs and for
// devices/embedded_toolpods.tsv.

"use strict";
const fs = require("fs");
const path = require("path");

const HTML = fs.readFileSync(path.join(__dirname, "index.html"), "utf8");

// Grab everything between the last <script> (no src=) and </script>.
const scripts = [...HTML.matchAll(/<script(?![^>]*src=)[^>]*>([\s\S]*?)<\/script>/g)];
if (!scripts.length) { console.error("no inline <script> found"); process.exit(2); }
const source = scripts[scripts.length - 1][1];

// Sandbox: no window, no document. The module-export tail returns the API.
const exported = new Function("module", source + "\nreturn module.exports;")({exports:{}});

// __dirname is the editor's directory (machines/). Repo root is one up.
const repo = path.resolve(__dirname, "..");

function checkKinematic(relpath) {
  const p = path.join(repo, relpath);
  const original = fs.readFileSync(p, "utf8");
  const parsed = exported.parseKinematicTSV(original);
  const out = exported.serializeKinematicTSV(parsed);
  const ok = out === original;
  console.log(`[${ok ? "ok" : "FAIL"}] ${relpath}  (${original.length} -> ${out.length} bytes)`);
  if (!ok) {
    const a = original.split("\n"), b = out.split("\n");
    for (let i = 0; i < Math.max(a.length, b.length); ++i) {
      if (a[i] !== b[i]) {
        console.log(`  line ${i+1} diff:`);
        console.log(`    orig: ${JSON.stringify(a[i])}`);
        console.log(`    out : ${JSON.stringify(b[i])}`);
        break;
      }
    }
  }
  return ok;
}

function checkPods(relpath) {
  const p = path.join(repo, relpath);
  const original = fs.readFileSync(p, "utf8");
  const parsed = exported.parsePodsTSV(original);
  const out = exported.serializePodsTSV(parsed);
  const ok = out === original;
  console.log(`[${ok ? "ok" : "FAIL"}] ${relpath}  (${original.length} -> ${out.length} bytes)`);
  if (!ok) {
    const a = original.split("\n"), b = out.split("\n");
    for (let i = 0; i < Math.max(a.length, b.length); ++i) {
      if (a[i] !== b[i]) {
        console.log(`  line ${i+1} diff:`);
        console.log(`    orig: ${JSON.stringify(a[i])}`);
        console.log(`    out : ${JSON.stringify(b[i])}`);
        break;
      }
    }
  }
  return ok;
}

// Synthetic 22-column TSV (mesh_scale set on one row) — verifies the editor
// promotes to the new header width when scale != 1, and that round-tripping
// the resulting text is byte-identical.
function check22ColScale() {
  const text =
    "name,type,parent,dir_x,dir_y,dir_z,off_x,off_y,off_z,min,max,mesh,channel,motion_axis,obj_file,mesh_off_x,mesh_off_y,mesh_off_z,mesh_rot_x,mesh_rot_y,mesh_rot_z,mesh_scale\n" +
    "base,Fixed,-1,0,0,0,0,0,0,0,0,none,0,-1,,0,0,0,0,0,0,1\n" +
    "X,Linear,base,1,0,0,0,0,0,0,500,obj,0,0,part.stl,0,0,0,90,0,0,25.4\n";
  const parsed = exported.parseKinematicTSV(text);
  if (parsed.axes[1].mesh_scale !== 25.4) {
    console.log(`[FAIL] 22-col parse: mesh_scale=${parsed.axes[1].mesh_scale}`);
    return false;
  }
  const out = exported.serializeKinematicTSV(parsed);
  const ok = out === text;
  console.log(`[${ok ? "ok" : "FAIL"}] 22-col mesh_scale round-trip  (${text.length} -> ${out.length} bytes)`);
  if (!ok) {
    console.log(`  orig: ${JSON.stringify(text)}`);
    console.log(`  out : ${JSON.stringify(out)}`);
  }
  return ok;
}

function originOf(chain, name) {
  const i = chain.axes.findIndex(a => a.name === name);
  const w = exported.computeForwardKinematics(chain).world[i];
  return [w[12], w[13], w[14]];
}

function checkForwardKinematics() {
  // mill3 is a VMC: Z moves the head up, while X/Y move the table, whose
  // dirs are negated (ISO 841) so the spindle's position in the table frame
  // reads back the commanded X/Y.
  const text = fs.readFileSync(path.join(repo, "machines/kinematic_mill3.tsv"), "utf8");
  const chain = exported.parseKinematicTSV(text);
  const z0 = originOf(chain, "Z");
  chain.axes.find(a => a.name === "Z").position = 100;
  chain.axes.find(a => a.name === "X").position = 30;
  chain.axes.find(a => a.name === "Y").position = 20;
  const z1 = originOf(chain, "Z");
  const t = originOf(chain, "X");
  const spindleInTable = [z1[0] - t[0], z1[1] - t[1]];
  const ok = Math.abs(z1[2] - z0[2] - 100) < 1e-4 &&
             Math.abs(spindleInTable[0] - 30) < 1e-4 && Math.abs(spindleInTable[1] - 20) < 1e-4;
  console.log(`[${ok ? "ok" : "FAIL"}] forward kinematics: Z+100 lifts the head ` +
              `${(z1[2] - z0[2]).toFixed(3)}; X30 Y20 puts the spindle at ` +
              `(${spindleInTable.map(v => v.toFixed(3)).join(", ")}) on the table`);
  return ok;
}

// The editor's built-in templates carry an inline copy of each shipped TSV
// (for file:// use). scripts/gen_machines.py writes both; make sure they match.
function checkTemplates() {
  let ok = true;
  for (const [name, tpl] of Object.entries(exported.TEMPLATES)) {
    if (!tpl.file || tpl.text == null) continue;
    const file = fs.readFileSync(path.join(__dirname, tpl.file), "utf8");
    const same = file === tpl.text;
    if (!same) ok = false;
    console.log(`[${same ? "ok" : "FAIL"}] template ${name} matches machines/${tpl.file}`);
  }
  return ok;
}

let pass = 0, fail = 0;
for (const r of [
  checkKinematic("machines/kinematic_mill3.tsv"),
  checkKinematic("machines/kinematic_mill5.tsv"),
  checkKinematic("machines/kinematic_millturn.tsv"),
  checkKinematic("machines/kinematic_default_5axis.tsv"),
  checkPods("devices/embedded_toolpods.tsv"),
  // The lights-out scheduler reads these via the same line-based
  // parser as toolpods, so the editor reuses parsePodsTSV /
  // serializePodsTSV for both. Round-trip must be byte-identical so
  // edits land in git without churn.
  checkPods("devices/embedded_pallets.tsv"),
  checkPods("devices/embedded_jobs.tsv"),
  check22ColScale(),
  checkForwardKinematics(),
  checkTemplates(),
]) {
  if (r) ++pass; else ++fail;
}
console.log(`\n${pass} passed, ${fail} failed.`);
process.exit(fail ? 1 : 0);
