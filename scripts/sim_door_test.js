#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Aims jets of coolant at the edges of the closed door and lets every drop bounce between the
// sheets as they are drawn (machines/sim_frame.js), gaps and all. sim_flow_test.js takes the
// closed door for a wall; this one shows that it may. A drop keeps a fifth of its speed across
// a sheet and three quarters along it, and sprays by 15 %: a guess, on the wet side. Water that comes to rest on a sheet is
// pushed on, any way, by what comes after it, until it finds a hole or an edge.
// Usage: node scripts/sim_door_test.js [case] [--worn]     --worn: without anything of rubber, only to see how much hangs on it
"use strict";
const fs = require("fs"), path = require("path"), root = path.join(__dirname, "..");
const Frame = new Function(fs.readFileSync(path.join(root, "machines", "sim_frame.js"), "utf8") + "\nreturn Frame;")();
const R = Frame.room, args = process.argv.slice(2), worn = args.includes("--worn"), only = args.find((a) => !a.startsWith("--"));
let failed = 0, seed = 7;
const rnd = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 4294967296; }, spread = (w) => (rnd() + rnd() - 1) * w;

// ----- the sheets near the door, in cells of 24 x 24 mm across and up
const CELL = 24, IN = -250, cells = new Map(), tris = [];
function triangle(q) {
  const lo = [0, 1, 2].map((k) => Math.min(q[k], q[3 + k], q[6 + k])), hi = [0, 1, 2].map((k) => Math.max(q[k], q[3 + k], q[6 + k]));
  if (lo[1] > IN) return;
  const i = tris.push(q) - 1;
  for (let a = Math.floor(lo[0] / CELL); a <= Math.floor(hi[0] / CELL); ++a) for (let b = Math.floor(lo[2] / CELL); b <= Math.floor(hi[2] / CELL); ++b) {
    const k = a * 4096 + b; if (!cells.has(k)) cells.set(k, []); cells.get(k).push(i);
  }
}
function box(x0, y0, z0, x1, y1, z1) {
  const p = (i) => [i & 1 ? x1 : x0, i & 2 ? y1 : y0, i & 4 ? z1 : z0];
  for (const [a, b, c, d] of [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]) { triangle([...p(a), ...p(b), ...p(c)]); triangle([...p(a), ...p(c), ...p(d)]); }
}
for (const n of ["cabin floor", "cabin front", "cabin left", "cabin right", "cabin door", ...(worn ? [] : ["cabin seals"])]) {
  const m = Frame[n]; if (!m) continue;
  for (let i = 0; i < m.t.length; i += 3) triangle([0, 1, 2].flatMap((k) => [0, 1, 2].map((c) => m.p[3 * m.t[i + k] + c] / 100)));
}
const [dy, half, d0, d1] = R.door;
box(-half + 34, dy - 6, d0 + 42, half - 34, dy + 6, d1 - 34);                 // the pane

/** The first sheet between p and p + d: how far, and its normal towards p. */
const hit = { t: 0, n: [0, 0, 0] };
function first(p, d) {
  hit.t = 2;
  const a0 = Math.floor(Math.min(p[0], p[0] + d[0]) / CELL), a1 = Math.floor(Math.max(p[0], p[0] + d[0]) / CELL), b0 = Math.floor(Math.min(p[2], p[2] + d[2]) / CELL), b1 = Math.floor(Math.max(p[2], p[2] + d[2]) / CELL);
  for (let a = a0; a <= a1; ++a) for (let b = b0; b <= b1; ++b) for (const i of cells.get(a * 4096 + b) || []) {
    const q = tris[i], ax = q[3] - q[0], ay = q[4] - q[1], az = q[5] - q[2], bx = q[6] - q[0], by = q[7] - q[1], bz = q[8] - q[2];
    const nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx, det = -(d[0] * nx + d[1] * ny + d[2] * nz);
    if (Math.abs(det) < 1e-9) continue;
    const ox = p[0] - q[0], oy = p[1] - q[1], oz = p[2] - q[2], t = (ox * nx + oy * ny + oz * nz) / det;
    if (t < 0 || t > 1 || t >= hit.t) continue;
    const ex = oy * d[2] - oz * d[1], ey = oz * d[0] - ox * d[2], ez = ox * d[1] - oy * d[0];
    const u = (bx * ex + by * ey + bz * ez) / det, w = -(ax * ex + ay * ey + az * ez) / det;
    if (u < -1e-6 || w < -1e-6 || u + w > 1 + 1e-6) continue;
    const l = Math.hypot(nx, ny, nz) * (det > 0 ? 1 : -1);
    hit.t = t; hit.n[0] = nx / l; hit.n[1] = ny / l; hit.n[2] = nz / l;
  }
  return hit.t <= 1;
}
/** One drop until it is out ("out"), under the panel behind the rim ("rim"), or back inside. */
function follow(p, v) {
  for (let i = 0, time = 0; i < 9000 && time < 9; ++i) {
    const dt = Math.min(0.002, 6 / (Math.hypot(...v) + 1)), d = [v[0] * dt, v[1] * dt, (v[2] - 4905 * dt) * dt];
    time += dt; v[2] -= 9810 * dt;
    if (first(p, d)) {
      // It stops a little before the sheet, on the way it came: that is clear of every other sheet too.
      const go = Math.max(0, hit.t - 0.02 / Math.hypot(...d));
      const n = hit.n, vn = v[0] * n[0] + v[1] * n[1] + v[2] * n[2], fast = Math.hypot(...v), s = [spread(1), spread(1), spread(1)], sn = s[0] * n[0] + s[1] * n[1] + s[2] * n[2];
      for (let k = 0; k < 3; ++k) { p[k] += d[k] * go; v[k] = 0.75 * (v[k] - vn * n[k]) + 0.2 * Math.abs(vn) * n[k] + 0.15 * Math.max(fast, n[2] > 0.5 ? 900 : 0) * (s[k] - sn * n[k] + Math.abs(sn) * n[k]); }
    } else for (let k = 0; k < 3; ++k) p[k] += d[k];
    if (p[1] < R.front - 1) return "out";
    if (p[1] < R.apron[2] - 1 && p[2] < R.apron[3] + 20) return "rim";
    if (p[1] > IN || p[2] < R.apron[3] - 25 || p[2] > 1000) return "in";
  }
  return "left";
}

// ----- where the jets point: at a gap, from inside, at 5, 20 and 60 m/s
const [wide, high] = R.open, [, , , bottom] = [0, 0, 0, d0];
const along = () => (2 * rnd() - 1) * (wide - 5), jet = (x, y, z, from) => {
  const f = from(), at = [x + spread(8), y + spread(8), z + spread(12)], l = Math.hypot(at[0] - f[0], at[1] - f[1], at[2] - f[2]), s = [5000, 20000, 60000][Math.floor(rnd() * 3)];
  return [f, at.map((q, k) => (q - f[k]) / l * s)];
};
const CASES = {
  "below": () => jet(along(), dy - 8, bottom - 10, () => [along(), IN - 5 - rnd() * 60, bottom - 60 + rnd() * 160]),
  "above": () => jet(along(), dy - 8, d1 + 10, () => [along(), IN - 5 - rnd() * 60, d1 - 200 + rnd() * 260]),
  "beside": () => { const s = rnd() < 0.5 ? -1 : 1; return jet(s * half, dy, bottom + rnd() * (d1 - bottom), () => [s * (half - 250 * rnd()), IN - 5 - rnd() * 60, bottom + rnd() * (d1 - bottom)]); },
  "corners": () => { const s = rnd() < 0.5 ? -1 : 1, z = rnd() < 0.5 ? bottom - 8 : d1 + 8; return jet(s * (wide + 5), dy - 6, z, () => [s * (wide - 200 * rnd()), IN - 5 - rnd() * 60, z - 80 + rnd() * 160]); },
  "standing in the folds": () => [rnd() < 0.5 ? [along(), R.front + 7, -108] : [(2 * rnd() - 1) * (half - 8), dy, d1 + 3], [0, 0, 0]],
  "running down behind the panel": () => [[along(), R.front + 2.3, 700 + rnd() * 200], [0, -20, -200]],
};
const N = 40000;
for (const name of only ? [only] : Object.keys(CASES)) {
  const n = { out: 0, rim: 0, in: 0, left: 0 };
  for (let i = 0; i < N; ++i) { const [p, v] = CASES[name](); ++n[follow(p, v)]; }
  const ok = worn || n.out + n.rim <= N * 0.001 && n.left <= N * 0.02;
  if (!ok) ++failed;
  console.log(`${worn ? "note" : ok ? "PASS" : "FAIL"}  ${name}${worn ? ", rubber worn away" : ""}: ${(100 * n.out / N).toFixed(2)} % through the door, ${(100 * n.rim / N).toFixed(2)} % behind the rim, ${(100 * n.left / N).toFixed(1)} % stays between the sheets, ${(100 * n.in / N).toFixed(1)} % back on the apron or in the room`);
}
if (failed) { console.log(`${failed} FAILED`); process.exit(1); }
