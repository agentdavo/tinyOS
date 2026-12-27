// SPDX-License-Identifier: MIT OR Apache-2.0
// Gears and the cutters that skive them: the shape a gear should have, the edge its
// cutter needs, and what is left when that edge moves as the machine really moved.
// Used by the 3D machine and by scripts/wasm_gear_test.js. It takes nothing from the
// control. mm and radians; seen from above, angles go counterclockwise; a right-handed
// helix is positive.
"use strict";

const SimGear = (() => {
  const TAU = 2 * Math.PI, inv = (a) => Math.tan(a) - a;

  /** g: { teeth (negative = internal), module, helix, pressure = 20 degrees }. */
  function gear(g) {
    const internal = g.teeth < 0, z = Math.abs(g.teeth), m = g.module, b = g.helix || 0, an = g.pressure || Math.PI / 9;
    const at = Math.atan(Math.tan(an) / Math.cos(b)), r = m * z / (2 * Math.cos(b)), rb = r * Math.cos(at);
    const bb = Math.atan(Math.tan(b) * Math.cos(at)), out = internal ? -1 : 1;
    // Half the angle of a tooth space at radius R, null where there is no involute.
    const half = (R) => (R < rb ? null : Math.PI / (2 * z) + out * (inv(Math.acos(rb / R)) - inv(at)));
    return { internal, z, m, b, an, at, r, rb, half, tip: r + out * m, root: r - out * 1.25 * m,
      twist: Math.tan(b) / r,                                // of a tooth, per mm of height
      normal: rb * Math.cos(bb) };                           // mm on the flank per radian
  }

  /** Where the machine has to be: the same rules as cnc/gear.cpp, worked out again. */
  function mesh(w, c, side) {
    const plus = w.internal ? c.b - w.b : -(w.b + c.b);
    return { side, tilt: side * plus, centre: w.internal ? w.root - c.tip25 : w.root + c.tip25 };
  }

  /** A cutter: as an external gear, with tips `radius`. */
  function cutter(t) {
    const c = gear({ teeth: t.teeth, module: t.module, helix: t.helix });
    c.tip25 = t.radius;
    return c;
  }

  /** A point of the front of the cutter in the work. e: cutter's axis at x, y and its
   *  front at z, from the zero of the work; a: tilt; c: how far the table has turned
   *  clockwise. r, f: the point, seen from the cutter's axis. Returns [R, angle, height]. */
  function place(e, r, f) {
    const x = e.x + r * Math.cos(f), y = e.y + r * Math.sin(f);
    const y1 = y * e.ca - e.z * e.sa, h = y * e.sa + e.z * e.ca;
    return [Math.hypot(x, y1), Math.atan2(y1, x) + e.c, h];
  }

  /** The edges of one tooth for a flat front face: for each radius the half angles to
   *  the left and right at which the edge just reaches the flank of `w` and never goes
   *  behind it. This is what the maker of a cutter works out. */
  function edges(w, c, side, steps = 21) {
    const s = mesh(w, c, side), list = [], ratio = (w.internal ? 1 : -1) * c.z / w.z;
    const e = { x: side * s.centre, y: 0, z: 0, ca: Math.cos(s.tilt), sa: Math.sin(s.tilt), c: 0 };
    const towards = (side > 0) !== w.internal ? Math.PI : 0, gap = side > 0 ? 0 : Math.PI;
    const from = Math.max(c.r - 1.2 * c.m, 0), to = c.tip25;
    for (let i = 0; i < steps; ++i) {
      const r = from + (to - from) * i / (steps - 1), angle = [0, 0], where = [0, 0];
      let ok = true;
      for (const k of [0, 1]) {
        const sign = k ? -1 : 1;
        let half = (c.half(Math.max(r, c.rb)) === null ? 0 : Math.PI / c.z - c.half(Math.max(r, c.rb)));
        for (let n = 0; n < 12; ++n) {
          let least = Infinity, at = 0;
          for (let j = -160; j <= 160; ++j) {
            const f = j / 160 * 0.7;                          // of the cutter, ccw
            const p = clear(w, { ...e, c: -f * ratio }, r, towards + f + sign * half, gap, sign);
            if (p && p[0] < least) { least = p[0]; at = p[1]; }
          }
          if (least === Infinity) { ok = false; break; }
          half += least / c.normal;
          where[k] = at;
          if (Math.abs(least) < 1e-7) break;
        }
        angle[k] = half;
      }
      if (ok) list.push({ r, left: angle[0], right: angle[1], where });
    }
    return list;
  }

  /** How far a point of the edge is from the flank of the space around `gap`, mm along
   *  the normal, and where: [distance, R, height]. Negative = it has cut into it. */
  function clear(w, e, r, f, gap, sign) {
    const [R, at, h] = place(e, r, f), half = w.half(R);
    if (half === null || (w.internal ? R < w.tip : R > w.tip)) return null;
    let off = at - gap - h * w.twist;
    off -= Math.round(off / TAU) * TAU;
    // Beside each other, the left of the cutter meets the right of the space.
    return [(half - (w.internal ? sign : -sign) * off) * w.normal, R, h];
  }

  return { gear, cutter, mesh, place, edges, clear };
})();
if (typeof module !== "undefined") module.exports = SimGear;
