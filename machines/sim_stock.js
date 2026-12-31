// SPDX-License-Identifier: MIT OR Apache-2.0
// What the browser machine cuts. Block: a field of heights, square or round, for
// milling, drilling and turning. GearBlank: a disc or a ring whose tooth spaces come
// from where the encoders say spindle, table and slides were. Both count what they
// lose, for the chips, the cutting force and the heat in sim_physics.js.
"use strict";

const SimStock = ((Gear, Heat, Shape, Hob) => {
  const TAU = Math.PI * 2;
  const CELLS = 4;                               // per mm
  const SIZE = { block: { x: 80, y: 80, z: 50 }, round: { r: 48, z: 50 } };   // bolted to the table from below
  const FIELD = 64;                              // coolant on the work: a map this wide
  const RAW = [0.50, 0.53, 0.56], CUT = [0.80, 0.83, 0.86];                   // as sawn, and freshly cut

  /** The material of the work: bright where it was cut, it glows with the heat of the
   *  cut and shines where coolant stands on it. `size`: mm the map covers. */
  function material(size) {
    const map = new THREE.DataTexture(new Uint8Array(FIELD * FIELD * 4), FIELD, FIELD, THREE.RGBAFormat);
    map.magFilter = map.minFilter = THREE.LinearFilter;
    map.needsUpdate = true;
    const m = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.42, metalness: 0.55, vertexColors: true, flatShading: true, side: THREE.DoubleSide });
    m.userData.field = map;
    const heat = m.userData.heat = { heatMap: { value: null }, heatDim: { value: new THREE.Vector3(1, 1, 1) }, heatSize: { value: new THREE.Vector3(size, size, 50) }, heatShow: { value: 0 }, heatFull: { value: 60 } };
    m.onBeforeCompile = (s) => {
      const deep = typeof WebGL2RenderingContext !== "undefined";      // else no heat to be seen
      s.uniforms.field = { value: map }; Object.assign(s.uniforms, heat);
      s.vertexShader = "varying vec2 vField; varying vec3 vPlace;\n" + s.vertexShader.replace("#include <begin_vertex>", `#include <begin_vertex>\n vField = position.xy / ${size.toFixed(1)} + 0.5; vPlace = position;`);
      s.fragmentShader = "uniform sampler2D field;\nvarying vec2 vField; varying vec3 vPlace;\n" + (deep ? Heat.LOOKUP : "") + s.fragmentShader
        .replace("#include <color_fragment>", "#include <color_fragment>\n vec4 onIt = texture2D(field, vField);\n diffuseColor.rgb *= 1.0 - 0.35 * onIt.g;")
        .replace("#include <roughnessmap_fragment>", "#include <roughnessmap_fragment>\n roughnessFactor = mix(roughnessFactor, 0.06, onIt.g);")
        .replace("#include <emissivemap_fragment>", `#include <emissivemap_fragment>\n ${deep ? `if (heatShow > 0.5) {
  float hot = heatAt(vPlace);
  if (heatShow < 1.5) { float g = clamp(hot / 80.0, 0.0, 1.0); totalEmissiveRadiance += g * g * vec3(1.0, 0.26, 0.05); }
  else { diffuseColor.rgb *= 0.12; totalEmissiveRadiance += pow(heatColour(hot / heatFull), vec3(2.2)) * 0.9; }
 }` : ""}`);
    };
    return m;
  }

  function mesh(parent, geometry, size) {
    const m = new THREE.Mesh(geometry, material(size));
    m.castShadow = m.receiveShadow = true;
    m.userData.os = false;
    parent.add(m);
    return m;
  }

  class Block {
    constructor(parent, round) {
      this.round = round;
      this.top = round ? SIZE.round.z : SIZE.block.z;
      this.size = round ? SIZE.round.r * 2 : Math.max(SIZE.block.x, SIZE.block.y);
      const pos = [], idx = [], edge = [], Z = this.top, N = CELLS;
      if (round) {
        const nr = this.nr = SIZE.round.r * N, na = this.na = 512;
        pos.push(0, 0, Z);
        for (let k = 1; k <= nr; ++k) for (let j = 0; j < na; ++j) pos.push(k / N * Math.cos(j / na * TAU), k / N * Math.sin(j / na * TAU), Z);
        const v = (k, j) => (k ? 1 + (k - 1) * na + j % na : 0);
        for (let j = 0; j < na; ++j) {
          idx.push(0, v(1, j), v(1, j + 1));
          for (let k = 1; k < nr; ++k) idx.push(v(k, j), v(k + 1, j), v(k, j + 1), v(k + 1, j), v(k + 1, j + 1), v(k, j + 1));
          edge.push(v(nr, j));
        }
      } else {
        const nx = this.nx = SIZE.block.x * N, ny = this.ny = SIZE.block.y * N, w = nx + 1;
        for (let j = 0; j <= ny; ++j) for (let i = 0; i <= nx; ++i) pos.push((i - nx / 2) / N, (j - ny / 2) / N, Z);
        for (let j = 0; j < ny; ++j) for (let i = 0; i < nx; ++i) {
          const a = j * w + i;
          idx.push(a, a + 1, a + w, a + 1, a + w + 1, a + w);
        }
        for (let i = 0; i < nx; ++i) edge.push(i);
        for (let j = 0; j < ny; ++j) edge.push(j * w + nx);
        for (let i = nx; i > 0; --i) edge.push(ny * w + i);
        for (let j = ny; j > 0; --j) edge.push(j * w);
      }
      // The sides hang from the edge of the top.
      const base = pos.length / 3;
      edge.forEach((v) => pos.push(pos[3 * v], pos[3 * v + 1], 0));
      edge.forEach((v, k) => {
        const n = (k + 1) % edge.length;
        idx.push(v, base + k, base + n, v, base + n, edge[n]);
      });
      const g = new THREE.BufferGeometry();
      this.pos = new THREE.Float32BufferAttribute(pos, 3);
      this.col = new THREE.Float32BufferAttribute(new Float32Array(pos.length), 3);
      g.setAttribute("position", this.pos);
      g.setAttribute("color", this.col);
      g.setIndex(idx);
      this.mesh = mesh(parent, g, this.size);
      this.cells = base;
      this.from = Infinity; this.to = -1;                    // vertices the graphics card has not seen
      this.hit = new Int32Array(base);
      // How far each cell is from the axis of the table, in cells, and what is the
      // highest at that distance: a turning tool meets the whole ring.
      this.ring = new Int16Array(base);
      let last = 0;
      for (let v = 0; v < base; ++v) { this.ring[v] = Math.round(Math.hypot(pos[3 * v], pos[3 * v + 1]) * N); last = Math.max(last, this.ring[v]); }
      this.high = new Float32Array(last + 1);
      this.low = new Float32Array(last + 1);
      // How far a cell beside a cut is from the edge the cutter left, plus where metal
      // is: between the cells the probe finds the wall from it (hal/wasm/sim_work.hpp).
      this.edge = new Float32Array(base);
      this.area = new Float32Array(base);
      for (let v = 0; v < base; ++v) this.area[v] = round ? Math.max(this.ring[v], 0.25) / N * TAU / this.na / N : 1 / (N * N);
      this.renew();
    }
    renew() {
      for (let v = 0; v < this.cells; ++v) this.pos.array[3 * v + 2] = this.top;
      for (let v = 0; v < this.col.array.length; v += 3) this.col.array.set(RAW, v);
      this.high.fill(this.top);
      this.edge.fill(1e3);
      this.stale = false;
      this.removed = 0;
      this.taken();
      this.from = 0; this.to = this.pos.count - 1;
    }
    /** What was cut since the last call: volume v, the same times its depth, x and y, and
     *  the heights it was between. */
    taken() { const c = this.cut; this.cut = { v: 0, d: 0, x: 0, y: 0, lo: 1e9, hi: -1e9 }; return c; }
    /** Before a picture is drawn: only what has changed goes to the graphics card. */
    upload() {
      if (this.to < this.from) return;
      for (const a of [this.pos, this.col]) { a.updateRange.offset = this.from * 3; a.updateRange.count = (this.to - this.from + 1) * 3; a.needsUpdate = true; }
      this.from = Infinity; this.to = -1;
    }
    lower(v, z) {
      const at = 3 * v, h = this.pos.array, deep = h[at + 2] - z, V = deep * this.area[v], c = this.cut;
      this.removed += V;
      c.v += V; c.d += V * deep; c.x += V * h[at]; c.y += V * h[at + 1];
      if (z < c.lo) c.lo = z;
      if (h[at + 2] > c.hi) c.hi = h[at + 2];
      h[at + 2] = z;
      this.col.array[at] = CUT[0]; this.col.array[at + 1] = CUT[1]; this.col.array[at + 2] = CUT[2];
      if (v < this.from) this.from = v;
      if (v > this.to) this.to = v;
    }
    /** Height of the work at x, y; below 0 beside it. */
    height(x, y) {
      const N = CELLS;
      if (this.round) {
        const k = Math.round(Math.hypot(x, y) * N);
        if (k > this.nr) return -1;
        return this.pos.array[3 * (k ? 1 + (k - 1) * this.na + ((Math.round(Math.atan2(y, x) / TAU * this.na) % this.na) + this.na) % this.na : 0) + 2];
      }
      const i = Math.round(x * N + this.nx / 2), j = Math.round(y * N + this.ny / 2);
      return i < 0 || j < 0 || i > this.nx || j > this.ny ? -1 : this.pos.array[3 * (j * (this.nx + 1) + i) + 2];
    }
    rings() {
      if (this.stale) {
        this.high.fill(0);
        for (let v = 0; v < this.cells; ++v) { const h = this.pos.array[3 * v + 2]; if (h > this.high[this.ring[v]]) this.high[this.ring[v]] = h; }
        this.stale = false;
      }
      return this.high;
    }
    /** Puts the cells inside a rectangle into `hit` and returns how many. */
    find(x0, x1, y0, y1) {
      const N = CELLS;
      let n = 0;
      if (!this.round) {
        const { nx, ny } = this, w = nx + 1;
        const i0 = Math.max(0, Math.ceil(x0 * N + nx / 2)), i1 = Math.min(nx, Math.floor(x1 * N + nx / 2));
        const j0 = Math.max(0, Math.ceil(y0 * N + ny / 2)), j1 = Math.min(ny, Math.floor(y1 * N + ny / 2));
        for (let j = j0; j <= j1; ++j) for (let i = i0; i <= i1; ++i) this.hit[n++] = j * w + i;
        return n;
      }
      const cx = Math.max(x0, Math.min(0, x1)), cy = Math.max(y0, Math.min(0, y1));       // nearest to the middle
      const far = Math.max(Math.hypot(x0, y0), Math.hypot(x1, y0), Math.hypot(x0, y1), Math.hypot(x1, y1));
      const k0 = Math.max(1, Math.ceil(Math.hypot(cx, cy) * N)), k1 = Math.min(this.nr, Math.floor(far * N));
      if (cx === 0 && cy === 0) this.hit[n++] = 0;
      let from = 0, count = this.na;
      if (cx !== 0 || cy !== 0) {
        const mid = Math.atan2((y0 + y1) / 2, (x0 + x1) / 2);
        let lo = 0, hi = 0;
        for (const x of [x0, x1]) for (const y of [y0, y1]) {
          let d = Math.atan2(y, x) - mid;
          d -= Math.round(d / TAU) * TAU;
          lo = Math.min(lo, d); hi = Math.max(hi, d);
        }
        from = Math.floor((mid + lo) / TAU * this.na); count = Math.min(this.na, Math.ceil((mid + hi) / TAU * this.na) - from + 1);
      }
      for (let k = k0; k <= k1; ++k) for (let c = 0; c < count; ++c) this.hit[n++] = 1 + (k - 1) * this.na + ((from + c) % this.na + this.na) % this.na;
      return n;
    }
    /** Tool from pose a to b, each { p: tip, u: axis up into the spindle } in
     *  the frame of the work. `tool.solids`: cylinders { r, from, to, shape } along
     *  the axis; the first is the cutter. Cuts if `turning`. Returns 0, 1 for the
     *  cutter in the material, 2 for its holder. */
    pass(a, b, turning, tool) {
      const len = Math.hypot(b.p[0] - a.p[0], b.p[1] - a.p[1], b.p[2] - a.p[2]);
      const lean = Math.hypot(b.u[0] - a.u[0], b.u[1] - a.u[1], b.u[2] - a.u[2]) * 40;
      // Half a millimetre leaves 4 um between two places of a 16 mm cutter.
      const steps = Math.max(1, Math.ceil((len + lean) / Math.min(0.5, Math.max(0.1, tool.solids[0].r / 12))));
      let touched = 0;
      for (let s = 1; s <= steps; ++s) {
        const t = s / steps, mix = (k, i) => a[k][i] + (b[k][i] - a[k][i]) * t;
        const p = [mix("p", 0), mix("p", 1), mix("p", 2)], u = [mix("u", 0), mix("u", 1), mix("u", 2)];
        for (let i = 0; i < tool.solids.length; ++i) {
          const c = tool.solids[i];
          if (this.at(p, u, turning && !!c.cuts, c)) touched = Math.max(touched, c.cuts ? 1 : 2);
        }
      }
      // Also where no cell got lower: a circle closes in pieces shorter than the cells.
      if (turning && tool.solids[0].cuts && a.u[2] > 0.999999 && b.u[2] > 0.999999) this.border(a.p, b.p, tool.solids[0]);
      return touched;
    }
    /** An upright cutter went from a to b: where its side left a wall. */
    border(a, b, c) {
      const R = c.r, z = Math.min(a[2], b[2]) + c.from + (c.shape === "ball" ? R : c.shape === "drill" ? 0.6 * R : 0);
      if (z >= this.top) return;
      const n = this.find(Math.min(a[0], b[0]) - R - 1.1, Math.max(a[0], b[0]) + R + 1.1, Math.min(a[1], b[1]) - R - 1.1, Math.max(a[1], b[1]) + R + 1.1);
      const h = this.pos.array, dx = b[0] - a[0], dy = b[1] - a[1], L = dx * dx + dy * dy;
      for (let q = 0; q < n; ++q) {
        const i = this.hit[q], v = 3 * i;
        if (h[v + 2] < z - 0.02) continue;                   // it passed above
        const px = h[v] - a[0], py = h[v + 1] - a[1], t = L > 0 ? Math.max(0, Math.min(1, (px * dx + py * dy) / L)) : 0;
        const d = Math.hypot(px - t * dx, py - t * dy) - R, was = this.edge[i];
        // A step in the floor of a wider pocket has an edge of its own.
        if (d < 1.1 && (d < was || (d > 0 && was < 0 && -was > d && h[v + 2] > z + 0.02))) this.edge[i] = d;
      }
    }
    /** For the probe: the outline, and what was cut. */
    feel() {
      const h = new Float32Array(this.cells);
      for (let v = 0; v < this.cells; ++v) h[v] = this.pos.array[3 * v + 2];
      return this.round ? { kind: 2, a: SIZE.round.r, b: 0, top: this.top, bore: 0, nu: this.nr, nv: this.na, height: h, edge: this.edge }
        : { kind: 1, a: SIZE.block.x / 2, b: SIZE.block.y / 2, top: this.top, bore: 0, nu: this.nx + 1, nv: this.ny + 1, height: h, edge: this.edge };
    }
    at(p, u, cuts, c) {
      if (u[2] < 0.05) return false;
      const R = c.r, wide = (k) => R * Math.sqrt(Math.max(0, 1 - u[k] * u[k]));
      const a = [0, 1, 2].map((k) => p[k] + u[k] * c.from), b = [0, 1, 2].map((k) => p[k] + u[k] * c.to);
      if (a[2] - wide(2) > this.top) return false;
      const n = this.find(Math.min(a[0], b[0]) - wide(0), Math.max(a[0], b[0]) + wide(0), Math.min(a[1], b[1]) - wide(1), Math.max(a[1], b[1]) + wide(1));
      const h = this.pos.array, L = c.to - c.from, k2 = 1 - u[2] * u[2];
      let touched = false;
      for (let q = 0; q < n; ++q) {
        const v = 3 * this.hit[q], top = h[v + 2];
        if (top <= 0) continue;
        // Where the upright through this cell is inside the cylinder.
        const dx = h[v] - a[0], dy = h[v + 1] - a[1];
        const s = dx * u[0] + dy * u[1];                     // along the axis at the height of its end
        const d2 = dx * dx + dy * dy, rr = d2 - s * s - R * R;
        const skip = c.shape === "ball" ? R : 0;
        let lo = (skip - s) / u[2], hi = (L - s) / u[2];
        let inside = true;
        if (k2 < 1e-9) { if (rr > 0) inside = false; } else {
          const m = s * u[2] / k2, d = m * m - rr / k2;
          if (d < 0) inside = false; else { const e = Math.sqrt(d); lo = Math.max(lo, m - e); hi = Math.min(hi, m + e); }
        }
        if (hi <= lo) inside = false;
        if (c.shape === "ball") {                            // and the ball at its end
          const m = u[2] * R, gx = dx - u[0] * R, gy = dy - u[1] * R, d = R * R - gx * gx - gy * gy;
          if (d > 0) { const e = Math.sqrt(d); lo = inside ? Math.min(lo, m - e) : m - e; hi = inside ? Math.max(hi, m + e) : m + e; inside = true; }
        }
        if (!inside) continue;
        if (c.shape === "drill" && k2 < 1e-9) lo += Math.sqrt(d2) * 0.6;       // 118 degrees
        const z = a[2] + lo;
        // Only from above: a height cannot show a hole with a roof.
        if (z >= top || a[2] + hi < top) continue;
        // The last hundredth is cut too, or a floor would stay high for the probe; but
        // it is no collision.
        if (z >= top - 0.011) { if (cuts) { this.lower(this.hit[q], Math.max(0, z)); this.stale = true; } continue; }
        touched = true;
        if (cuts) { this.lower(this.hit[q], Math.max(0, z)); this.stale = true; }
      }
      return touched;
    }
    /** The same for the edge of a turning tool while the table stands still. Only what
     *  is 0.8 mm deep in the work counts: the tool may leave the groove it has cut. */
    stab(p, tool) {
      const top = this.pos.array, e = tool.edge;
      const mx = e.reduce((n, q) => n + q[0], 0) / e.length, mz = e.reduce((n, q) => n + q[1], 0) / e.length;
      for (const [x0, z0] of e) {
        const k = Math.min(1, 0.8 / Math.hypot(mx - x0, mz - z0)), x = x0 + (mx - x0) * k, z = z0 + (mz - z0) * k;
        const q = [0, 1, 2].map((i) => p.p[i] + p.d[i] * x + p.u[i] * z);
        if (q[2] < 0 || q[2] > this.top) continue;
        const n = this.find(q[0] - 0.25, q[0] + 0.25, q[1] - 0.25, q[1] + 0.25);
        for (let i = 0; i < n; ++i) if (top[3 * this.hit[i] + 2] > q[2] + 0.02) return true;
      }
      return false;
    }
    /** A turning tool while the table turns. Poses as pose() gives them, in the frame
     *  that tilts but does not turn: `d` is the way the edge points, `n` out of its
     *  face. `way`: +1 if the table turns against the clock from above. Returns 0, 1
     *  for a cut, 2 for the holder in the material, 3 for the back of the insert. */
    turn(a, b, way, tool) {
      const N = CELLS, len = Math.hypot(b.p[0] - a.p[0], b.p[1] - a.p[1], b.p[2] - a.p[2]), steps = Math.max(1, Math.ceil(len * N * 2));
      const high = this.rings(), rings = high.length, low = this.low;
      let touched = 0, first = rings, last = -1;
      low.fill(1e9);
      const put = (k, z) => { if (z < low[k]) { low[k] = z; if (k < first) first = k; if (k > last) last = k; } };
      for (let s = 1; s <= steps; ++s) {
        const t = s / steps, p = [0, 1, 2].map((i) => a.p[i] + (b.p[i] - a.p[i]) * t);
        for (const c of tool.solids) {                       // the holder first: rings it is over
          if (b.u[2] < 0.999) continue;
          const d = Math.hypot(p[0], p[1]), z = p[2] + c.from;
          for (let k = Math.max(0, Math.ceil((d - c.r) * N)); k <= Math.min(rings - 1, (d + c.r) * N); ++k) if (high[k] > z + 0.02) touched = 2;
        }
        let was = null;
        const n = tool.edge.length;
        for (let e = 0; e <= n; ++e) {
          const [x, z] = tool.edge[e % n];
          const q = [0, 1, 2].map((i) => p[i] + b.d[i] * x + b.u[i] * z), at = Math.hypot(q[0], q[1]) * N, k = Math.round(at);
          // The rings between two points of the edge get the height between them.
          if (was && Math.abs(at - was[0]) > 0.5) {
            const lo = Math.max(0, Math.ceil(Math.min(at, was[0]))), hi = Math.min(rings - 1, Math.floor(Math.max(at, was[0])));
            for (let i = lo; i <= hi; ++i) { const h = was[1] + (q[2] - was[1]) * (i - was[0]) / (at - was[0]); if (h < high[i] - 0.011) put(i, h); }
          }
          was = [at, q[2]];
          if (k >= rings || q[2] >= high[k] - 0.011) continue;
          put(k, q[2]);
          // The material has to come towards the face of the insert.
          if (k > N && way * (-q[1] * b.n[0] + q[0] * b.n[1]) > 0) touched = Math.max(touched, 3);
        }
      }
      if (touched > 1) return touched;
      const h = this.pos.array;
      const one = (v) => {
        const m = Math.max(0, low[this.ring[v]]);
        if (h[3 * v + 2] > m) { this.lower(v, m); touched = 1; }
      };
      if (last < 0) return touched;
      if (!this.round) for (let v = 0; v < this.cells; ++v) one(v);
      else {
        if (first === 0) one(0);
        for (let v = 1 + (Math.max(1, first) - 1) * this.na; v < 1 + last * this.na; ++v) one(v);
      }
      // On a round blank the insert applies a common ceiling to every
      // vertex of each touched ring. Its maximum falls to min(old, ceiling)
      // even if an earlier milling operation left some vertices lower.
      if (touched && this.round) {
        for (let k = first; k <= last; ++k) high[k] = Math.min(high[k], Math.max(0, low[k]));
      } else if (touched) this.stale = true;
      return touched;
    }
  }

  /** A ring gauge to calibrate the probe with: exactly 50 mm inside, hard and ground. */
  class Gauge {
    constructor(parent) {
      this.r = 25; this.R = 45; this.top = SIZE.block.z; this.size = 2 * this.R; this.removed = 0;
      const { r, R, top } = this, pts = [[r, 1], [r + 1, 0], [R - 1, 0], [R, 1], [R, top - 1], [R - 1, top], [r + 1, top], [r, top - 1], [r, 1]].map((p) => new THREE.Vector2(...p));
      const g = new THREE.LatheGeometry(pts, 128); g.rotateX(TAU / 4);
      g.setAttribute("color", new THREE.Float32BufferAttribute(new Float32Array(g.attributes.position.count * 3).fill(0.82), 3));
      this.mesh = mesh(parent, g, this.size);
      this.mesh.material.roughness = 0.18; this.mesh.material.flatShading = false;
    }
    renew() {}
    upload() {}
    height(x, y) { const d = Math.hypot(x, y); return d >= this.r && d <= this.R ? this.top : -1; }
    /** Nothing cuts it: the first solid that gets into it has hit it. */
    pass(a, b, turning, tool) {
      for (const c of tool.solids) {
        const d = Math.hypot(b.p[0], b.p[1]), z = b.p[2] + c.from;
        if (z < this.top - 0.05 && d + c.r > this.r + 0.05 && d - c.r < this.R - 0.05) return 2;
      }
      return 0;
    }
    turn(a, b, way, tool) { return this.pass(a, b, false, tool); }
    stab() { return false; }
    feel() { return { kind: 2, a: this.R, b: 0, top: this.top, bore: this.r, nu: 0, nv: 0 }; }
  }

  /** Near the edge of the table a block with a ball of exactly 20 mm on a stem, its middle
   *  100 mm high, to find with the probe where the axes of the machine are. Far out and high
   *  up it moves most when the table tilts and turns: 135 mm is as far as X, and Z at
   *  A-60, still reach round it. The probe is calibrated on it too, so no ring is needed. */
  class BallGauge {
    constructor(parent) {
      this.top = SIZE.block.z; this.size = 40; this.removed = 0;
      const g = new THREE.Group(), b = this.ball = { r: 10, x: 135, y: 0, z: 100, stem: 5, half: 17, high: 58 };
      parent.add(g);
      const put = (geometry, z, rough) => { const m = mesh(g, geometry, this.size); geometry.setAttribute("color", new THREE.Float32BufferAttribute(new Float32Array(geometry.attributes.position.count * 3).fill(0.82), 3)); m.position.set(b.x, b.y, z); m.material.roughness = rough; m.material.flatShading = false; };
      put(new THREE.SphereGeometry(b.r, 64, 40), b.z, 0.12);
      const rod = (r, z0, z1) => { const q = new THREE.CylinderGeometry(r, r, z1 - z0, 48); q.rotateX(TAU / 4); put(q, (z0 + z1) / 2, 0.3); };
      rod(b.stem, b.high + 6, b.z - 8); rod(9, b.high, b.high + 6);
      const block = new THREE.BoxGeometry(2 * b.half, 2 * b.half, b.high - 0.4, 1, 1, 1); put(block, b.high / 2, 0.45);
      for (const x of [-1, 1]) for (const y of [-1, 1]) {      // four screws down into the table
        const q = new THREE.CylinderGeometry(3.4, 3.4, 0.8, 24); q.rotateX(TAU / 4);
        q.translate(x * 11.5, y * 11.5, 0); put(q, b.high, 0.5);
      }
      this.skins = [];
      this.mesh = g;
    }
    renew() {}
    upload() {}
    height(x, y) {
      const b = this.ball, d2 = (x - b.x) ** 2 + (y - b.y) ** 2;
      return d2 < b.r * b.r ? b.z + Math.sqrt(b.r * b.r - d2) : -1;
    }
    pass(p, q, turning, tool) {
      const b = this.ball, u = q.u;
      for (const c of tool.solids) {
        // Nearest place of the tool's axis to a point, for the ball and up its stem.
        const near = (z, r) => {
          const d = [b.x - q.p[0], b.y - q.p[1], z - q.p[2]], t = Math.min(c.to, Math.max(c.from, d[0] * u[0] + d[1] * u[1] + d[2] * u[2]));
          return Math.hypot(d[0] - t * u[0], d[1] - t * u[1], d[2] - t * u[2]) < c.r + r - 0.05;
        };
        if (near(b.z, b.r)) return 2;
        for (let z = 0; z < b.z; z += 5) if (near(z, z < b.high ? 1.15 * b.half : b.stem)) return 2;
      }
      return 0;
    }
    turn(a, b, way, tool) { return this.pass(a, b, false, tool); }
    stab() { return false; }
    feel() { return { kind: 0, a: 0, b: 0, top: 0, bore: 0, nu: 0, nv: 0, ball: this.ball }; }
  }

  /** A turned disc, or a ring, that becomes a gear. Each layer remembers how much is
   *  left of the full depth and where its spaces are. */
  class GearBlank {
    constructor(parent, ring) {
      this.gear = true;
      this.ring = ring;
      this.group = new THREE.Group();
      parent.add(this.group);
      this.mesh = this.group;
      this.top = SIZE.block.z;
      this.removed = 0;
      this.fit(ring ? { teeth: -61, module: 1, helix: 0, pressure: 20 * TAU / 360, crown: 0 } : { teeth: 40, module: 2, helix: 0, pressure: 20 * TAU / 360 }, 12);
    }
    /** A blank for the gear of the program. */
    fit(g, width) {
      this.want = g;
      this.width = width;
      this.w = Gear.gear(g);
      const { w } = this, z = w.z, F = this.F = this.shaping ? 180 : 10;
      // Retain the circular OD between the evolving flanks, even on virgin stock.
      this.land = this.shaping ? 12 : 0;
      const per = this.per = 2 * F + 4 + 2 * this.land;
      const layers = this.layers = Math.max(2, Math.round(width * 3)) + 1;
      this.left = new Float64Array(layers); this.phase = new Float64Array(layers); this.known = new Uint8Array(layers);
      this.full = w.m * 2.25;
      const around = z * per;
      this.other = this.shaping ? 0 : this.hobbing ? 8 : w.internal ? w.root + 9 : Math.max(8, w.root * 0.42);                // outside of the ring, or the bore
      if (this.body) { this.group.remove(this.body); this.body.geometry.dispose(); }
      this.pos = new THREE.BufferAttribute(new Float32Array((layers + 2) * around * 3), 3);
      this.col = new THREE.BufferAttribute(new Float32Array((layers + 2) * around * 3), 3);
      const idx = [], v = (l, i) => l * around + i % around, flip = w.internal;
      const quad = (a, b, c, d) => (flip ? idx.push(a, c, b, b, c, d) : idx.push(a, b, c, b, d, c));
      for (let l = 0; l + 1 < layers; ++l) for (let i = 0; i < around; ++i) quad(v(l, i), v(l, i + 1), v(l + 1, i), v(l + 1, i + 1));
      for (let i = 0; i < around; ++i) {                     // faces and the plain cylinder
        quad(v(layers - 1, i), v(layers - 1, i + 1), v(layers + 1, i), v(layers + 1, i + 1));
        quad(v(layers + 1, i), v(layers + 1, i + 1), v(layers, i), v(layers, i + 1));
        quad(v(layers, i), v(layers, i + 1), v(0, i), v(0, i + 1));
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", this.pos); geo.setAttribute("color", this.col); geo.setIndex(idx);
      this.size = 2 * Math.max(this.other, w.root, w.tip);
      this.body = mesh(this.group, geo, this.size);
      this.stand(this.shaping ? 5 : w.internal ? w.root + 2.5 : this.other * 0.6, w.internal ? this.other : Math.max(this.other + 3, w.root * 0.55));
      this.renew();
    }
    /** What it stands on, from radius a to b, leaves room for the cutter to run out below. */
    stand(a, b) {
      if (this.under) { this.group.remove(this.under); this.under.geometry.dispose(); }
      const foot = this.top - this.width, shape = new THREE.Shape(), hole = new THREE.Path();
      shape.absarc(0, 0, b, 0, TAU);
      hole.absarc(0, 0, a, 0, TAU, true);
      shape.holes.push(hole);
      const geometry = this.hobbing ? Hob.mandrelGeometry() :
        new THREE.ExtrudeGeometry(shape, { depth: foot, bevelEnabled: false, curveSegments: 64 });
      this.under = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color: new THREE.Color(0x39444a).convertSRGBToLinear(), roughness: 0.55, metalness: 0.3 }));
      this.under.castShadow = this.under.receiveShadow = true;
      this.under.userData.os = false;
      if (this.hobbing) {
        const profile=[[0,-28],[4,-28],[4,118],[11,118],[11,122],[6.5,122],[6.5,130],[0,130]];
        const bolt=new THREE.Mesh(new THREE.LatheGeometry(profile.map(([r,z])=>new THREE.Vector2(r,z)),64).rotateX(Math.PI/2),this.under.material);
        bolt.userData.os=false;
        const pin=new THREE.Mesh(new THREE.CylinderGeometry(2,2,12,24).rotateX(Math.PI/2),this.under.material);
        pin.position.set(Hob.fixture.pin,0,1);
        pin.userData.os=false;
        this.under.add(bolt,pin);
      }
      this.group.add(this.under);
    }
    /** Moves the plain cylinder; the teeth stay as they are. */
    bound(R) { this.other = R; for (const l of [this.layers, this.layers + 1]) this.shape(l); this.dirty = true; }
    /** The part of the blank that gets these teeth. */
    part(teeth) { return teeth < 0 === this.ring ? this : null; }
    get skins() { return [this.material]; }
    renew() {
      this.left.fill(this.full); this.known.fill(0); this.removed = 0; this.spoiled = false;
      for (let l = 0; l < this.layers + 2; ++l) this.shape(l);
      this.dirty = true;
    }
    get material() { return this.body.material; }
    /** For the probe: a plain disc or ring. */
    feel() {
      const { w } = this, inner = Math.min(w.root, w.tip), outer = Math.max(w.root, w.tip);
      return this.ring ? { kind: 2, a: this.other, b: 0, top: this.top, bore: inner, nu: 0, nv: 0 } : { kind: 2, a: outer, b: 0, top: this.top, bore: this.other, nu: 0, nv: 0 };
    }
    layerZ(l) { return this.top - this.width + this.width * l / (this.layers - 1); }
    /** The half angle of a space at radius R with `left` still to go. */
    half(R, left) {
      const { w } = this, h = w.half(R);
      return h === null ? null : Math.max(0, h - left * Math.sin(w.an) / w.normal);
    }
    shape(l) {
      const { w, per, F } = this, p = this.pos.array, c = this.col.array, n = w.z * per;
      const side = l >= this.layers, layer = side ? (l === this.layers ? 0 : this.layers - 1) : l;
      const left = this.left[layer], out = w.internal ? -1 : 1, deepest = w.root + out * left, cut = left < this.full - 1e-6;
      const z = this.layerZ(layer), phase = this.phase[layer];
      const flank = [], pitch = TAU / w.z;
      for (let i = 0; i <= F; ++i) {
        let R = w.tip + (deepest - w.tip) * i / F;
        if (out * (R - deepest) < 0) R = w.tip;
        const h = cut ? this.half(R, left) : pitch * (0.35 - 0.15 * i / F);
        flank.push([cut ? R : w.tip, h === null ? this.half(Math.max(R, w.rb), left) : Math.min(h, pitch / 2)]);
      }
      for (let k = 0, o = l * n * 3; k < w.z; ++k) {
        const mid = phase + k * pitch;
        const put = (R, a, bright) => {
          if (side) R = this.hobbing ? Math.min(this.other,Hob.fixture.flat/2/Math.abs(Math.cos(a))) : this.other;
          p[o] = R * Math.cos(a); p[o + 1] = R * Math.sin(a); p[o + 2] = z;
          const q = bright && !side ? CUT : RAW;
          c[o++] = q[0]; c[o++] = q[1]; c[o++] = q[2];
        };
        put(w.tip, mid - pitch / 2, false);
        for (let i = 0; i <= F; ++i) put(flank[i][0], mid - flank[i][1], cut);
        put(cut ? deepest : w.tip, mid, cut);
        for (let i = F; i >= 0; --i) put(flank[i][0], mid + flank[i][1], cut);
      }
    }
    space(left) {                                            // area of one space, mm2
      const { w } = this, a = w.internal ? w.root - left : w.root + left, N = 8;
      let sum = 0;
      for (let i = 0; i < N; ++i) { const R = a + (w.tip - a) * (i + 0.5) / N, h = this.half(R, left); if (h) sum += 2 * h * R * Math.abs(w.tip - a) / N; }
      return left >= this.full ? 0 : sum;
    }
    upload() { if (this.dirty) { this.pos.needsUpdate = this.col.needsUpdate = true; this.dirty = false; } }
    height(x, y) {
      const { w } = this, R = Math.hypot(x, y);
      return R > Math.max(this.other, w.tip) || R < Math.min(this.other, w.tip) ? -1 : this.top;
    }
    /** Anything but a skiving cutter in the way of the blank. */
    pass(a, b, turning, tool) {
      const { w } = this, lo = Math.min(this.other, w.tip), hi = Math.max(this.other, w.tip);
      for (const c of tool.solids) {
        const z = b.p[2] + b.u[2] * c.from, d = Math.hypot(b.p[0] + b.u[0] * c.from, b.p[1] + b.u[1] * c.from);
        if (z < this.top && d - c.r < hi && d + c.r > lo) return 2;
      }
      return 0;
    }
    stab() { return false; }
    /** The front of the skiving cutter at p (its centre) with the axis u, in the frame
     *  that tilts with the table. Turns, clockwise from above: `spindle`, `table`.
     *  Returns "" or what went wrong. */
    skive(p, u, cutter, spindle, table, turning) {
      const { w } = this, side = p[0] > 0 ? 1 : -1, E = Math.hypot(p[0], p[1]), rt = cutter.radius;
      const lean = Math.hypot(u[0], u[1]), upright = u[2];
      const gap = w.internal ? rt + E - w.tip : w.tip - (E - rt);          // how deep the tips stand in the blank
      if (gap <= 1e-3 || p[2] - lean * rt > this.top || p[2] > this.top + lean * rt) return "";
      if (p[2] + 14 * upright < this.top - this.width - lean * rt) return "";      // below it
      const reach = (h) => {                                  // the radius the tips get to at height h
        // Only the front of the cutter cuts: a leaning disc. Behind it the teeth are backed off.
        const y = lean < 1e-6 ? (Math.abs(h - p[2]) < 0.2 ? 0 : rt) : (h - p[2]) / lean;
        if (Math.abs(y) >= rt) return null;
        const across = Math.sqrt(rt * rt - y * y);
        return w.internal ? Math.hypot(E + across, y * upright) : Math.hypot(E - across, y * upright);
      };
      // Which way a tooth of the cutter points, and the space it stands in.
      const towards = (side > 0) !== w.internal ? Math.PI : 0, zc = cutter.teeth;
      let f = -spindle * TAU - towards;
      f -= Math.round(f / TAU * zc) * TAU / zc;
      const at = (side > 0 ? 0 : Math.PI) + table * TAU + (w.internal ? 1 : -1) * f * zc / w.z;
      let wrong = "";
      for (let l = 0; l < this.layers; ++l) {
        const h = this.layerZ(l), R = h > p[2] + 14 * upright ? null : reach(h);
        if (R === null) continue;
        const left = Math.max(-0.2 * w.m, w.internal ? w.root - R : R - w.root);
        if (left >= this.left[l] - 1e-4) continue;
        if (!turning) return "The skiving cutter ran into the blank while it was not turning.";
        const pitch = TAU / w.z;
        let phase = at + (h - p[2]) * w.twist;
        if (this.known[l]) {
          let off = phase - this.phase[l];
          off -= Math.round(off / pitch) * pitch;
          if (Math.abs(off) * w.r > 0.08 * w.m) wrong = "The teeth do not meet the spaces that are already there: spindle and table were out of step.";
          phase = this.phase[l] + off;
        }
        this.removed += (this.space(left) - this.space(this.left[l])) * w.z * this.width / (this.layers - 1);
        this.left[l] = left; this.phase[l] = phase % TAU; this.known[l] = 1;
        this.shape(l);
        if (l === 0) this.shape(this.layers);
        if (l === this.layers - 1) this.shape(this.layers + 1);
        this.dirty = true;
      }
      return wrong;
    }
  }

  // Ideal generating envelope on a raised mandrel. The controller supplies
  // the actual pose and synchronisation. This is not per-gash chip simulation.
  class HobBlank extends GearBlank {
    constructor(parent,helical) {
      super(parent,false);
      this.hobbing=true;
      this.top=Hob.fixture.height+4; // 4 mm blank on the stepped mandrel
      this.fit({teeth:20,module:2,helix:(helical?6:0)*TAU/360,pressure:20*TAU/360},4);
    }
    half(radius,left) {
      // Match the setup study's radial continuation below the base circle.
      return super.half(Math.max(radius,this.w.rb),left);
    }
    hob(tip,s) {
      if (s.gear_step!==6 || !s.sync_on || s.gear_model!==1) return "";
      const centre=tip.p.map((v,i)=>v+20*tip.u[i]);
      const {w}=this, x=Math.abs(centre[0]);
      if (Math.abs(centre[1])>.5) return "Hob is out of the fixture plane.";
      for(let l=0;l<this.layers;l++){
        const z=this.layerZ(l), gap=Math.abs(centre[2]-z);
        if(gap>=25)continue;
        const left=Math.max(0,x-Math.sqrt(625-gap*gap)-w.root);
        if (left>=this.left[l]-1e-5) continue;
        const weight=(l===0||l===this.layers-1)?.5:1;
        this.removed+=weight*(this.space(left)-this.space(this.left[l]))*w.z*this.width/(this.layers-1);
        this.phase[l]=(z-(this.top-this.width/2))*w.twist;
        this.left[l]=left;
        this.known[l]=1;
        this.shape(l);
        if(l===0)this.shape(this.layers);
        if(l===this.layers-1)this.shape(this.layers+1);
        this.dirty=true;
      }
      return "";
    }
  }

  // One angular interval per radius and height, expressed in a frame
  // following the helix. Start with a solid disc. No pre-cut flank geometry.
  class ShapeBlank extends GearBlank {
    constructor(parent, helical) {
      super(parent,false);
      this.shaping=true;
      this.job=Shape.plan(helical);
      this.fit({teeth:20,module:4,helix:helical?Math.PI/30:0},4);
    }
    renew() {
      if(!this.shaping) return super.renew();
      const size=this.layers*this.w.z;
      this.sections=Array.from({length:size},()=>Shape.section(this.job,this.F));
      this.visits=new Uint16Array(size);
      this.strokes=0;
      this.active=-1;
      this.error=0;
      super.renew();
    }
    shape(l,k) {
      if(!this.shaping) return super.shape(l);
      if(k===undefined) {
        for(let i=0;i<this.w.z;i++) this.shape(l,i);
        return;
      }
      const w=this.w, pitch=TAU/w.z, side=l>=this.layers;
      const row=side?(l===this.layers?0:this.layers-1):l;
      const z=this.layerZ(row), phi=k*pitch+(z-this.top)*w.twist;
      const sec=this.sections[row*w.z+k];
      let at=(l*w.z+k)*this.per;
      const vertex=(r,a,cut)=>{
        if(side) r=0;
        this.pos.setXYZ(at,r*Math.cos(phi+a),r*Math.sin(phi+a),z);
        this.col.setXYZ(at++,...(cut&&!side?CUT:RAW));
      };
      vertex(w.tip,-pitch/2,false);
      for(let i=1;i<=this.land;i++)
        vertex(w.tip,-pitch/2+(sec.lo[0]+pitch/2)*i/(this.land+1),false);
      for(const sign of [-1,1]) {
        if(sign===1) vertex(sec.floor,0,sec.floor<w.tip);
        for(let j=0;j<=this.F;j++){
          const i=sign<0?j:this.F-j, r=w.tip-i*this.full/this.F;
          const a=sign<0?sec.lo[i]:sec.hi[i];
          vertex(Math.max(r,sec.floor),a,sec.floor<w.tip);
        }
      }
      for(let i=1;i<=this.land;i++)
        vertex(w.tip,sec.hi[0]+(pitch/2-sec.hi[0])*i/(this.land+1),false);
    }
    stroke(from,to,s,t) {
      this.active=-1;
      if(!t.item.button) return this.pass(from,to,false,t)?"The solid blank requires the virtual T19 button.":"";
      const w=this.w,p=to.p,q=from.p,tip=t.solids[0].r, R=Math.hypot(p[0],p[1]);
      if(Math.min(q[2],p[2])>this.top || R>w.tip+tip+.1) return "";
      if(p[2]+8<=this.top || R<w.root+tip-.10) return "Button below root or shank clearance.";
      if(Math.max(q[2],p[2])<this.top-this.width || R>=w.tip+tip) return "";
      if(s.lock_state!==3 || s.lock_ring!==1000 || s.spindle_rpm || s.table_turning)
        return "Shaping needs a stationary spindle and confirmed lock.";
      if(Math.abs(tip-Shape.tool)>.0001) return "The button radius differs from the posted tool.";
      if(p[2]>q[2]+.001) return "Clear the OD before returning.";
      if(p[2]>=q[2]) return "";
      const pitch=TAU/w.z, n=this.job.path.length;
      this.active=Math.max(0,this.strokes-1)%n;
      for(let l=this.layers-1;l>=0;l--){
        const z=this.layerZ(l);
        if(z>=q[2] || z<p[2]) continue;
        const f=(z-q[2])/(p[2]-q[2]), x=q[0]+(p[0]-q[0])*f, y=q[1]+(p[1]-q[1])*f;
        const phase=(z-this.top)*w.twist;
        const k=(Math.round((Math.atan2(y,x)-phase)/pitch)+w.z)%w.z;
        const j=l*w.z+k, i=this.visits[j], phi=phase+k*pitch;
        const c=Math.cos(phi), d=Math.sin(phi), loc={x:x*c+y*d,y:y*c-x*d};
        if(i>=n || k*n+i!==this.strokes-(l===this.layers-1?0:1))
          return "Stroke sequence lost. Fit fresh solid stock and start from the beginning.";
        const expected=Shape.centre(this.job.path[i],z-this.top);
        const off=Math.hypot(loc.x-expected.x,loc.y-expected.y);
        if(off>.003) return "Button missed the posted involute path by more than 3 µm.";
        this.error=Math.max(this.error,off);
        this.visits[j]++;
        if(l===this.layers-1) this.strokes++;
        this.active=i;
        const area=Shape.cut(this.sections[j],loc);
        this.removed+=area*this.width/(this.layers-1)*(l===0||l===this.layers-1?.5:1);
        this.shape(l,k);
        this.dirty=true;
      }
      return "";
    }
  }
  /** One blank with teeth outside and inside: two that meet on a cylinder in the wall. */
  class BothBlank {
    feel() { return { ...this.outer.feel(), bore: this.inner.feel().bore }; }
    constructor(parent) {
      this.gear = true;
      this.group = this.mesh = new THREE.Group();
      parent.add(this.group);
      this.top = SIZE.block.z;
      this.outer = new GearBlank(this.group, false); this.inner = new GearBlank(this.group, true);
      this.parts = [this.outer, this.inner];
      for (const p of this.parts) { const fit = p.fit.bind(p); p.fit = (g, width) => { fit(g, width); this.join(); }; }
      this.outer.fit({ teeth: 40, module: 2, helix: 20 / 360 * TAU, pressure: 20 / 360 * TAU }, 12);
      this.inner.fit({ teeth: -61, module: 1, helix: 8 / 360 * TAU, pressure: 20 / 360 * TAU }, 12);
    }
    join() {
      const a = this.inner.w.root, b = this.outer.w.root;
      this.wall = b - a;                                     // between the roots
      this.mid = (a + b) / 2;
      for (const p of this.parts) p.bound(this.mid);
      this.inner.under.visible = false;
      this.outer.stand(Math.min(a + 2.5, this.mid), Math.max(b - 1, this.mid + 0.5));
    }
    part(teeth) { return teeth < 0 ? this.inner : this.outer; }
    get removed() { return this.outer.removed + this.inner.removed; }
    get size() { return this.outer.size; }
    get material() { return this.outer.material; }
    get skins() { return this.parts.map((p) => p.material); }
    renew() { this.parts.forEach((p) => p.renew()); }
    upload() { this.parts.forEach((p) => p.upload()); }
    height(x, y) { return Math.max(this.outer.height(x, y), this.inner.height(x, y)); }
    pass(...a) { return Math.max(...this.parts.map((p) => p.pass(...a))); }
    stab() { return false; }
    skive(p, ...a) {
      if (this.wall < 1) return "Nothing is left between the teeth inside and outside.";
      return (Math.hypot(p[0], p[1]) < this.mid ? this.inner : this.outer).skive(p, ...a);
    }
  }

  return { Block, GearBlank, HobBlank, ShapeBlank, BothBlank, Gauge, BallGauge, SIZE, CELLS, FIELD };
})(typeof SimGear !== "undefined" ? SimGear : require("./sim_gear.js"), typeof SimHeat !== "undefined" ? SimHeat : require("./sim_heat.js"),
   typeof SimShape !== "undefined" ? SimShape : require("./sim_shape.js"), typeof SimHob !== "undefined" ? SimHob : require("./sim_hob.js"));
if (typeof module !== "undefined") module.exports = SimStock;
