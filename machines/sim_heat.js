// SPDX-License-Identifier: MIT OR Apache-2.0
// Heat in the work of the browser machine, in three dimensions. The work is a box of
// cells; heat flows between those that are still there, comes in where the tool cuts, and
// leaves through every open face: to the air, to coolant where it is wet, and through the
// bottom into the table. Explicit steps, never longer than they stay stable.
//   Gpu : 64 x 64 x 32 cells in one float picture, one WebGL2 draw for each step
//   Cpu : the same sums on 32 x 32 x 16 cells, without WebGL2 and in the tests
// Units: mm, s, J, W, K above the air.
"use strict";

const SimHeat = (() => {
  const TABLE = 1e-3;                            // W/(mm2 K) through the bottom, bolted down dry
  const HEAD = "precision highp float;\nprecision highp int;\nprecision highp sampler2D;\n";
  const VERTEX = HEAD + "in vec3 position;\nvoid main() { gl_Position = vec4(position.xy, 0.0, 1.0); }";

  const STEP = HEAD + `
uniform sampler2D prev, ground;                                   // r: K, a: 1 = metal; r: height, g: wet, b: bottom
uniform ivec3 dim;                                                // cells across, cells high, pictures side by side
uniform vec3 flow;                                                // to a neighbour: across, up; height of a cell
uniform vec4 loss;                                                // through a face: air, more where wet, table, side : top
uniform vec4 at, shape;                                           // middle x, y, from z, to z; from r, to r, K, cell across
out vec4 o;
bool metal(ivec3 c) {
  if (any(lessThan(c, ivec3(0))) || c.x >= dim.x || c.y >= dim.x || c.z >= dim.y) return false;
  vec4 g = texelFetch(ground, c.xy, 0); float z = (float(c.z) + 0.5) * flow.z;
  return z < g.r && z > g.b;
}
float K(ivec3 c) { return texelFetch(prev, c.xy + dim.x * ivec2(c.z % dim.z, c.z / dim.z), 0).r; }
void main() {
  ivec2 f = ivec2(gl_FragCoord.xy), t = f / dim.x;
  ivec3 c = ivec3(f - t * dim.x, t.x + t.y * dim.z);
  if (!metal(c)) { o = vec4(0.0); return; }
  float T = K(c), open = loss.x + loss.y * texelFetch(ground, c.xy, 0).g, sum = 0.0;
  for (int i = 0; i < 4; ++i) {
    ivec3 q = c + ivec3(i == 0 ? 1 : i == 1 ? -1 : 0, i == 2 ? 1 : i == 3 ? -1 : 0, 0);
    sum += metal(q) ? flow.x * (K(q) - T) : -open * loss.w * T;
  }
  sum += metal(c + ivec3(0, 0, 1)) ? flow.y * (K(c + ivec3(0, 0, 1)) - T) : -open * T;
  sum += metal(c - ivec3(0, 0, 1)) ? flow.y * (K(c - ivec3(0, 0, 1)) - T) : -loss.z * T;
  vec3 p = (vec3(c) + 0.5) * vec3(shape.w, shape.w, flow.z) - vec3(vec2(float(dim.x) * shape.w * 0.5), 0.0);
  float d = distance(p.xy, at.xy);
  if (d >= shape.x && d <= shape.y && p.z >= at.z && p.z <= at.w) sum += shape.z;
  o = vec4(T + sum, 0.0, 0.0, 1.0);
}`;

  // 8 x 8 parts of the picture, each summed up: K, hottest, cells.
  const SUM = HEAD + `
uniform sampler2D prev;
out vec4 o;
void main() {
  ivec2 s = textureSize(prev, 0) / 8, a = ivec2(gl_FragCoord.xy) * s;
  float sum = 0.0, top = 0.0, n = 0.0;
  for (int j = 0; j < s.y; ++j) for (int i = 0; i < s.x; ++i) { vec4 q = texelFetch(prev, a + ivec2(i, j), 0); sum += q.r; top = max(top, q.r); n += q.a; }
  o = vec4(sum, top, n, 1.0);
}`;

  /** What both have in common. `add` once for each step of the machine, `flush` once
   *  before the picture. */
  class Heat {
    constructor(n, layers, wide) {
      Object.assign(this, { n, layers, wide, block: null, asleep: true, stats: { mean: 0, top: 0, joules: 0 } });
      this.ground = new Float32Array(n * n * 4);
    }
    /** Cold work of this shape. `m`: { cap J/(mm3 K), alpha mm2/s }. */
    reset(block, m) {
      this.block = block; this.m = m; this.cell = block.size / this.n; this.high = block.top / this.layers;
      this.limit = 0.95 / (2 * m.alpha * (2 / this.cell ** 2 + 1 / this.high ** 2));       // s, the longest stable step
      this.asleep = true; this.stats = { mean: 0, top: 0, joules: 0 };
      this.survey(null, 0);
      this.cold();
    }
    /** Looks where metal is left. `wet`: a map `w` x `w` over the work, 0 to 1. */
    survey(wet, w) {
      const { n, ground, block, cell } = this, low = block.gear ? block.top - (block.width || block.outer.width) : 0;
      for (let j = 0, k = 0; j < n; ++j) for (let i = 0; i < n; ++i, k += 4) {
        ground[k] = block.height((i + 0.5 - n / 2) * cell, (j + 0.5 - n / 2) * cell); ground[k + 2] = low;
        if (wet) ground[k + 1] = wet[Math.floor((j + 0.5) / n * w) * w + Math.floor((i + 0.5) / n * w)];
      }
    }
    /** How many cells of metal a source reaches. */
    cells(q) {
      const { n, cell, high, layers, ground } = this;
      let sum = 0;
      const to = (v) => Math.max(0, Math.min(n - 1, Math.floor(v / cell + n / 2)));
      for (let j = to(q.y - q.r1); j <= to(q.y + q.r1); ++j) for (let i = to(q.x - q.r1); i <= to(q.x + q.r1); ++i) {
        const k = 4 * (j * n + i), d = Math.hypot((i + 0.5 - n / 2) * cell - q.x, (j + 0.5 - n / 2) * cell - q.y);
        if (d < q.r0 || d > q.r1) continue;
        for (let l = Math.max(0, Math.floor(q.z0 / high)); l < layers; ++l) {
          const z = (l + 0.5) * high;
          if (z > q.z1 || z >= ground[k]) break;
          if (z >= q.z0 && z > ground[k + 2]) ++sum;
        }
      }
      return sum;
    }
    /** `joules` into the metal between the radii r0 and r1 round x, y and the heights z0
     *  and z1. Returns the source with `K` for each cell, or null: nothing there. */
    source(q, joules) {
      for (let i = 0; i < 4; ++i) {
        const n = this.cells(q);
        if (n) return { ...q, K: joules / (n * this.cell * this.cell * this.high * this.m.cap) };
        q = { ...q, r0: Math.max(0, q.r0 - this.cell), r1: q.r1 + this.cell, z0: q.z0 - this.high };
      }
      return null;
    }
    /** What a face lets through in `dt`: of the K of its cell. `air`, `wet`: W/(mm2 K). */
    faces(dt, air, wet) {
      const f = dt / (this.m.cap * this.high);
      return [air * f, wet * f, TABLE * f, this.high / this.cell];
    }
    note(sum, top, count) {
      this.stats = { mean: count ? sum / count : 0, top, joules: sum * this.cell * this.cell * this.high * this.m.cap };
      if (top < 0.02) this.asleep = true;
    }
  }

  class Cpu extends Heat {
    constructor() {
      super(32, 16, 8);
      this.T = new Float32Array(this.n * this.n * this.layers); this.next = this.T.slice(); this.due = 0;
    }
    cold() { this.T.fill(0); this.due = 0; this.changed = true; }
    metal(i, j, l) {
      const { n, ground, high } = this;
      if (i < 0 || j < 0 || l < 0 || i >= n || j >= n || l >= this.layers) return false;
      const k = 4 * (j * n + i), z = (l + 0.5) * high;
      return z < ground[k] && z > ground[k + 2];
    }
    add(dt, q, air, wet) {
      const { n, layers, cell, high } = this;
      if (q) {
        this.asleep = false;
        for (let l = 0; l < layers; ++l) for (let j = 0; j < n; ++j) for (let i = 0; i < n; ++i) {
          const z = (l + 0.5) * high, d = Math.hypot((i + 0.5 - n / 2) * cell - q.x, (j + 0.5 - n / 2) * cell - q.y);
          if (z >= q.z0 && z <= q.z1 && d >= q.r0 && d <= q.r1 && this.metal(i, j, l)) this.T[(l * n + j) * n + i] += q.K;
        }
      }
      if (this.asleep) return;
      this.due += dt;
      if (this.due + dt <= this.limit) return;
      this.conduct(this.due, air, wet); this.due = 0;
    }
    conduct(dt, air, wet) {
      const { n, layers, T, next, m, ground } = this, a = m.alpha * dt / this.cell ** 2, b = m.alpha * dt / this.high ** 2, [f, w, t, side] = this.faces(dt, air, wet);
      let sum = 0, top = 0, count = 0;
      for (let l = 0; l < layers; ++l) for (let j = 0; j < n; ++j) for (let i = 0; i < n; ++i) {
        const k = (l * n + j) * n + i;
        if (!this.metal(i, j, l)) { next[k] = 0; continue; }
        const c = T[k], open = f + w * ground[4 * (j * n + i) + 1], to = (i1, j1, l1, by, out) => (this.metal(i1, j1, l1) ? by * (T[(l1 * n + j1) * n + i1] - c) : -out * c);
        const v = c + to(i + 1, j, l, a, open * side) + to(i - 1, j, l, a, open * side) + to(i, j + 1, l, a, open * side) + to(i, j - 1, l, a, open * side) + to(i, j, l + 1, b, open) + to(i, j, l - 1, b, t);
        next[k] = v; sum += v; ++count; if (v > top) top = v;
      }
      [this.T, this.next] = [next, T]; this.changed = true;
      this.note(sum, top, count);
    }
    flush() {}
    /** For the picture: laid out as the shader does it. */
    get texture() {
      const { n, layers, wide } = this, w = n * wide;
      if (!this.map) { this.map = new THREE.DataTexture(new Float32Array(w * n * layers / wide * 4), w, n * layers / wide, THREE.RGBAFormat, THREE.FloatType); this.map.minFilter = this.map.magFilter = THREE.NearestFilter; }
      if (this.changed) {
        const p = this.map.image.data;
        for (let l = 0; l < layers; ++l) for (let j = 0; j < n; ++j) for (let i = 0; i < n; ++i) {
          const k = 4 * ((Math.floor(l / wide) * n + j) * w + (l % wide) * n + i);
          p[k] = this.T[(l * n + j) * n + i]; p[k + 3] = this.metal(i, j, l) ? 1 : 0;
        }
        this.map.needsUpdate = true; this.changed = false;
      }
      return this.map;
    }
  }

  class Gpu extends Heat {
    static able(renderer) { return renderer.capabilities.isWebGL2 && !!renderer.extensions.get("EXT_color_buffer_float"); }
    constructor(renderer) {
      super(64, 32, 8);
      this.renderer = renderer; this.steps = [];
      const raw = (fragmentShader, uniforms) => new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, vertexShader: VERTEX, fragmentShader, uniforms: Object.fromEntries(Object.entries(uniforms).map(([k, value]) => [k, { value }])), depthTest: false, depthWrite: false });
      const target = (w, h) => new THREE.WebGLRenderTarget(w, h, { type: THREE.FloatType, format: THREE.RGBAFormat, minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter, depthBuffer: false, stencilBuffer: false, generateMipmaps: false });
      this.map = new THREE.DataTexture(this.ground, this.n, this.n, THREE.RGBAFormat, THREE.FloatType); this.map.minFilter = this.map.magFilter = THREE.NearestFilter;
      const V4 = () => new THREE.Vector4();
      this.step = raw(STEP, { prev: null, ground: this.map, dim: [this.n, this.layers, this.wide], flow: new THREE.Vector3(), loss: V4(), at: V4(), shape: V4() });
      this.total = raw(SUM, { prev: null });
      this.two = [0, 1].map(() => target(this.n * this.wide, this.n * this.layers / this.wide)); this.few = target(8, 8);
      this.quad = new THREE.Mesh(new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute([-1, -1, 0, 3, -1, 0, -1, 3, 0], 3)), this.step);
      this.quad.frustumCulled = false; this.scene = new THREE.Scene(); this.scene.add(this.quad); this.eye = new THREE.Camera();
      this.gl = renderer.getContext(); this.pbo = this.gl.createBuffer(); this.fence = null; this.unread = false; this.next = 0;
      this.gl.bindBuffer(this.gl.PIXEL_PACK_BUFFER, this.pbo); this.gl.bufferData(this.gl.PIXEL_PACK_BUFFER, 8 * 8 * 16, this.gl.STREAM_READ); this.gl.bindBuffer(this.gl.PIXEL_PACK_BUFFER, null);
    }
    get texture() { return this.two[0].texture; }
    cold() { this.steps.length = 0; this.wipe = true; this.drop(); }
    drop() { if (this.fence) this.gl.deleteSync(this.fence); this.fence = null; }
    add(dt, q, air, wet) {
      if (q) this.asleep = false;
      if (!this.asleep) this.steps.push([dt, q, air, wet]);
    }
    draw(material, to) { this.quad.material = material; this.renderer.setRenderTarget(to); this.renderer.render(this.scene, this.eye); }
    /** Works off what `add` has collected. */
    flush() {
      const { renderer: r, steps, step, two, m } = this;
      if (!this.wipe && !steps.length && !this.fence && !this.unread) return;
      const was = r.getRenderTarget(), auto = r.autoClear, u = step.uniforms;
      if (this.wipe) { r.setClearColor(0, 0); for (const t of two) { r.setRenderTarget(t); r.clear(); } this.wipe = false; }
      r.autoClear = false; this.map.needsUpdate = true;
      for (const [dt, q, air, wet] of steps) {
        const parts = Math.max(1, Math.ceil(dt / this.limit)), h = dt / parts;
        u.flow.value.set(m.alpha * h / this.cell ** 2, m.alpha * h / this.high ** 2, this.high); u.loss.value.set(...this.faces(h, air, wet));
        if (q) { u.at.value.set(q.x, q.y, q.z0, q.z1); u.shape.value.set(q.r0, q.r1, q.K / parts, this.cell); } else { u.at.value.set(0, 0, 0, 0); u.shape.value.set(1, 0, 0, this.cell); }
        for (let i = 0; i < parts; ++i) { u.prev.value = two[0].texture; this.draw(step, two[1]); two.reverse(); }
      }
      this.look(steps.length > 0);
      steps.length = 0;
      r.autoClear = auto; r.setRenderTarget(was);
    }
    /** Whether numbers are there to be fetched. Whoever draws then lets the card finish first. */
    ready() {
      const { gl } = this;
      if (!this.fence) return false;
      const s = gl.clientWaitSync(this.fence, 0, 0);
      return s === gl.ALREADY_SIGNALED || s === gl.CONDITION_SATISFIED;
    }
    /** The numbers come back a few pictures later, and at most every two seconds while something
     *  is cut: fetching them holds everything up until the card has done all it was given. */
    look(more) {
      const { gl } = this;
      if (this.fence) {
        if (!this.ready()) return;
        this.drop();
        const p = new Float32Array(8 * 8 * 4);
        gl.bindBuffer(gl.PIXEL_PACK_BUFFER, this.pbo); gl.getBufferSubData(gl.PIXEL_PACK_BUFFER, 0, p); gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
        this.sum(p);
      }
      const now = performance.now();
      if (more) this.unread = true;
      if (!this.unread || now < this.next) return;
      this.next = now + 2000; this.unread = more;
      this.total.uniforms.prev.value = this.two[0].texture; this.draw(this.total, this.few);
      gl.bindBuffer(gl.PIXEL_PACK_BUFFER, this.pbo); gl.readPixels(0, 0, 8, 8, gl.RGBA, gl.FLOAT, 0); gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
      this.fence = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0); gl.flush();
    }
    sum(p) { let sum = 0, top = 0, n = 0; for (let k = 0; k < p.length; k += 4) { sum += p[k]; top = Math.max(top, p[k + 1]); n += p[k + 2]; } this.note(sum, top, n); }
    /** For tests: waits for the card and returns the numbers as they are now. */
    wait() {
      const r = this.renderer, was = r.getRenderTarget(), p = new Float32Array(8 * 8 * 4);
      this.flush(); this.drop();
      this.total.uniforms.prev.value = this.two[0].texture; this.draw(this.total, this.few);
      r.readRenderTargetPixels(this.few, 0, 0, 8, 8, p); r.setRenderTarget(was); this.sum(p);
      return this.stats;
    }
  }

  /** The heat on the skin of the work. For the shader of its material: K at a place in
   *  the frame of the work, blended from the cells of metal round it. */
  const LOOKUP = `
uniform highp sampler2D heatMap; uniform vec3 heatDim, heatSize; uniform float heatShow, heatFull;
float heatAt(vec3 p) {
  vec3 q = clamp((p / heatSize + vec3(0.5, 0.5, 0.0)) * heatDim.xxy, vec3(0.5), heatDim.xxy - 0.5) - 0.5, i0 = floor(q), k = q - i0;
  float sum = 0.0, all = 1e-6;
  for (int j = 0; j < 8; ++j) {
    vec3 d = vec3(float(j & 1), float((j >> 1) & 1), float(j >> 2)), c = min(i0 + d, heatDim.xxy - 1.0), w = mix(1.0 - k, k, d);
    vec4 t = texelFetch(heatMap, ivec2(c.xy + heatDim.x * vec2(mod(c.z, heatDim.z), floor(c.z / heatDim.z))), 0);
    float f = (w.x * w.y * w.z + 1e-4) * t.a; sum += f * t.r; all += f;
  }
  return sum / all;
}
vec3 heatColour(float t) {                                        // black, violet, red, yellow, white: as a thermal camera
  t = clamp(t, 0.0, 1.0);
  return clamp(vec3(1.6 * t + 0.08 * sin(9.0 * t), 1.9 * t * t - 0.15 * sin(6.0 * t), 0.75 * sin(3.6 * t + 0.35) * (1.0 - t) + 1.1 * pow(t, 7.0) + 0.05), 0.0, 1.0);
}
`;
  return { Cpu, Gpu, LOOKUP, TABLE };
})();
if (typeof module !== "undefined") module.exports = SimHeat;
