// SPDX-License-Identifier: MIT OR Apache-2.0
// The mill: a compact 5-axis machine modelled in millimetres, Z up. X points
// right and Y away from the operator. A bridge runs on two side walls (Y, one
// motor and ballscrew on each wall), a carriage on the bridge (X), a ram in the
// carriage (Z), and a table that tilts between the walls (A) and turns (C). Behind
// the back wall waits a carousel with 30 tools; it slides out under the bridge to
// change them. The origin is the centre of the table face, which is where the tip
// of tool 1 is when all axes stand at zero.
//
// miniOS draws the same model on its own screen: scripts/wasm_machine_obj.js
// exports each moving part from here, with `userData.os` in place of a detail
// that is too fine for it (false = leave out).
"use strict";

const Mill = ((Tools, Stock) => {
  const PITCH = 5, SCREW_R = 10;                 // 20 x 5 mm, right-hand thread
  const STOCK = Stock.SIZE;
  const TOOL_LEN = Tools.ZERO_LENGTH;            // face of the spindle to the tip of tool 1
  const PIVOT = 25;                              // A axis above the table face
  const DISC = 30;                               // motor turns per turn of the carousel; A and C are direct
  const SCREEN = { w: 236.6, h: 420.6 };         // 19 inch, 9:16
  const TAU = Math.PI * 2;

  const mat = (color, rough = 0.6, metal = 0.1, more = {}) =>
    new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal, ...more });
  const M = {
    casting: mat(0xb4bab5, 0.75), castingDark: mat(0x2f434b, 0.65),
    steel: mat(0xaab0b3, 0.35, 0.6), ground: mat(0x7f888b, 0.6, 0.2),
    black: mat(0x23272a, 0.5, 0.2), brass: mat(0xb98a35, 0.35, 0.6),
    rail: mat(0x8e979b, 0.25, 0.8), mark: mat(0xe8562a, 0.6),
    screw: mat(0xffffff, 0.3, 0.55, { vertexColors: true }),
    copper: mat(0xb8733a, 0.35, 0.7), hose: mat(0x1d2a33, 0.5, 0.1), optic: mat(0x1f7a45, 0.4, 0.2),
    brakeOpen: mat(0x3f8f5c, 0.5), brakeShut: mat(0xd8402c, 0.5),
  };

  function add(parent, geo, material, x = 0, y = 0, z = 0) {
    const m = new THREE.Mesh(geo, material);
    m.position.set(x, y, z);
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  }
  /** A box with its edges broken by c mm, which is where a real one catches the light. */
  function chamferBox(w, h, d, c) {
    const at = (s, k) => [s[0] * (w / 2 - (k === 0 ? 0 : c)), s[1] * (h / 2 - (k === 1 ? 0 : c)), s[2] * (d / 2 - (k === 2 ? 0 : c))];
    const pos = [];
    const face = (...v) => {
      const [a, b, q] = v, n = [0, 1, 2].map((i) => (b[(i + 1) % 3] - a[(i + 1) % 3]) * (q[(i + 2) % 3] - a[(i + 2) % 3]) - (b[(i + 2) % 3] - a[(i + 2) % 3]) * (q[(i + 1) % 3] - a[(i + 1) % 3]));
      const m = [0, 1, 2].map((i) => v.reduce((t, p) => t + p[i], 0));
      if (n[0] * m[0] + n[1] * m[1] + n[2] * m[2] < 0) v.reverse();
      for (let i = 1; i + 1 < v.length; ++i) pos.push(...v[0], ...v[i], ...v[i + 1]);
    };
    const S = [-1, 1];
    for (let k = 0; k < 3; ++k) {
      const i = (k + 1) % 3, j = (k + 2) % 3, v = (a, b, q) => { const o = []; o[k] = a; o[i] = b; o[j] = q; return o; };
      for (const a of S) face(at(v(a, -1, -1), k), at(v(a, 1, -1), k), at(v(a, 1, 1), k), at(v(a, -1, 1), k));
      for (const a of S) for (const b of S) face(at(v(-1, a, b), i), at(v(1, a, b), i), at(v(1, a, b), j), at(v(-1, a, b), j));
    }
    for (const a of S) for (const b of S) for (const q of S) face(at([a, b, q], 0), at([a, b, q], 1), at([a, b, q], 2));
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    g.computeVertexNormals();
    return g;
  }
  /** A box from its two corners. miniOS gets it with sharp edges. */
  const box = (parent, material, x0, y0, z0, x1, y1, z1) => {
    const w = x1 - x0, h = y1 - y0, d = z1 - z0, least = Math.min(w, h, d), plain = new THREE.BoxGeometry(w, h, d);
    const m = add(parent, least < 5 ? plain : chamferBox(w, h, d, Math.min(3, least * 0.12)), material, (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
    if (least >= 5) m.userData.os = plain;
    return m;
  };
  /** Many small equal parts, such as screws: at [x, y, z] in `parent`, along `axis`. */
  function many(parent, geo, material, places, axis = null) {
    const m = new THREE.InstancedMesh(geo, material, places.length), o = new THREE.Object3D();
    if (axis) o.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
    places.forEach((p, i) => { o.position.set(...p); o.updateMatrix(); m.setMatrixAt(i, o.matrix); });
    m.castShadow = m.receiveShadow = true; m.userData.os = false;
    m.frustumCulled = false;                       // three.js would only look at the first of them
    parent.add(m);
    return m;
  }
  /** The head of a hexagon socket screw, sitting on z = 0. */
  function screwHead(r) {
    const s = new THREE.Shape(), h = new THREE.Path();
    s.absarc(0, 0, r, 0, TAU);
    for (let i = 0; i <= 6; ++i) h[i ? "lineTo" : "moveTo"](r * 0.52 * Math.cos(-i / 6 * TAU), r * 0.52 * Math.sin(-i / 6 * TAU));
    s.holes.push(h);
    return new THREE.ExtrudeGeometry(s, { depth: r * 0.9, bevelEnabled: true, bevelThickness: r * 0.1, bevelSize: r * 0.1, bevelOffset: -r * 0.1, bevelSegments: 1, curveSegments: 16 });
  }
  /** A hose through points. */
  function hose(parent, material, r, points) {
    const m = add(parent, new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(...p))), points.length * 14, r, 12), material);
    m.userData.os = false; m.userData.hose = true;
    return m;
  }
  /** A cylinder along local Z. */
  function rod(parent, material, r, z0, z1, r2 = r, seg = r > 40 ? 96 : 64) {
    const make = (n) => {
      const g = new THREE.CylinderGeometry(r2, r, z1 - z0, n);
      return g.rotateX(Math.PI / 2);
    };
    const m = add(parent, make(seg), material, 0, 0, (z0 + z1) / 2);
    m.userData.os = r <= 4 ? false : make(r < 20 ? 6 : r < 60 ? 9 : 14);
    return m;
  }

  /** What miniOS gets instead of a thread. */
  const osRod = (r, z0, z1) => {
    const g = new THREE.CylinderGeometry(r, r, z1 - z0, 10);
    g.rotateX(Math.PI / 2);
    g.translate(0, 0, (z0 + z1) / 2);
    return g;
  };

  /** The thread itself: a round groove winding once every 5 mm. */
  function threadGeometry(length, PITCH) {
    // The rows of the mesh follow the groove, so few of them show it well.
    const AROUND = 24, ACROSS = 6, rings = Math.ceil((length / PITCH + 1) * ACROSS);
    const pos = [], col = [], idx = [];
    for (let i = 0; i <= rings; ++i) {
      const p = i / ACROSS;
      for (let j = 0; j <= AROUND; ++j) {
        const a = j / AROUND * TAU;
        // Right-hand: the groove moves up +Z as it turns from +X to +Y.
        const s = Math.max(0, Math.min(length, (p + j / AROUND - 1) * PITCH));
        const f = Math.abs(p - Math.floor(p) - 0.5) * 2;      // 0 in the groove, 1 on the land
        const depth = f < 0.66 ? Math.sqrt(1 - (f / 0.66) ** 2) : 0;
        const r = SCREW_R - 1.7 * depth;
        pos.push(r * Math.cos(a), r * Math.sin(a), s);
        const c = 0.78 - 0.5 * depth;
        col.push(c, c, c * 1.03);
      }
    }
    const w = AROUND + 1;
    for (let i = 0; i < rings; ++i) for (let j = 0; j < AROUND; ++j) {
      const a = i * w + j;
      idx.push(a, a + 1, a + w, a + 1, a + w + 1, a + w);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute("color", new THREE.Float32BufferAttribute(col, 3));
    g.setIndex(idx);
    g.computeVertexNormals();
    return g;
  }

  /** A ClearPath servo along local +Z with its flange at z0. */
  function servo(parent, z0) {
    add(parent, new THREE.BoxGeometry(72, 72, 8), M.steel, 0, 0, z0 - 4);
    add(parent, new THREE.BoxGeometry(70, 70, 92), M.black, 0, 0, z0 + 46);
    add(parent, new THREE.BoxGeometry(71, 71, 7), M.mark, 0, 0, z0 + 20);
    add(parent, new THREE.BoxGeometry(48, 24, 34), M.black, 0, 42, z0 + 66);
    many(parent, screwHead(4.5), M.steel, [[-29, -29, z0], [29, -29, z0], [-29, 29, z0], [29, 29, z0]]);
    // Cooling ribs, the two M12 connectors and the status light.
    many(parent, new THREE.BoxGeometry(71.6, 60, 2), M.black, [0, 1, 2, 3, 4, 5, 6].map((i) => [0, 0, z0 + 32 + i * 8]));
    many(parent, new THREE.CylinderGeometry(6, 6, 12, 20), M.steel, [[-13, 58, z0 + 66], [13, 58, z0 + 66]]);
    add(parent, new THREE.SphereGeometry(2.2, 12, 8), M.optic, 0, 54.5, z0 + 78).userData.os = false;
  }

  /** A driven ballscrew along local +Z: bearings, coupling and ClearPath. What
   *  turns is in `turn`. `gap` leaves room for a brake before the coupling. */
  function ballscrew(parent, length, gap = 0, pitch = PITCH) {
    const g = new THREE.Group();
    parent.add(g);
    const turn = new THREE.Group();
    g.add(turn);
    const thread = add(turn, threadGeometry(length, pitch), M.screw);
    thread.userData.os = osRod(SCREW_R, 0, length);
    rod(turn, M.steel, 7, -22, 0);
    rod(turn, M.steel, 7, length, length + 62 + gap);
    const c0 = length + 34 + gap;
    rod(turn, M.black, 15, c0, c0 + 32);
    for (const a of [0, Math.PI]) {                          // clamp screws show it turn
      const s = add(turn, new THREE.BoxGeometry(4, 7, 26), M.mark, 15 * Math.cos(a), 15 * Math.sin(a), c0 + 16);
      s.rotation.z = a;
    }
    for (const z of [-17, length + 15]) add(g, new THREE.BoxGeometry(46, 46, 22), M.castingDark, 0, 0, z);
    const m0 = c0 + 44;
    for (const [x, y] of [[-29, -29], [29, -29], [-29, 29], [29, 29]]) {
      const p = rod(g, M.steel, 4, length + 26 + gap, m0 - 8); p.position.x = x; p.position.y = y;
    }
    servo(g, m0);
    return { group: g, turn, length };
  }
  function ballnut(parent) {
    const g = new THREE.Group();
    parent.add(g);
    rod(g, M.brass, 18, -24, 16);
    rod(g, M.brass, 27, 16, 27);
    return g;
  }
  const point = (g, axis) => g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  const VX = new THREE.Vector3(1, 0, 0), VY = new THREE.Vector3(0, 1, 0);

  /** Links of a cable chain between a fixed and a moving end, folded once with radius
   *  r. Local: it runs along Z, folds towards X; `y0` across. */
  class Chain {
    constructor(parent, length, r, width) {
      this.L = length; this.r = r; this.pitch = 14; this.n = Math.floor(length / this.pitch);
      const g = chamferBox(9, width, 12.5, 1.6);
      this.mesh = new THREE.InstancedMesh(g, M.black, this.n);
      this.mesh.castShadow = true; this.mesh.frustumCulled = false; this.mesh.userData.os = false;
      parent.add(this.mesh);
      this.m = new THREE.Matrix4(); this.e = new THREE.Euler(); this.q = new THREE.Quaternion(); this.v = new THREE.Vector3(); this.one = new THREE.Vector3(1, 1, 1);
      this.set(0);
    }
    /** The moving end is at height z, the fixed one at 0. */
    set(z) {
      const bend = Math.PI * this.r, straight = this.L - bend, up = (straight + z) / 2;          // the fold is at `up`
      for (let i = 0; i < this.n; ++i) {
        const s = (i + 0.5) * this.pitch;
        let x, h, a;
        if (s < up) { x = 0; h = s; a = 0; } else if (s < up + bend) { a = (s - up) / this.r; x = this.r * (1 - Math.cos(a)); h = up + this.r * Math.sin(a); } else { x = 2 * this.r; h = up - (s - up - bend); a = Math.PI; }
        this.mesh.setMatrixAt(i, this.m.compose(this.v.set(x, 0, h), this.q.setFromEuler(this.e.set(0, a, 0)), this.one));
      }
      this.mesh.instanceMatrix.needsUpdate = true;
    }
  }

  /** The way of the tool in the frame of the block: rapids blue, cuts orange. */
  class Path {
    constructor(parent) {
      this.max = 40000;
      this.geo = new THREE.BufferGeometry();
      this.p = new THREE.BufferAttribute(new Float32Array(this.max * 6), 3);
      this.c = new THREE.BufferAttribute(new Float32Array(this.max * 6), 3);
      this.geo.setAttribute("position", this.p);
      this.geo.setAttribute("color", this.c);
      this.line = new THREE.LineSegments(this.geo, new THREE.LineBasicMaterial({ vertexColors: true }));
      this.line.frustumCulled = false;
      parent.add(this.line);
      this.clear();
    }
    clear() { this.n = 0; this.geo.setDrawRange(0, 0); }
    add(a, b, cut) {
      if (this.n >= this.max) this.clear();
      const col = cut ? [0.86, 0.27, 0.05] : [0.1, 0.42, 0.72];
      this.p.array.set([a[0], a[1], a[2] + 0.15, b[0], b[1], b[2] + 0.15], this.n * 6);
      this.c.array.set([...col, ...col], this.n * 6);
      this.p.needsUpdate = this.c.needsUpdate = true;
      this.geo.setDrawRange(0, ++this.n * 2);
    }
  }

  /** The beam of the tool setter, `long` mm along X from its transmitter, with WebGL2
   *  shaders: a hot core in a red glow, mist that drifts through it, a spot that sparkles
   *  where a tool stands in it. Behind the tool it is dark. */
  function laserLight(long) {
    const group = new THREE.Group(); group.userData.os = false;
    const HEAD = "precision highp float;\n", shared = { time: { value: 0 }, len: { value: long }, blocked: { value: 0 } };
    const NOISE = "float h1(float x) { return fract(sin(x * 91.17) * 43758.5453); }\nfloat n1(float x) { float i = floor(x), f = fract(x); return mix(h1(i), h1(i + 1.0), f * f * (3.0 - 2.0 * f)); }\n";
    const make = (vertexShader, fragmentShader, more) => {
      const m = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, vertexShader: HEAD + vertexShader, fragmentShader: HEAD + NOISE + fragmentShader, uniforms: { ...shared, ...more },
        transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide });
      const quad = new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute([0, -1, 0, 1, -1, 0, 1, 1, 0, 0, -1, 0, 1, 1, 0, 0, 1, 0], 3));
      const mesh = new THREE.Mesh(quad, m); mesh.frustumCulled = false; mesh.renderOrder = 5; mesh.userData.os = false; group.add(mesh);
      return mesh;
    };
    // A ribbon that always shows its full width to the eye.
    make(`in vec3 position; uniform mat4 modelViewMatrix, projectionMatrix; uniform float len; out float u, x;
void main() {
  vec4 a = modelViewMatrix * vec4(0.0, 0.0, 0.0, 1.0), b = modelViewMatrix * vec4(len, 0.0, 0.0, 1.0), p = mix(a, b, position.x);
  vec3 side = normalize(cross(normalize(b.xyz - a.xyz), normalize(-p.xyz)));
  u = position.y; x = position.x * len; p.xyz += side * position.y * max(5.0, -p.z * 0.007);
  gl_Position = projectionMatrix * p;
}`, `in float u, x; uniform float time, len, blocked; out vec4 o;
void main() {
  float mist = 0.55 * n1(x * 0.045 - time * 0.7) + 0.45 * n1(x * 0.16 + time * 1.3 + 9.0);
  float cell = floor(x / 3.0 - time * 2.0), mote = step(0.965, h1(cell)) * exp(-pow((u - h1(cell + 5.0) * 0.5 + 0.25) * 9.0, 2.0)) * (0.5 + 0.5 * sin(time * 19.0 + cell));
  float end = blocked * exp(-(len - x) / 14.0), beat = 0.94 + 0.06 * n1(time * 31.0);
  float core = exp(-u * u * 90.0) * beat, glow = exp(-u * u * 7.0) * (0.10 + 0.34 * mist * mist + 0.5 * end) * (1.0 - u * u);
  o = vec4(vec3(1.0, 0.10, 0.05) * (core * 0.95 + glow + mote) + vec3(1.0, 0.75, 0.6) * core * core * (0.35 + end), 1.0);
}`);
    // Lights that face the eye: the transmitter, the receiver, and the spot on the tool.
    const flare = (size, kind) => {
      const at = { value: 0 }, power = { value: 1 };
      make(`in vec3 position; uniform mat4 modelViewMatrix, projectionMatrix; uniform float at, size; out vec2 q;
void main() { vec4 p = modelViewMatrix * vec4(at, 0.0, 0.0, 1.0); q = vec2(position.x * 2.0 - 1.0, position.y); p.xy += q * max(size, -p.z * 0.012); p.z += 3.0; gl_Position = projectionMatrix * p; }`,
      `in vec2 q; uniform float time, power, kind; out vec4 o;
void main() {
  float r = length(q), a = atan(q.y, q.x), soft = max(1.0 - r, 0.0);
  float ray = pow(n1(a * 5.0 + floor(time * 40.0) * 7.3), 3.0) * exp(-r * 3.2) * kind;      // speckle, new for every edge
  float c = exp(-r * r * 70.0) * 1.5 + exp(-r * r * 9.0) * 0.45 + ray * 1.4;
  o = vec4((vec3(1.0, 0.13, 0.06) * c + vec3(1.0, 0.8, 0.65) * exp(-r * r * 160.0)) * power * soft, 1.0);
}`, { at, power, size: { value: size }, kind: { value: kind } });
      return { at, power };
    };
    const from = flare(9, 0), to = flare(11, 0), spot = flare(26, 1);
    from.power.value = 0.7; to.at.value = long;
    let since = 0, was = 0;
    return {
      group,
      /** `len`: how far it gets, mm; `broken`: by a tool; `now` in seconds. */
      set(len, broken, now) {
        const dt = Math.min(0.1, Math.max(0, now - was)); was = now;
        shared.time.value = now % 1000;
        since = broken ? 0.12 : Math.max(0, since - dt);         // a short afterglow, else the edges of a fast cutter would be missed
        const k = since / 0.12;
        shared.blocked.value = k; shared.len.value = Math.max(1, Math.min(long, len));
        if (broken) spot.at.value = shared.len.value;
        spot.power.value = k * (0.8 + 0.5 * Math.random()); to.power.value = broken ? 0 : 0.75 * (1 - 0.6 * k);
      },
    };
  }

  function build(scene, screenTexture) {
    const root = new THREE.Group();
    scene.add(root);
    const shop = new THREE.Group(); root.add(shop);           // floor and operator panel
    const group = (parent, x = 0, y = 0, z = 0) => {
      const g = new THREE.Group(); g.position.set(x, y, z); parent.add(g); return g;
    };
    const FLOOR = -700;
    // The floor itself is in sim_shop.js.

    // ----- base: bed, two side walls and the wall behind. The walls lean out over
    // the motor and the bearing of the tilting table, which stand on a ledge of the
    // bed, so the machine is only as wide as the travel of X and the magazine need.
    const WALL = 250, RAIL = 275, SCREW = 316, HALF = 357;               // inner face and what runs on top
    const BED = 280;                                         // top of the bed under the walls
    const SLOPE = 35 / 360 * TAU, SWING = 235;               // the table and its motor reach 200 mm from the A axis
    const base = group(root);
    // Extrudes a shape in Y and Z along X, from 0.
    const alongX = (shape, depth, n) => new THREE.ExtrudeGeometry(shape, { depth, bevelEnabled: false, curveSegments: n })
      .applyMatrix4(new THREE.Matrix4().set(0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1));
    for (const x of [-HALF, WALL]) box(base, M.casting, x, -330, -600, x + HALF - WALL, 700, -BED);
    // Between the walls the floor falls to the front, so that the
    // table clears it when it tilts forward, and swarf and coolant run out into the tray.
    const fall = (y) => PIVOT - SWING / Math.cos(SLOPE) + y * Math.tan(SLOPE);
    const floor = new THREE.Shape();
    [[-330, -600], [700, -600], [700, fall(610)], [610, fall(610)], [-330, fall(-330)]].forEach(([a, b], i) => (i ? floor.lineTo(a, b) : floor.moveTo(a, b)));
    add(base, alongX(floor, 2 * WALL, 1), M.casting, -WALL, 0, 0);
    box(base, M.castingDark, -HALF - 2, -332, -600, HALF + 2, 702, -562);
    for (const x of [-290, 290]) for (const y of [-260, 620]) { const f = rod(base, M.black, 32, FLOOR, -600, 24, 16); f.position.x = x; f.position.y = y; }
    // Level only under the drive and the bearing, then falling at the same angle.
    const ledge = new THREE.Shape();
    [[92, -600], [92, -90], [-62, -90], [-330, -90 - 268 * Math.tan(SLOPE)], [-330, -600]].forEach(([a, b], i) => (i ? ledge.lineTo(a, b) : ledge.moveTo(a, b)));
    for (const x of [-HALF, 184]) add(base, alongX(ledge, HALF - 184, 1), M.casting, x, 0, 0);
    // Chip tray
    box(base, M.steel, -200, -510, -672, 200, -300, -666);
    for (const x of [-200, 194]) box(base, M.steel, x, -510, -666, x + 6, -333, -590).userData.os = false;
    box(base, M.steel, -200, -510, -666, 200, -504, -590);
    const profile = (columns, r) => {                         // in Y and Z
      const s = new THREE.Shape();
      [[92, -BED], [92, 118], [-150, 232], [-150, 360], [700, 360], [700, -BED]].forEach(([a, b], i) => (i ? s.lineTo(a, b) : s.moveTo(a, b)));
      const window = (y, z) => { if (z - r < fall(y) + 10) return; const h = new THREE.Path(); h.absarc(y, z, r, 0, TAU, true); s.holes.push(h); };
      for (let i = 0; i < columns; ++i) {                     // the cast windows
        for (const z of [-145, -20, 105]) window(165 + i * 460 / (columns - 1), z);
      }
      for (let i = 0; i <= columns; ++i) window(-85 + i * 710 / columns, 285);
      return s;
    };
    for (const side of [-1, 1]) {
      add(base, alongX(profile(5, 32), 90, 16), M.casting, side < 0 ? -WALL - 90 : WALL, 0, 0).userData.os = alongX(profile(3, 40), 90, 2);
    }
    box(base, M.casting, -WALL, 610, -100, WALL, 700, 110);   // low, for the carousel to pass

    // ----- Y: a rail and a driven screw on each wall
    const ys = [-1, 1].map((side) => {
      box(base, M.rail, side * RAIL - 10, -85, 360, side * RAIL + 10, 600, 381);
      const s = ballscrew(base, 450);
      point(s.group, VY);
      s.group.rotateZ(side * Math.PI / 2);                    // connectors outwards
      s.group.position.set(side * SCREW, 75, 400);
      for (const y of [58, 540]) box(base, M.casting, side * SCREW - 16, y - 11, 360, side * SCREW + 16, y + 11, 378);   // narrow: the slides pass it
      return s;
    });

    // ----- the bridge
    const bridge = group(root);
    for (const side of [-1, 1]) {
      const x0 = side < 0 ? -WALL - 90 : WALL;
      box(bridge, M.casting, x0, 130, 432, x0 + 90, 400, 462);
      for (const y of [165, 365]) box(bridge, M.black, side * RAIL - 23, y - 32, 372, side * RAIL + 23, y + 32, 432);
      const n = ballnut(bridge); point(n, VY); n.position.set(side * SCREW, 270, 400);
      box(bridge, M.casting, side * SCREW - 20, 250, 416, side * SCREW + 20, 275, 434);
    }
    box(bridge, M.casting, -WALL - 90, 205, 462, WALL + 90, 350, 680);
    for (let i = -2; i <= 2; ++i) box(bridge, M.castingDark, i * 118 - 40, 350, 500, i * 118 + 40, 352, 640);
    for (const z of [495, 645]) box(bridge, M.rail, -262, 190, z - 10, 262, 205, z + 10);
    const x = ballscrew(bridge, 400);
    point(x.group, VX);
    x.group.position.set(-265, 178, 570);                    // the nut sits left of the middle, so the motor stays over the wall

    // ----- X carriage with the tower for the Z screw
    const carriage = group(bridge);
    box(carriage, M.castingDark, -92, 124, 475, 92, 150, 1010);
    for (const s of [-1, 1]) for (let k = 0; k < 4; ++k) box(carriage, M.castingDark, s * 60 - 6, 150, 700 + k * 80, s * 60 + 6, 190 - k * 8, 712 + k * 80);
    box(carriage, M.castingDark, -8, 150, 690, 8, 180, 1005);
    for (const s of [-1, 1]) for (const z of [495, 645]) box(carriage, M.black, s * 62 - 26, 150, z - 20, s * 62 + 26, 192, z + 20);
    for (const s of [-1, 1]) for (const z of [510, 700]) box(carriage, M.black, s * 58 - 20, 78, z - 32, s * 58 + 20, 124, z + 32);
    const xnut = ballnut(carriage); point(xnut, VX); xnut.position.set(-66, 178, 570);
    box(carriage, M.casting, -86, 148, 552, -52, 164, 588);

    // ----- Z ram: the screw stands in the carriage, the nut is in the ram
    const z = ballscrew(carriage, 460, 62);
    z.group.position.set(0, 101, 540);
    for (const zz of [523, 1015]) box(carriage, M.casting, -26, 112, zz - 11, 26, 126, zz + 11);
    const ram = group(carriage);
    const N = TOOL_LEN;
    box(ram, M.casting, -66, -66, N + 46, 66, 62, N + 690);
    for (const s of [-1, 1]) {
      box(ram, M.rail, s * 58 - 9, 62, N + 46, s * 58 + 9, 80, N + 685);
      for (let k = 0; k < 9; ++k) box(ram, M.castingDark, s * 66 - 3, -50, N + 70 + k * 66, s * 66 + 3, 46, N + 100 + k * 66);
    }
    const znut = ballnut(ram); znut.position.set(0, 101, N + 440);
    box(ram, M.casting, -30, 60, N + 418, 30, 84, N + 456);
    rod(ram, M.castingDark, 40, N + 30, N + 46);              // slim, to pass over the shanks in the carousel
    box(ram, M.black, -46, -46, N + 690, 46, 46, N + 810);
    box(ram, M.mark, -47, -47, N + 710, 47, 47, N + 718);
    // Eight coolant nozzles in the face of the nose, aimed at the tip, and their pipe.
    for (let i = 0; i < 8; ++i) {
      const a = (i + 0.5) / 8 * TAU, q = group(ram, 33 * Math.cos(a), 33 * Math.sin(a), N + 30);
      q.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3(33 * Math.cos(a), 33 * Math.sin(a), N).normalize());
      add(q, new THREE.SphereGeometry(3.6, 20, 12), M.brass, 0, 0, 0.5).userData.os = false;
      rod(q, M.brass, 1.4, -5, 0, 2.6, 20);
    }
    hose(ram, M.copper, 4, [[-45, -60, N + 60], [-60, -72, N + 90], [-60, -73, N + 380], [-60, -72, N + 660], [-40, -58, N + 742], [-30, -46, N + 752]]);
    many(ram, screwHead(4), M.steel, [-1, 1].flatMap((q) => [0, 1, 2, 3, 4, 5].map((i) => [q * 50, -66, N + 70 + i * 116])), VY.clone().negate());
    // The spindle's ring encoder: a RESA30 of 115 mm on the end of the motor.
    const spinRing = group(ram, 0, 0, N + 810);
    rod(spinRing, M.steel, 57.5, 6, 16, 57.5, 128).userData.os = false; rod(spinRing, M.ground, 24, 0, 22).userData.os = false;
    many(spinRing, new THREE.BoxGeometry(0.5, 0.5, 8), M.black, Array.from({ length: 90 }, (_, i) => [57.6 * Math.cos(i / 90 * TAU), 57.6 * Math.sin(i / 90 * TAU), 11]));
    box(ram, M.black, -18, -73, N + 812, 18, -59, N + 828).userData.os = false; box(ram, M.castingDark, -14, -73, N + 790, 14, -46, N + 812).userData.os = false;

    // Spring-applied brake: the disc turns with the screw, the two plates do not.
    const brake = group(z.group);
    const B0 = 460 + 30;
    rod(z.turn, M.ground, 34, B0 + 26, B0 + 32);
    for (let k = 0; k < 6; ++k) {
      const a = k / 6 * TAU;
      const t = add(z.turn, new THREE.BoxGeometry(12, 5, 7), M.mark, 31 * Math.cos(a), 31 * Math.sin(a), B0 + 29);
      t.rotation.z = a;
      t.userData.os = false;
    }
    const plate = (z0) => {
      const shape = new THREE.Shape(); shape.absarc(0, 0, 38, 0, TAU);
      const hole = new THREE.Path(); hole.absarc(0, 0, 11, 0, TAU, true); shape.holes.push(hole);
      const m = add(brake, new THREE.ExtrudeGeometry(shape, { depth: 13, bevelEnabled: false, curveSegments: 40 }), M.brakeShut, 0, 0, z0);
      m.userData.os = osRod(38, 0, 13);
      return m;
    };
    const lower = plate(B0 + 12), upper = plate(B0 + 33);

    // ----- spindle and tool; origin at the tip
    const spindle = group(ram);
    rod(spindle, M.steel, 23, N, N + 30);
    for (const s of [-1, 1]) add(spindle, new THREE.BoxGeometry(5, 8, 8), M.mark, s * 21.5, 0, N + 14);
    const inSpindle = group(spindle, 0, 0, N);
    const osTool = osRod(8, -N, -Tools.PSC.width);
    const mount = new THREE.Mesh(osTool, M.steel); mount.visible = false; inSpindle.add(mount);

    // ----- the carousel. It slides out under the bridge, which is at Y190 then, with
    // its plate in the gripper groove of the tool in the spindle.
    const C = Tools.CAROUSEL, FACE = C.z + N;                // height of the spindle's face at the change
    const slide = group(root, 0, C.parked, FACE);
    const disc = group(slide);
    {
      const plate = new THREE.Shape(), body = new THREE.Shape();
      const at = (r, a) => [r * Math.cos(a), r * Math.sin(a)];
      const mouth = Tools.PSC.grooveBottom / 2 + 0.1, OUT = C.radius + 11;
      for (let i = 0; i < C.pockets; ++i) {                  // fingers round each groove
        const a = i / C.pockets * TAU - TAU / 4, c = Math.cos(a), n = Math.sin(a);
        const local = (x, y) => [x * c - y * n, x * n + y * c];
        const side = Math.asin(mouth / OUT);
        for (const [x, y] of [at(OUT, a - TAU / C.pockets / 2 + 0.004), at(OUT, a - side)]) { if (!i && plate.curves.length === 0 && plate.currentPoint.length() === 0) plate.moveTo(x, y); else plate.lineTo(x, y); }
        for (let k = 0; k <= 10; ++k) { const g = -TAU / 4 - k / 10 * TAU / 2; plate.lineTo(...local(C.radius + mouth * Math.cos(g), mouth * Math.sin(g))); }
        plate.lineTo(...at(OUT, a + side)); plate.lineTo(...at(OUT, a + TAU / C.pockets / 2 - 0.004));
      }
      body.absarc(0, 0, C.radius - 55, 0, TAU);
      for (let i = 0; i < 6; ++i) { const h = new THREE.Path(), a = i / 6 * TAU; h.absarc(108 * Math.cos(a), 108 * Math.sin(a), 34, 0, TAU, true); body.holes.push(h); }
      const G = -Tools.PSC.groove;
      // The edges are bevelled to fit the V of the groove.
      add(disc, new THREE.ExtrudeGeometry(plate, { depth: 1, bevelThickness: 1.5, bevelSize: 2.8, bevelOffset: -2.8, bevelSegments: 1 }), M.steel, 0, 0, G - 0.5).userData.os = false;
      const m = add(disc, new THREE.ExtrudeGeometry(body, { depth: 6, bevelEnabled: false, curveSegments: 48 }), M.castingDark, 0, 0, G - 8);
      m.userData.os = new THREE.CylinderGeometry(C.radius - 17, C.radius - 17, 8, 30).rotateX(TAU / 4).translate(0, 0, 4);
      rod(disc, M.steel, 52, G + 2, 26);
      for (let i = 0; i < C.pockets; i += 5) {                // numbers would be too small: every fifth is marked
        const a = i / C.pockets * TAU - TAU / 4, q = add(disc, new THREE.BoxGeometry(i ? 10 : 22, 4, 1), M.mark, (C.radius - 33) * Math.cos(a), (C.radius - 33) * Math.sin(a), G + 2.5);
        q.rotation.z = a; q.userData.os = false;
      }
    }
    // Arm: over the disc, under the bridge. Its motor lies behind the hub.
    box(slide, M.castingDark, -58, -58, 71, 58, 360, 86);
    rod(slide, M.castingDark, 58, 28, 71);
    const dMotor = group(slide, 0, 58, 36); point(dMotor, VY);
    const dTurn = group(dMotor); rod(dTurn, M.black, 13, 0, 16);
    for (const a of [0, Math.PI]) { const m = add(dTurn, new THREE.BoxGeometry(4, 6, 12), M.mark, 13 * Math.cos(a), 13 * Math.sin(a), 8); m.rotation.z = a; }
    servo(dMotor, 24);
    for (const y of [262, 338]) for (const s of [-1, 1]) box(slide, M.black, s * 36 - 14, y - 22, 86, s * 36 + 14, y + 22, 96);
    // Its frame: a beam with the rails, on the side walls in front and on posts behind.
    const RAILS = FACE + 96, BACK = C.parked - 995, POST = WALL + 15;
    for (const s of [-1, 1]) {
      box(base, M.rail, s * 36 - 8, 670 + BACK, RAILS, s * 36 + 8, 1385 + BACK, RAILS + 12);
      box(base, M.casting, s * POST - 12, 620, 360, s * POST + 12, 680, RAILS + 62);
      box(base, M.casting, s * POST - 25, 1390 + BACK, FLOOR, s * POST + 25, 1440 + BACK, RAILS + 62);
      box(base, M.casting, s * POST - 60, 1355 + BACK, FLOOR, s * POST + 60, 1475 + BACK, FLOOR + 14);
    }
    box(base, M.casting, -70, 620, RAILS + 12, 70, 1440 + BACK, RAILS + 62);
    for (const y of [620, 1390 + BACK]) for (const s of [-1, 1]) box(base, M.casting, s < 0 ? 12 - POST : 70, y, RAILS + 12, s < 0 ? -70 : POST - 12, y + (y < 700 ? 60 : 50), RAILS + 62);
    const slideScrew = ballscrew(base, 640, 0, C.pitch);
    point(slideScrew.group, VY);
    slideScrew.group.position.set(112, 690 + BACK, FACE + 66);
    slideScrew.group.traverse((o) => { if (o.isMesh) o.userData.os = false; });
    for (const y of [673 + BACK, 1345 + BACK]) box(base, M.casting, 89, y - 11, FACE + 89, 135, y + 11, RAILS + 62).userData.os = false;
    const slideNut = ballnut(slide); point(slideNut, VY); slideNut.position.set(112, 300, 66);
    box(slide, M.casting, 50, 290, 66, 96, 316, 86);
    // The shutter keeps swarf out of the magazine. It opens downwards.
    const shutter = group(root);
    const door = box(shutter, M.steel, 2 - WALL, 703, 112, WALL - 2, 707, FACE + 70);
    for (let k = 0; k < 5; ++k) box(shutter, M.castingDark, 2 - WALL, 701.5, 150 + k * 62, WALL - 2, 703, 156 + k * 62).userData.os = false;
    door.userData.os = false;
    for (const s of [-1, 1]) box(base, M.castingDark, s * (WALL + 3) - 5, 700, -230, s * (WALL + 3) + 5, 712, 360).userData.os = false;

    // The tools, each in its pocket or in the spindle.
    const maker = Tools.meshes(M), tools = [];
    const pocketOf = (n) => {
      const a = (n - 1) / C.pockets * TAU;
      return { x: C.radius * Math.sin(a), y: -C.radius * Math.cos(a), turn: a };
    };
    function putAway(n) {
      const t = tools[n], q = pocketOf(n);
      t.group.position.set(q.x, q.y, 0); t.group.rotation.z = q.turn;
      disc.add(t.group);
    }
    /** Tool n is item `id` of the library with an extension of `ext` mm. */
    function setTool(n, id, ext) {
      const old = tools[n];
      if (old && old.id === id && old.ext === ext) return;
      const parent = old && old.group.parent;
      if (old) { parent.remove(old.group); old.group.traverse((o) => { if (o.isMesh && o.geometry !== maker.shank && o.geometry !== maker.flange) o.geometry.dispose(); }); }
      const item = Tools.library[id], g = maker.build(item, ext);
      g.traverse((o) => { if (o.isMesh) o.userData.os = false; });
      const low = new THREE.Mesh(osRod(item.kind === "turn" ? 14 : Math.max(6, item.radius), -item.length - ext, 0), M.steel);
      low.geometry = new THREE.CylinderGeometry(15, 15, item.length + ext, 6).rotateX(TAU / 4).translate(0, 0, -(item.length + ext) / 2);
      low.visible = false; low.userData.osOnly = true; g.add(low);
      tools[n] = { group: g, id, ext, item, gauge: item.length + ext, slack: 0, solids: Tools.solids(item, ext), edge: item.head ? Tools.edge(item.head) : null };
      if (parent && parent !== disc) { g.position.set(0, 0, 0); g.rotation.z = 0; parent.add(g); } else putAway(n);
    }
    Tools.pockets.forEach((q, i) => setTool(i + 1, q.id, q.ext));
    let held = 0;
    function hold(n) {
      if (n === held) return;
      if (held) putAway(held);
      held = n;
      if (!n) return;
      tools[n].group.position.set(0, 0, 0); tools[n].group.rotation.z = 0;
      inSpindle.add(tools[n].group);
    }
    hold(1);

    // ----- the tool setter: a Renishaw NC4, transmitter in the left wall, receiver in
    // the right one, only their noses showing
    const beam = (() => {
      const S = Tools.SETTER, u = S.unit / 2, lamps = [];
      for (const q of [-1, 1]) {
        const x = q * WALL, in_ = x - q * S.proud, g = [Math.min(x, in_), Math.max(x, in_)];
        box(base, M.steel, g[0], S.y - u, S.z - u, g[1], S.y + u, S.z + u);
        const nose = group(base, in_, S.y, S.z); point(nose, new THREE.Vector3(-q, 0, 0));
        rod(nose, M.black, 9, 0, 3, 7, 24).userData.os = false; rod(nose, M.ground, 2.2, 3, 3.6, 2.2, 16).userData.os = false;
        const lamp = new THREE.Mesh(new THREE.SphereGeometry(2.6, 12, 8), new THREE.MeshBasicMaterial({ color: 0x33dd66 }));
        lamp.position.set(in_, S.y + u - 5, S.z + u - 5); lamp.userData.os = false; base.add(lamp); lamps.push(lamp);
      }
      const light = laserLight(2 * (WALL - S.proud));
      light.group.position.set(-WALL + S.proud, S.y, S.z); base.add(light.group);
      return { S, light, lamps, long: 2 * (WALL - S.proud) };
    })();

    // ----- A: the same torque motor as C on the left, its brake at the end; a bearing
    // with the ring encoder on the right; the cradle between
    const along = (parent, x0) => { const g = group(parent, x0, 0, PIVOT); point(g, VX); return g; };
    const aDrive = along(base, 0);
    rod(aDrive, M.casting, 78, -306, -188, 78, 96);
    many(aDrive, new THREE.TorusGeometry(78, 2.2, 8, 72), M.castingDark, [0, 1, 2, 3, 4, 5].map((i) => [0, 0, -290 + i * 14]));
    many(aDrive, screwHead(4), M.steel, Array.from({ length: 8 }, (_, i) => [68 * Math.cos(i / 8 * TAU), 68 * Math.sin(i / 8 * TAU), -188]));
    rod(aDrive, M.ground, 50, -334, -324, 50, 64).userData.os = false;      // the brake disc turns with A
    const calipers = group(base, -335.5, 0, PIVOT); point(calipers, VX);
    const aPads = [0, 14].map((zz) => {
      const s = new THREE.Shape(); s.absarc(0, 0, 60, 0.5, Math.PI - 0.5); s.absarc(0, 0, 30, Math.PI - 0.5, 0.5, true);
      const m = add(calipers, new THREE.ExtrudeGeometry(s, { depth: 0.1 + 1.4, bevelEnabled: false, curveSegments: 32 }), M.brakeShut, 0, 0, zz);
      m.userData.os = false;
      return m;
    });
    for (const q of [-1, 1]) box(base, M.castingDark, -340, q * 62 - 7, PIVOT - 40, -306, q * 62 + 7, PIVOT + 40).userData.os = false;
    rod(along(base, 0), M.casting, 62, 188, 290, 62, 96);
    const aRing = along(base, 0);
    rod(aRing, M.steel, 57.5, 294, 304, 57.5, 128).userData.os = false;
    many(aRing, new THREE.BoxGeometry(0.5, 0.5, 8), M.black, Array.from({ length: 90 }, (_, i) => [57.6 * Math.cos(i / 90 * TAU), 57.6 * Math.sin(i / 90 * TAU), 299]));
    box(base, M.black, 291, -18, PIVOT + 59, 308, 18, PIVOT + 73).userData.os = false;
    box(base, M.castingDark, 278, -14, PIVOT + 55, 291, 14, PIVOT + 73).userData.os = false;
    box(base, M.casting, -306, -62, -90, -192, 62, PIVOT - 30);
    box(base, M.casting, 192, -52, -90, 290, 52, PIVOT - 30);
    const cradle = group(root, 0, 0, PIVOT);
    const boss = group(cradle); point(boss, VX);
    rod(boss, M.ground, 50, -186, -168); rod(boss, M.ground, 46, 168, 186);
    const yoke = new THREE.Shape();                           // in X and Z
    [[-168, 48], [-168, -130], [-130, -176], [130, -176], [168, -130], [168, 48], [138, 48], [138, -118], [112, -148], [-112, -148], [-138, -118], [-138, 48]]
      .forEach(([a, b], i) => (i ? yoke.lineTo(a, b) : yoke.moveTo(a, b)));
    const yokeGeo = new THREE.ExtrudeGeometry(yoke, { depth: 124, bevelEnabled: false });
    yokeGeo.applyMatrix4(new THREE.Matrix4().set(1, 0, 0, 0, 0, 0, -1, 62, 0, 1, 0, 0, 0, 0, 0, 1));
    add(cradle, yokeGeo, M.casting);
    rod(cradle, M.castingDark, 78, -150, -PIVOT - 32);
    // C: a torque motor in the round housing, right under the table. Coolant for the
    // motor and its cables come through the hollow trunnion on the left.
    many(cradle, new THREE.TorusGeometry(78, 2.2, 8, 72), M.castingDark, [0, 1, 2, 3].map((i) => [0, 0, -140 + i * 12]));
    box(cradle, M.castingDark, -30, -92, -142, 30, -70, -104);
    for (const x of [-16, 0, 16]) { const c = rod(cradle, M.steel, 6, -4, 10); point(c, VY.clone().negate()); c.position.set(x, -97, -122); c.userData.os = false; }
    for (const [x, m] of [[-16, M.hose], [0, M.hose], [16, M.copper]]) hose(cradle, m, 4, [[x, -100, -122], [x - 8, -108, -134], [x - 60, -88, -152], [-118, -40, -152]]);

    const table = group(cradle, 0, 0, -PIVOT);
    rod(table, M.ground, 100, -30, 0, 100, 128);
    // Its ring encoder: a RESA30 of 200 mm on the rotor. The readhead tilts with it.
    rod(table, M.steel, 100, -42, -32, 100, 128).userData.os = false;
    many(table, new THREE.BoxGeometry(0.5, 0.4, 8), M.black, Array.from({ length: 180 }, (_, i) => [100.1 * Math.cos(i / 180 * TAU), 100.1 * Math.sin(i / 180 * TAU), -37]));
    const eye = group(cradle, 0, 0, -PIVOT);
    box(eye, M.black, -18, 101.5, -46, 18, 116, -29).userData.os = false; box(eye, M.optic, -4, 103, -29, 4, 108, -28).userData.os = false;
    box(eye, M.castingDark, -14, 70, -62, 14, 116, -46).userData.os = false;
    hose(eye, M.hose, 2.5, [[-18, 109, -38], [-40, 104, -46], [-92, 66, -70], [-128, 20, -100]]);
    for (let k = 0; k < 6; ++k) {                             // T-slots
      const s = add(table, new THREE.BoxGeometry(44, 9, 1), M.black, 0, 0, 0.1);
      const a = k / 6 * TAU; s.position.set(77 * Math.cos(a), 77 * Math.sin(a), 0.1); s.rotation.z = a;
    }
    box(table, M.mark, 88, -3, -31, 101.5, 3, -4);            // where C zero is
    const work = group(table);
    many(table, screwHead(5), M.steel, Array.from({ length: 6 }, (_, i) => [40 * Math.cos((i + 0.5) / 6 * TAU), 40 * Math.sin((i + 0.5) / 6 * TAU), -1]));
    const blocks = { block: new Stock.Block(work, false), round: new Stock.Block(work, true), gear: new Stock.GearBlank(work, false), ring: new Stock.GearBlank(work, true), both: new Stock.BothBlank(work) };
    const osBlock = new THREE.BoxGeometry(STOCK.block.x, STOCK.block.y, STOCK.block.z); osBlock.translate(0, 0, STOCK.block.z / 2);
    blocks.block.mesh.userData.os = osBlock;
    for (const k of ["round", "gear", "ring", "both"]) blocks[k].mesh.visible = false;
    const path = new Path(work);
    const still = group(cradle, 0, 0, -PIVOT);                // tilts with the table but does not turn
    const lathePath = new Path(still);

    // ----- screws of the rails, and the cable chains that follow the axes
    for (const q of [-1, 1]) many(base, screwHead(4.5), M.steel, Array.from({ length: 12 }, (_, i) => [q * RAIL, -60 + i * 58, 381]));
    for (const zz of [495, 645]) many(bridge, screwHead(4), M.steel, Array.from({ length: 11 }, (_, i) => [-245 + i * 49, 190, zz]), VY.clone().negate());
    many(base, screwHead(9), M.steel, [-1, 1].flatMap((q) => [120, 300, 480, 640].map((y) => [q * (WALL + 45), y, 360])));
    many(bridge, screwHead(6), M.steel, [-1, 1].flatMap((q) => [480, 660].map((zz) => [q * (WALL + 45), 350, zz])), VY);
    const chainY = group(base, HALF + 17, -60, 288), chainX = group(bridge, -250, 285, 690);
    // On edge outside the right wall: it lies along Y and folds upwards.
    chainY.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 0, 1), VX, VY)); chainX.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), VX); chainX.rotateZ(Math.PI);
    const chains = { y: new Chain(chainY, 780, 34, 34), x: new Chain(chainX, 620, 30, 34) };
    box(base, M.castingDark, WALL + 88, -20, 270, HALF + 36, 260, 281).userData.os = false;

    // ----- operator panel: 19 inch portrait touchscreen and four hard keys
    const panel = group(shop, 690, -420, 470);
    panel.rotation.z = -0.38;
    const { w, h } = SCREEN, back = 34;
    box(panel, M.castingDark, -w / 2 - 22, 0, -h / 2 - 102, w / 2 + 22, back, h / 2 + 22);
    box(panel, M.black, -w / 2 - 9, -4, -h / 2 - 9, w / 2 + 9, 2, h / 2 + 9);
    const glass = new THREE.Mesh(new THREE.PlaneGeometry(w, h),
      new THREE.MeshBasicMaterial({ map: screenTexture, toneMapped: false }));
    glass.rotation.x = Math.PI / 2;                            // faces the operator, -Y
    glass.position.y = -4.6;
    panel.add(glass);
    const keys = {};
    const key = (name, px, r, color, tall) => {
      const g = new THREE.CylinderGeometry(r, r, tall, 32);
      const m = add(panel, g, mat(color, 0.45), px, -tall / 2, -h / 2 - 48);
      m.userData.key = name; m.userData.rest = m.position.y;
      keys[name] = m;
    };
    key("reset", -92, 13, 0x4b7f91, 10); key("start", -46, 13, 0x1f8a4c, 10); key("hold", 0, 13, 0xd08a1a, 10);
    add(panel, new THREE.CylinderGeometry(31, 31, 4, 40), mat(0xe8c21f, 0.6), 80, -2, -h / 2 - 48).castShadow = false;
    key("estop", 80, 23, 0xc92a1c, 24);
    if (typeof document !== "undefined") {                     // engraved names
      const c = document.createElement("canvas"); c.width = 1024; c.height = 64;
      const x2 = c.getContext("2d");
      x2.fillStyle = "#e8ece9"; x2.font = "600 40px system-ui, sans-serif"; x2.textAlign = "center";
      const mmpx = c.width / (w + 40);
      for (const [name, px] of [["RESET", -92], ["START", -46], ["HOLD", 0], ["E-STOP", 80]]) x2.fillText(name, c.width / 2 + px * mmpx, 46);
      const names = new THREE.Mesh(new THREE.PlaneGeometry(w + 40, (w + 40) / 16),
        new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(c), transparent: true }));
      names.rotation.x = Math.PI / 2;
      names.position.set(0, -0.5, -h / 2 - 90);
      panel.add(names);
    }
    box(panel, M.castingDark, -22, back, FLOOR - 470, 22, back + 44, 60);
    box(panel, M.castingDark, -110, -60, FLOOR - 470, 110, 160, FLOOR - 450);

    const castings = [M.casting, M.castingDark];
    const inv = new THREE.Matrix4(), vec = new THREE.Vector3();
    let pads = 0, tip = null;
    const turnOf = (s, a) => s["enc_" + a] / s["cpr_" + a];
    return {
      root, bridge, carriage, ram, spindle, cradle, table, panel, glass, keys, path, lathePath, work, still, slide, disc, shutter, tools,
      block: blocks.block,
      /** "block", "round", "gear" (teeth outside), "ring" (inside) or "both". */
      stock(kind) {
        this.block = blocks[kind];
        for (const k of Object.keys(blocks)) blocks[k].mesh.visible = k === kind;
        this.block.renew();
      },
      setTool, hold,
      get held() { return held ? tools[held] : null; },
      /** The last pose the tool was moved to, as pose() returns it. */
      get tip() { return tip; },
      /** The real tool n differs a little from the list: its gauge length, and its
       *  radius or reach. The cutter and the edge get the real size. */
      tune(n, length, side) {
        const t = tools[n], h = t.item.head;
        t.slack = length - t.gauge;
        t.edge = h ? Tools.edge({ ...h, f: h.f ? side : 0 }) : null;
        for (const c of t.solids) if (c.cuts) c.r = side;
      },
      /** Moves the machine to where miniOS reports it and lets the tool cut on the
       *  way. Returns what is wrong, or "". */
      run(s) {
        // The program names its gear: the blank is turned to suit.
        const b0 = this.block.gear && s.gear_teeth ? this.block.part(s.gear_teeth) : null;
        if (b0 && b0.removed === 0) {
          const g = { teeth: s.gear_teeth, module: s.gear_module / 1000, helix: s.gear_helix / 1000 * TAU / 360, pressure: s.gear_pressure / 1000 * TAU / 360 };
          const width = s.gear_bottom < s.gear_top ? (s.gear_top - s.gear_bottom) / 1000 : 12, a = b0.want;
          if (g.teeth !== a.teeth || g.module !== a.module || g.helix !== a.helix || g.pressure !== a.pressure || width !== b0.width) b0.fit(g, width);
        }
        const p = this.pose(s), t = this.held, from = tip;
        p.tool = held;
        const same = (a, b, e) => a.every((v, i) => Math.abs(v - b[i]) < e);
        if (from && same(p.p, from.p, 1e-4) && same(p.u, from.u, 1e-6) && same(p.lathe.p, from.lathe.p, 1e-4)) return "";
        tip = p;
        if (!from || !t || from.tool !== held) return "";
        const rpm = s.table_rpm || 0, b = this.block;
        if (t.item.kind === "skive") {
          if (!b.gear) return b.pass(from, p, false, t) ? "The skiving cutter ran into the work. It needs a gear blank." : "";
          if (b.pass(from, p, false, { solids: t.solids.filter((c) => !c.cuts) })) return "The holder ran into the blank.";
          return b.skive(p.lathe.p, p.lathe.u, { teeth: t.item.teeth, radius: t.solids.find((c) => c.cuts).r }, turnOf(s, "s"), turnOf(s, "c"), Math.abs(s.spindle_rpm) > 5);
        }
        if (t.edge && Math.abs(rpm) > 5) {
          if (same(p.lathe.p, from.lathe.p, 1e-4)) return "";
          const hit = b.turn(from.lathe, p.lathe, rpm > 0 ? -1 : 1, t);        // M3 is clockwise from above
          lathePath.add(from.lathe.p, p.lathe.p, hit);
          return hit === 2 ? "The holder of the turning tool ran into the work." : hit === 3 ? "The table turned the wrong way for this insert." : "";
        }
        const turning = Math.abs(s.spindle_rpm) > 100;
        const hit = b.pass(from, p, turning, t);
        path.add(from.p, p.p, hit);
        if (t.edge && !same(p.lathe.p, from.lathe.p, 1e-3) && b.stab(p, t)) return "A turning tool ran into the work while the table stood still.";
        return hit === 2 ? "The holder ran into the work." : hit && !turning ? "The tool ran into the work while it was not turning." : "";
      },
      forget() { tip = null; path.clear(); lathePath.clear(); },
      chains, floor: FLOOR, trayAt: -666, tipWorld: new THREE.Vector3(), gaugeNow: N,
      /** Height of what coolant and chips fall on beside the table. */
      bedAt: (px, py) => (Math.abs(px) < WALL && py > -330 && py < 610 ? fall(py) : Math.abs(px) < 200 && py > -510 && py <= -330 ? -666 : FLOOR),
      screws: { x, y: ys[0], y2: ys[1], z, slide: slideScrew }, nuts: { x: xnut, z: znut, slide: slideNut }, brake: { group: brake, lower, upper },
      motors: { disc: dTurn },
      // miniOS's links (hal/wasm/kinematic.tsv) and the mesh slot each one fills.
      links: { base: [base, "base"], Y: [bridge, "y"], X: [carriage, "x"], Z: [ram, "z"],
               spindle: [spindle, "spindle"], A: [cradle, "b"], C: [table, "c"], slide: [slide, "slide"], disc: [disc, "disc"] },
      seeThrough(on) {
        for (const m of castings) { m.transparent = on; m.opacity = on ? 0.16 : 1; m.depthWrite = !on; m.needsUpdate = true; }
      },
      /** Puts the machine where the drives' encoders say it is: a screw turns once
       *  for one motor turn and carries its nut 5 mm. Returns the tip and the axis of
       *  the tool in the frame of the work, `p` and `u`, and in the one that does not
       *  turn with the table, `lathe`: there also the way its edge points. */
      pose(s) {
        const turns = (a) => s["enc_" + a] / s["cpr_" + a];
        const mm = (a) => turns(a) * PITCH;
        // Each wall's screw drives its own end of the bridge.
        const left = mm("y"), right = mm("y2");
        bridge.position.y = (left + right) / 2;
        bridge.rotation.z = Math.atan2(right - left, 2 * SCREW);
        carriage.position.x = mm("x");
        ram.position.z = mm("z");
        cradle.rotation.x = -TAU * turns("a");
        table.rotation.z = -TAU * turns("c");
        // A nut that goes +d along a right-hand screw needs it turned by -d.
        x.turn.rotation.z = -TAU * turns("x");
        ys[0].turn.rotation.z = -TAU * turns("y");
        ys[1].turn.rotation.z = -TAU * turns("y2");
        z.turn.rotation.z = -TAU * turns("z");
        spindle.rotation.z = -TAU * (turns("s") % 1);         // M3: clockwise from above
        slide.position.y = C.parked - turns("slide") * C.pitch;
        slideScrew.turn.rotation.z = TAU * turns("slide");
        disc.rotation.z = -TAU * turns("disc") / DISC;
        dTurn.rotation.z = TAU * turns("disc");
        hold(s.tool_held || 0);
        inSpindle.position.z = N;
        shutter.position.z = -347 * (s.shutter || 0) / 1000;
        root.updateMatrixWorld();
        const e = spindle.matrixWorld.elements, down = held ? N - tools[held].gauge - tools[held].slack : N;
        this.gaugeNow = N - down;
        this.tipWorld.set(e[12] + e[8] * down, e[13] + e[9] * down, e[14] + e[10] * down);
        const see = (frame) => {
          inv.copy(frame.matrixWorld).invert();
          const dir = (k) => vec.set(e[k], e[k + 1], e[k + 2]).transformDirection(inv).toArray();
          const u = dir(8);
          const hand = held && tools[held].item.head ? tools[held].item.head.hand : 1;
          return { p: vec.set(e[12] + e[8] * down, e[13] + e[9] * down, e[14] + e[10] * down).applyMatrix4(inv).toArray(), u, d: dir(0), n: dir(4).map((v) => -v * hand) };
        };
        const at = see(work);
        at.lathe = see(still);
        return at;
      },
      /** What only the picture needs, once for each. `field`: heat and coolant. */
      refresh(s) {
        chains.y.set(bridge.position.y + 330);
        chains.x.set(carriage.position.x + 250);
        this.block.upload();
        // The laser is always on, as it is on a real machine; a tool in it makes a shadow.
        const broken = !!s.setter_on, r = this.held && !this.held.edge ? this.held.solids[0].r : 0, dy = this.tipWorld.y - beam.S.y;
        beam.light.group.visible = !!s.mains;
        beam.light.set(broken ? this.tipWorld.x + beam.long / 2 - Math.sqrt(Math.max(0, r * r - dy * dy)) : beam.long, broken, performance.now() / 1000);
        beam.lamps.forEach((l) => l.material.color.setHex(!s.mains ? 0x333333 : broken ? 0xff3322 : 0x33dd66));
      },
      brakeState(fitted, closed, tilt) {
        aPads.forEach((p, i) => { p.material = tilt ? M.brakeShut : M.brakeOpen; p.position.z = (i ? 14 : 0) + (tilt ? 0 : i ? 1.5 : -1.5); });
        brake.visible = fitted;
        pads += ((closed ? 0 : 5) - pads) * 0.35;
        lower.position.z = B0 + 12 - pads; upper.position.z = B0 + 33 + pads;
        lower.material = upper.material = closed ? M.brakeShut : M.brakeOpen;
      },
    };
  }
  return { build, PITCH, STOCK, SCREEN };
})(typeof SimTools !== "undefined" ? SimTools : require("./sim_tools.js"), typeof SimStock !== "undefined" ? SimStock : require("./sim_stock.js"));
if (typeof module !== "undefined") module.exports = Mill;
