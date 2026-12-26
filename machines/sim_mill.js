// SPDX-License-Identifier: MIT OR Apache-2.0
// The mill: a compact 5-axis machine modelled in millimetres, Z up. X points
// right and Y away from the operator. A bridge runs on two side walls (Y, one
// motor and ballscrew on each wall), a carriage on the bridge (X), a ram in the
// carriage (Z), and a table that tilts between the walls (A) and turns (C). The
// origin is the centre of the table face, which is where the tool tip is when all
// axes stand at zero.
//
// miniOS draws the same model on its own screen: scripts/wasm_machine_obj.js
// exports each moving part from here, with `userData.os` in place of a detail
// that is too fine for it (false = leave out).
"use strict";

const Mill = (() => {
  const PITCH = 5, SCREW_R = 10;                 // 20 x 5 mm, right-hand thread
  const BLOCK = { x: 80, y: 80, z: 50 };       // bolted to the table from below
  const TOOL_R = 5, TOOL_LEN = 120;              // end mill; spindle nose to tip
  const FLUTES = 38;
  const PIVOT = 25;                              // A axis above the table face
  const WORM = 90;                               // motor turns per turn of A or C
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
    alu: mat(0x9aa7ae, 0.65, 0.1, { flatShading: true, side: THREE.DoubleSide }),
    brakeOpen: mat(0x3f8f5c, 0.5), brakeShut: mat(0xd8402c, 0.5),
  };

  function add(parent, geo, material, x = 0, y = 0, z = 0) {
    const m = new THREE.Mesh(geo, material);
    m.position.set(x, y, z);
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  }
  /** A box from its two corners. */
  const box = (parent, material, x0, y0, z0, x1, y1, z1) =>
    add(parent, new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0), material, (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
  /** A cylinder along local Z. */
  function rod(parent, material, r, z0, z1, r2 = r, seg = 40) {
    const make = (n) => {
      const g = new THREE.CylinderGeometry(r2, r, z1 - z0, n);
      return g.rotateX(Math.PI / 2);
    };
    const m = add(parent, make(seg), material, 0, 0, (z0 + z1) / 2);
    m.userData.os = r <= 4 ? false : make(r < 20 ? 6 : r < 60 ? 12 : 20);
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
  function threadGeometry(length) {
    const AROUND = 28, PER_PITCH = 8;
    const rings = Math.round(length / PITCH * PER_PITCH);
    const pos = [], col = [], idx = [];
    for (let i = 0; i <= rings; ++i) {
      const s = i * length / rings;
      for (let j = 0; j <= AROUND; ++j) {
        const a = j / AROUND * TAU;
        // Right-hand: the groove moves up +Z as it turns from +X to +Y.
        const p = s / PITCH - j / AROUND;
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
  }

  /** A driven ballscrew along local +Z: bearings, coupling and ClearPath. What
   *  turns is in `turn`. `gap` leaves room for a brake before the coupling. */
  function ballscrew(parent, length, gap = 0) {
    const g = new THREE.Group();
    parent.add(g);
    const turn = new THREE.Group();
    g.add(turn);
    const thread = add(turn, threadGeometry(length), M.screw);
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

  /** The block as a field of heights, cut by whatever the tool passes over, from
   *  any direction that a height can show. Origin: centre of its underside. */
  class Block {
    constructor(parent) {
      this.nx = BLOCK.x * 2; this.ny = BLOCK.y * 2;          // 0.5 mm cells
      const { nx, ny } = this, w = nx + 1, pos = [], idx = [];
      const X0 = -BLOCK.x / 2, Y0 = -BLOCK.y / 2;
      for (let j = 0; j <= ny; ++j) for (let i = 0; i <= nx; ++i) pos.push(X0 + i / 2, Y0 + j / 2, BLOCK.z);
      for (let j = 0; j < ny; ++j) for (let i = 0; i < nx; ++i) {
        const a = j * w + i;
        idx.push(a, a + 1, a + w, a + 1, a + w + 1, a + w);
      }
      // The sides hang from the edge of the top.
      const edge = [];
      for (let i = 0; i < nx; ++i) edge.push(i);
      for (let j = 0; j < ny; ++j) edge.push(j * w + nx);
      for (let i = nx; i > 0; --i) edge.push(ny * w + i);
      for (let j = ny; j > 0; --j) edge.push(j * w);
      const base = pos.length / 3;
      edge.forEach((v) => pos.push(pos[3 * v], pos[3 * v + 1], 0));
      edge.forEach((v, k) => {
        const n = (k + 1) % edge.length;
        idx.push(v, base + k, base + n, v, base + n, edge[n]);
      });
      const g = new THREE.BufferGeometry();
      this.pos = new THREE.Float32BufferAttribute(pos, 3);
      g.setAttribute("position", this.pos);
      g.setIndex(idx);
      this.mesh = add(parent, g, M.alu);
      this.mesh.userData.os = false;
      this.cells = base;
      this.removed = 0;
    }
    renew() {
      for (let v = 0; v < this.cells; ++v) this.pos.array[3 * v + 2] = BLOCK.z;
      this.pos.needsUpdate = true;
      this.removed = 0;
    }
    /** Tool from pose a to b, each { p: tip, u: axis up into the spindle } in
     *  block coordinates. Cuts if `turning`; true if it touched material. */
    pass(a, b, turning) {
      const len = Math.hypot(b.p[0] - a.p[0], b.p[1] - a.p[1], b.p[2] - a.p[2]);
      const lean = Math.hypot(b.u[0] - a.u[0], b.u[1] - a.u[1], b.u[2] - a.u[2]) * 40;
      const steps = Math.max(1, Math.ceil((len + lean) / 0.5));
      let touched = false;
      for (let s = 1; s <= steps; ++s) {
        const t = s / steps, mix = (k, i) => a[k][i] + (b[k][i] - a[k][i]) * t;
        if (this.at([mix("p", 0), mix("p", 1), mix("p", 2)], [mix("u", 0), mix("u", 1), mix("u", 2)], turning)) touched = true;
      }
      if (touched && turning) this.pos.needsUpdate = true;
      return touched;
    }
    at(p, u, turning) {
      if (u[2] < 0.05) return false;
      // The box around the cutting part of the tool.
      const rx = TOOL_R * Math.sqrt(Math.max(0, 1 - u[0] * u[0])), ry = TOOL_R * Math.sqrt(Math.max(0, 1 - u[1] * u[1]));
      if (p[2] - TOOL_R * Math.sqrt(Math.max(0, 1 - u[2] * u[2])) > BLOCK.z) return false;
      const x0 = Math.min(p[0], p[0] + u[0] * FLUTES) - rx, x1 = Math.max(p[0], p[0] + u[0] * FLUTES) + rx;
      const y0 = Math.min(p[1], p[1] + u[1] * FLUTES) - ry, y1 = Math.max(p[1], p[1] + u[1] * FLUTES) + ry;
      const i0 = Math.max(0, Math.ceil((x0 + BLOCK.x / 2) * 2)), i1 = Math.min(this.nx, Math.floor((x1 + BLOCK.x / 2) * 2));
      const j0 = Math.max(0, Math.ceil((y0 + BLOCK.y / 2) * 2)), j1 = Math.min(this.ny, Math.floor((y1 + BLOCK.y / 2) * 2));
      const h = this.pos.array, w = this.nx + 1, k2 = 1 - u[2] * u[2];
      let touched = false;
      for (let j = j0; j <= j1; ++j) for (let i = i0; i <= i1; ++i) {
        const k = 3 * (j * w + i) + 2, top = h[k];
        if (top <= 0) continue;
        // Where the upright through this cell is inside the cylinder.
        const dx = i / 2 - BLOCK.x / 2 - p[0], dy = j / 2 - BLOCK.y / 2 - p[1];
        const c = dx * u[0] + dy * u[1];                     // along the axis at the tip's height
        let lo = -c / u[2], hi = (FLUTES - c) / u[2];
        const rr = dx * dx + dy * dy - c * c - TOOL_R * TOOL_R;
        if (k2 < 1e-9) { if (rr > 0) continue; } else {
          const m = c * u[2] / k2, d = m * m - rr / k2;
          if (d < 0) continue;
          const q = Math.sqrt(d);
          lo = Math.max(lo, m - q); hi = Math.min(hi, m + q);
        }
        const z = p[2] + lo;
        // Only from above: a height cannot show a hole with a roof.
        if (hi <= lo || z >= top - 0.011 || p[2] + hi < top) continue;
        touched = true;
        if (turning) { const n = Math.max(0, z); this.removed += (top - n) / 4; h[k] = n; }
      }
      return touched;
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

  function build(scene, screenTexture) {
    const root = new THREE.Group();
    scene.add(root);
    const shop = new THREE.Group(); root.add(shop);           // floor and operator panel
    const group = (parent, x = 0, y = 0, z = 0) => {
      const g = new THREE.Group(); g.position.set(x, y, z); parent.add(g); return g;
    };
    const FLOOR = -700;
    add(shop, new THREE.PlaneGeometry(7000, 7000), mat(0xc3c9c4, 0.95, 0), 0, 0, FLOOR).castShadow = false;

    // ----- base: bed, two side walls and the wall behind. The walls lean out over
    // the drive and the bearing of the tilting table, which stand on a ledge of the
    // bed, so the machine is only as wide as the travel of X needs.
    const WALL = 285, RAIL = 310, SCREW = 351;               // inner face and what runs on top
    const BED = 280;                                         // top of the bed under the walls
    const SLOPE = 35 / 360 * TAU, SWING = 285;               // the C motor reaches 270 mm from the A axis
    const base = group(root);
    // Extrudes a shape in Y and Z along X, from 0.
    const alongX = (shape, depth, n) => new THREE.ExtrudeGeometry(shape, { depth, bevelEnabled: false, curveSegments: n })
      .applyMatrix4(new THREE.Matrix4().set(0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1));
    for (const x of [-425, WALL]) box(base, M.casting, x, -330, -600, x + 425 - WALL, 700, -BED);
    // Between the walls the floor falls to the front, so that the C motor clears
    // it when the table tilts forward, and swarf and coolant run out into the tray.
    const fall = (y) => PIVOT - SWING / Math.cos(SLOPE) + y * Math.tan(SLOPE);
    const floor = new THREE.Shape();
    [[-330, -600], [700, -600], [700, fall(610)], [610, fall(610)], [-330, fall(-330)]].forEach(([a, b], i) => (i ? floor.lineTo(a, b) : floor.moveTo(a, b)));
    add(base, alongX(floor, 2 * WALL, 1), M.casting, -WALL, 0, 0);
    box(base, M.castingDark, -427, -332, -600, 427, 702, -562);
    for (const x of [-350, 350]) for (const y of [-260, 620]) { const f = rod(base, M.black, 32, FLOOR, -600, 24, 16); f.position.x = x; f.position.y = y; }
    // Level only under the drive and the bearing, then falling at the same angle.
    const ledge = new THREE.Shape();
    [[92, -600], [92, -90], [-62, -90], [-330, -90 - 268 * Math.tan(SLOPE)], [-330, -600]].forEach(([a, b], i) => (i ? ledge.lineTo(a, b) : ledge.moveTo(a, b)));
    for (const x of [-425, 184]) add(base, alongX(ledge, 241, 1), M.casting, x, 0, 0);
    // Chip tray
    box(base, M.steel, -200, -510, -672, 200, -300, -666);
    for (const x of [-200, 194]) box(base, M.steel, x, -510, -666, x + 6, -333, -590);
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
      add(base, alongX(profile(5, 32), 90, 16), M.casting, side < 0 ? -WALL - 90 : WALL, 0, 0).userData.os = alongX(profile(3, 40), 90, 3);
    }
    box(base, M.casting, -WALL, 610, -100, WALL, 700, 240);

    // ----- Y: a rail and a driven screw on each wall
    const ys = [-1, 1].map((side) => {
      box(base, M.rail, side * RAIL - 10, -85, 360, side * RAIL + 10, 600, 381);
      const s = ballscrew(base, 450);
      point(s.group, VY);
      s.group.rotateZ(side * Math.PI / 2);                    // connectors outwards
      s.group.position.set(side * SCREW, 75, 400);
      for (const y of [58, 540]) box(base, M.casting, side * SCREW - 23, y - 11, 360, side * SCREW + 23, y + 11, 378);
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
    box(bridge, M.casting, -375, 205, 462, 375, 350, 680);
    for (let i = -2; i <= 2; ++i) box(bridge, M.castingDark, i * 130 - 42, 350, 500, i * 130 + 42, 352, 640);
    for (const z of [495, 645]) box(bridge, M.rail, -300, 190, z - 10, 300, 205, z + 10);
    const x = ballscrew(bridge, 490);
    point(x.group, VX);
    x.group.position.set(-245, 178, 570);

    // ----- X carriage with the tower for the Z screw
    const carriage = group(bridge);
    box(carriage, M.castingDark, -92, 124, 475, 92, 150, 1010);
    for (const s of [-1, 1]) for (let k = 0; k < 4; ++k) box(carriage, M.castingDark, s * 60 - 6, 150, 700 + k * 80, s * 60 + 6, 190 - k * 8, 712 + k * 80);
    box(carriage, M.castingDark, -8, 150, 690, 8, 180, 1005);
    for (const s of [-1, 1]) for (const z of [495, 645]) box(carriage, M.black, s * 62 - 26, 150, z - 20, s * 62 + 26, 192, z + 20);
    for (const s of [-1, 1]) for (const z of [510, 700]) box(carriage, M.black, s * 58 - 20, 78, z - 32, s * 58 + 20, 124, z + 32);
    const xnut = ballnut(carriage); point(xnut, VX); xnut.position.set(0, 178, 570);
    box(carriage, M.casting, -20, 148, 552, 14, 164, 588);

    // ----- Z ram: the screw stands in the carriage, the nut is in the ram
    const z = ballscrew(carriage, 460, 62);
    z.group.position.set(0, 101, 540);
    for (const zz of [523, 1015]) box(carriage, M.casting, -26, 112, zz - 11, 26, 126, zz + 11);
    const ram = group(carriage);
    const N = TOOL_LEN;
    box(ram, M.casting, -66, -66, N + 14, 66, 62, N + 690);
    for (const s of [-1, 1]) {
      box(ram, M.rail, s * 58 - 9, 62, N + 30, s * 58 + 9, 80, N + 685);
      for (let k = 0; k < 9; ++k) box(ram, M.castingDark, s * 66 - 3, -50, N + 70 + k * 66, s * 66 + 3, 46, N + 100 + k * 66);
    }
    const znut = ballnut(ram); znut.position.set(0, 101, N + 440);
    box(ram, M.casting, -30, 60, N + 418, 30, 84, N + 456);
    rod(ram, M.castingDark, 50, N, N + 14, 60);
    box(ram, M.black, -46, -46, N + 690, 46, 46, N + 810);
    box(ram, M.mark, -47, -47, N + 710, 47, 47, N + 718);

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
    rod(spindle, M.steel, 33, N - 14, N);
    rod(spindle, M.black, 16, 58, N - 14, 25);
    for (const s of [-1, 1]) add(spindle, new THREE.BoxGeometry(12, 9, 10), M.mark, s * 28, 0, N - 7);
    rod(spindle, M.steel, TOOL_R, FLUTES, 58, TOOL_R, 16);
    const flutes = new THREE.CylinderGeometry(TOOL_R, TOOL_R, FLUTES, 40, 38);
    flutes.rotateX(Math.PI / 2);
    for (let i = 0, p = flutes.attributes.position; i < p.count; ++i) {
      const px = p.getX(i), py = p.getY(i), pz = p.getZ(i), r = Math.hypot(px, py);
      if (r < 0.1) continue;
      const a = Math.atan2(py, px), g = 1 - 0.36 * Math.max(0, Math.cos(4 * a - pz * 0.42)) ** 1.5;
      p.setXY(i, px * g, py * g);
    }
    flutes.computeVertexNormals();
    add(spindle, flutes, M.ground, 0, 0, FLUTES / 2).userData.os = osRod(TOOL_R, -FLUTES / 2, FLUTES / 2);

    // ----- A: the drive on the left, a bearing on the right, the cradle between
    const along = (parent, x0) => { const g = group(parent, x0, 0, PIVOT); point(g, VX); return g; };
    const aDrive = along(base, 0);
    rod(aDrive, M.casting, 78, -282, -186);
    rod(aDrive, M.castingDark, 80, -252, -240);
    const aMotor = group(base, -326, 0, PIVOT); point(aMotor, VX.clone().negate());
    servo(aMotor, 0);
    const aTurn = group(aMotor); rod(aTurn, M.black, 15, -36, -8);
    for (const a of [0, Math.PI]) { const m = add(aTurn, new THREE.BoxGeometry(4, 7, 22), M.mark, 15 * Math.cos(a), 15 * Math.sin(a), -22); m.rotation.z = a; }
    for (const [yy, zz] of [[-29, -29], [29, -29], [-29, 29], [29, 29]]) { const p = rod(aMotor, M.steel, 4, -44, -8); p.position.x = yy; p.position.y = zz; }
    rod(along(base, 0), M.casting, 62, 186, 262);
    box(base, M.casting, -282, -62, -90, -192, 62, PIVOT - 30);
    box(base, M.casting, 192, -52, -90, 262, 52, PIVOT - 30);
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
    // C: a worm box in front with its motor.
    box(cradle, M.castingDark, -40, -96, -146, 40, -50, -74);
    const cMotor = group(cradle, 0, -96, -110); point(cMotor, VY.clone().negate());
    const cTurn = group(cMotor); rod(cTurn, M.black, 13, 0, 18);
    for (const a of [0, Math.PI]) { const m = add(cTurn, new THREE.BoxGeometry(4, 6, 14), M.mark, 13 * Math.cos(a), 13 * Math.sin(a), 9); m.rotation.z = a; }
    servo(cMotor, 26);

    const table = group(cradle, 0, 0, -PIVOT);
    rod(table, M.ground, 100, -30, 0, 100, 64);
    for (let k = 0; k < 6; ++k) {                             // T-slots
      const s = add(table, new THREE.BoxGeometry(44, 9, 1), M.black, 0, 0, 0.1);
      const a = k / 6 * TAU; s.position.set(77 * Math.cos(a), 77 * Math.sin(a), 0.1); s.rotation.z = a;
    }
    box(table, M.mark, 88, -3, -31, 101.5, 3, -4);            // where C zero is
    const work = group(table);
    const block = new Block(work);
    const osBlock = new THREE.BoxGeometry(BLOCK.x, BLOCK.y, BLOCK.z); osBlock.translate(0, 0, BLOCK.z / 2);
    block.mesh.userData.os = osBlock;
    const path = new Path(work);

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
    const tipV = new THREE.Vector3(), upV = new THREE.Vector3(), inv = new THREE.Matrix4();
    let pads = 0;
    return {
      root, bridge, carriage, ram, spindle, cradle, table, panel, glass, keys, block, path, work,
      screws: { x, y: ys[0], y2: ys[1], z }, nuts: { x: xnut, z: znut }, brake: { group: brake, lower, upper },
      motors: { a: aTurn, c: cTurn },
      // miniOS's links (hal/wasm/kinematic.tsv) and the mesh slot each one fills.
      links: { base: [base, "base"], Y: [bridge, "y"], X: [carriage, "x"], Z: [ram, "z"],
               spindle: [spindle, "spindle"], A: [cradle, "b"], C: [table, "c"] },
      seeThrough(on) {
        for (const m of castings) { m.transparent = on; m.opacity = on ? 0.16 : 1; m.depthWrite = !on; m.needsUpdate = true; }
      },
      /** Puts the machine where the drives' encoders say it is: a screw turns once
       *  for one motor turn and carries its nut 5 mm. Returns the tool in the frame
       *  of the block. */
      pose(s) {
        const turns = (a) => s["enc_" + a] / s["cpr_" + a];
        const mm = (a) => turns(a) * PITCH;
        // Each wall's screw drives its own end of the bridge.
        const left = mm("y"), right = mm("y2");
        bridge.position.y = (left + right) / 2;
        bridge.rotation.z = Math.atan2(right - left, 2 * SCREW);
        carriage.position.x = mm("x");
        ram.position.z = mm("z");
        cradle.rotation.x = -TAU * turns("a") / WORM;
        table.rotation.z = -TAU * turns("c") / WORM;
        // A nut that goes +d along a right-hand screw needs it turned by -d.
        x.turn.rotation.z = -TAU * turns("x");
        ys[0].turn.rotation.z = -TAU * turns("y");
        ys[1].turn.rotation.z = -TAU * turns("y2");
        z.turn.rotation.z = -TAU * turns("z");
        aTurn.rotation.z = TAU * turns("a");
        cTurn.rotation.z = TAU * turns("c");
        spindle.rotation.z = -TAU * (turns("s") % 1);         // M3: clockwise from above
        root.updateMatrixWorld();
        inv.copy(work.matrixWorld).invert();
        const e = ram.matrixWorld.elements;
        tipV.set(e[12], e[13], e[14]).applyMatrix4(inv);
        upV.set(e[8], e[9], e[10]).transformDirection(inv);
        return { p: tipV.toArray(), u: upV.toArray() };
      },
      brakeState(fitted, closed) {
        brake.visible = fitted;
        pads += ((closed ? 0 : 5) - pads) * 0.35;
        lower.position.z = B0 + 12 - pads; upper.position.z = B0 + 33 + pads;
        lower.material = upper.material = closed ? M.brakeShut : M.brakeOpen;
      },
    };
  }
  return { build, PITCH, BLOCK, SCREEN, TOOL_R };
})();
if (typeof module !== "undefined") module.exports = Mill;
