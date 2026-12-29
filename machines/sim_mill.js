// SPDX-License-Identifier: MIT OR Apache-2.0
// The mill: a compact 5-axis machine modelled in millimetres, Z up. X points
// right and Y away from the operator. A bridge runs on two side walls (Y, one
// motor and ballscrew on each wall), a carriage on the bridge (X), a ram in the
// carriage (Z), and a table that tilts between the walls (A) and turns (C). Behind
// the back wall runs a chain with 28 tools; an arm under the bridge swaps
// them. The origin is the centre of the table face, which is where the tip
// of tool 1 is when all axes stand at zero.
//
// miniOS draws the same model on its own screen: scripts/wasm_machine_obj.js
// exports each moving part from here, with `userData.os` in place of a detail
// that is too fine for it (false = leave out).
"use strict";

const Mill = ((Tools, Stock, Frame, { tint, finish, layers }) => {
  const PITCH = 5;                               // right-hand thread; the screws are 32 x 5 mm on X and Y, 20 x 5 on Z
  const STOCK = Stock.SIZE;
  const TOOL_LEN = Tools.ZERO_LENGTH;            // face of the spindle to the tip of tool 1
  const PIVOT = 25;                              // A axis above the table face
  const SCREEN = { w: 236.6, h: 420.6 };         // 19 inch, 9:16
  const TAU = Math.PI * 2;

  const mat = (color, rough = 0.6, metal = 0.1, more = {}) =>
    new THREE.MeshStandardMaterial({ color: tint(color), roughness: rough, metalness: metal, ...more });
  const M = {
    casting: finish(mat(0xc6cac5, 0.55, 0), "paint"), castingDark: finish(mat(0x3a4e57, 0.5, 0), "paint"),
    seats: finish(mat(0x868d8b, 0.55, 0), "paint", [Frame.guides.y.base, Frame.joint.plane]),      // the lower base: a little darker than what is bolted on it, with milled seats
    walls: finish(mat(0xc6cac5, 0.55, 0), "paint", [Frame.guides.y.base, Frame.joint.plane]),
    steel: finish(mat(0xc6cacc, 0.34, 0.9), "ground"), ground: finish(mat(0xa2a8aa, 0.46, 0.8), "ground"),
    sheet: finish(mat(0xc2c6c7, 0.36, 0.9), "brushed"),
    black: finish(mat(0x303437, 0.48, 0.1), "cast"), brass: mat(0xd2a24a, 0.3, 0.95),
    rail: finish(mat(0xd8dbdd, 0.2, 1), "ground"), mark: mat(0xe8562a, 0.55, 0),
    screw: mat(0xf4f6f7, 0.24, 0.95, { vertexColors: true }),
    copper: mat(0xc98650, 0.3, 0.95), hose: finish(mat(0x24303a, 0.55, 0), "rubber"), optic: mat(0x1f7a45, 0.3, 0.1),
    clear: mat(0xcfe0e4, 0.08, 0, { transparent: true, opacity: 0.18, depthWrite: false }),
    brakeOpen: mat(0x3f8f5c, 0.5, 0), brakeShut: mat(0xd8402c, 0.5, 0),
    apron: finish(mat(0xc2c6c7, 0.36, 0.9), "brushed"),
    panel: finish(mat(0xe3e6e2, 0.5, 0, { side: THREE.DoubleSide }), "paint"), door: finish(mat(0x2f424b, 0.46, 0, { side: THREE.DoubleSide }), "paint"), seal: finish(mat(0x24303a, 0.55, 0), "rubber"),      // last: seen before what lies right behind them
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

  /** A ring round local Z, open in the middle. */
  function ring(parent, material, r, bore, z0, z1) {
    const shape = new THREE.Shape(), hole = new THREE.Path();
    shape.absarc(0, 0, r, 0, TAU); hole.absarc(0, 0, bore, 0, TAU, true); shape.holes.push(hole);
    const m = add(parent, new THREE.ExtrudeGeometry(shape, { depth: z1 - z0, bevelEnabled: false, curveSegments: 40 }), material, 0, 0, z0);
    m.userData.os = false;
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
  function threadGeometry(length, PITCH, SCREW_R) {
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

  /** Teknic's CPM-ECHP-3436J (NEMA 34) or 2346F (NEMA 23), after their drawings; the plugs at local +Y look forward. */
  function servoLarge(parent, z0, { half: h, long, holes, plug }) {
    const inside = h - 1.2, rear = z0 + long, k = h / 43.43;
    add(parent, new THREE.BoxGeometry(2 * h, 2 * h, 9), M.black, 0, 0, z0 + 4.5);
    const body = rod(parent, M.black, inside, z0 + 9, rear - 38);
    add(parent, new THREE.BoxGeometry(2 * h - 8, 2 * h - 8, long - 47), M.black, 0, 0, z0 + 9 + (long - 47) / 2);
    add(parent, new THREE.BoxGeometry(2 * h - 3.6, 2 * h - 3.6, 7), M.mark, 0, 0, z0 + 24);
    rod(parent, M.black, inside, rear - 38, rear - 9);
    add(parent, new THREE.BoxGeometry(Math.min(70, 2 * h - 2), plug - 4, 30), M.black, 0, (plug - 4) / 2, rear - 24);
    body.userData.os = false;
    many(parent, screwHead(4.5), M.steel, [-1, 1].flatMap((a) => [-1, 1].map((b) => [a * holes, b * holes, z0 + 13.5])));
    const ribs = [];                                       // along the body, and pins on the back of its electronics
    for (let i = -6; i <= 6; ++i) for (const [x, y] of [[i * 5.4 * k, h - 3.4], [i * 5.4 * k, 3.4 - h], [h - 3.4, i * 5.4 * k], [3.4 - h, i * 5.4 * k]]) ribs.push([x, y, z0 + 9 + (long - 47) / 2]);
    many(parent, new THREE.BoxGeometry(2.2, 2.2, long - 49), M.black, ribs);
    const pins = [], step = 11 * k;
    for (let i = -3; i <= 3; ++i) for (let k = -3; k <= 3; ++k) if (i * i + k * k < 13) pins.push([i * step, k * step, rear - 5]);
    many(parent, new THREE.CylinderGeometry(2.4, 3, 10, 12), M.black, pins, new THREE.Vector3(0, 1, 0));
    many(parent, new THREE.CylinderGeometry(7.5, 7.5, 14, 20), M.steel, [-15.5, 15.5].map((x) => [x, plug - 13, rear - 45]), new THREE.Vector3(0, 1, 0));
    add(parent, new THREE.SphereGeometry(2.2, 12, 8), M.optic, 0, plug - 4, rear - 18).userData.os = false;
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

  /** A weldment or folded part of the frame, from CAD (scripts/mill_plates.py). Faces that
   *  meet at less than 40 degrees are shaded as one, the others keep their edge. */
  function cast(parent, name, z = 0, material = M.casting) {
    const geometry = ({ p, t }) => {
      const at = new Float32Array(t.length * 3), n = new Float32Array(t.length * 3), faces = [], round = new Map();
      const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
      t.forEach((q, i) => { for (let k = 0; k < 3; ++k) at[3 * i + k] = p[3 * q + k] / 100 + (k === 2 ? z : 0); });
      for (let i = 0; i < t.length; i += 3) {
        a.fromArray(at, 3 * i); b.fromArray(at, 3 * i + 3).sub(a); c.fromArray(at, 3 * i + 6).sub(a);
        const face = b.clone().cross(c), area = face.length();
        faces.push(face.divideScalar(area || 1));
        for (let k = 0; k < 3; ++k) { if (!round.has(t[i + k])) round.set(t[i + k], []); round.get(t[i + k]).push([face, area]); }
      }
      t.forEach((q, i) => {
        const own = faces[Math.floor(i / 3)];
        a.set(0, 0, 0);
        for (const [f, area] of round.get(q)) if (f.dot(own) > 0.766) a.addScaledVector(f, area);
        a.normalize().toArray(n, 3 * i);
      });
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(at, 3)); g.setAttribute("normal", new THREE.BufferAttribute(n, 3));
      return g;
    };
    const mesh = add(parent, geometry(Frame[name]), material);
    // The panel has a 1024 vertex budget per link. Omit the 32 recesses
    // there, keeping the rail lands, feet and continuous webs.
    if (name === "bridge" && Frame.bridgePanel) mesh.userData.os = geometry(Frame.bridgePanel);
    return mesh;
  }

  // ----- linear guides THK SPS20LR on Z, and SPS25LR on X and Y; sizes from scripts/mill_plates.py. In both, the cross
  // section stands in X and Y with the rail's foot on Y = 0, and it runs along Z.
  const SMALL = Frame.guides, LARGE = Frame.guides.y;
  /** Closed geometry from triangles of [x, y, z]. */
  function solidOf(tris) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(tris.flat(2), 3));
    g.computeVertexNormals();
    return g;
  }
  /** A rail with its eight ball grooves and counterbored holes, from 0 to `long`. */
  function railGeometry(long, { size: LM, rail: LM_RAIL }) {
    const tris = [], quad = (a, b, c, d) => tris.push([a, b, c], [a, c, d]);
    const half = LM_RAIL, line = [...half.map(([x, y]) => [-x, y]).reverse(), ...half].reverse();   // against the clock, open at the top
    for (let i = 0; i < line.length; ++i) {
      if (i === half.length * 2 - 1) continue;
      const [a, b] = [line[i], line[i + 1]];
      if (a[1] === LM.M1 && b[1] === LM.M1) continue;        // the top has the holes
      quad([...a, 0], [...a, long], [...b, long], [...b, 0]);
    }
    const foot = LM.W1 / 2;
    quad([-foot, 0, long], [-foot, 0, 0], [foot, 0, 0], [foot, 0, long]);
    const flat = line.map(([x, y]) => new THREE.Vector2(x, y));
    for (const t of THREE.ShapeUtils.triangulateShape(flat, [])) {
      const [a, b, c] = t.map((i) => flat[i]), left = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > 0;
      const at = (z, ccw) => (ccw === left ? [a, b, c] : [a, c, b]).map((q) => [q.x, q.y, z]);
      tris.push(at(long, true), at(0, false));
    }
    const w = half[half.length - 1][0], N = 20, r = LM.D2 / 2, deep = LM.M1 - LM.H;
    const n = 1 + Math.round((long - 2 * LM.G) / LM.F);
    const ring = Array.from({ length: N }, (_, i) => new THREE.Vector2(r * Math.cos(-i / N * TAU), r * Math.sin(-i / N * TAU)));
    for (let k = 0; k < n; ++k) {
      const lo = k ? -LM.F / 2 : -LM.G, hi = k === n - 1 ? LM.G : LM.F / 2;
      const cell = [[-w, lo], [w, lo], [w, hi], [-w, hi]].map((q) => new THREE.Vector2(...q)), all = [...cell, ...ring];
      const top = THREE.ShapeUtils.triangulateShape(cell, [ring]);
      const at = (q, y) => [q.x, y, LM.G + k * LM.F + q.y];
      for (const t of top) tris.push([...t].reverse().map((i) => at(all[i], LM.M1)));
      ring.forEach((q, i) => {
        const p = ring[(i + 1) % N];
        quad(at(p, LM.M1), at(p, deep), at(q, deep), at(q, LM.M1));
        tris.push([at(q, deep), at(p, deep), at(new THREE.Vector2(0, 0), deep)]);
      });
    }
    return solidOf(tris);
  }
  /** The cross section of a block, `less` smaller all round. */
  function blockShape(less, { size: LM, rail: LM_RAIL }) {
    const w = LM.W / 2 - less, h = LM.M - less, foot = LM.H3 + less, k = LM.M1 / 16;
    const hole = LM_RAIL.filter(([, y]) => y > 4.2 * k).map(([x, y]) => (y < 13.2 * k ? [x + 0.8, y] : [x + 0.3, y + 0.9]));
    const out = [[w, foot], [w, h], [-w, h], [-w, foot], [-hole[0][0], foot], ...hole.map(([x, y]) => [-x, y]), ...hole.slice().reverse(), [hole[0][0], foot]];
    return new THREE.Shape(out.map((q) => new THREE.Vector2(...q)));
  }
  /** Puts a guide's part on its axis: `up` away from the foot, `along` its way. */
  function stand(o, up, along, x, y, z) {
    o.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(up.clone().cross(along), up, along));
    o.position.set(x, y, z);
    return o;
  }
  /** What miniOS gets: a box over [x0, x1], [y0, y1], [z0, z1]. */
  const osBox = (x0, y0, z0, x1, y1, z1) => new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0).translate((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
  function rail(parent, up, along, x, y, z, long, guide = SMALL) {
    const LM = guide.size;
    const g = stand(new THREE.Group(), up, along, x, y, z);
    parent.add(g);
    add(g, railGeometry(long, guide), M.rail).userData.os = osBox(-LM.W1 / 2, 0, 0, LM.W1 / 2, LM.M1, long);
    many(g, screwHead(LM.D2 * 0.42), M.steel, Array.from({ length: 1 + Math.round((long - 2 * LM.G) / LM.F) }, (_, i) => [0, LM.M1 - LM.H, LM.G + i * LM.F]), VY);
  }
  /** A block with its middle at the point: steel over the balls, end plates with seals. */
  function block(parent, up, along, x, y, z, guide = SMALL) {
    const LM = guide.size, wide = LM.W / 60, tall = LM.M / 28;
    const g = stand(new THREE.Group(), up, along, x, y, z), a = LM.L1 / 2, b = LM.L / 2;
    parent.add(g);
    const piece = (material, less, z0, z1) => add(g, new THREE.ExtrudeGeometry(blockShape(less, guide), { depth: z1 - z0, bevelEnabled: false }), material, 0, 0, z0);
    piece(M.steel, 0, -a, a).userData.os = osBox(-LM.W / 2, LM.H3, a - b, LM.W / 2, LM.M, a + b);
    for (const s of [-1, 1]) {
      piece(M.black, 0.6, s > 0 ? a : -b + 2, s > 0 ? b - 2 : -a).userData.os = false;
      piece(M.castingDark, 1.2, s > 0 ? b - 2 : -b, s > 0 ? b : -b + 2).userData.os = false;    // the seal
      many(g, new THREE.SphereGeometry(1.9, 10, 6), M.steel, [[-24 * wide, 9 * tall, s * b], [24 * wide, 9 * tall, s * b], [-12 * wide, 22.5 * tall, s * b], [12 * wide, 22.5 * tall, s * b]]);
    }
    const nipple = rod(g, M.brass, 2.5, b, b + 3); nipple.position.y = LM.M - 5.7; nipple.userData.os = false;
  }

  /** A driven ballscrew along local +Z; its thread goes from 0 to `length`. What turns is in
   *  `turn`. In front its bearing floats in a housing; at the servo end come the fixed
   *  bearing, its locknut, a coupling and the ClearPath. All that holds them is part of the
   *  frame, and so are the sizes in `ends` (scripts/mill_plates.py). */
  function ballscrew(parent, length, axis, ends) {
    const g = new THREE.Group();
    parent.add(g);
    const turn = new THREE.Group();
    g.add(turn);
    const seat = ends.seat[axis], motor = ends.motor[axis], R = ends.d[axis] / 2, big = R > 12;
    const [rb, wide, rn, wn, re] = ends.fixed[axis];
    const thread = add(turn, threadGeometry(length, PITCH, R), M.screw);
    thread.userData.os = osRod(R, 0, length); thread.castShadow = false;
    const shade = rod(turn, M.steel, R - 1.8, 0, length); shade.userData.os = false;            // throws the shadow for its many faces
    // Floating end: a journal of 15, the 6002 on it and the circlip that keeps it there.
    rod(turn, M.steel, 7.5, -21, 0);
    rod(turn, M.black, 9.5, -18.6, -17.4).userData.os = false;
    rod(turn, M.ground, 10.5, -17, -8).userData.os = false;
    ring(g, M.mark, 15, 10.6, -16.8, -8.2); ring(g, M.ground, 16, 15, -17, -8);
    // Fixed end: the double row bearing and the slotted locknut. The one of Z is screwed on.
    const b = seat + wide, n = b + wn, c0 = motor - ends.coupling[axis], inner = re + 4.5, seal = big ? rb - 5 : 17.5;
    rod(turn, M.steel, 7, length, length + c0 + 14);
    rod(turn, M.ground, R, length, length + seat);
    ring(g, M.ground, rb, seal, length + seat, length + b);
    ring(g, M.mark, seal, inner + 0.2, length + seat + 1, length + b - 0.8);
    rod(turn, M.ground, inner, length + seat, length + b).userData.os = false;
    if (big) many(g, screwHead(4), M.steel, [45, 135, 225, 315].map((q) => [29.7 * Math.cos(q / 360 * TAU), 29.7 * Math.sin(q / 360 * TAU), length + b + 8]));
    else many(g, screwHead(5), M.steel, [0, 1, 2].map((k) => [23 * Math.cos((k / 3 + 0.25) * TAU), 23 * Math.sin((k / 3 + 0.25) * TAU), length + b - 4.5]));
    rod(turn, M.steel, rn - 1.8, length + b, length + n);
    for (let k = 0; k < 6; ++k) {
      const a = k / 6 * TAU, t = add(turn, new THREE.BoxGeometry(5.6, rn * 0.58, wn - 2), M.steel, (rn - 2.8) * Math.cos(a), (rn - 2.8) * Math.sin(a), length + b + wn / 2);
      t.rotation.z = a; t.userData.os = false;
    }
    for (const [z0, z1] of [[c0, c0 + 12.5], [c0 + 17.5, c0 + 30]]) rod(turn, M.casting, 15, length + z0, length + z1);
    rod(turn, M.mark, 13.5, length + c0 + 12.5, length + c0 + 17.5).userData.os = false;             // the star between its hubs
    for (const a of [0, Math.PI]) {                          // clamp screws show it turn
      const s = add(turn, new THREE.BoxGeometry(3, 6, 6), M.black, 14.4 * Math.cos(a), 14.4 * Math.sin(a), length + c0 + 6);
      s.rotation.z = a;
    }
    const drive = big ? ends.servo : ends.servoZ;
    rod(turn, M.ground, drive.shaft[0], length + motor - drive.shaft[1], length + motor);
    servoLarge(g, length + motor, drive);
    return { group: g, turn, length };
  }
  /** Its flange begins at 16. `wide`: the nut of a 32 mm screw, with flats at +-X. */
  function ballnut(parent, wide = false) {
    const g = new THREE.Group();
    parent.add(g);
    if (!wide) { rod(g, M.brass, 18, -24, 16); rod(g, M.brass, 27, 16, 27); return g; }
    rod(g, M.brass, 25, -29, 16);
    const shape = new THREE.Shape(), a = Math.acos(31 / 40);
    shape.absarc(0, 0, 40, a, Math.PI - a); shape.absarc(0, 0, 40, Math.PI + a, TAU - a); shape.closePath();
    add(g, new THREE.ExtrudeGeometry(shape, { depth: 12, bevelEnabled: false, curveSegments: 40 }), M.brass, 0, 0, 16).userData.os = osBox(-31, -40, 0, 31, 40, 12);
    many(g, screwHead(6), M.steel, [60, 90, 120, 240, 270, 300].map((q) => [32.5 * Math.cos(q / 360 * TAU), 32.5 * Math.sin(q / 360 * TAU), 28])).userData.os = false;
    return g;
  }
  const point = (g, axis) => g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  const VX = new THREE.Vector3(1, 0, 0), VY = new THREE.Vector3(0, 1, 0), VZ = new THREE.Vector3(0, 0, 1);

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
      const col = cut ? [0.72, 0.06, 0.004] : [0.01, 0.15, 0.48];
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

  /** The chip conveyor (scripts/mill_plates.py): a hinged steel belt in a trough that
   *  runs through the base and climbs behind the magazine. `bin`: where it drops them. */
  function conveyor(base) {
    cast(base, "conveyor", 0, M.sheet).userData.os = false;
    const PITCH = 40, SPEED = 2500 / 60, WAY = [[-312, -577], [1010, -577], [1333, -17.5], [1510, -17.5]];
    const beside = (by) => WAY.map((p, i) => {
      const n = [[WAY[i - 1], p], [p, WAY[i + 1]]].filter(([a, b]) => a && b).map(([a, b]) => { const l = Math.hypot(b[0] - a[0], b[1] - a[1]); return [(a[1] - b[1]) / l, (b[0] - a[0]) / l]; });
      const x = n.reduce((q, v) => q + v[0], 0) / n.length, y = n.reduce((q, v) => q + v[1], 0) / n.length, k = by / (x * x + y * y);
      return [p[0] + x * k, p[1] + y * k];
    });
    // The loop of the belt, as points in (y, z): out on top, round the sprocket, back below.
    const R = 36, run = (by) => { const q = beside(by); q[0][0] = -262; q[3][0] = 1455; return q; }, loop = [...run(53 + R)];
    const round = (y, z, from) => { for (let k = 1; k < 12; ++k) { const a = from - k / 12 * Math.PI; loop.push([y + R * Math.cos(a), z + R * Math.sin(a)]); } };
    round(1455, WAY[3][1] + 53, Math.PI / 2); loop.push(...run(53 - R).reverse()); round(-262, WAY[0][1] + 53, -Math.PI / 2); loop.push(loop[0]);
    const far = [0];
    for (let i = 1; i < loop.length; ++i) far.push(far[i - 1] + Math.hypot(loop[i][0] - loop[i - 1][0], loop[i][1] - loop[i - 1][1]));
    const slats = Math.floor(far[far.length - 1] / PITCH), step = far[far.length - 1] / slats, o = new THREE.Object3D();
    const belt = many(base, new THREE.BoxGeometry(210, PITCH - 3, 3), M.ground, Array.from({ length: slats }, () => [0, 0, 0]));
    const hinges = many(base, new THREE.CylinderGeometry(3.4, 3.4, 212, 8).rotateZ(TAU / 4), M.steel, Array.from({ length: slats }, () => [0, 0, 0]));
    const put = (mesh, i, at) => {
      let k = 1;
      while (at > far[k]) ++k;
      const [a, b] = [loop[k - 1], loop[k]], t = (at - far[k - 1]) / (far[k] - far[k - 1]);
      o.position.set(0, a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t); o.rotation.x = Math.atan2(b[1] - a[1], b[0] - a[0]);
      o.updateMatrix(); mesh.setMatrixAt(i, o.matrix);
    };
    const place = (by) => { for (let i = 0; i < slats; ++i) { put(belt, i, i * step + by); put(hinges, i, (i * step + by + step / 2) % far[far.length - 1]); } belt.instanceMatrix.needsUpdate = hinges.instanceMatrix.needsUpdate = true; };
    place(0);
    for (const [y, z] of [[-262, WAY[0][1] + 53], [1455, WAY[3][1] + 53]]) { const s = new THREE.Group(); s.position.set(-124, y, z); base.add(s); point(s, VX); rod(s, M.ground, 15, 0, 248).userData.os = false; for (const k of [30, 90, 150, 210]) rod(s, M.castingDark, 32, k, k + 8, 32, 20).userData.os = false; }
    box(base, M.black, 131, 1400, -20, 231, 1500, 90).userData.os = false;
    let at = 0;
    return {
      speed: SPEED, lip: -190, top: WAY[0][1] + 53 + R + 2, drain: WAY[0][1] + 4,
      /** Seconds from the opening behind the front to the end of the belt. */
      travel: (far[3] - (-190 + 262)) / SPEED, end: [1485, WAY[3][1] + 40],
      bin: { x: 285, y0: 1335, y1: 1810, z: -640 },
      run(dt, on) { if (on && dt > 0) { at = (at + SPEED * dt) % step; place(at); } },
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
    const WALL = 250, HALF = 388, { x: GX, y: GY, z: GZ, screws: ENDS } = Frame.guides, TOP = GY.base, SCREW = GY.screw;       // inner face and what runs on top
    const BED = 280;                                         // top of the bed under the walls
    const EDGE = 385, LEDGE = Frame.joint.plane;             // inside of the rim round the ledges, and their height
    const SLOPE = 35 / 360 * TAU, SWING = 235;               // the cradle reaches 216 mm from the A axis
    const T = Frame.tilt;                                    // the tilting table and the bed it swings in
    const base = group(root);
    cast(base, "base", 0, M.seats);
    // The side walls are parts of their own, bolted down from the pockets in their outside.
    // miniOS's own screen has room for 1024 points: it gets them without their windows.
    {
      const J = Frame.joint.plane, side = new THREE.Shape([[92, J], [700, J], [700, TOP], [-150, TOP], [-150, 232], [92, 118]].map((q) => new THREE.Vector2(...q)));
      const one = new THREE.ExtrudeGeometry(side, { depth: HALF - WALL, bevelEnabled: false }).attributes.position.array, both = new Float32Array(2 * one.length);
      for (let i = 0; i < one.length; i += 3) for (const s of [0, 1]) both.set([(s ? WALL : -HALF) + one[i + 2], one[i], one[i + 1]], i + s * one.length);
      cast(base, "walls", 0, M.walls).userData.os = new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(both, 3));
    }
    many(base, new THREE.CylinderGeometry(10.4, 10.4, 7.5, 6).rotateX(TAU / 4), M.steel, [-1, 1].flatMap((s) => Frame.joint.x.flatMap((x) => Frame.joint.y.map((y) => [s * x, y, Frame.joint.top + 6.2]))));
    // Between the walls the floor falls to the front, so that the
    // table clears it when it tilts forward, and swarf and coolant fall on the conveyor.
    const fall = (y) => PIVOT - SWING / Math.cos(SLOPE) + y * Math.tan(SLOPE);
    box(base, M.castingDark, -HALF - 2, -332, -600, HALF + 2, 702, -581).userData.os = false;
    for (const s of [-1, 1]) box(base, M.castingDark, Math.min(s * 136, s * (HALF + 2)), 697, -581, Math.max(s * 136, s * (HALF + 2)), 702, -562).userData.os = false;
    for (const x of [-315, 315]) for (const y of [-285, 185, 655]) { const f = rod(base, M.black, 32, FLOOR, -600, 24, 16); f.position.x = x; f.position.y = y; }
    cast(base, "rack").userData.os = new THREE.BoxGeometry(684, 12, 374).translate(0, 706, 385);      // for miniOS only its plate, and the stand below
    cast(base, "covers", 0, M.sheet).userData.os = false;    // chutes, shelf of the Y chain
    const belt = conveyor(base);
    // Height of what coolant and chips fall on beside the table, and which way it runs off:
    // floor, corner slides and the chute all lead to the trough, the slides over the ledges
    // to the front and to the middle.
    const [NARROW, SLIDE_Y, RISE, SLIDE_IN] = T.slide, SIDE = T.bed - 2, LIP_Z = fall(belt.lip) + 3;
    const BACK = (fall(SLIDE_Y) + 3 - LIP_Z - (SIDE - NARROW) * RISE) / (SLIDE_Y - belt.lip);
    const ROOM = Frame.room, APRON = (ROOM.apron[3] - ROOM.apron[1]) / (ROOM.apron[0] - ROOM.apron[2]);
    const bedAt = (px, py) => {
      const x = Math.abs(px);
      if (py >= 93 && x > T.centre - 1 && x < WALL && fall(py) < LEDGE) return LEDGE + 2 + (x - T.centre + 1) * 0.88;                // the slide over the side plate
      if (x < (py < 92 ? SIDE : WALL) && py > belt.lip && py < 610) return Math.max(fall(py), x > NARROW && py < SLIDE_Y ? LIP_Z + (x - NARROW) * RISE + (py - belt.lip) * BACK : -1e9);
      if (x < SIDE && py > -314 && py <= belt.lip) return x < NARROW - 1 ? belt.top : LIP_Z - 5 + (x - NARROW + 1) * RISE;     // the belt, or the chute beside it
      const front = py >= ROOM.apron[2] && x < EDGE ? ROOM.apron[1] + (ROOM.apron[0] - py) * APRON + Math.max(0, x - SIDE) * SLIDE_IN : -1e9;      // the apron before the base
      if (py <= (x < SIDE ? -311 : -329) && front > -1e9) return front;
      if (x < EDGE && py > -330 && py < 92) {                 // beside the table, under the walls
        if (Math.abs(py) < 60) return x < T.right[0] ? PIVOT + Math.sqrt(T.flange[0] * T.flange[0] - py * py) : x < T.right[1] - 2 ? PIVOT + Math.sqrt(T.r * T.r - py * py) : py > -34 && py < 34 ? 109 : 66 + (64 - Math.abs(py)) * 1.4;   // a motor of A, or its hood
        return Math.max(front, LEDGE + (Math.min(-62, py) + 62) * Math.tan(SLOPE) + 3 + (x - SIDE) * SLIDE_IN);
      }
      if (x >= HALF && x < (px < 0 ? -ROOM.left : ROOM.right) && py > ROOM.shoulder && py < 700) return ROOM.gutter[0] + (py + 150) * ROOM.gutter[1] + (x - HALF) * 14 / ((px < 0 ? -ROOM.left : ROOM.right) - HALF);
      return x < belt.bin.x && py > belt.bin.y0 && py < belt.bin.y1 ? belt.bin.z : FLOOR;
    };
    const flow = (x, y, out = [0, 0]) => {
      // Not over the rim: from its foot there is only the way back.
      const gutter = Math.abs(x) >= HALF, end = (gutter ? 1e4 : y < 92 ? EDGE : WALL) - 0.1, least = gutter ? HALF : -end;
      const X = (q) => gutter ? Math.sign(q) * Math.max(least, Math.abs(q)) : Math.max(-end, Math.min(end, q)), Y = Math.max(gutter ? ROOM.shoulder + 0.1 : ROOM.apron[2] + 0.1, y - 2);
      const u = bedAt(X(x - 2), y) - bedAt(X(x + 2), y), v = bedAt(x, Y) - bedAt(x, y + 2), l = Math.hypot(u, v);
      out[0] = l > 0.1 ? u / l : 0; out[1] = l > 0.1 ? v / l : 0;
      return out;
    };
    // ----- the enclosure: panels that can be put away one by one, and the door, which lifts
    const cabin = {}, shut = group(base), lampOn = new THREE.MeshBasicMaterial({ color: 0xffffff }), lockLamp = new THREE.MeshBasicMaterial({ color: 0x33dd66 });
    {
      { const m = cast(base, "cabin floor", 0, M.apron); m.userData.os = false; m.castShadow = false; }
      for (const n of ["front", "left", "right", "top", "back", "door"]) {
        const g = cabin[n] = n === "door" ? shut : group(base), m = cast(g, "cabin " + n, 0, n === "door" ? M.door : M.panel);
        m.userData.os = false; m.castShadow = false;           // it would only be dark inside
      }
      { const m = cast(cabin.front, "cabin seals", 0, M.seal); m.userData.os = false; m.castShadow = false; }
      const pane = (g, x0, y0, z0, x1, y1, z1) => { const w = box(g, M.clear, x0, y0, z0, x1, y1, z1); w.userData.os = false; w.castShadow = false; };
      const [y, half, d0, d1] = ROOM.door, [w0, w1, z0, z1] = ROOM.window;
      pane(shut, -half + 34, y - 6, d0 + 42, half - 34, y + 6, d1 - 34);
      pane(cabin.left, -ROOM.side + 2, w0 - 28, z0 - 28, -ROOM.side + 14, w1 + 28, z1 + 28);
      pane(cabin.right, ROOM.side - 14, w0 - 28, z0 - 28, ROOM.side - 2, w1 + 28, z1 + 28);
      box(shut, M.steel, -110, y - 16, d0 + 26, 110, y - 8, d0 + 52).userData.os = false;                      // the grip, flat enough to pass behind the panel
      const [zc, yc] = ROOM.chamfer, tilt = Math.atan2(ROOM.top - zc, yc - ROOM.front), lamp = box(cabin.front, lampOn, -260, -18, -5, 260, 18, 0);
      lamp.geometry.translate(0, 0, -2.5); lamp.position.set(0, (ROOM.front + yc) / 2 + 3 * Math.sin(tilt), (zc + ROOM.top) / 2 - 3 * Math.cos(tilt)); lamp.rotation.x = tilt;
      lamp.userData.os = false; lamp.castShadow = false;
      const light = rod(cabin.front, lockLamp, 7, 0, 4, 20); point(light, VY); light.position.set(359, ROOM.front - 4, 300); light.userData.os = false; light.castShadow = false;
    }
    let doorUp = 0;
    // The electric cabinet on the back; what is in it is in sim_shop.js.
    cast(base, "cabinet", 0, M.casting).userData.os = false;
    const doors = [-1, 1].map((s) => {
      const hinge = group(base, s * Frame.drives.x, Frame.drives.y[1], 0), leaf = group(hinge, -s * Frame.drives.x, -Frame.drives.y[1], 0);
      cast(leaf, s < 0 ? "door left" : "door right", 0, M.casting).userData.os = false;
      const d0 = Frame.drives.door;
      for (const [z0, z1] of Frame.drives.panes) { const w = box(leaf, M.clear, Math.min(s * (d0 + 26), s * (Frame.drives.x - 26)), Frame.drives.y[1] - 3, z0 - 2, Math.max(s * (d0 + 26), s * (Frame.drives.x - 26)), Frame.drives.y[1] - 1, z1 + 2); w.userData.os = false; w.castShadow = false; }
      const x = s * (d0 + 14);
      box(leaf, M.black, x - 7, Frame.drives.y[1], -170, x + 7, Frame.drives.y[1] + 5, -60).userData.os = false; box(leaf, M.steel, x - 4, Frame.drives.y[1] + 5, -120, x + 4, Frame.drives.y[1] + 20, -72).userData.os = false;
      return { hinge, side: s };
    });

    // ----- Y: a rail and a driven screw on each wall
    const ys = [-1, 1].map((side) => {
      rail(base, VZ, VY, side * GY.at, GY.ends[0], TOP, GY.ends[1] - GY.ends[0], LARGE);
      const s = ballscrew(base, GY.thread[1] - GY.thread[0], "y", ENDS);
      point(s.group, VY);
      s.group.rotateZ(Math.PI);                               // plugs upwards
      s.group.position.set(side * SCREW, GY.thread[0], GY.high);
      const [a, b] = GY.thread;                               // what holds its bearings and the motor down
      many(base, screwHead(6), M.steel, [-24, 10].flatMap((u) => [[a - 37, 15], [a + 3, 15], [b + ENDS.motor.y - 25, 11]].map(([y, h]) => [side * (SCREW + u), y, TOP + h])));
      return s;
    });

    // ----- the bridge
    const bridge = group(root);
    for (const side of [-1, 1]) {
      for (const y of GY.blocks) block(bridge, VZ, VY, side * GY.at, y, TOP, LARGE);
      const n = ballnut(bridge, true); point(n, VY); n.position.set(side * SCREW, GY.nut - 16, GY.high);
      many(bridge, screwHead(6.5), M.steel, GY.bolts.flatMap((y) => [-1, 1].map((q) => [side * GY.at + q * GY.size.B / 2, y, GY.foot - GY.recess])));
    }
    cast(bridge, "bridge");
    cast(bridge, "bridge covers", 0, M.castingDark).userData.os = false;
    const FRONT = VY.clone().negate();
    for (const z of GX.at) rail(bridge, FRONT, VX, GX.ends[0], GX.base, z, GX.ends[1] - GX.ends[0], LARGE);
    const [xy, xz, x0, x1] = ENDS.x;
    const x = ballscrew(bridge, x1 - x0, "x", ENDS);          // so long that the carriage never reaches the motor
    many(bridge, screwHead(6), M.steel, [-26, 26].map((q) => [x1 + ENDS.seat.x - 13, 142, xz + q]), FRONT);
    point(x.group, VX);
    x.group.rotateZ(Math.PI / 2);                            // plugs upwards
    x.group.position.set(x0, xy, xz);

    // ----- X carriage with the tower for the Z screw
    const carriage = group(bridge);
    cast(carriage, "carriage");
    for (const x of GX.blocks) for (const z of GX.at) block(carriage, FRONT, VX, x, GX.base, z, LARGE);
    for (const s of [-1, 1]) for (const z of GZ.blocks) block(carriage, VY, VZ, s * GZ.at, GZ.base, z);
    const xnut = ballnut(carriage, true); point(xnut, VX); xnut.rotateZ(Math.PI / 2); xnut.position.set(GX.nut - 16, xy, xz);      // between the blocks, its flats to the front and back

    // ----- Z ram: the screw stands in the carriage, the nut is in the ram
    const [zy, z0, z1] = ENDS.z;
    const z = ballscrew(carriage, z1 - z0, "z", ENDS);
    z.group.position.set(0, zy, z0);
    const ram = group(carriage);
    const N = TOOL_LEN;
    cast(ram, "ram");
    for (const s of [-1, 1]) {
      rail(ram, VY, VZ, s * GZ.at, GZ.base, GZ.ends[0], GZ.ends[1] - GZ.ends[0]);
      for (let k = 0; k < 9; ++k) box(ram, M.castingDark, s * (GZ.width / 2 - 1.4) - 2, GZ.front + 16, N + 70 + k * 66, s * (GZ.width / 2 - 1.4) + 2, 46, N + 100 + k * 66);
    }
    const znut = ballnut(ram); znut.position.set(0, zy, GZ.nut - 16);
    if (!GZ.holder) box(ram, M.casting, -26, 60, N + 442, 26, 84, N + 480);
    rod(ram, M.ground, 50, N + 24, N + 36); rod(ram, M.ground, 57.5, N + 30, N + 36);      // the nose, with the lock in it
    // The flange of the spindle closes the ram; twelve screws hold it in the four walls.
    box(ram, M.ground, -74, -66, N + 36, 74, 62, N + 46);
    many(ram, screwHead(8), M.steel, [-1, 1].flatMap((q) => [-45, -15, 15, 41].map((y) => [q * 66.5, y, N + 36]).concat([-58.5, 57].map((y) => [q * 28, y, N + 36]))), VZ.clone().negate());
    // The tuned mass is a study option only. No damper hardware is installed.
    rod(ram, M.black, 30, N + 690, N + 722); rod(ram, M.steel, 15, N + 722, N + 740);      // oil, air and coolant
    // Eight coolant nozzles in the face of the nose, aimed at the tip, and their pipe.
    for (let i = 0; i < 8; ++i) {
      const a = (i + 0.5) / 8 * TAU, q = group(ram, 46.5 * Math.cos(a), 46.5 * Math.sin(a), 0);
      rod(q, M.brass, 2.8, N + 23.85, N + 27); rod(q, M.black, 1.1, N + 23.8, N + 24);
    }
    hose(ram, M.copper, 4, [[-45, -60, N + 60], [-60, -72, N + 90], [-60, -73, N + 380], [-60, -72, N + 660], [-52, -56, N + 716], [-24, -14, N + 712]]);
    many(ram, screwHead(4), M.steel, [-1, 1].flatMap((q) => [0, 1, 2, 3, 4, 5].map((i) => [q * 50, GZ.front, N + 70 + i * 116])), VY.clone().negate());
    // Spring-applied brake (mayr ROBA-stop-M, size 2): the disc turns with the screw. Springs in the
    // coil's body push the armature down on it, and it on the wall of the lantern.
    const brake = group(z.group);
    const B0 = z1 - z0 + ENDS.brake.from;
    rod(z.turn, M.ground, 28.5, B0 + 0.5, B0 + 6.5);
    for (let k = 0; k < 6; ++k) {
      const a = k / 6 * TAU;
      const t = add(z.turn, new THREE.BoxGeometry(6, 5, 5), M.mark, 26.5 * Math.cos(a), 26.5 * Math.sin(a), B0 + 3.5);
      t.rotation.z = a;
      t.userData.os = false;
    }
    const plate = (r, z0, depth, inner) => {
      const shape = new THREE.Shape(); shape.absarc(0, 0, r, 0, TAU);
      const hole = new THREE.Path(); hole.absarc(0, 0, inner, 0, TAU, true); shape.holes.push(hole);
      const m = add(brake, new THREE.ExtrudeGeometry(shape, { depth, bevelEnabled: false, curveSegments: 40 }), M.brakeShut, 0, 0, z0);
      m.userData.os = osRod(r, 0, depth);
      return m;
    };
    const lower = plate(29.5, B0 + 7, 4, 16), upper = plate(ENDS.brake.r, B0 + 13, ENDS.brake.long - 13, 11);
    for (const q of [90, 210, 330]) {
      const x = 33 * Math.cos(q / 360 * TAU), y = 33 * Math.sin(q / 360 * TAU);
      rod(group(brake, x, y, 0), M.steel, 3.4, B0, B0 + 13).userData.os = false;
      many(brake, screwHead(4), M.steel, [[x, y, B0 + ENDS.brake.long]]);
    }

    // ----- spindle and tool; origin at the tip
    const spindle = group(ram);
    for (const s of [-1, 1]) add(spindle, new THREE.BoxGeometry(5, 8, 8), M.mark, s * 21.5, 0, N + 14);
    const inSpindle = group(spindle, 0, 0, N);
    const osTool = osRod(8, -N, -Tools.PSC.width);
    const mount = new THREE.Mesh(osTool, M.steel); mount.visible = false; inSpindle.add(mount);

    // ----- the tool changer. The chain runs behind the side walls with the tools lying; the
    // pot in the middle of its top row swings down through the loop, and the arm swaps its
    // tool for the one in the spindle.
    const C = Tools.CHANGER, FACE = C.z + N, PLANE = C.plane, [HY, HZ] = C.hinge;                // height of the spindle's face at the change, the plane of the chain, the hinge of the pot's lever
    const magazine = group(root), WHEEL = 8 * C.pitch / TAU, HX = C.across / 2 * C.pitch, HIGH = C.row - WHEEL, LOW = HIGH - C.up * C.pitch, MID = LOW + HIGH;
    /** Place `u` pockets along the chain from the change place, over the wheel on the left and
     *  round below: x, z, and how far the pot has turned. */
    const along_ = (u) => { const [x, z, turn] = below(u); return [-x, MID - z, turn]; };
    const below = (u) => {                                      // the same from the middle of the lowest row, the other way round
      const C_ROW = LOW - WHEEL;
      u = ((u % C.pockets) + C.pockets) % C.pockets;
      let turn = 0;
      const legs = [[C.across / 2, 0, C_ROW], [C.up, HX + WHEEL, LOW], [C.across, HX, HIGH + WHEEL], [C.up, -HX - WHEEL, HIGH], [C.across / 2, -HX, C_ROW]];
      const mid = [[HX, LOW], [HX, HIGH], [-HX, HIGH], [-HX, LOW]];
      for (let k = 0; k < 5; ++k) {
        const [long, x0, z0] = legs[k], c = Math.round(Math.cos(turn)), n = Math.round(Math.sin(turn));
        if (u <= long) return [x0 + c * u * C.pitch, z0 + n * u * C.pitch, turn];
        u -= long;
        if (u < 2) { const a = turn + u / 2 * TAU / 4; return [mid[k][0] + WHEEL * Math.sin(a), mid[k][1] - WHEEL * Math.cos(a), a]; }
        u -= 2; turn += TAU / 4;
      }
      return [0, C_ROW, 0];
    };
    const pots = Array.from({ length: C.pockets }, () => { const g = group(magazine); g.rotation.order = "YXZ"; return g; });
    const nowhere = Array.from({ length: C.pockets }, () => [0, 0, 0]);
    // Drawn once for each pocket, about the place where the axis of its tool meets PLANE:
    // y to the rear, z out of the loop. Sizes and loads: scripts/mill_pots.py. A key on each
    // side of the pot runs in a slot of its carrier, an arc about the hinge of the lever, open
    // to the inside. A rail inside the loop keeps it there; over the lever the rail is open,
    // and the T-head of the lever stands in the slot across the inner side of the pot.
    const P_ = Frame.chain.pot;
    const shift = (g, x, y, z) => g.translate(x, y, z), alongY = (g) => g, bars = (...l) => l.map(([x0, y0, z0, x1, y1, z1]) => shift(new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0), (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2));
    const joined = (list) => {                                  // several shapes as one, or each would be drawn on its own
      const all = list.map((g) => (g.index ? g.toNonIndexed() : g)), out = new THREE.BufferGeometry();
      for (const [k, w] of [["position", 3], ["normal", 3]]) {
        const v = new Float32Array(all.reduce((n, g) => n + g.attributes[k].array.length, 0));
        let at = 0;
        for (const g of all) { v.set(g.attributes[k].array, at); at += g.attributes[k].array.length; }
        out.setAttribute(k, new THREE.BufferAttribute(v, w));
      }
      return out;
    };
    const side = (points, x0, x1) => {                          // a side view, y and z, pushed along x
      const g = new THREE.ExtrudeGeometry(new THREE.Shape(points.map((v) => new THREE.Vector2(...v))), { depth: x1 - x0, bevelEnabled: false });
      return g.applyMatrix4(new THREE.Matrix4().makeBasis(VY, VZ, VX)).translate(x0, 0, 0);
    };
    const both = (points, [x0, x1]) => [side(points, x0, x1), side(points, -x1, -x0)];
    // The cup: its bore has the shape of the shank, so the tool stands at the right angle. The
    // flange lies on its face, a collar goes 2.5 mm over the rim. Flat where the carrier is.
    const cup = (y0, y1, outer, hole) => { const q = outer(new THREE.Shape()); q.holes.push(hole); return new THREE.ExtrudeGeometry(q, { depth: y1 - y0, bevelEnabled: false, curveSegments: 40 }).rotateX(TAU / 4).translate(0, y1, 0); };
    const whole = (q) => { q.absarc(0, 0, 25, 0, TAU, false); return q; };
    const flats = (q) => { const a = Math.acos(22.6 / 25); q.absarc(0, 0, 25, a, TAU / 2 - a, false); q.absarc(0, 0, 25, TAU / 2 + a, TAU - a, false); q.closePath(); return q; };
    const POT_TURN = TAU / 2 - C.angle / 360 * TAU, cs = Math.cos(POT_TURN), sn = Math.sin(POT_TURN);
    const shape3 = new THREE.Path(Tools.PSC.lobes(Tools.PSC.gauge, 72, 0.25).map(([x, y]) => new THREE.Vector2(x * cs - y * sn, x * sn + y * cs)));
    const ring_ = (r) => { const q = new THREE.Path(); q.absarc(0, 0, r, 0, TAU, true); return q; };
    const potBody = many(magazine, joined([side(P_.block, -19, 19), cup(34, 44, flats, shape3), cup(44, 60, whole, shape3), cup(60, 62.5, whole, ring_(20.4))]), M.black, nowhere);
    // What is steel on it: the two keys, and the cage in the hollow of the shank with its balls.
    const [BALLS, BALL, CIRCLE, CAGE, BALL_Y] = P_.grip;
    const potPins = many(magazine, joined([...both(P_.key, P_.keyX), new THREE.LatheGeometry([[0, 34], [CAGE / 2, 34], [CAGE / 2, 48], [CAGE / 2 - 2, 50], [0, 50]].map((q) => new THREE.Vector2(...q)), 36),
      ...Array.from({ length: BALLS }, (_, i) => shift(new THREE.SphereGeometry(BALL / 2, 16, 12), CIRCLE * Math.cos(i / BALLS * TAU), BALL_Y, CIRCLE * Math.sin(i / BALLS * TAU)))]), M.steel, nowhere);
    // A carrier: its plate with the two slotted sides, the tabs that run in the inner guide, the
    // stud that its switch sees, and the nuts of the two long pins of the chain.
    const [T0, T1, TZ0, TZ1] = P_.tabs, [PL0, PL1] = P_.plate, [RR, RX, RY, RZ0, RZ1] = P_.roller;
    const carriers = many(magazine, joined([...both(P_.cheek, P_.cheekX), ...bars([-29.5, PL0, TZ1, 29.5, PL1, 12], [-27, PL0, 12, 27, PL1, 16], [T0, PL0, TZ0, T1, PL1, TZ1], [-T1, PL0, TZ0, -T0, PL1, TZ1])]), M.sheet, nowhere);
    const carrierSteel = many(magazine, joined([shift(alongY(new THREE.CylinderGeometry(3, 3, 2, 12)), 12, PL0 - 1, 12.5),
      ...[-1, 1].flatMap((e) => [shift(new THREE.CylinderGeometry(2.54, 2.54, 12, 12), e * C.pitch / 8, -9, 0), shift(new THREE.CylinderGeometry(4.6, 4.6, 3, 6), e * C.pitch / 8, PL1 + 1.5, 0),
        shift(new THREE.CylinderGeometry(RR, RR, RZ1 - RZ0, 24).rotateX(TAU / 4), e * RX, RY, (RZ0 + RZ1) / 2), shift(new THREE.CylinderGeometry(2.5, 2.5, 3, 12).rotateX(TAU / 4), e * RX, RY, RZ0 - 0.6)])]), M.ground, nowhere);
    // Chain 10B-1 after DIN 8187, four links for a pocket: inner ones with their rollers,
    // and between them the outer ones with the pins.
    const PER = 4, P = C.pitch / PER, LINKS = C.pockets * PER, ROW = -25;
    const side_ = (y, r) => { const q = new THREE.Shape(); q.absarc(-P / 2, 0, r, TAU / 4, 3 * TAU / 4, false); q.absarc(P / 2, 0, r, -TAU / 4, TAU / 4, false); q.closePath(); return shift(new THREE.ExtrudeGeometry(q, { depth: 1.6, bevelEnabled: false, curveSegments: 8 }).rotateX(TAU / 4), 0, y + 0.8, 0); };
    const pin_ = (r, long) => [-1, 1].map((e) => shift(new THREE.CylinderGeometry(r, r, long, 12), e * P / 2, 0, 0));
    const inner = many(magazine, joined([side_(-5.8, 7.36), side_(5.8, 7.36), ...pin_(5.08, 9.6)]), M.steel, Array.from({ length: LINKS / 2 }, () => [0, 0, 0]));
    const outer = many(magazine, joined([side_(-7.6, 6.86), side_(7.6, 6.86), ...pin_(2.54, 19.6)]), M.ground, Array.from({ length: LINKS / 2 }, () => [0, 0, 0]));
    // A wheel of 32 teeth: a round seat for every roller, and flanks that let it out.
    const sprocket = (() => {
      const q = new THREE.Shape(), T = 8 * PER;
      for (let k = 0; k < T; ++k) {
        const a = (k + 0.5) / T * TAU, cx = WHEEL * Math.cos(a), cy = WHEEL * Math.sin(a);
        for (let i = 0; i <= 8; ++i) { const v = a + TAU / 2 + (4 - i) / 4 * 1.12; q[k + i ? "lineTo" : "moveTo"](cx + 5.2 * Math.cos(v), cy + 5.2 * Math.sin(v)); }
        for (const [r, off] of [[WHEEL + 1.8, 0.31], [WHEEL + 4.2, 0.41]]) q.lineTo(r * Math.cos(a + off / T * TAU), r * Math.sin(a + off / T * TAU));
        for (const [r, off] of [[WHEEL + 4.2, 0.59], [WHEEL + 1.8, 0.69]]) q.lineTo(r * Math.cos(a + off / T * TAU), r * Math.sin(a + off / T * TAU));
      }
      q.closePath();
      for (let k = 0; k < 6; ++k) { const h = new THREE.Path(), a = (k + 0.5) / 6 * TAU; h.absarc(50 * Math.cos(a), 50 * Math.sin(a), 15, 0, TAU, true); q.holes.push(h); }
      { const h = new THREE.Path(); h.absarc(0, 0, P_.axle[3] - 1, 0, TAU, true); q.holes.push(h); }
      return shift(new THREE.ExtrudeGeometry(q, { depth: 9, bevelEnabled: false, curveSegments: 16 }).rotateX(TAU / 4), 0, ROW + 4.5, 0);
    })();
    const wheels = [[HX, LOW], [HX, HIGH], [-HX, HIGH], [-HX, LOW]].map(([wx, wz], i) => {
      const g = group(i === 1 ? root : magazine, wx, PLANE, wz); g.rotation.order = "XYZ";
      const t = group(g);
      add(t, sprocket, M.ground).userData.os = new THREE.CylinderGeometry(WHEEL + 4, WHEEL + 4, 8, 16);
      // It turns on two ball bearings inside its hub, on an axle that stands still: its flange is
      // screwed to the plate, on the left to the slide, and a nut holds the bearings.
      const [ar, h0, h1, hr, fr, ft, nr, nt] = P_.axle, still_ = (m) => { m.userData.os = false; return m; };
      const turned = (list) => new THREE.LatheGeometry(list.map((q) => new THREE.Vector2(...q)), 40);
      still_(add(t, turned([[23.5, h0], [hr - 1, h0], [hr, h0 + 1], [hr, h1 - 1], [hr - 1, h1], [23.5, h1], [23.5, h0]]), M.steel));
      for (const y of [h0 + 0.5, h1 - 0.5]) { const e = y < -10 ? 5 : -5; still_(add(t, turned(e > 0 ? [[ar + 1, y], [23.4, y], [23.4, y + e], [ar + 1, y + e], [ar + 1, y]] : [[ar + 1, y + e], [23.4, y + e], [23.4, y], [ar + 1, y], [ar + 1, y + e]]), M.black)); }
      const face = i < 2 ? 700 : 712;
      still_(add(base, new THREE.CylinderGeometry(ar, ar, PLANE + h1 + nt + 2 - face, 28), M.ground, wx, (PLANE + h1 + nt + 2 + face) / 2, wz));
      still_(add(base, new THREE.CylinderGeometry(fr, fr, ft, 40), M.ground, wx, face - ft / 2, wz));
      still_(add(base, new THREE.CylinderGeometry(nr, nr, nt, 6), M.steel, wx, PLANE + h1 + nt / 2, wz));
      const mark = add(t, new THREE.BoxGeometry(16, 1, 4), M.mark, 72, ROW + 4.7, 0); mark.userData.os = false;
      return g;
    });
    let chainAt = null, tipped = null;
    const spot = new THREE.Object3D(); spot.rotation.order = "YXZ";
    function chainTo(turn, tip) {
      if (turn === chainAt && tip === tipped) return;
      const front = ((Math.round(turn) % C.pockets) + C.pockets) % C.pockets;
      for (let i = 0; i < C.pockets; ++i) {
        const [px, pz, way] = along_(i - turn), g = pots[i], a = i === front ? tip * TAU / 4 : 0;
        // The one in front swings about the hinge, from (PLANE, row) to over the end of the arm.
        const dy = PLANE - HY, dz = pz - HZ;
        g.position.set(px, a ? HY + dy * Math.cos(a) + dz * Math.sin(a) : PLANE, a ? HZ - dy * Math.sin(a) + dz * Math.cos(a) : pz);
        g.rotation.set(TAU / 4 - a, -way, 0);
        spot.position.copy(g.position); spot.rotation.copy(g.rotation); spot.rotation.x -= TAU / 4; spot.updateMatrix(); potBody.setMatrixAt(i, spot.matrix); potPins.setMatrixAt(i, spot.matrix);
        spot.rotation.set(0, -way, 0); spot.position.set(px, PLANE, pz); spot.updateMatrix(); carriers.setMatrixAt(i, spot.matrix); carrierSteel.setMatrixAt(i, spot.matrix);
      }
      if (turn !== chainAt) {
        for (let k = 0; k < LINKS; ++k) {
          const [mx, mz, mid] = along_(k / PER - turn);
          spot.position.set(mx, PLANE + ROW, mz); spot.rotation.set(0, -mid, 0); spot.updateMatrix(); (k & 1 ? inner : outer).setMatrixAt(k >> 1, spot.matrix);
        }
        inner.instanceMatrix.needsUpdate = outer.instanceMatrix.needsUpdate = true;
      }
      for (const m of [potBody, potPins, carriers, carrierSteel]) m.instanceMatrix.needsUpdate = true;
      wheels.forEach((w) => { w.rotation.y = turn * TAU / 8; });
      pinion.rotation.y = turn * TAU * 3 / 8;
      lever.rotation.x = -tip * TAU / 4;
      const h = tip * TAU / 4 - TAU / 8, ry = HY + 35 * Math.sin(h), rz = HZ + 35 * Math.cos(h);      // the horn of the lever, and the rod that pulls it
      pull.position.set(0, ry, rz); pull.rotation.x = barrel.rotation.x = Math.atan2(PUSH_Z - rz, PUSH - ry);
      lampUp.material = tip < 0.03 ? M.brakeOpen : M.black; lampDown.material = tip > 0.97 ? M.brakeOpen : M.black; lampLine.material = Math.abs(turn - Math.round(turn)) < 0.03 ? M.brakeOpen : M.black;
      chainAt = turn; tipped = tip;
    }
    // The lever hangs in front of the chain and reaches back under its top row. The pots pass
    // over the T-head at its end; the one that stands there it takes along when it swings
    // down. A cylinder pushes it by a horn of 35 mm.
    const lever = group(magazine, 0, HY, HZ), pull = group(root), PUSH = 772, PUSH_Z = 561, barrel = group(base, 0, PUSH, PUSH_Z), plain = (m) => { m.userData.os = false; return m; };
    {
      const q = new THREE.Shape(Frame.chain.lever.map((v) => new THREE.Vector2(...v)));
      const g = new THREE.ExtrudeGeometry(q, { depth: 36, bevelEnabled: true, bevelThickness: 0.8, bevelSize: 0.8, bevelOffset: -0.8, bevelSegments: 1 }).translate(0, 0, -18);
      plain(add(lever, g.applyMatrix4(new THREE.Matrix4().makeBasis(VY, VZ, VX)), M.steel));
      // Its horn: a tongue of 9.6 mm that stands in the fork of the rod, with a bush of bronze.
      const horn = new THREE.Shape(); horn.moveTo(-9, 0); horn.lineTo(-6, 20); horn.lineTo(-6.6, 29); horn.absarc(0, 35, 9, -2.32, -0.82, true); horn.lineTo(6, 20); horn.lineTo(9, 0);
      const tongue = plain(add(lever, new THREE.ExtrudeGeometry(horn, { depth: 8.4, bevelEnabled: true, bevelThickness: 0.6, bevelSize: 0.6, bevelOffset: -0.6, bevelSegments: 1, curveSegments: 24 }).translate(0, 0, -4.2).applyMatrix4(new THREE.Matrix4().makeBasis(VY, VZ, VX)), M.steel)); tongue.rotation.x = TAU / 8;
      plain(add(lever, new THREE.CylinderGeometry(6.5, 6.5, 9.8, 28).rotateZ(TAU / 4), M.brass, 0, -35 * Math.SQRT1_2, 35 * Math.SQRT1_2));
      plain(add(lever, new THREE.CylinderGeometry(9, 9, 82, 28).rotateZ(TAU / 4), M.steel));      // its hub on the pin
      plain(add(lever, new THREE.CylinderGeometry(12, 12, 14, 32).rotateZ(TAU / 4), M.steel));    // thicker where the horn grows out of it
      plain(box(lever, M.ground, 33, -5, 0, 43, 5, 20, 0.8));                                     // the finger that meets the stop screws
      plain(box(lever, M.mark, -41, -5, 0, -35, 5, 18));                                          // the cam that both switches look at
    }
    // The rod, 12 mm, ends in a thread M10 x 1.25 with a fork of DIN 71752 on it, 10 x 20, and
    // a nut that locks the two. The pin of the fork has a head on one side, a clip on the other.
    plain(add(pull, new THREE.CylinderGeometry(6, 6, 80, 24), M.rail, 0, 86, 0));
    {
      const q = new THREE.Shape([[-10, -10], [-8, -12], [-5, -12], [-5, 18], [-3, 20], [3, 20], [5, 18], [5, -12], [8, -12], [10, -10], [10, 24], [8, 27], [-8, 27], [-10, 24]].map((v) => new THREE.Vector2(...v)));
      plain(add(pull, new THREE.ExtrudeGeometry(q, { depth: 18.4, bevelEnabled: true, bevelThickness: 0.8, bevelSize: 0.5, bevelOffset: -0.5, bevelSegments: 1 }).translate(0, 0, -9.2), M.ground));
      plain(add(pull, new THREE.CylinderGeometry(8, 9, 14, 28), M.ground, 0, 33, 0));
      plain(add(pull, new THREE.CylinderGeometry(9.8, 9.8, 5, 6), M.steel, 0, 43, 0));
      plain(add(pull, new THREE.CylinderGeometry(5, 5, 25, 20).rotateZ(TAU / 4), M.rail));
      plain(add(pull, new THREE.CylinderGeometry(7.5, 7.5, 2, 24).rotateZ(TAU / 4), M.rail, 11.4, 0, 0));
      plain(add(pull, new THREE.CylinderGeometry(7, 7, 1.2, 24).rotateZ(TAU / 4), M.black, -11, 0, 0));
    }
    plain(add(base, new THREE.CylinderGeometry(5, 5, 114, 20).rotateZ(TAU / 4), M.ground, 0, HY, HZ));
    // Bushes of bronze with a collar in both cheeks, for the hinge pin and for the trunnions of
    // the cylinder, and a ring on each end that keeps them in.
    for (const e of [-1, 1]) for (const [y, z, r] of [[HY, HZ, 5], [PUSH, PUSH_Z, 6]]) {
      plain(add(base, new THREE.CylinderGeometry(r + 4.5, r + 4.5, 1.5, 28).rotateZ(TAU / 4), M.brass, e * (y === HY ? 54.8 : 45.2), y, z));
      plain(add(base, new THREE.CylinderGeometry(r + 2.5, r + 2.5, 1.2, 28).rotateZ(TAU / 4), M.black, e * 56.2, y, z));
    }
    // The two screws that end the swing, M8 with a nut: the pot is level, the pot is upright.
    for (const [y, z, axis] of [[HY - 5, HZ + 16, VY], [HY + 16, HZ - 5, VZ]]) {
      const g = group(base, 38, y, z); g.quaternion.setFromUnitVectors(VY, axis);
      plain(add(g, new THREE.CylinderGeometry(3.4, 4, 1.2, 20), M.steel, 0, -0.6, 0));
      plain(add(g, new THREE.CylinderGeometry(4, 4, 26, 20), M.steel, 0, -14.2, 0));
      const back = axis === VY ? 12 : 10;                                                         // behind the block it is screwed into
      plain(add(g, new THREE.CylinderGeometry(7.5, 7.5, 5, 6), M.steel, 0, -back - 2.7, 0));
      plain(add(g, new THREE.CylinderGeometry(2.3, 2.3, 0.4, 6), M.black, 0, -27.3, 0));
    }
    // The cylinder: a compact one of bore 40, stroke 50, cushioned at both ends, on two trunnions that
    // are screwed into its front head, so that it can follow the horn and nothing crosses its bore. A
    // flow control on each port; on the side that lifts also a check valve that shuts the air in. The
    // rear port is on the side: at the top it would meet the roof.
    plain(box(barrel, M.sheet, -27.5, 2, -27.5, 27.5, 66, 27.5, 2.5));
    plain(add(barrel, new THREE.CylinderGeometry(10, 9, 3.4, 28), M.steel, 0, -15.5, 0));           // the gland: guide, seal and wiper of the rod
    for (const [y0, y1] of [[-14, 2], [66, 80]]) plain(box(barrel, M.black, -27.5, y0, -27.5, 27.5, y1, 27.5, 2));
    for (const x of [-20, 20]) for (const z of [-20, 20]) plain(add(barrel, new THREE.CylinderGeometry(3.6, 3.6, 0.8, 6), M.steel, x, 80.2, z));      // four screws through each head
    plain(add(barrel, new THREE.CylinderGeometry(4.5, 4.5, 4, 6).rotateX(TAU / 4), M.brass, 0, -6, 29));
    plain(add(barrel, new THREE.CylinderGeometry(4.5, 4.5, 8, 6).rotateZ(TAU / 4), M.brass, -31, 73, 0));
    plain(box(barrel, M.optic, 5, 50, 27, 14, 64, 31, 1));                                          // a switch in its slot
    for (const e of [-1, 1]) {
      plain(add(barrel, new THREE.CylinderGeometry(6, 6, 29, 24).rotateZ(TAU / 4), M.ground, e * 41.5, 0, 0));
      plain(add(barrel, new THREE.CylinderGeometry(9.5, 9.5, 3, 24).rotateZ(TAU / 4), M.steel, e * 29, 0, 0));
    }
    // Its valve with two coils stays where it is without power. The lamps show what the three
    // switches see: the pot is up, it is down, a pocket stands in line.
    plain(box(base, M.sheet, -98, 712, 532.5, -62, 738, 560.5, 1.5));
    for (const z of [526.5, 566.5]) plain(box(base, M.black, -92, 714, z - 6, -68, 736, z + 6, 1.5));
    hose(base, M.hose, 2, [[-62, 725, 540], [-61, 727, 572], [-50, 732, 588], [-26, PUSH - 13, 594], [0, PUSH - 6, 592]]);
    hose(base, M.hose, 2, [[-62, 725, 553], [-61, 740, 577], [-50, 752, 588], [-41, PUSH + 24, 584], [-39, PUSH + 73, PUSH_Z]]);
    const seen = (x, y, z, axis) => {
      const g = group(base, x, y, z); g.quaternion.setFromUnitVectors(VY, axis);
      plain(add(g, new THREE.CylinderGeometry(4, 4, 33, 20), M.steel, 0, -16.5, 0));
      for (const y0 of [-18, -9]) plain(add(g, new THREE.CylinderGeometry(7.5, 7.5, 3.5, 6), M.brass, 0, y0, 0));
      plain(add(g, new THREE.CylinderGeometry(4.2, 4.2, 5, 20), M.mark, 0, 0.6, 0));
      hose(g, M.hose, 1.8, [[0, -33, 0], [0, -44, 0], [0, -56, -8], [0, -60, -22]]);
      return plain(add(g, new THREE.CylinderGeometry(4.3, 4.3, 4, 20), M.black, 0, -31, 0));
    };
    const lampUp = seen(-45.2, HY, HZ + 13, VX), lampDown = seen(-45.2, HY + 13, HZ, VX), lampLine = seen(C.pitch + 12, 736.8, 504.5, VY);
    // What keeps the tools level: the two rollers of every carrier run in a groove round the
    // whole loop, and its two tabs in another one inside it. Further in, a rail keeps the pots
    // in their carriers. Both are open at the change place. The left ends are on the slide of the wheels.
    {
      const loop = (Q, o) => { const q = new Q(), r = WHEEL + o; q.moveTo(-HX, HIGH + r); q.absarc(HX, HIGH, r, TAU / 4, 0, true); q.absarc(HX, LOW, r, 0, -TAU / 4, true); q.absarc(-HX, LOW, r, -TAU / 4, -TAU / 2, true); q.absarc(-HX, HIGH, r, TAU / 2, TAU / 4, true); return q; };
      // Between two loops, from y to y + t; `gap`: not within that much of the middle of the top row.
      const layer = (o0, o1, y, t, m, gap = 0) => {
        let q;
        if (!gap) { q = loop(THREE.Shape, o1); q.holes.push(loop(THREE.Path, o0)); }
        else {
          q = new THREE.Shape();
          const r1 = WHEEL + o1, r0 = WHEEL + o0;
          q.moveTo(gap, HIGH + r1); q.absarc(HX, HIGH, r1, TAU / 4, 0, true); q.absarc(HX, LOW, r1, 0, -TAU / 4, true); q.absarc(-HX, LOW, r1, -TAU / 4, -TAU / 2, true); q.absarc(-HX, HIGH, r1, TAU / 2, TAU / 4, true); q.lineTo(-gap, HIGH + r1);
          q.lineTo(-gap, HIGH + r0); q.absarc(-HX, HIGH, r0, TAU / 4, TAU / 2, false); q.absarc(-HX, LOW, r0, TAU / 2, 3 * TAU / 4, false); q.absarc(HX, LOW, r0, -TAU / 4, 0, false); q.absarc(HX, HIGH, r0, 0, TAU / 4, false); q.lineTo(gap, HIGH + r0); q.closePath();
        }
        plain(add(base, new THREE.ExtrudeGeometry(q, { depth: t, bevelEnabled: false, curveSegments: 20 }).rotateX(TAU / 4), m, 0, PLANE + y + t, 0));
      };
      const [wall, floor, outside] = Frame.chain.guide, [o0, o1, o2, o3] = P_.outer, [i0, i1, i2, i3, low, deep, lip, open] = P_.inner, green = mat(0x3d7a58, 0.6);
      layer(wall, outside, o0, o1 - o0, M.steel); layer(floor, outside, o1, o2 - o1, M.steel); layer(wall, outside, o2, o3 - o2, M.steel);
      layer(low, lip, i0, i1 - i0, green); layer(low, deep, i1, i2 - i1, green, open); layer(low, lip, i2, i3 - i2, green, open);
      const [r0, r1, y0, y1, gap] = P_.rail;
      layer(r0, r1, y0, y1 - y0, M.ground, gap);
      for (const [list, y] of [[Frame.chain.posts, o0], [Frame.chain.inner, i0]]) for (const [x, z] of list) plain(add(base, new THREE.CylinderGeometry(4, 4, PLANE + y - 712, 16), M.steel, x, (PLANE + y + 712) / 2, z));
      // The brackets that carry the rail, beside those posts and in the rows between them.
      for (const [x, z, turn] of [...[-1, 1].flatMap((e) => [60, 150].map((x) => [e * x, C.row, 0])), ...[-1, 1].map((e) => [e * (HX + WHEEL), MID / 2, -e * TAU / 4]), ...[-150, -50, 50, 150].map((x) => [x, LOW - WHEEL, TAU / 2])]) {
        const g = group(base, x, PLANE, z); g.rotation.y = -turn;
        plain(box(g, M.steel, -10, i3, r0, 10, 3, lip - 1)); plain(box(g, M.steel, -10, 3, r0, 10, y0, r1));
      }
    }
    // The screw that pushes the slide of the left wheels out and so tightens the chain.
    plain(add(base, new THREE.CylinderGeometry(3.3, 3.3, 24, 16).rotateZ(TAU / 4), M.steel, -272, 717, 316));
    plain(add(base, new THREE.CylinderGeometry(6.5, 6.5, 5, 6).rotateZ(TAU / 4), M.steel, -269, 717, 316));
    // The motor of the chain stands inside the loop on a console. A belt behind the wheels
    // turns the upper right one: 3:1 after a gearbox of 8:1.
    const [MX, MZ] = Frame.chain.motor;
    const chainMotor = group(base, MX, 768, MZ); point(chainMotor, VY);
    box(chainMotor, M.steel, -30, -30, 0, 30, 30, 42).userData.os = false;
    servo(chainMotor, 50);
    chainMotor.traverse((o) => { if (o.isMesh) o.userData.os = false; });
    const pinion = group(base, MX, 748, MZ), big = group(wheels[1].children[0], 0, 748 - PLANE, 0);
    for (const [g, r, teeth] of [[pinion, 16, 20], [big, 47.5, 60]]) {
      // HTD 5M: round grooves under the belt, and on the small wheel two flanges that keep it on.
      const q = new THREE.Shape(), step = TAU / teeth;
      for (let k = 0; k < teeth; ++k) for (const [a, d] of [[-0.3, 0], [-0.2, 1.5], [0, 2.1], [0.2, 1.5], [0.3, 0]]) q[k || a > -0.3 ? "lineTo" : "moveTo"]((r - d) * Math.cos((k + a) * step), (r - d) * Math.sin((k + a) * step));
      q.closePath();
      if (teeth === 60) q.holes.push(ring_(P_.axle[3] - 1));
      plain(add(g, new THREE.ExtrudeGeometry(q, { depth: 16, bevelEnabled: false }).rotateX(TAU / 4), M.steel, 0, 8, 0));
      if (teeth === 20) for (const y of [-8.6, 8.6]) plain(add(g, new THREE.CylinderGeometry(20, 20, 1.2, 40), M.sheet, 0, y, 0));
      const m = add(g, new THREE.BoxGeometry(r * 0.7, 1, 4), M.mark, r * 0.55, 8.4, 0); m.userData.os = false;
    }
    {
      const dx = HX - MX, dz = HIGH - MZ, way = Math.atan2(dz, dx), a = Math.acos((47.5 - 16) / Math.hypot(dx, dz)), out = new THREE.Shape(), hole = new THREE.Path();
      for (const [q, k] of [[out, 2.5], [hole, 0.2]]) { q.absarc(dx, dz, 47.5 + k, way - Math.PI + a, way + Math.PI - a, false); q.absarc(0, 0, 16 + k, way + Math.PI - a, way + Math.PI + a, false); q.closePath(); }
      out.holes.push(hole);
      add(base, new THREE.ExtrudeGeometry(out, { depth: 15, bevelEnabled: false, curveSegments: 40 }).rotateX(TAU / 4), M.black, MX, 755.5, MZ).userData.os = false;
    }
    // The arm, its stand and drives. Origin: on its axis, at the face of the tools.
    const arm = group(root, 0, C.pivot, FACE);
    const armBody = group(arm, 0, -C.pivot, -FACE);
    cast(armBody, "arm", 0, M.steel).userData.os = new THREE.BoxGeometry(2 * C.reach + 40, 46, 12).translate(0, C.pivot, FACE - 10);
    for (const e of [-1, 1]) box(arm, e < 0 ? M.mark : M.black, e * 130 - 16, -9, -4, e * 130 + 16, 9, -3.2).userData.os = false;      // the end that starts at the spindle is marked
    // In its hub a slide with an inclined groove in each side draws the two bolts in and out (scripts/mill_arm.py).
    const A_ = Frame.swing, plate_ = (q, z0, z1) => new THREE.ExtrudeGeometry(outline(q), { depth: z1 - z0, bevelEnabled: false }).translate(0, 0, z0);
    const outline = (q) => { const o = new THREE.Shape(); q.forEach(([x, y], i) => o[i ? "lineTo" : "moveTo"](x, y)); return o; };
    const quiet = (o) => { o.traverse((m) => { if (m.isMesh) m.userData.os = false; }); return o; };
    const bolts = [0, 1].map((e) => {
      const half = group(arm); half.rotation.z = e * TAU / 2;
      const g = group(half), x = A_.pin[0] + A_.stroke;
      add(g, plate_(A_.bolt, ...A_.boltZ), M.steel); box(g, M.steel, x - 4, 9, A_.boltZ[1] - 1, x + 4, 12, 4);
      const pin = add(g, new THREE.CylinderGeometry(A_.pin[1], A_.pin[1], 5, 20), M.steel, x, 9, A_.pin[2]);
      pin.userData.os = false;
      return quiet(g);
    });
    const slide = group(arm);
    {
      const [w, h, deep, z0, z1] = A_.slide;
      box(slide, M.brass, -w, -h + deep, z0, w, h - deep, z1);
      for (const e of [0, 1]) {
        const o = outline([[-w, z0], [w, z0], [w, z1], [-w, z1]]);
        o.holes.push(new THREE.Path(A_.groove.map(([x, z]) => new THREE.Vector2(x, z))));
        const g = group(slide); g.rotation.z = e * TAU / 2;
        add(g, new THREE.ExtrudeGeometry(o, { depth: deep, bevelEnabled: false }).rotateX(TAU / 4), M.brass, 0, h, 0);
      }
      rod(slide, M.steel, A_.tube[0], A_.tube[1], z0); rod(slide, M.mark, A_.tube[0] + 2, A_.tube[1], A_.tube[1] + 4);
      quiet(slide);
    }
    // What stands still, turns or only goes up and down below it.
    const drive = group(base, 0, C.pivot, FACE), [mx, my] = A_.drive;
    rod(drive, M.steel, A_.rod[0], A_.rod[2], A_.slide[4]); rod(drive, M.steel, A_.rod[1], A_.slide[4], A_.slide[4] + 4);
    box(drive, M.steel, -62, -5, A_.anchor[0], 62, 5, A_.anchor[1]);
    { const q = add(drive, new THREE.CylinderGeometry(4, 4, 44, 20), M.steel, 0, 28, A_.ring + 2); q.userData.os = false; }
    rod(drive, M.casting, 40, A_.bearing[1] + 12, A_.bearing[2]);
    box(drive, M.casting, -A_.cylinder[0], -A_.cylinder[0], A_.cylinder[1], A_.cylinder[0], A_.cylinder[0], A_.cylinder[2]);
    box(drive, M.castingDark, mx - 30, my - 30, 220 - FACE, mx + 30, my + 30, 260 - FACE);
    const armMotor = group(drive, mx, my, 220 - FACE); point(armMotor, new THREE.Vector3(0, 0, -1));
    servoLarge(armMotor, 0, Frame.guides.screws.servoZ);
    const beltWheels = [[0, 0, 56], [mx, my, 28]].map(([x, y, teeth]) => {
      const g = group(drive, x, y, (A_.wheel[1] + A_.wheel[2]) / 2), r = A_.wheel[0] * teeth / 56, q = new THREE.Shape(), step = TAU / teeth, high = A_.wheel[2] - A_.wheel[1];
      for (let k = 0; k < teeth; ++k) for (const [a, d] of [[-0.3, 0], [-0.2, 1.5], [0, 2.1], [0.2, 1.5], [0.3, 0]]) q[k || a > -0.3 ? "lineTo" : "moveTo"]((r - d) * Math.cos((k + a) * step), (r - d) * Math.sin((k + a) * step));
      q.closePath();
      add(g, new THREE.ExtrudeGeometry(q, { depth: high, bevelEnabled: false }).translate(0, 0, -high / 2), M.steel);
      box(g, M.mark, r * 0.6, -2, high / 2, r * 0.9, 2, high / 2 + 0.4);
      return g;
    });
    {
      const r = A_.wheel[0], way = Math.atan2(my, mx), a = Math.acos(r / 2 / Math.hypot(mx, my)), out = new THREE.Shape(), hole = new THREE.Path();
      for (const [q, k] of [[out, 2.5], [hole, 0.2]]) { q.absarc(0, 0, r + k, way + a, way - a + TAU, false); q.absarc(mx, my, r / 2 + k, way - a, way + a, false); q.closePath(); }
      out.holes.push(hole);
      add(drive, new THREE.ExtrudeGeometry(out, { depth: 20, bevelEnabled: false, curveSegments: 40 }), M.black, 0, 0, A_.wheel[1] + 1);
    }
    const piston = group(drive); rod(piston, M.steel, A_.cylinder[3], -277, A_.end);
    quiet(drive); piston.children[0].userData.os = false;
    // The shutter keeps swarf from the arm and the magazine. Two leaves go down behind each other.
    const shutter = group(root), leaf = group(root);
    cast(shutter, "shutter", 0, M.sheet).userData.os = false; cast(leaf, "shutter lower", 0, M.sheet).userData.os = false;
    for (let k = 0; k < 3; ++k) { box(shutter, M.castingDark, -244, 338.5, 322 + k * 48, 244, 340, 327 + k * 48).userData.os = false; box(leaf, M.castingDark, -244, 343.5, 176 + k * 44, 244, 345, 181 + k * 44).userData.os = false; }
    for (const e of [-1, 1]) box(base, M.castingDark, e * 245.5 - 4, 334, -20, e * 245.5 + 4, 352, 431).userData.os = false;
    // Its cover: sheet round three sides, a window to load tools through at the back.
    const cover = cast(base, "magazine cover", 0, M.casting); cover.userData.os = false;
    const [MW, MY, M0, M1] = Frame.chain.house;
    const pane = box(base, new THREE.MeshStandardMaterial({ color: tint(0xbfd8e0), transparent: true, opacity: 0.16, roughness: 0.1, depthWrite: false }), -MW, MY - 4, M0 + 16, MW, MY, M1 - 4);
    pane.userData.os = false; pane.castShadow = false;
    for (const x of [-MW + 5, -5, 5, MW - 5]) box(base, M.castingDark, x - 5, MY - 5, M0 + 14, x + 5, MY + 3, M1 - 2).userData.os = false;
    box(base, M.steel, -16, MY, 320, -8, MY + 17, 390).userData.os = false;

    // The tools, each in its pocket or in the spindle.
    const maker = Tools.meshes(M), tools = [];
    const nose = maker.nose(23, 30); nose.position.z = N; spindle.add(nose);
    nose.traverse((o) => { if (o.isMesh) o.userData.os = false; });
    nose.children[0].userData.os = osRod(23, 0, 30);
    // Where each tool is: in a pot, in an end of the arm or in the spindle. In the pot it
    // stands half a turn on from the spindle, because the arm brings it round like that. The
    // spindle stands at C.angle then, so that the jaws meet the straight grooves of the holder.
    const TURNED = C.angle / 360 * TAU;
    const inJaw = [-1, 1].map((e) => group(arm, e * C.reach, 0, 0));
    inJaw.forEach((g, e) => { g.rotation.z = (e ? 1 : -1) * TAU / 4 - TURNED; });
    pots.forEach((g, i) => { pots[i] = Object.assign(g, { place: group(g, 0, 0, -C.pot) }); g.place.rotation.z = TAU / 2 - TURNED; });
    let pocket = Tools.pockets.map((q, i) => (q ? i + 1 : 0));
    function putAway(n) {
      const at = pocket.indexOf(n), g = tools[n].group;
      if (at >= 0) pots[at].place.add(g); else if (g.parent) g.parent.remove(g);           // taken out of the magazine
    }
    /** Tool n is item `id` of the library with an extension of `ext` mm. */
    let buttonSetup = false;
    function setTool(n, id, ext) {
      const old = tools[n];
      const button = buttonSetup && n === 19 && id === Tools.pockets[18].id && !ext;
      if (old && old.id === id && old.ext === ext && !!old.item.button === button) return;
      const parent = old && old.group.parent;
      if (old) { parent.remove(old.group); old.group.traverse((o) => { if (o.isMesh && o.geometry !== maker.shank && o.geometry !== maker.flange) o.geometry.dispose(); }); }
      const baseTool = Tools.library[id];
      // The demo swaps the insert in the simulated ER holder. Keep the measured
      // gauge and diameter. Never change the default machine's tool inventory.
      const item = button ? { ...baseTool, button:true, name:"AXIAL BUTTON 4", maker:"Study", code:"SIM",
        stack:baseTool.stack.map(p=>p.part==="cutter"?{...p,shape:"button"}:p) } : baseTool;
      const g = maker.build(item, ext);
      g.traverse((o) => { if (o.isMesh) o.userData.os = false; });
      const low = new THREE.Mesh(osRod(item.kind === "turn" ? 14 : Math.max(6, item.radius), -item.length - ext, 0), M.steel);
      low.geometry = new THREE.CylinderGeometry(15, 15, item.length + ext, 6).rotateX(TAU / 4).translate(0, 0, -(item.length + ext) / 2);
      low.visible = false; low.userData.osOnly = true; g.add(low);
      tools[n] = { group: g, id, ext, item, gauge: item.length + ext, slack: 0, solids: Tools.solids(item, ext), edge: item.head ? Tools.edge(item.head) : null };
      if (parent) parent.add(g); else putAway(n);
    }
    Tools.pockets.forEach((q, i) => { if (q) setTool(i + 1, q.id, q.ext); });
    let held = 0, jaws = [0, 0];
    /** The tool in the spindle, the two in the arm, and what is in each pocket. */
    function hold(n, a = 0, b = 0, list = null) {
      const moved = list && list.some((t, i) => t !== pocket[i]);
      if (n === held && a === jaws[0] && b === jaws[1] && !moved) return;
      const before = [held, ...jaws, ...(moved ? pocket : [])];
      if (list) pocket = Array.from(list);
      held = n; jaws = [a, b];
      const now = [n, a, b];
      for (const t of new Set([...before, ...(moved ? pocket : [])])) if (t && !now.includes(t)) putAway(t);
      if (n) inSpindle.add(tools[n].group);
      jaws.forEach((t, e) => { if (t) inJaw[e].add(tools[t].group); });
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
        const lamp = new THREE.Mesh(new THREE.SphereGeometry(2.6, 12, 8), new THREE.MeshBasicMaterial({ color: tint(0x33dd66) }));
        lamp.position.set(in_, S.y + u - 5, S.z + u - 5); lamp.userData.os = false; base.add(lamp); lamps.push(lamp);
      }
      const light = laserLight(2 * (WALL - S.proud));
      light.group.position.set(-WALL + S.proud, S.y, S.z); base.add(light.group);
      return { S, light, lamps, long: 2 * (WALL - S.proud) };
    })();

    // ----- A: a torque motor on each side of the cradle, outside of the bed and under the
    // side walls, both on one drive. The brake is at the end of the left one, the ring
    // encoder at the end of the right one. T: scripts/mill_plates.py.
    const along = (parent, x0) => { const g = group(parent, x0, 0, PIVOT); point(g, VX); return g; };
    const aDrive = along(base, 0), AL = T.left[0], AR = T.right[1];
    for (const [x0, x1, face] of [[...T.left, T.left[1]], [...T.right, T.right[0]]]) {
      rod(aDrive, M.casting, T.r, x0, x1, T.r, 96);
      many(aDrive, new THREE.TorusGeometry(T.r, 2.2, 8, 72), M.castingDark, [0, 1, 2, 3, 4].map((k) => [0, 0, x0 + 22 + k * 14]));
      many(aDrive, screwHead(4), M.steel, Array.from({ length: 8 }, (_, k) => [77 * Math.cos(k / 8 * TAU), 77 * Math.sin(k / 8 * TAU), face]));
      // Its nose reaches into the flange of the cradle and carries the bearing there.
      const in_ = Math.sign(face) * (T.seat[1] + 1);
      rod(aDrive, M.ground, 40, Math.min(face, in_), Math.max(face, in_), 40, 64).userData.os = false;
    }
    rod(aDrive, M.ground, 50, AL - 28, AL - 18, 50, 64).userData.os = false;      // the brake disc turns with A
    const calipers = group(base, AL - 29.5, 0, PIVOT); point(calipers, VX);
    const aPads = [0, 14].map((zz) => {
      const s = new THREE.Shape(); s.absarc(0, 0, 60, 0.5, Math.PI - 0.5); s.absarc(0, 0, 30, Math.PI - 0.5, 0.5, true);
      const m = add(calipers, new THREE.ExtrudeGeometry(s, { depth: 0.1 + 1.4, bevelEnabled: false, curveSegments: 32 }), M.brakeShut, 0, 0, zz);
      m.userData.os = false;
      return m;
    });
    for (const q of [-1, 1]) box(base, M.castingDark, AL - 34, q * 54 - 6, PIVOT - 36, AL, q * 54 + 6, PIVOT + 36).userData.os = false;
    const aRing = along(base, 0);
    rod(aRing, M.steel, 57.5, AR + 6, AR + 16, 57.5, 128).userData.os = false;
    many(aRing, new THREE.BoxGeometry(0.5, 0.5, 8), M.black, Array.from({ length: 90 }, (_, k) => [57.6 * Math.cos(k / 90 * TAU), 57.6 * Math.sin(k / 90 * TAU), AR + 11]));
    box(base, M.black, AR + 3, -18, PIVOT + 59, AR + 20, 18, PIVOT + 73).userData.os = false;
    box(base, M.castingDark, AR, -14, PIVOT + 55, AR + 3, 14, PIVOT + 73).userData.os = false;
    // The lids at the ends of both hoods are clear, so brake and encoder can be seen.
    {
      const lid = new THREE.Shape([[-65, LEDGE], [-65, 66.5], [-34.5, 109], [34.5, 109], [65, 66.5], [65, LEDGE]].map((q) => new THREE.Vector2(...q)));
      for (const x of [-HALF - 20, HALF + 18]) { const m = add(base, new THREE.ExtrudeGeometry(lid, { depth: 2, bevelEnabled: false }), M.clear, x, 0, 0); point(m, VX); m.rotateZ(Math.PI / 2); m.userData.os = false; m.castShadow = false; }
    }
    const cradle = group(root, 0, 0, PIVOT);
    const boss = group(cradle); point(boss, VX);
    for (const s of [-1, 1]) {                                  // the bearing with its seal, and the screws of the flange
      const a = s * T.seat[1], b = s * (T.flange[1] - 1);
      const ring = new THREE.Shape(); ring.absarc(0, 0, T.seat[0], 0, TAU); ring.holes.push(new THREE.Path().absarc(0, 0, 41, 0, TAU, true));
      add(boss, new THREE.ExtrudeGeometry(ring, { depth: Math.abs(b - a), bevelEnabled: false, curveSegments: 48 }), M.black, 0, 0, Math.min(a, b)).userData.os = false;
    }
    cast(cradle, "cradle", -PIVOT);
    rod(cradle, M.castingDark, T.motor, T.floor, -PIVOT - 32, T.motor, 96);
    // C: a torque motor in the round housing, right under the table. Coolant for the
    // motor and its cables come through the hollow trunnion on the left.
    many(cradle, new THREE.TorusGeometry(T.motor, 2.2, 8, 96), M.castingDark, [0, 1, 2, 3, 4].map((k) => [0, 0, T.floor + 10 + k * 12]));
    box(cradle, M.castingDark, -30, -T.motor - 14, T.floor + 6, 30, -T.motor + 8, T.floor + 44);
    for (const x of [-16, 0, 16]) { const c = rod(cradle, M.steel, 6, -4, 10); point(c, VX.clone().negate()); c.position.set(-34, -T.motor - 3, T.floor + 25 + x * 0.75); c.userData.os = false; }
    for (const [k, m] of [[-1, M.hose], [0, M.hose], [1, M.copper]]) {
      const z = T.floor + 25 + k * 12;
      hose(cradle, m, 4, [[-42, -T.motor - 3, z], [-66, -T.motor + 1, z + 2], [-112, -62, z + 14], [-146, -26 + k * 10, z + 40], [-T.arm + 46, -14 + k * 14, -44]]);
    }
    box(cradle, M.castingDark, -T.arm + 45, -36, -58, -T.arm + 52, 22, -30).userData.os = false;

    const table = group(cradle, 0, 0, -PIVOT);
    rod(table, M.ground, T.table, -30, 0, T.table, 160);
    // Its ring encoder: a RESA30 of 255 mm on the rotor. The readhead tilts with it.
    rod(table, M.steel, 127.5, -42, -30, 127.5, 160).userData.os = false;
    many(table, new THREE.BoxGeometry(0.5, 0.4, 8), M.black, Array.from({ length: 240 }, (_, k) => [127.6 * Math.cos(k / 240 * TAU), 127.6 * Math.sin(k / 240 * TAU), -37]));
    const eye = group(cradle, 0, 0, -PIVOT);
    box(eye, M.black, -18, 129, -47, 18, 143, -31.5).userData.os = false; box(eye, M.optic, 18, 133, -42, 19, 139, -37).userData.os = false;
    box(eye, M.castingDark, -14, 98, -62, 14, 143, -47).userData.os = false;
    hose(eye, M.hose, 2.5, [[-18, 136, -40], [-44, 130, -48], [-112, 70, -62], [-150, 24, -66], [-T.arm + 46, 10, -66]]);
    for (let k = 0; k < 8; ++k) {                             // T-slots
      const s = add(table, new THREE.BoxGeometry(108, 10, 1), M.black, 0, 0, 0.1);
      const a = k / 8 * TAU; s.position.set(113 * Math.cos(a), 113 * Math.sin(a), 0.1); s.rotation.z = a;
    }
    for (const r of [60, 90, 120, 150]) add(table, new THREE.TorusGeometry(r, 0.35, 4, 128), M.castingDark, 0, 0, 0).userData.os = false;   // to centre work by eye
    box(table, M.mark, T.table - 12, -3, -31, T.table + 1.5, 3, -4);            // where C zero is
    const work = group(table);
    many(table, screwHead(5), M.steel, Array.from({ length: 8 }, (_, i) => [45 * Math.cos((i + 0.5) / 8 * TAU), 45 * Math.sin((i + 0.5) / 8 * TAU), -1]));
    const blocks = { block: new Stock.Block(work, false), round: new Stock.Block(work, true), gear: new Stock.GearBlank(work, false), ring: new Stock.GearBlank(work, true), both: new Stock.BothBlank(work), gauge: new Stock.Gauge(work), ball: new Stock.BallGauge(work) };
    const osBlock = new THREE.BoxGeometry(STOCK.block.x, STOCK.block.y, STOCK.block.z); osBlock.translate(0, 0, STOCK.block.z / 2);
    blocks.block.mesh.userData.os = osBlock;
    for (const k of ["round", "gear", "ring", "both", "gauge", "ball"]) blocks[k].mesh.visible = false;
    const path = new Path(work);
    const still = group(cradle, 0, 0, -PIVOT);                // tilts with the table but does not turn
    const lathePath = new Path(still);

    // ----- screws, and the cable chains that follow the axes
    many(bridge, screwHead(6), M.steel, [-1, 1].flatMap((q) => [546, 636].map((zz) => [q * (WALL + 45), 350, zz])), VY);
    const chainY = group(base, HALF + 46, -60, 288), chainX = group(bridge, -250, 285, 666);
    // On edge outside the right wall: it lies along Y and folds upwards.
    chainY.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 0, 1), VX, VY)); chainX.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), VX); chainX.rotateZ(Math.PI);
    const chains = { y: new Chain(chainY, 780, 34, 34), x: new Chain(chainX, 620, 30, 34) };

    // ----- operator panel: 19 inch portrait touchscreen and four hard keys
    const panel = group(shop, 690, -420, 470);
    panel.rotation.z = -0.38;
    const { w, h } = SCREEN, back = 34;
    box(panel, M.castingDark, -w / 2 - 22, 0, -h / 2 - 102, w / 2 + 22, back, h / 2 + 22);
    box(panel, M.black, -w / 2 - 9, -4, -h / 2 - 9, w / 2 + 9, 2, h / 2 + 9);
    const glass = new THREE.Mesh(new THREE.PlaneGeometry(w, h),
      new THREE.MeshBasicMaterial({ map: screenTexture, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -60 }));      // from afar its black frame, drawn forward by layers(), would hide it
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

    layers(Object.values(M).filter((m) => m.isMaterial));
    // The more a face is seen edge-on, the more that pulls it forward: thin sheet behind a panel would show through.
    for (const m of [M.apron, M.panel, M.door, M.seal]) m.polygonOffsetFactor = 0;
    const castings = [M.casting, M.castingDark, M.seats, M.walls];
    const inv = new THREE.Matrix4(), vec = new THREE.Vector3();
    let pads = 0, tip = null, felt = "";
    const truth = new Array(33).fill(0);                      // what is wrong with its axes, as MiniOS.truth() takes it
    // How far curve n (Y and Z along X, X and Z along Y, X and Y along Z) is off at a place of
    // its axis. hal/wasm/sim.cpp has the same in bend().
    const MIDDLE = [0, 0, 62], REACH = [135, 155, 120];
    const bend = (n, at) => {
      const a = truth[11 + 2 * n], b = truth[12 + 2 * n], t = Math.max(-1.4, Math.min(1.4, (at - MIDDLE[n >> 1]) / REACH[n >> 1]));
      return a || b ? a * (t * t - 1 / 3) + b * t * (t * t - 0.6) + 0.0003 * Math.sin(at * TAU / 30) : 0;
    };
    const about = (o, home, line, dir, turns) => {            // turns a group about a line that is not quite where it was drawn
      o.quaternion.setFromAxisAngle(vec.set(...dir).normalize(), TAU * turns);
      o.position.copy(home).sub(line).applyQuaternion(o.quaternion).add(line);
    };
    const homeA = new THREE.Vector3(0, 0, PIVOT), homeC = new THREE.Vector3(0, 0, -PIVOT), lineOf = new THREE.Vector3();
    const stands = { x: 0, y: 0, turn: 0 };                   // how the work was put on the table: mm, degrees
    const turnOf = (s, a) => s["enc_" + a] / s["cpr_" + a];
    return {
      root, bridge, carriage, ram, spindle, cradle, table, panel, glass, keys, path, lathePath, work, still, arm, magazine, lever, shutter, tools, chainParts: { pot: [potBody, potPins], carrier: [carriers, carrierSteel] },
/** Takes the sheet off the tool chain, to look at how it works. */
      openChain(on) { cover.visible = !on; },
      block: blocks.block,
      /** "block", "round", "gear" (teeth outside), "ring" (inside), "both", "gauge", the
       *  ring for the probe, or "ball", a ball on a block near the edge of the table. `at`: { x, y, turn } if it stands beside its place, mm and degrees. */
      stock(kind, at = {}) {
        const shaping = kind === "shape" || kind === "shape_helix";
        if (shaping !== buttonSetup) {
          buttonSetup = shaping;
          const t = tools[19];
          if (t) {
            setTool(19, t.id, t.ext);
            this.tune(19,t.gauge+t.slack,t.solids[0].r);
            tools[19].real = t.real;
          }
        }
        if (shaping && !blocks[kind]) blocks[kind] = new Stock.ShapeBlank(work, kind === "shape_helix");
        this.block = blocks[kind];
        Object.assign(stands, { x: 0, y: 0, turn: 0 }, at);
        this.block.mesh.position.set(stands.x, stands.y, 0);
        this.block.mesh.rotation.z = stands.turn / 360 * TAU;
        felt = "";
        for (const k of Object.keys(blocks)) blocks[k].mesh.visible = k === kind;
        this.block.renew();
      },
      setTool, hold,
      /** The real errors of the axes, as MiniOS.truth() takes them. */
      spoil(e) { truth.forEach((_, i) => { truth[i] = e[i] || 0; }); tip = null; },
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
      /** A place in the frame of the table, seen from the work that stands on it. */
      toStock(x, y) {
        const a = stands.turn / 360 * TAU, c = Math.cos(a), s = Math.sin(a), dx = x - stands.x, dy = y - stands.y;
        return [dx * c + dy * s, dy * c - dx * s];
      },
      /** Once the probe is awake it feels this work, as it is cut now. */
      feel(os, s) {
        const now = s.probe_on ? `${this.block.removed} ${this.block.size} ${stands.x} ${stands.y} ${stands.turn}` : "";
        if (now && now !== felt) os.putWork(this.block.feel(), stands);
        felt = now;
      },
      /** Moves the machine to where miniOS reports it and lets the tool cut on the
       *  way. Returns what is wrong, or "". */
      run(s) {
        // The program names its gear: the blank is turned to suit.
        const b0 = this.block.gear && !this.block.shaping && s.gear_teeth ? this.block.part(s.gear_teeth) : null;
        if (b0 && b0.removed === 0) {
          const g = { teeth: s.gear_teeth, module: s.gear_module / 1000, helix: s.gear_helix / 1000 * TAU / 360, pressure: s.gear_pressure / 1000 * TAU / 360 };
          const width = s.gear_bottom < s.gear_top ? (s.gear_top - s.gear_bottom) / 1000 : 12, a = b0.want;
          if (g.teeth !== a.teeth || g.module !== a.module || g.helix !== a.helix || g.pressure !== a.pressure || width !== b0.width) b0.fit(g, width);
        }
        const p = this.pose(s), t = this.held, from = tip;
        p.tool = held;
        const seen = (q) => { [q[0], q[1]] = this.toStock(q[0], q[1]); };
        const turnedTo = (q) => { [q[0], q[1]] = this.toStock(q[0] + stands.x, q[1] + stands.y); };
        if (stands.x || stands.y || stands.turn) { seen(p.p); turnedTo(p.u); turnedTo(p.d); turnedTo(p.n); }
        const same = (a, b, e) => a.every((v, i) => Math.abs(v - b[i]) < e);
        if (from && same(p.p, from.p, 1e-4) && same(p.u, from.u, 1e-6) && same(p.lathe.p, from.lathe.p, 1e-4)) return "";
        tip = p;
        if (!from || !t || from.tool !== held) return "";
        const rpm = s.table_rpm || 0, b = this.block;
        if (b.shaping) {
          const before = b.removed;
          const error = b.stroke(from, p, s, t);
          path.add(from.p, p.p, b.removed > before ? 1 : 0);
          return error;
        }
        if (t.item.kind === "hob") {
          // This stock model has no rolling contact. The hob dialog handles the virtual fixture.
          return b.pass(from, p, false, t) ? "T18 needs the dedicated hobbing simulation." : "";
        }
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
        if (t.item.kind === "probe") {
          // Its stylus is there to touch; miniOS.wasm watches that it does not break.
          path.add(from.p, p.p, 0);
          return b.pass(from, p, false, { solids: t.solids.filter((c) => c.r > 4) }) ? "The body of the probe ran into the work." : "";
        }
        const turning = Math.abs(s.spindle_rpm) > 100;
        const hit = b.pass(from, p, turning, t);
        path.add(from.p, p.p, hit);
        if (t.edge && !same(p.lathe.p, from.lathe.p, 1e-3) && b.stab(p, t)) return "A turning tool ran into the work while the table stood still.";
        return hit === 2 ? "The holder ran into the work." : hit && !turning ? "The tool ran into the work while it was not turning." : "";
      },
      forget() { tip = null; path.clear(); lathePath.clear(); },
      chains, floor: FLOOR, conveyor: belt, trayAt: belt.drain, tipWorld: new THREE.Vector3(), gaugeNow: N,
      bedAt, flow, tableR: T.table,
      cabinet: Frame.drives,
      /** Doors of the electric cabinet: 0 shut, 1 open. */
      openCabinet(k) { for (const d of doors) d.hinge.rotation.z = -d.side * k * 1.95; },
      bed: { wall: WALL, edge: EDGE, ledge: LEDGE, slope: Math.tan(SLOPE), side: SIDE, tilt: SLIDE_IN, lip: LIP_Z },
      /** The door of the enclosure: 0 shut, 1 open. `locked`: its lamp is red. */
      openDoor(k, locked) { doorUp = k * ROOM.lift; shut.position.z = doorUp; lockLamp.color.setHex(locked ? 0xff3322 : 0x33dd66).convertSRGBToLinear(); },
      /** Puts away the panels of the enclosure that `eye` looks at from outside; none
       *  without it, all but the floor with `all`. Returns whether that changed anything. */
      cutAway(eye, all = false) {
        const E = eye || { x: 0, y: 0, z: 0 }, out = { front: E.y < ROOM.front, left: E.x < ROOM.left, right: E.x > ROOM.right, top: E.z > ROOM.top, back: E.y > ROOM.back };
        out.door = out.front;
        let changed = false;
        for (const n of Object.keys(cabin)) { const seen = !(all || out[n]); changed = changed || cabin[n].visible !== seen; cabin[n].visible = seen; }
        return changed;
      },
      room: ROOM, cabin,
      /** Keeps a drop or a chip inside the machine: `p`, `v` hold it from `o` on, `x` and `y`
       *  are where it was a moment ago. The side walls and the wall behind stop it, below
       *  them the sides of the opening over the conveyor, and around the ledges a rim. */
      keepIn(p, v, o, x, y) {
        const X = p[o], Y = p[o + 1], Z = p[o + 2], ax = Math.abs(X), side = X < 0 ? -1 : 1;
        const was = Math.abs(x), far = X < 0 ? -ROOM.left : ROOM.right, under = Y > 92 ? LEDGE : 118 + (92 - Y) * 114 / 242;      // the walls lean out over the ledges
        const stop = (k, at, s) => { p[o + k] = at; v[o + k] = -s * Math.min(80, Math.abs(v[o + k]) * 0.12); return true; };
        // The enclosure. Through the open door it may leave. Shut, the door is a wall:
        // scripts/sim_door_test.js lets drops at the gaps between the sheets as they are drawn.
        if (y < ROOM.front) return false;
        const [doorY, half, d0, d1] = ROOM.door;
        if (Y < doorY + 8 && y >= doorY + 8 && ax < half && Z > d0 + doorUp && Z < d1 + doorUp) return stop(1, doorY + 9, -1);
        if (Y < ROOM.front + 2) return doorUp && ax < ROOM.open[0] && Z > ROOM.sill && Z < Math.min(ROOM.open[1], d0 + doorUp) ? false : stop(1, ROOM.front + 3, -1);
        if (Y > ROOM.back - 2) return stop(1, ROOM.back - 3, 1);
        if (Z > ROOM.top - 2) return stop(2, ROOM.top - 3, 1);
        if (Y < ROOM.shoulder || (Y < 92 && Z < under)) {
          if (was > HALF && Z < ROOM.gutter[0] + 20) { p[o] = side * (EDGE - 8); p[o + 1] = -135; p[o + 2] = 148; v[o] = v[o + 1] = 0; return true; }      // out of the spout of the gutter
          if (was > HALF && Y < ROOM.shoulder) return stop(1, ROOM.shoulder + 1, -1);
          if (ax > EDGE) return stop(0, side * (EDGE - 1), side);
        } else if (ax > far - 2) return stop(0, side * (far - 3), side);
        // On top of a wall, beside the rail: off to the nearer side.
        if (ax > WALL && ax < HALF && was > WALL && Y > -150 && Y < 700 && Z < TOP && Z > TOP - 60) { p[o + 2] = TOP + 0.5; v[o] = side * (ax > GY.at ? 150 : -150); v[o + 1] *= 0.3; v[o + 2] = 0; return true; }
        if (ax > WALL && ax < HALF && Y > -150 && Z > under && Z < TOP) return was <= WALL ? stop(0, side * (WALL - 1), side) : was >= HALF ? stop(0, side * (HALF + 1), -side) : Y < 92 ? stop(2, under - 1, 1) : false;
        if (ax > SIDE && Y < 92 && Math.abs(x) <= SIDE && Z < bedAt(T.right[0] + 1, Y) - 4) return stop(0, side * (SIDE - 1), side);
        if (Z < LEDGE && ax > T.centre && Y >= 92) return stop(0, side * (T.centre - 1), side);
        if (Y > 360 && y <= 360 && ax < WALL && Z < 150) return stop(1, 359, 1);                // the wall under the shutter
        if (Y > 330 && y <= 330 && ax < WALL && Z < 455 && shutter.position.z > -20) return stop(1, 329, 1);
        return false;
      },
      screws: { x, y: ys[0], y2: ys[1], z }, nuts: { x: xnut, z: znut }, brake: { group: brake, lower, upper },
      // miniOS's links (hal/wasm/kinematic.tsv) and the mesh slot each one fills.
      links: { base: [base, "base"], Y: [bridge, "y"], X: [carriage, "x"], Z: [ram, "z"],
               spindle: [spindle, "spindle"], A: [cradle, "b"], C: [table, "c"], arm: [arm, "arm"], chain: [wheels[1], "chain"] },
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
        const X = mm("x"), Y = bridge.position.y, Z = mm("z");
        // X and Y also turn a little as they run, and the cradle gives way: only what that does
        // to the tip is shown. hal/wasm/sim.cpp has the same in feel().
        const m = truth.slice(23), end = (v) => Math.max(-1.4, Math.min(1.4, v)), u = end(X / REACH[0]), v = end(Y / REACH[1]);
        const high = Z - (held ? tools[held].gauge + tools[held].slack : 0), tilt = TAU * turns("a");
        carriage.position.x = X - bend(2, Y) - bend(4, Z) - (m[0] * u + m[3] * v) * high;
        carriage.position.y = -truth[8] * X - bend(0, X) - bend(5, Z) - m[5] * Y - m[4] * v * X + (m[1] * u + m[2] * v) * high;
        ram.position.z = Z - truth[9] * X - truth[10] * Y - bend(1, X) - bend(3, Y) - m[6] * high + m[3] * v * X;
        about(cradle, homeA, lineOf.set(0, truth[0], PIVOT + truth[1]), [1, truth[3], -truth[2]], -turns("a") - (m[7] * Math.sin(tilt) + m[8] * (Math.cos(tilt) - 1)) / TAU);
        cradle.position.y += m[9] * Math.sin(2 * tilt); cradle.position.z += m[9] * (Math.cos(2 * tilt) - 1);
        about(table, homeC, lineOf.set(truth[4], truth[5], -PIVOT), [truth[7], -truth[6], 1], -turns("c"));
        // A nut that goes +d along a right-hand screw needs it turned by -d.
        x.turn.rotation.z = -TAU * turns("x");
        ys[0].turn.rotation.z = -TAU * turns("y");
        ys[1].turn.rotation.z = -TAU * turns("y2");
        z.turn.rotation.z = -TAU * turns("z");
        spindle.rotation.z = -TAU * (turns("s") % 1);         // M3: clockwise from above
        arm.rotation.z = TAU * turns("arm") / C.gear;
        arm.position.z = FACE - C.lift * (s.arm_low || 0) / 1000;
        piston.position.z = -C.lift * (s.arm_low || 0) / 1000;
        beltWheels[0].rotation.z = arm.rotation.z; beltWheels[1].rotation.z = 2 * arm.rotation.z;
        slide.position.z = A_.lock * (s.arm_bolts || 0) / 1000;
        for (const b of bolts) b.position.x = Math.min(A_.stroke, slide.position.z) - A_.stroke;
        chainTo(turns("chain") / C.turns, (s.pot_low || 0) / 1000);
        hold(s.tool_held || 0, s.jaw_0 || 0, s.jaw_1 || 0, s.pockets);
        inSpindle.position.z = N;
        shutter.position.z = -297 * (s.shutter || 0) / 1000; leaf.position.z = -150 * (s.shutter || 0) / 1000;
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
        // The lamps behind the window of the probe: green at rest, red while it touches.
        if (this.held && this.held.item.kind === "probe") {
          const c = !s.probe_on ? 0x000000 : s.probe_touch ? 0xff2010 : 0x10c040;
          inSpindle.traverse((o) => { if (o.name === "lamp") o.material.emissive.setHex(c).convertSRGBToLinear(); });
        }
        // The laser is always on, as it is on a real machine; a tool in it makes a shadow.
        const broken = !!s.setter_on, r = this.held && !this.held.edge ? this.held.solids[0].r : 0, dy = this.tipWorld.y - beam.S.y;
        beam.light.group.visible = !!s.mains;
        beam.light.set(broken ? this.tipWorld.x + beam.long / 2 - Math.sqrt(Math.max(0, r * r - dy * dy)) : beam.long, broken, performance.now() / 1000);
        beam.lamps.forEach((l) => l.material.color.setHex(!s.mains ? 0x333333 : broken ? 0xff3322 : 0x33dd66).convertSRGBToLinear());
      },
      brakeState(fitted, closed, tilt) {
        aPads.forEach((p, i) => { p.material = tilt ? M.brakeShut : M.brakeOpen; p.position.z = (i ? 14 : 0) + (tilt ? 0 : i ? 1.5 : -1.5); });
        brake.visible = fitted;
        pads += ((closed ? 0 : 5) - pads) * 0.35;
        lower.position.z = B0 + 7 + pads * 0.36;            // much more than the 0.15 mm it really lifts
        lower.material = upper.material = closed ? M.brakeShut : M.brakeOpen;
      },
    };
  }
  return { build, PITCH, STOCK, SCREEN };
})(typeof SimTools !== "undefined" ? SimTools : require("./sim_tools.js"), typeof SimStock !== "undefined" ? SimStock : require("./sim_stock.js"),
  typeof Frame !== "undefined" ? Frame : require("./sim_frame.js"), typeof SimSurface !== "undefined" ? SimSurface : require("./sim_surface.js"));
if (typeof module !== "undefined") module.exports = Mill;
