// SPDX-License-Identifier: MIT OR Apache-2.0
// The plain room the browser machine stands in, and what stands or hangs at its back:
// the drives in the electric cabinet, coolant tank, pump and chip bin. Three things show
// the machine's state: the lamps of the drives, the signal tower and the level in the
// tank. miniOS does not draw any of it.
"use strict";

const SimShop = (({ tint, finish, layers }) => {
  const TAU = Math.PI * 2, FLOOR = -700, ROOM = { half: 4600, high: 5200 };      // the room: half its width and depth, its height

  /** A wall or the ceiling, painted once: few and large shapes, so that nothing flickers from afar. */
  function painted(w, h, paint) {
    const c = document.createElement("canvas"); c.width = w; c.height = h;
    paint(c.getContext("2d"), w, h);
    const map = new THREE.CanvasTexture(c); map.encoding = THREE.sRGBEncoding; map.anisotropy = 4;
    return new THREE.MeshBasicMaterial({ map, fog: false });
  }
  function shadeEdges(d, w, h, sides, below, above) {
    for (const [x0, y0, x1, y1, k] of [[0, 0, w * 0.16, 0, sides], [w, 0, w * 0.84, 0, sides], [0, h, 0, h * 0.8, below], [0, 0, 0, h * 0.25, above]]) {
      const g = d.createLinearGradient(x0, y0, x1, y1); g.addColorStop(0, `rgba(40,50,54,${k})`); g.addColorStop(1, "rgba(40,50,54,0)");
      d.fillStyle = g; d.fillRect(0, 0, w, h);
    }
  }

  /** Puts many static meshes together, one for each material. */
  class Batch {
    constructor() { this.by = new Map(); this.m = new THREE.Matrix4(); }
    add(geo, material, x = 0, y = 0, z = 0, rz = 0, rx = 0) {
      const g = geo.index ? geo.toNonIndexed() : geo.clone();
      g.applyMatrix4(this.m.makeRotationFromEuler(new THREE.Euler(rx, 0, rz)).setPosition(x, y, z));
      if (!this.by.has(material)) this.by.set(material, []);
      this.by.get(material).push(g);
      return this;
    }
    box(m, x0, y0, z0, x1, y1, z1) { return this.add(new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0), m, (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2); }
    rod(m, r, x, y, z0, z1, r2 = r, n = 24) { return this.add(new THREE.CylinderGeometry(r2, r, z1 - z0, n).rotateX(TAU / 4), m, x, y, (z0 + z1) / 2); }
    pipe(m, r, points, n = 40) { return this.add(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(...p))), n, r, 8), m); }
    build(parent, shadow = true) {
      for (const [m, list] of this.by) {
        const n = list.reduce((s, g) => s + g.attributes.position.count, 0), out = new THREE.BufferGeometry();
        for (const [name, size] of [["position", 3], ["normal", 3], ["uv", 2]]) {
          const a = new Float32Array(n * size); let o = 0;
          for (const g of list) { a.set(g.attributes[name].array, o); o += g.attributes[name].array.length; g.deleteAttribute(name); }
          out.setAttribute(name, new THREE.BufferAttribute(a, size));
        }
        const mesh = new THREE.Mesh(out, m);
        mesh.castShadow = shadow; mesh.receiveShadow = true; mesh.userData.os = false;
        parent.add(mesh);
      }
    }
  }

  /** `cabinet`: where the electric cabinet is, from the frame. */
  function build(scene, cabinet) {
    const mat = (color, rough = 0.6, metal = 0, more = {}) => new THREE.MeshStandardMaterial({ color: tint(color), roughness: rough, metalness: metal, ...more });
    const M = {
      floor: finish(mat(0xb4bab8, 0.62, 0), "concrete"), steel: finish(mat(0xbfc4c6, 0.38, 0.9), "brushed"), dark: finish(mat(0x333c42, 0.6, 0), "cast"), zinc: finish(mat(0xc9ced0, 0.42, 0.75), "brushed"),
      cabinet: finish(mat(0xcdd1ce, 0.5, 0), "paint"), blue: finish(mat(0x3a6276, 0.5, 0), "paint"), yellow: mat(0xe5bf1d, 0.6), black: finish(mat(0x25292c, 0.65), "rubber"), red: mat(0xb92c20, 0.45),
      rubber: finish(mat(0x2b2f31, 0.9), "rubber"), green: mat(0x2e8b57, 0.5), fluid: mat(0xdcebe4, 0.08, 0, { transparent: true, opacity: 0.88 }),
    };
    layers(Object.values(M).filter((m) => !m.transparent));
    const g = new THREE.Group(); scene.add(g);
    const b = new Batch();
    // A plain room, closed all round: behind every pixel there is something. Its walls are seen
    // from inside only, and they are painted, not lit: they cost next to nothing.
    const { half: S, high: H } = ROOM;
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(2 * S, 2 * S), M.floor); ground.position.z = FLOOR; ground.receiveShadow = true; g.add(ground);
    if (typeof document !== "undefined") {
      const wall = painted(1024, 512, (d, w, h) => {
        const y = (z) => h * (1 - z / H);
        d.fillStyle = "#c8cfcd"; d.fillRect(0, 0, w, h);
        d.fillStyle = "#a9b5b7"; d.fillRect(0, y(1250), w, h);
        d.fillStyle = "#e6eae8"; d.fillRect(0, y(1290), w, 5);
        d.fillStyle = "#707d82"; d.fillRect(0, y(130), w, h);
        d.fillStyle = "rgba(60,72,76,0.16)"; for (let i = 1; i < 6; ++i) d.fillRect(w * i / 6 - 1, 0, 2, y(1290));      // joints of the panels
        shadeEdges(d, w, h, 0.2, 0.16, 0.14);
      });
      const ceiling = painted(512, 512, (d, w, h) => {
        d.fillStyle = "#bcc4c2"; d.fillRect(0, 0, w, h); shadeEdges(d, w, h, 0.18, 0.18, 0.18);
        d.fillStyle = "#ffffff"; for (const x of [-1500, 0, 1500]) d.fillRect((x + S - 160) / (2 * S) * w, h * 0.22, 320 / (2 * S) * w, h * 0.56);      // where the metal mirrors them
      });
      const side = new THREE.PlaneGeometry(2 * S, H).rotateX(TAU / 4);      // it faces -Y
      for (let k = 0; k < 4; ++k) { const m = new THREE.Mesh(side, wall); m.rotation.z = k * TAU / 4; m.position.set(-Math.sin(k * TAU / 4) * S, Math.cos(k * TAU / 4) * S, FLOOR + H / 2); m.userData.os = false; g.add(m); }
      const top = new THREE.Mesh(new THREE.PlaneGeometry(2 * S, 2 * S).rotateX(TAU / 2), ceiling); top.position.z = FLOOR + H; top.userData.os = false; g.add(top);
    }

    // In the electric cabinet (scripts/mill_plates.py): two rows of drives behind the left
    // door, one behind the right, below it the 24 V supply and the EtherCAT terminals.
    const { x: X, door: D, y: [, front], z: [z0, z1], plate, rows: [HIGH, LOW] } = cabinet, leds = [];
    const slot = (n) => { const right = n > 5, k = n % 3; return [right ? D + 8 + k * 74 : -X + 14 + k * 74, n > 2 && !right ? LOW : HIGH]; };
    for (let i = 0; i < 9; ++i) {                              // the emulated drives, in bus order
      const [x, z] = slot(i), y = plate + 150;
      b.box(M.black, x, plate, z, x + 66, y, z + 190); b.box(M.red, x + 5, y, z + 162, x + 61, y + 3, z + 182);
      for (let k = 0; k < 7; ++k) b.box(M.dark, x + 7, y, z + 14 + k * 12, x + 59, y + 4, z + 20 + k * 12);
      const led = new THREE.Mesh(new THREE.SphereGeometry(5.5, 12, 8), new THREE.MeshBasicMaterial({ color: tint(0x444444) })); led.position.set(x + 33, y + 3, z + 140); g.add(led); leds.push(led);
      if (i % 3 < 2) b.pipe(M.green, 3, [[x + 36, y, z + 118], [x + 48, y + 14, z + 104], [x + 92, y + 14, z + 104], [x + 104, y, z + 118]], 12);
      b.pipe(M.black, 6, [[x + 33, y - 30, z], [x + 33, y - 40, z - 14], [x + 33, plate + 40, z - 26]], 8);
    }
    for (const s of [-1, 1]) for (const z of [HIGH - 40, LOW - 33]) { const [a, e] = s < 0 ? [-X + 12, -D] : [D, X - 12]; b.box(M.zinc, a, plate, z, e, plate + 50, z + 28); }
    b.box(M.zinc, D + 8, plate, LOW, D + 84, plate + 120, LOW + 155); b.box(M.dark, D + 14, plate + 120, LOW + 15, D + 78, plate + 122, LOW + 85);   // 24 V
    for (let i = 0; i < 11; ++i) { const x = D + 94 + i * 12.5; b.box(i % 6 === 5 ? M.yellow : M.cabinet, x, plate, LOW + 25, x + 11.5, plate + 70, LOW + 125); b.box(M.green, x + 2, plate + 70, LOW + 105, x + 9, plate + 72, LOW + 115); }
    b.box(M.black, -112, front, z1 - 286, 112, front + 58, z1 - 46);                          // cooler on the panel in the middle
    for (let k = 0; k < 12; ++k) b.box(M.dark, -96, front + 58, z1 - 276 + k * 18, 96, front + 61, z1 - 266 + k * 18);
    b.box(M.yellow, -28, front, z1 - 34, 28, front + 3, z1 - 4); b.box(M.red, -9, front + 3, z1 - 27, 9, front + 24, z1 - 11);          // main switch
    for (const x of [-250, 250]) b.pipe(M.black, 20, [[x, 780, z0 + 4], [x, 780, z0 - 40], [x * 1.04, 745, z0 - 80], [x * 1.06, 702, z0 - 84]], 20);   // cables into the base

    // Coolant: the conveyor's trough drains into a tank behind the machine, which also
    // catches what drips from the magazine. A pump, and the hose up to the bridge.
    for (const y of [715, 1295]) b.box(M.blue, -451, y, FLOOR + 1, 451, y + 15, FLOOR + 112);
    for (const x of [-451, 436]) b.box(M.blue, x, 715, FLOOR + 1, x + 15, 1310, FLOOR + 112);
    // The bin for the chips, under the end of the conveyor.
    const B = [-300, 1320, 300, 1825];
    b.box(M.blue, B[0], B[1], FLOOR + 50, B[2], B[3], FLOOR + 58);
    for (const y of [B[1], B[3] - 6]) b.box(M.blue, B[0], y, FLOOR + 58, B[2], y + 6, FLOOR + 560);
    for (const x of [B[0], B[2] - 6]) b.box(M.blue, x, B[1], FLOOR + 58, x + 6, B[3], FLOOR + 560);
    for (const x of [-255, 255]) for (const y of [B[1] + 50, B[3] - 50]) { b.rod(M.rubber, 24, x, y, FLOOR, FLOOR + 40, 24, 20); b.rod(M.steel, 30, x, y, FLOOR + 40, FLOOR + 50); }
    const level = new THREE.Mesh(new THREE.BoxGeometry(872, 565, 60), M.fluid); level.position.set(0, 1012, FLOOR + 40); g.add(level);
    b.rod(M.steel, 46, 370, 1225, FLOOR + 30, FLOOR + 190); b.rod(M.blue, 40, 370, 1225, FLOOR + 190, FLOOR + 310); b.rod(M.dark, 43, 370, 1225, FLOOR + 310, FLOOR + 325);
    b.pipe(M.black, 13, [[410, 1225, FLOOR + 160], [480, 1180, FLOOR + 170], [482, 900, -520], [460, 745, -380], [420, 720, -200], [406, 716, 0], [388, 690, 250]], 60);

    // Signal tower on the machine: red alarm, yellow held, green running, white mist of work.
    const tower = new THREE.Group(); tower.position.set(-325, 660, 334); g.add(tower);
    const tb = new Batch(); tb.rod(M.steel, 9, 0, 0, 0, 260); tb.rod(M.dark, 30, 0, 0, 255, 275); tb.rod(M.dark, 30, 0, 0, 455, 470); tb.build(tower);
    const lamps = [0x1fae5b, 0xe9b01e, 0xe03021].map((color, i) => {
      const m = new THREE.MeshStandardMaterial({ color: tint(color), emissive: tint(color), emissiveIntensity: 0, roughness: 0.25, transparent: true, opacity: 0.85 });
      const o = new THREE.Mesh(new THREE.CylinderGeometry(28, 28, 56, 28).rotateX(TAU / 4), m); o.position.z = 305 + i * 60; o.castShadow = true; tower.add(o); return m;
    });
    b.build(g);

    return {
      group: g, tank: level, tower,
      /** Lamps and tank, from miniOS's state. */
      update(s, now, running) {
        const names = ["x", "y", "y2", "z", "a", "c", "s", "chain", "arm"];
        names.forEach((a, i) => { const c = s["cia_" + a]; leds[i].material.color.setHex(!s.mains ? 0x333333 : c === 7 ? 0xff3322 : c === 4 ? 0x33ff77 : now % 1000 < 500 ? 0xffbb33 : 0x553c10).convertSRGBToLinear(); });
        const bad = !!s.estop || s.program_state === 7, wait = !bad && (!!s.hold || !running);
        lamps[2].emissiveIntensity = s.mains && bad ? (now % 800 < 400 ? 1.4 : 0.2) : 0;
        lamps[1].emissiveIntensity = s.mains && wait ? 1.1 : 0; lamps[0].emissiveIntensity = s.mains && running && !bad && !s.hold ? 1.2 : 0;
        level.position.z = FLOOR + 40 - (s.coolant & 1 ? 9 : 0) + (s.coolant & 1 ? Math.sin(now / 160) : 0);
      },
    };
  }

  /** Light for a WebGL renderer: a sun with sharp shadows, what comes back from the floor,
   *  and `reflect`: a picture of an even, bright room with long lamps for the metal to mirror. */
  function light(renderer, scene) {
    scene.add(new THREE.HemisphereLight(tint(0xf3f7ff), tint(0x9aa09a), 0.05));
    const sun = new THREE.DirectionalLight(tint(0xfff4e2), 3.0);
    sun.position.set(-1100, -1700, 2100);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1500, right: 1500, top: 1700, bottom: -1500, near: 200, far: 5600 });
    sun.shadow.bias = -0.0005; sun.shadow.normalBias = 1.5;
    scene.add(sun);
    return sun;
  }
  function reflect(renderer, scene) {
    const room = new THREE.Scene(), glow = (v, k) => { const m = new THREE.MeshBasicMaterial({ color: tint(v), side: THREE.DoubleSide }); m.color.multiplyScalar(k); return m; };
    const wall = glow(0xc3c8c6, 0.85), under = glow(0xaab0ad, 0.55), over = glow(0xe6e9e8, 1.1);
    room.add(new THREE.Mesh(new THREE.BoxGeometry(6400, 6400, 3600).translate(0, 0, FLOOR + 1800), [wall, wall, wall, wall, over, under]));
    const lamp = glow(0xffffff, 9), dark = glow(0x59615f, 0.6);
    const panel = (w, h, d, x, y, z, m) => { const p = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), m); p.position.set(x, y, z); room.add(p); };
    for (const x of [-1500, 0, 1500]) panel(420, 3600, 20, x, 0, 2700, lamp);              // three long lamps above
    panel(20, 900, 2200, -3000, -1800, 700, glow(0xffffff, 5)); panel(1100, 20, 1900, 2000, -3000, 700, glow(0xffffff, 4));
    for (const x of [-3100, 3100]) panel(30, 5600, 260, x, 0, FLOOR + 130, dark);          // something dark low down, or metal has no edges
    const cube = new THREE.WebGLCubeRenderTarget(256, { type: THREE.HalfFloatType, format: THREE.RGBAFormat }), pm = new THREE.PMREMGenerator(renderer), tone = renderer.toneMapping;
    renderer.toneMapping = THREE.NoToneMapping;
    new THREE.CubeCamera(10, 12000, cube).update(renderer, room);
    renderer.toneMapping = tone;
    scene.environment = pm.fromCubemap(cube.texture).texture;
    pm.dispose(); cube.dispose();
  }
  /** Keeps the eye inside the room, and above its floor. */
  function inside(p) {
    const s = ROOM.half - 150;
    p.set(Math.max(-s, Math.min(s, p.x)), Math.max(-s, Math.min(s, p.y)), Math.max(FLOOR + 60, Math.min(FLOOR + ROOM.high - 150, p.z)));
    return p;
  }
  return { build, light, reflect, inside, Batch };
})(typeof SimSurface !== "undefined" ? SimSurface : require("./sim_surface.js"));
if (typeof module !== "undefined") module.exports = SimShop;
