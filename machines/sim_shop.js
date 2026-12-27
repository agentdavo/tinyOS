// SPDX-License-Identifier: MIT OR Apache-2.0
// The workshop round the browser machine: floor, walls, lamps, electric cabinet,
// coolant tank, tool trolley and bench. Scenery, except for three things that show
// the machine's state: the lamps of the drives in the cabinet, the signal tower and
// the level in the tank. miniOS does not draw any of it.
"use strict";

const SimShop = (() => {
  const TAU = Math.PI * 2, FLOOR = -700;

  function rng(seed) { return () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }; }

  /** Pictures drawn once: concrete, a wall, brushed metal. */
  function texture(w, h, draw, rx = 1, ry = 1) {
    if (typeof document === "undefined") return null;
    const c = document.createElement("canvas"); c.width = w; c.height = h;
    draw(c.getContext("2d"), w, h, rng(11));
    const t = new THREE.CanvasTexture(c);
    t.encoding = THREE.sRGBEncoding; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(rx, ry); t.anisotropy = 8;
    return t;
  }
  const concrete = (x, w, h, r) => {
    x.fillStyle = "#b9bfba"; x.fillRect(0, 0, w, h);
    for (let i = 0; i < 9000; ++i) { x.fillStyle = `rgba(${r() < 0.5 ? "40,48,46" : "255,255,255"},${0.02 + r() * 0.05})`; const s = 1 + r() * 5; x.fillRect(r() * w, r() * h, s, s); }
    for (let i = 0; i < 16; ++i) { const g = x.createRadialGradient(0, 0, 0, 0, 0, 90); g.addColorStop(0, "rgba(60,66,62,.10)"); g.addColorStop(1, "rgba(60,66,62,0)"); x.save(); x.translate(r() * w, r() * h); x.fillStyle = g; x.fillRect(-90, -90, 180, 180); x.restore(); }
    x.strokeStyle = "rgba(50,56,54,.55)"; x.lineWidth = 3; x.strokeRect(0, 0, w, h);
  };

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

  function build(scene) {
    const mat = (color, rough = 0.6, metal = 0, more = {}) => new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal, ...more });
    const M = {
      floor: mat(0xffffff, 0.82, 0, { map: texture(1024, 1024, concrete, 9, 9) }), wall: mat(0xd9dedb, 0.9), dado: mat(0x5c757d, 0.8),
      steel: mat(0xa9b0b3, 0.35, 0.75), dark: mat(0x2b343a, 0.6, 0.2), cabinet: mat(0xc7ccc9, 0.55, 0.15), blue: mat(0x35596a, 0.5, 0.1), yellow: mat(0xe5bf1d, 0.6),
      black: mat(0x1b1f22, 0.7), red: mat(0xb92c20, 0.45), wood: mat(0xa8855c, 0.75), rubber: mat(0x25292b, 0.95), copper: mat(0xb4713d, 0.35, 0.7), green: mat(0x2e8b57, 0.5),
      glass: mat(0xbfd6de, 0.08, 0, { transparent: true, opacity: 0.5 }), lamp: new THREE.MeshBasicMaterial({ color: 0xfffdf4 }), sky: new THREE.MeshBasicMaterial({ color: 0xd5e6ef }),
      fluid: mat(0xdcebe4, 0.08, 0, { transparent: true, opacity: 0.88 }),
    };
    const g = new THREE.Group(); scene.add(g);
    const b = new Batch(), lit = new Batch();
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(9000, 9000), M.floor); ground.position.z = FLOOR; ground.receiveShadow = true; g.add(ground);

    // Lines on the floor round the machine, and a mat where the operator stands.
    for (const [x0, y0, x1, y1] of [[-1500, -1500, 1500, -1440], [-1500, 1990, 1500, 2050], [-1500, -1440, -1440, 1990], [1440, -1440, 1500, 1990]]) lit.box(M.yellow, x0, y0, FLOOR, x1, y1, FLOOR + 1.2);
    lit.box(M.rubber, 150, -1330, FLOOR, 1050, -760, FLOOR + 12);
    for (let i = 0; i < 17; ++i) lit.box(M.dark, 170 + i * 52, -1320, FLOOR + 12, 190 + i * 52, -770, FLOOR + 14);

    // Walls with windows, columns, a cable tray and lamps.
    const back = 2900, left = -2900, top = 2500;
    b.box(M.wall, left, back, FLOOR, 3600, back + 60, top); b.box(M.wall, left - 60, -2200, FLOOR, left, back, top);
    b.box(M.dado, left, back - 6, FLOOR, 3600, back, 300); b.box(M.dado, left, -2200, FLOOR, left + 6, back, 300);
    for (let i = 0; i < 4; ++i) {
      const x = -2150 + i * 1450;
      lit.box(M.sky, x, back - 5, 700, x + 1000, back - 2, 1900);
      for (const [x0, z0, x1, z1] of [[-30, 670, 0, 1930], [1000, 670, 1030, 1930], [0, 670, 1000, 700], [0, 1900, 1000, 1930], [485, 700, 515, 1900], [0, 1285, 1000, 1315]]) b.box(M.steel, x + x0, back - 24, z0, x + x1, back, z1);
    }
    for (const x of [-2650, -400, 1050, 2500]) { b.box(M.blue, x - 70, back - 170, FLOOR, x + 70, back, top); b.box(M.blue, x - 110, back - 210, FLOOR, x + 110, back, FLOOR + 30); }
    b.box(M.steel, left, back - 330, 2120, 3600, back - 180, 2130); for (const y of [-330, -186]) b.box(M.steel, left, back + y, 2130, 3600, back + y + 6, 2190);
    for (let i = 0; i < 5; ++i) b.pipe(M.black, 11, [[left, back - 300 + i * 25, 2143], [0, back - 298 + i * 25, 2143 + (i % 2) * 6], [3600, back - 300 + i * 25, 2143]], 4);
    for (const x of [-1300, 200, 1700]) for (const y of [-300, 1500]) { b.box(M.steel, x - 620, y - 80, 2330, x + 620, y + 80, 2380); lit.box(M.lamp, x - 600, y - 60, 2322, x + 600, y + 60, 2330); }

    // Electric cabinet: door open, one module for each drive, the terminals below.
    const cab = [-1330, 380], leds = [];
    b.box(M.cabinet, cab[0] - 230, cab[1] - 420, FLOOR + 90, cab[0] - 200, cab[1] + 420, 1150);
    b.box(M.cabinet, cab[0] - 230, cab[1] - 450, FLOOR + 90, cab[0] + 170, cab[1] - 420, 1150); b.box(M.cabinet, cab[0] - 230, cab[1] + 420, FLOOR + 90, cab[0] + 170, cab[1] + 450, 1150);
    b.box(M.cabinet, cab[0] - 230, cab[1] - 450, 1150, cab[0] + 170, cab[1] + 450, 1180); b.box(M.dark, cab[0] - 220, cab[1] - 440, FLOOR, cab[0] + 160, cab[1] + 440, FLOOR + 90);
    b.box(M.cabinet, cab[0] + 170, cab[1] + 450, FLOOR + 100, cab[0] + 1040, cab[1] + 475, 1170);
    b.box(M.yellow, cab[0] + 560, cab[1] + 446, 640, cab[0] + 660, cab[1] + 450, 730);
    for (let i = 0; i < 9; ++i) {                              // the emulated drives, in bus order
      const y = cab[1] - 372 + i * 82;
      b.box(M.black, cab[0] - 200, y, 560, cab[0] - 40, y + 70, 860); b.box(M.red, cab[0] - 40, y + 6, 800, cab[0] - 36, y + 64, 830);
      for (let k = 0; k < 9; ++k) b.box(M.dark, cab[0] - 40, y + 8, 580 + k * 17, cab[0] - 34, y + 62, 586 + k * 17);
      const led = new THREE.Mesh(new THREE.SphereGeometry(6, 12, 8), new THREE.MeshBasicMaterial({ color: 0x444444 })); led.position.set(cab[0] - 35, y + 35, 772); g.add(led); leds.push(led);
      if (i < 8) b.pipe(M.green, 3.5, [[cab[0] - 38, y + 30, 745], [cab[0] - 5, y + 50, 722], [cab[0] - 5, y + 92, 722], [cab[0] - 38, y + 112, 745]], 12);
      b.pipe(M.black, 8, [[cab[0] - 110, y + 35, 560], [cab[0] - 100, y + 35, 480], [cab[0] - 110, y + 30, 400]], 8);
    }
    for (const z of [905, 385, 130]) b.box(M.steel, cab[0] - 200, cab[1] - 400, z, cab[0] - 150, cab[1] + 400, z + 45);
    for (let i = 0; i < 18; ++i) { b.box(i % 6 === 5 ? M.yellow : M.cabinet, cab[0] - 190, cab[1] - 380 + i * 24, 265, cab[0] - 105, cab[1] - 358 + i * 24, 365); b.box(M.green, cab[0] - 105, cab[1] - 376 + i * 24, 340, cab[0] - 103, cab[1] - 362 + i * 24, 350); }
    b.box(M.black, cab[0] - 200, cab[1] + 120, 150, cab[0] - 60, cab[1] + 390, 370); b.box(M.dark, cab[0] - 200, cab[1] - 380, -150, cab[0] - 20, cab[1] + 380, 90);
    b.pipe(M.black, 26, [[cab[0] + 100, cab[1] - 100, FLOOR + 40], [-900, 300, FLOOR + 30], [-640, 500, FLOOR + 30], [-362, 560, -560]], 30);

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
    b.pipe(M.black, 13, [[410, 1225, FLOOR + 160], [475, 1180, FLOOR + 190], [480, 900, -400], [430, 745, -250], [395, 715, -50], [385, 680, 250]], 60);
    // Tool trolley with C3 holders, a bench with a vice, an extinguisher.
    const T = [1900, 900];
    b.box(M.blue, T[0], T[1], FLOOR + 110, T[0] + 460, T[1] + 700, 130); for (let i = 0; i < 4; ++i) { b.box(M.steel, T[0] - 8, T[1] + 40, FLOOR + 270 + i * 160, T[0], T[1] + 660, FLOOR + 285 + i * 160); b.box(M.dark, T[0] - 2, T[1] + 12, FLOOR + 296 + i * 160, T[0], T[1] + 688, FLOOR + 299 + i * 160); }
    b.box(M.rubber, T[0] - 12, T[1] - 12, 130, T[0] + 472, T[1] + 712, 146);
    for (const x of [60, 400]) for (const y of [70, 630]) b.rod(M.black, 48, T[0] + x, T[1] + y, FLOOR, FLOOR + 96, 48, 20);
    for (let i = 0; i < 24; ++i) { const x = T[0] + 70 + (i % 4) * 105, y = T[1] + 80 + Math.floor(i / 4) * 108; b.rod(M.steel, 16, x, y, 146, 161); b.rod(M.steel, 11 - (i % 3) * 2, x, y, 161, 200 + (i * 37) % 60); b.rod(i % 5 ? M.steel : M.copper, 4 + (i * 7) % 6, x, y, 200 + (i * 37) % 60, 250 + (i * 53) % 60); }
    b.box(M.wood, -2700, 1700, 120, -1900, 2850, 170); for (const x of [-2660, -1960]) for (const y of [1740, 2790]) b.box(M.dark, x, y, FLOOR, x + 50, y + 50, 120); b.box(M.steel, -2700, 1700, -350, -1900, 2850, -330);
    b.box(M.blue, -2100, 2000, 170, -1880, 2140, 260); b.box(M.steel, -2110, 1985, 245, -1870, 2003, 300); b.box(M.steel, -2110, 2110, 245, -1870, 2128, 300); b.pipe(M.steel, 7, [[-1990, 1900, 235], [-1990, 1950, 235], [-1990, 1985, 235]], 3);
    for (let i = 0; i < 6; ++i) b.box([M.red, M.cabinet, M.blue][i % 3], -2660 + (i % 2) * 210, 2250 + Math.floor(i / 2) * 170, 170, -2480 + (i % 2) * 210, 2390 + Math.floor(i / 2) * 170, 260 + (i * 31) % 60);
    b.rod(M.red, 80, -2800, 1200, FLOOR + 250, FLOOR + 700); b.rod(M.dark, 26, -2800, 1200, FLOOR + 700, FLOOR + 770);

    // Signal tower on the machine: red alarm, yellow held, green running, white mist of work.
    const tower = new THREE.Group(); tower.position.set(-325, 660, 334); g.add(tower);
    const tb = new Batch(); tb.rod(M.steel, 9, 0, 0, 0, 260); tb.rod(M.dark, 30, 0, 0, 255, 275); tb.rod(M.dark, 30, 0, 0, 455, 470); tb.build(tower);
    const lamps = [0x1fae5b, 0xe9b01e, 0xe03021].map((color, i) => {
      const m = new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0, roughness: 0.25, transparent: true, opacity: 0.85 });
      const o = new THREE.Mesh(new THREE.CylinderGeometry(28, 28, 56, 28).rotateX(TAU / 4), m); o.position.z = 305 + i * 60; tower.add(o); return m;
    });
    b.build(g); lit.build(g, false);

    return {
      group: g, tank: level,
      /** Lamps and tank, from miniOS's state. */
      update(s, now, running) {
        const names = ["x", "y", "y2", "z", "a", "c", "s", "chain", "arm"];
        names.forEach((a, i) => { const c = s["cia_" + a]; leds[i].material.color.setHex(!s.mains ? 0x333333 : c === 7 ? 0xff3322 : c === 4 ? 0x33ff77 : now % 1000 < 500 ? 0xffbb33 : 0x553c10); });
        const bad = !!s.estop || s.program_state === 7, wait = !bad && (!!s.hold || !running);
        lamps[2].emissiveIntensity = s.mains && bad ? (now % 800 < 400 ? 1.4 : 0.2) : 0;
        lamps[1].emissiveIntensity = s.mains && wait ? 1.1 : 0; lamps[0].emissiveIntensity = s.mains && running && !bad && !s.hold ? 1.2 : 0;
        level.position.z = FLOOR + 40 - (s.coolant & 1 ? 9 : 0) + (s.coolant & 1 ? Math.sin(now / 160) : 0);
      },
    };
  }

  /** Light for a WebGL renderer: soft reflections of the lamps and windows, a sun
   *  with sharp shadows. */
  function light(renderer, scene) {
    const room = new THREE.Scene(); room.background = new THREE.Color(0x4a5254);
    const panel = (w, h, x, y, z, k) => { const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ color: new THREE.Color(k, k, k * 0.97), side: THREE.DoubleSide })); m.position.set(x, y, z); m.lookAt(0, 0, 0); room.add(m); };
    for (const x of [-6, 0, 6]) for (const y of [-4, 4]) panel(5, 0.8, x, y, 9, 4);
    for (let i = 0; i < 4; ++i) panel(3, 4, -7 + i * 4.6, 12, 4, 1.6);
    panel(40, 40, 0, 0, -9, 0.2);
    const pm = new THREE.PMREMGenerator(renderer);
    scene.environment = pm.fromScene(room, 0.03).texture;
    pm.dispose();
    scene.add(new THREE.HemisphereLight(0xffffff, 0x8b948d, 0.06));
    const sun = new THREE.DirectionalLight(0xfff6e8, 1.8);
    sun.position.set(-1100, -1700, 2100);
    sun.castShadow = true;
    sun.shadow.mapSize.set(4096, 4096);
    Object.assign(sun.shadow.camera, { left: -1500, right: 1500, top: 1700, bottom: -1500, near: 200, far: 5600 });
    sun.shadow.bias = -0.0005; sun.shadow.normalBias = 0.8;
    scene.add(sun);
    return sun;
  }
  return { build, light, Batch };
})();
if (typeof module !== "undefined") module.exports = SimShop;
