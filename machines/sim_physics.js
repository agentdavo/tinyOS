// SPDX-License-Identifier: MIT OR Apache-2.0
// What happens where the browser machine cuts: force, power, bending, heat, chips and
// coolant, all from the material the tool really removed. Textbook models, good for
// seeing cause and effect, not for choosing cutting data:
//   engagement : how deep and how wide the cutter stands in the work, from the volume and
//                the place of what it has just cut
//   force      : each tooth is followed through one pitch, slice by slice along the
//                helix; kc = kc1.1 / h^mc (Kienzle) with the chip as thick as it is there
//   bending    : the tool as a stepped beam in a spindle and a frame that give way as
//                scripts/mill_structure.py and mill_spindle.py have worked out
//   chatter    : the depth below which no speed chatters (Tlusty), from the same numbers
//   heat       : the edge after Cook, what goes into the work after Boothroyd; the tool is
//                one lump, the work is solved in 3D (sim_heat.js)
//   coolant    : drops from the nozzles, with gravity; they bounce, run and are flung off,
//                and cool the work where they wet it
// The load goes back to the emulated drives, so miniOS's panel shows it. Nothing here
// moves the tool: bending and growth are only reported.
"use strict";

const SimPhysics = ((Stock, Heat) => {
  const TAU = Math.PI * 2, G = 9810, AIR = 20;               // mm/s2, degrees C
  // kc1.1 N/mm2, mc, heat capacity J/(mm3 K), diffusivity mm2/s, growth 1/K, density g/mm3
  // kr, ka: force away from and along the axis for each N round it
  const MATERIAL = {
    aluminium: { name: "Aluminium 6082", kc: 700, mc: 0.25, kr: 0.3, ka: 0.1, cap: 2.43e-3, alpha: 69, grow: 23.4e-6, rho: 2.7e-3 },
    steel: { name: "Steel C45", kc: 1700, mc: 0.25, kr: 0.45, ka: 0.15, cap: 3.7e-3, alpha: 12, grow: 11.5e-6, rho: 7.85e-3 },
  };
  // Tecnotion QTR-A-160-25Z. Cold nominal catalogue, simulated peak
  // scaling and a deliberately lower planning limit. See C_MOTOR.md.
  const C_DRIVE = Object.freeze({ peak:14.2, continuous:9.6, plan:7, rpm:3000,
    inertia:.18, drag:2, ramp:250, flow:3, kt:.62, poles:36 });
  function cDuty(torque, rpm, drag=C_DRIVE.drag, flow=C_DRIVE.flow) {
    const m=C_DRIVE, speed=Math.abs(rpm), t=Math.abs(torque), w=speed*TAU/60;
    const current=t<=m.continuous ? t/m.kt : null;
    const loss=current===null ? null : 323*(t/m.continuous)**2;
    const bearing=drag*w;
    const rise=loss!==null && flow>0 ? (bearing+loss)*60/(4180*flow) : null;
    return { current, loss, bearing, rise, watts:t*w, hz:speed*m.poles/120,
      energy:.5*m.inertia*w*w, backEMF:38*speed/1000,
      status:flow<=0 ? "No flow" : speed>m.rpm ? "Overspeed" : t>=m.peak ? "At / above peak" :
        t>m.continuous ? "Transient only" : t>m.plan ? "Check duty" : "Within plan" };
  }
  const TEETH = { mill: 4, ball: 2, drill: 2, shell: 6 }, HELIX = Math.tan(35 / 360 * TAU), POINT = Math.sin(59 / 360 * TAU);
  // Keep the static and dynamic terms of the indexed fork-bed modal fit together.
  // Retain the simulator's own spindle. The panel separately reports PSC 40.
  const model = typeof ChassisData !== "undefined" ? ChassisData : require("./sim_response.js");
  const FRAME = model.frame, SWING = Math.min(model.peaks[0][1],model.peaks[1][1]), NOSE_K = { side: 85, along: 255 };
  const toothCount = held => held && held.item && held.solids?.[0] ?
    held.item.kind === "hob" ? 14 : held.item.teeth || TEETH[held.solids[0].shape] || (held.item.kind === "mill" ? 4 : 0) : 0;
  const CARBIDE = { E: 6e5, rho: 14.5e-6 }, STEEL = { E: 2.1e5, rho: 7.85e-6 }, DAMP = 0.03;      // N/mm2, kg/mm3
  const DROPS = 5000, CHIPS = 1400, NOZZLES = 8, NOSE = { r: 46.5, z: 23 };       // in the rim of the nose, above the spindle face

  /** The tool as a beam: how far N at its tip push it, mm/N, how fast it would swing, Hz,
   *  and how much it takes to swing it, N/mm. `long`: from the tip to the face. */
  function beam(held) {
    const long = held.gauge + (held.slack || 0);
    let flex = 0, kg = 0, at = 0;
    const parts = held.solids.filter((c) => c.from < long - 0.01).map((c) => ({ from: Math.max(0, c.from), to: Math.min(long, c.to), r: c.cuts && c.shape !== "shell" ? 0.8 * c.r : c.r, m: c.r < 12 && c.shape !== "shell" ? CARBIDE : STEEL })).sort((a, b) => a.from - b.from);
    for (const c of parts) {
      const from = Math.max(at, c.from);
      if (c.to <= from) continue;
      if (from > at) flex += (from ** 3 - at ** 3) / (3 * STEEL.E * Math.PI * c.r ** 4 / 4);   // an insert head: as stout as what holds it
      flex += (c.to ** 3 - from ** 3) / (3 * c.m.E * Math.PI * c.r ** 4 / 4);
      kg += c.m.rho * Math.PI * c.r ** 2 * (c.to - from) * (1 - (from + c.to) / 2 / long) ** 2;
      at = c.to;
    }
    const k = 1 / flex;
    return { flex, hz: Math.sqrt(k * 1000 / Math.max(kg, 1e-4)) / TAU, swing: 2 * k * DAMP * (1 + DAMP) };
  }

  /** The teeth of a cutter in a strip of the work. Across the feed the strip goes from
   *  y0 to y1, plus to the left; `ap` deep, `fz` for each tooth, `way` 1 for M3. Forces on
   *  the tool in the feed, to its left and up its axis, N; the middle of one pitch, and
   *  the most. */
  function teeth(m, R, z, ap, fz, y0, y1, way) {
    const a0 = Math.asin(Math.max(-1, Math.min(1, y0 / R))), a1 = Math.asin(Math.max(-1, Math.min(1, y1 / R)));
    const SLICES = 6, TURNS = 16, pitch = TAU / z, b = ap / SLICES, out = { f: 0, l: 0, u: 0, round: 0, most: 0, h: 0, busy: 0 };
    let chips = 0;
    for (let t = 0; t < TURNS; ++t) {
      let f = 0, l = 0, u = 0, round = 0;
      for (let k = 0; k < z; ++k) for (let q = 0; q < SLICES; ++q) {
        let a = (t / TURNS + k) * pitch - (q + 0.5) * b * HELIX / R;
        a -= Math.round(a / TAU) * TAU;
        if (a <= a0 || a >= a1) continue;
        const h = Math.max(0.003, fz * Math.cos(a)), T = m.kc * Math.pow(h, -m.mc) * b * h, N = m.kr * T, s = Math.sin(a), c = Math.cos(a);
        f += -way * T * s - N * c; l += way * T * c - N * s; u += m.ka * T; round += T;
        out.h += h; ++chips;
      }
      out.f += f / TURNS; out.l += l / TURNS; out.u += u / TURNS; out.round += round / TURNS;
      out.most = Math.max(out.most, Math.hypot(f, l, u));
    }
    out.h = chips ? out.h / chips : fz; out.busy = z * (a1 - a0) / TAU;
    return out;
  }

  /** Numbers alone; needs no picture. `heat`: the solver for the work. */
  class Cutting {
    constructor(heat) {
      this.material = "aluminium";
      this.n = Stock.FIELD;
      this.heat = heat || new Heat.Cpu();
      this.wet = new Float32Array(this.n * this.n);
      this.tool = 0; this.toolNo = 0; this.seen = 0; this.block = null; this.rate = 0; this.deep = 0; this.off = 0; this.chipVolume = 0; this.energy = 0; this.intoWork = 0; this.speed = 0; this.along = 0; this.looked = 0;
      this.way = [1, 0, 0];
      this.out = { rate: 0, power: 0, torque: 0, force: 0, peak: 0, bend: 0, limit: 0, ap: 0, ae: 0, h: 0, edge: AIR, chip: AIR, share: 0, tool: AIR, work: AIR, hot: AIR, grow: 0, vc: 0, f: [0, 0, 0], onTable: false };
    }
    begin(block) {
      this.block = block; this.made = this.material; this.seen = block.removed; this.wet.fill(0); this.chipVolume = 0; this.energy = 0; this.intoWork = 0; this.rate = 0;
      if (block.taken) block.taken();
      this.heat.reset(block, MATERIAL[this.material]); this.looked = 0; this.shape = block.size;
    }
    /** After each step of the machine. `tip`: pose() of the mill; `held`: its tool. */
    step(dt, s, block, held, tip) {
      const m = MATERIAL[this.material], o = this.out, heat = this.heat;
      if (block !== this.block || block.removed < this.seen || this.made !== this.material || this.shape !== block.size) this.begin(block);
      if (s.tool_held !== this.toolNo) { this.toolNo = s.tool_held; this.tool = 0; this.last = null; this.rate = 0; this.bar = null; }
      const cut = block.removed - this.seen, soon = Math.min(1, dt / 0.04), at = tip ? tip.lathe.p : [0, 0, 0], was = this.last || at;     // mm3
      this.seen = block.removed; this.chipVolume += cut;
      const c = block.taken ? block.taken() : null;
      const speed = Math.hypot(at[0] - was[0], at[1] - was[1], at[2] - was[2]) / dt;
      this.last = at.slice();
      if (speed > 0.01) { const w = [0, 1, 2].map((i) => (at[i] - was[i]) / dt / speed); this.along += (Math.abs(w[0] * tip.lathe.u[0] + w[1] * tip.lathe.u[1] + w[2] * tip.lathe.u[2]) - this.along) * soon; this.way = w; }
      const turn = !!(held && held.edge && s.table_turning), rpm = Math.abs(turn ? s.table_rpm : s.spindle_rpm), way = (turn ? s.table_rpm : s.spindle_rpm) < 0 ? -1 : 1;
      if (this.rate === 0 && cut > 0) { this.speed = speed; this.deep = c && c.v ? c.d / c.v : 0; this.off = 0; }
      this.rate += (cut / dt - this.rate) * soon; this.speed += (speed - this.speed) * soon;
      if (this.rate < 0.01) this.rate = 0;
      const cutter = held && held.solids[0], item = held && held.item;
      // Where in front of the tool the metal was, plus to the left of its way.
      if (c && c.v > 0 && tip) {
        this.deep += (c.d / c.v - this.deep) * soon;
        const u = tip.u, p0 = this.lastWork || tip.p, d = [tip.p[0] - p0[0], tip.p[1] - p0[1]], L = Math.hypot(...d);
        if (L > 1e-5 && u[2] > 0.3) this.off += (((c.y / c.v - tip.p[1]) * d[0] - (c.x / c.v - tip.p[0]) * d[1]) / L - this.off) * soon;
      }
      if (tip) this.lastWork = tip.p.slice();
      let power = 0, torque = 0, force = 0, peak = 0, vc = 0, h = 0, ap = 0, ae = 0, limit = 0, share = 0, kc = m.kc, f = [0, 0, 0], source = null;
      if (this.rate > 0 && rpm > 1 && held && tip) {
        const u = tip.lathe.u, D = turn ? 2 * Math.hypot(at[0], at[1]) : 2 * cutter.r, turnsBy = Math.max(this.speed * 60 / rpm, 1e-4);        // mm for each turn
        const z = turn ? 1 : toothCount(held) || 4, w = this.way;
        const kinds = (v) => { kc = m.kc * Math.pow(v, -m.mc); power = kc * this.rate / 1000; torque = power / (rpm * TAU / 60); };
        this.bar = this.bar || beam(held);
        if (turn || item.kind === "skive") {
          h = Math.min(0.5, Math.max(0.01, turn ? turnsBy : turnsBy / z)); kinds(h);
          vc = Math.PI * Math.max(D, 1) * rpm / 60000 * (turn ? 1 : Math.sin(20 / 360 * TAU));               // a skiving cutter cuts by sliding
          force = power / Math.max(vc, 0.05); peak = force * Math.hypot(1, m.kr, m.ka); ap = this.rate / 1000 / vc / h;
          for (let i = 0; i < 3; ++i) f[i] = -w[i] * force * 0.7 + (i === 2 ? force * 0.3 : 0);
        } else if (this.along > 0.7 || cutter.shape === "drill") {
          h = Math.min(0.5, Math.max(0.005, turnsBy / z * POINT)); kinds(h); vc = Math.PI * D * rpm / 60000;
          force = peak = 0.5 * kc * D / 2 * turnsBy * POINT;                       // thrust, up the axis
          ap = D / 2; ae = D; f = u.map((v) => v * force);
        } else {
          const R = cutter.shape === "ball" && this.deep < cutter.r ? Math.sqrt(Math.max(0.01, this.deep * (2 * cutter.r - this.deep))) : cutter.r, vf = Math.max(this.speed, 0.01);
          ap = Math.max(0.01, Math.min(this.deep, cutter.to - cutter.from)); ae = Math.min(2 * R, this.rate / (ap * vf));
          const y = Math.max(-R + ae / 2, Math.min(R - ae / 2, this.off)), t = teeth(m, R, z, ap, vf * 60 / rpm / z, y - ae / 2, y + ae / 2, way);
          h = t.h; vc = Math.PI * 2 * R * rpm / 60000; peak = t.most; force = Math.hypot(t.f, t.l, t.u); torque = t.round * R / 1000; power = torque * rpm * TAU / 60;
          kc = power / this.rate * 1000;
          // Out of the feed, its left and the axis into the frame of the machine.
          const left = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
          for (let i = 0; i < 3; ++i) f[i] = w[i] * t.f + left[i] * t.l + u[i] * t.u;
          const need = kc * Math.max(1, t.busy) * 0.35;                             // N/mm2 that come back for each mm it swings
          limit = Math.min(this.bar.swing, SWING * 1000) / need;
        }
        // Heat. How much of it the work keeps depends on how fast the edge runs away from it.
        const run = vc * 1000 * h / m.alpha, away = run * 0.47;
        share = 0.75 * Math.max(0.03, Math.min(0.45, away < 10 ? 0.5 - 0.35 * Math.log10(Math.max(away, 0.1)) : 0.3 - 0.15 * Math.log10(away)));
        const warm = kc * 1e-3 / m.cap, wash = s.coolant & 1 ? 0.8 : s.coolant & 2 ? 0.9 : 1;
        o.edge = AIR + 0.4 * warm * Math.cbrt(Math.max(run, 0.1)) * wash; o.chip = AIR + (0.9 - share) * warm;
        const joules = power * share * dt, zp = tip.p[2], lo = c && c.v ? c.lo : zp, hi = c && c.v ? c.hi : zp + 1, e = heat.cell;
        const ring = turn || block.gear, r = ring ? Math.hypot(tip.p[0], tip.p[1]) + (block.gear ? (block.part(item.teeth || 1) || block).ring ? cutter.r : -cutter.r : 0) : 0;
        source = heat.source(ring ? { x: 0, y: 0, z0: Math.min(lo, zp) - heat.high, z1: hi + 0.01, r0: Math.max(0, r - e), r1: r + e }
          : { x: c && c.v ? c.x / c.v : tip.p[0], y: c && c.v ? c.y / c.v : tip.p[1], z0: lo - heat.high, z1: hi + 0.01, r0: 0, r1: Math.max(1.3 * e, Math.min(ae / 2 + e, cutter.r + e)) }, joules);
        if (source) this.intoWork += joules;
      }
      const flood = !!(s.coolant & 1), mist = !!(s.coolant & 2);
      this.looked -= dt;
      if (this.looked <= 0 && !heat.asleep) { this.looked = 0.016; heat.survey(this.wet, this.n); }
      heat.add(dt, source, mist ? 2e-4 : 2.5e-5, 8e-3);
      this.tool += (power * 0.10 - this.tool * (flood ? 1.6 : mist ? 0.55 : 0.17)) * dt / 5;               // W/K, tool and holder
      this.energy += power * dt;
      this.dry = (this.dry || 0) + dt;
      if (this.dry > 0.1) { const k = Math.exp(-this.dry / (s.table_turning ? 1.2 : 25)); for (let i = 0; i < this.wet.length; ++i) this.wet[i] *= k; this.dry = 0; }
      const side = Math.hypot(f[0], f[1]), soft = this.bar ? this.bar.flex * 1000 : 0;                      // um/N
      o.bend = power ? Math.hypot(f[0] * (1 / FRAME.x + 1 / NOSE_K.side), f[1] * (1 / FRAME.y + 1 / NOSE_K.side), f[2] * (1 / FRAME.z + 1 / NOSE_K.along)) + side * soft : 0;
      if (!power) { o.edge = AIR; o.chip = AIR; }
      // What the sensor at the front bearings makes of it, mm/s: more with the force of each tooth, and
      // with a cut that is deeper than any speed bears. An estimate: such a cut warns, it stops nothing.
      o.shake = power ? Math.min(2.6, 0.002 * peak + (limit > 0 && ap > limit ? Math.min(1.5, ap / limit - 1) : 0)) : 0;
      Object.assign(o, { rate: this.rate, power, torque, force, peak, vc: vc * 60, h, ap, ae, limit, share, f, onTable: turn, tool: AIR + this.tool,
        work: AIR + heat.stats.mean, hot: AIR + heat.stats.top, grow: heat.stats.mean * m.grow * block.size * 1000 });
      return o;
    }
    wetten(x, y, by) {
      const c = this.block ? this.block.size / this.n : 1, i = Math.floor(x / c + this.n / 2), j = Math.floor(y / c + this.n / 2);
      if (i >= 0 && j >= 0 && i < this.n && j < this.n) this.wet[j * this.n + i] = Math.min(1, this.wet[j * this.n + i] + by);
    }
    /** The skin of the work: where it is wet, and its heat. `show`: 0 nothing, 1 hot spots
     *  glow, 2 as a thermal camera sees it, blue-black at the air's 20 degrees and white at
     *  `full` K above. */
    paint(skin, show) {
      const map = skin.userData.field, p = map.image.data, u = skin.userData.heat, h = this.heat;
      for (let k = 0; k < this.wet.length; ++k) p[4 * k + 1] = this.wet[k] * 255;
      map.needsUpdate = true;
      const top = Math.max(20, h.stats.top * 0.9);
      this.full = this.full ? this.full + (top - this.full) * 0.05 : top;
      u.heatMap.value = h.texture; u.heatDim.value.set(h.n, h.layers, h.wide); u.heatShow.value = this.block && this.block.taken || this.block && this.block.gear ? show : 0; u.heatFull.value = this.full;
      if (this.block) u.heatSize.value.set(this.block.size, this.block.size, this.block.top);
    }
  }

  /** Coolant and chips that fly, bounce, run and fall. */
  class Flying {
    constructor(mill) {
      this.mill = mill;
      this.group = new THREE.Group(); mill.root.add(this.group);
      let seed = 7;
      this.rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
      const make = (n) => ({ n, p: new Float32Array(n * 3), v: new Float32Array(n * 3), age: new Float32Array(n), state: new Uint8Array(n), next: 0, live: 0 });
      this.drops = make(DROPS); this.chips = make(CHIPS);
      this.size = new Float32Array(CHIPS); this.born = new Float32Array(CHIPS); this.spin = new Float32Array(CHIPS * 3);
      const water = new THREE.MeshStandardMaterial({ color: new THREE.Color(0xe6f4ef).convertSRGBToLinear(), roughness: 0.08, metalness: 0, transparent: true, opacity: 0.62, depthWrite: false });
      this.dropMesh = new THREE.InstancedMesh(new THREE.OctahedronGeometry(1, 0), water, DROPS);
      const curl = new THREE.TorusGeometry(1, 0.34, 3, 9, 4.6); curl.scale(1, 1, 1.9);
      this.hot = new THREE.InstancedBufferAttribute(new Float32Array(CHIPS * 3), 3).setUsage(THREE.DynamicDrawUsage); curl.setAttribute("hot", this.hot);
      const swarf = new THREE.MeshStandardMaterial({ color: new THREE.Color(0xe2e5e8).convertSRGBToLinear(), roughness: 0.28, metalness: 0.9, side: THREE.DoubleSide });
      // Steel keeps the colour of the hottest it has been: straw at 220 degrees, violet,
      // blue at 300, then grey. Above 500 it glows until it has cooled.
      swarf.onBeforeCompile = (s) => {
        s.vertexShader = "attribute vec3 hot; varying vec3 vHot;\n" + s.vertexShader.replace("#include <begin_vertex>", "#include <begin_vertex>\n vHot = hot;");
        s.fragmentShader = "varying vec3 vHot;\n" + s.fragmentShader
          .replace("#include <color_fragment>", `#include <color_fragment>
 float t = vHot.x * vHot.z;
 vec3 skin = mix(vec3(1.0), vec3(0.92, 0.70, 0.30), smoothstep(190.0, 230.0, t));
 skin = mix(skin, vec3(0.50, 0.26, 0.42), smoothstep(235.0, 275.0, t)); skin = mix(skin, vec3(0.16, 0.26, 0.62), smoothstep(275.0, 305.0, t)); skin = mix(skin, vec3(0.36, 0.42, 0.50), smoothstep(320.0, 420.0, t));
 diffuseColor.rgb *= skin;`)
          .replace("#include <emissivemap_fragment>", "#include <emissivemap_fragment>\n float g = clamp((vHot.y - 500.0) / 400.0, 0.0, 1.0); totalEmissiveRadiance += g * g * vec3(1.6, 0.4, 0.06);");
      };
      this.chipMesh = new THREE.InstancedMesh(curl, swarf, CHIPS);
      this.chipMesh.castShadow = true;
      this.jets = Array.from({ length: NOZZLES }, () => {
        const g = new THREE.CylinderGeometry(1.5, 0.95, 1, 8, 1, true).translate(0, 0.5, 0).rotateX(Math.PI / 2);
        const j = new THREE.Mesh(g, water); j.visible = false; this.group.add(j); return j;
      });
      for (const m of [this.dropMesh, this.chipMesh]) { m.frustumCulled = false; m.instanceMatrix.setUsage(THREE.DynamicDrawUsage); m.count = 0; this.group.add(m); }
      const fog = typeof document !== "undefined" ? (() => {
        const c = document.createElement("canvas"); c.width = c.height = 64;
        const x = c.getContext("2d"), g = x.createRadialGradient(32, 32, 0, 32, 32, 32);
        g.addColorStop(0, "rgba(255,255,255,.5)"); g.addColorStop(1, "rgba(255,255,255,0)"); x.fillStyle = g; x.fillRect(0, 0, 64, 64);
        return new THREE.CanvasTexture(c);
      })() : null;
      this.mist = make(260);
      this.mistGeo = new THREE.BufferGeometry(); this.mistGeo.setAttribute("position", new THREE.BufferAttribute(this.mist.p, 3));
      this.mistCloud = new THREE.Points(this.mistGeo, new THREE.PointsMaterial({ size: 34, map: fog, transparent: true, opacity: 0.16, depthWrite: false, color: new THREE.Color(0xf4fbff).convertSRGBToLinear() }));
      this.mistCloud.frustumCulled = false; this.mistCloud.visible = false; this.group.add(this.mistCloud);
      this.m = new THREE.Matrix4(); this.q = new THREE.Quaternion(); this.a = new THREE.Vector3(); this.b = new THREE.Vector3(); this.c = new THREE.Vector3(); this.e = new THREE.Euler();
      this.inv = new THREE.Matrix4();
      this.way = [0, 0]; this.owed = 0; this.owedChips = 0; this.tray = 0; this.hits = 0; this.detail = 1;
    }
    clear() { for (const k of [this.drops, this.chips, this.mist]) k.state.fill(0); this.tray = 0; this.dropMesh.count = this.chipMesh.count = 0; }
    add(k, x, y, z, vx, vy, vz, state = 1) {
      const i = k.next; k.next = (i + 1) % k.n;
      k.p.set([x, y, z], 3 * i); k.v.set([vx, vy, vz], 3 * i); k.age[i] = 0; k.state[i] = state;
      return i;
    }
    /** What is below a point of the world: [height, kind]; kind 1 work, 2 table, 3 bed. */
    ground(x, y, z) {
      const e = this.inv.elements, lx = e[0] * x + e[4] * y + e[8] * z + e[12], ly = e[1] * x + e[5] * y + e[9] * z + e[13], lz = e[2] * x + e[6] * y + e[10] * z + e[14];
      this.lx = lx; this.ly = ly; this.lz = lz;
      if (lz < 0.6 && lz > -30 && lx * lx + ly * ly < this.mill.tableR * this.mill.tableR) return 2;
      if (lz < 60 && lz > 0 && this.mill.block.height(lx, ly) > lz) return 1;
      return z < this.mill.bedAt(x, y) ? 3 : 0;
    }
    /** `dt` seconds of the machine; `cut`: Cutting. */
    step(dt, s, cut) {
      const { mill, rnd } = this, held = mill.held, tip = mill.tipWorld;
      const flood = !!(s.coolant & 1) && s.mains, mist = !!(s.coolant & 2) && s.mains, blast = !!(s.coolant & 4) && s.mains;
      this.inv.copy(mill.work.matrixWorld).invert();
      const W = -s.table_rpm * TAU / 60, sp = -s.spindle_rpm * TAU / 60, up = mill.work.matrixWorld.elements;
      const base = tip.z + mill.gaugeNow, reach = held ? held.solids[0].r : 6;
      // Out of the nozzles, spread over the time that passed.
      this.jetOn = flood;
      if (flood) {
        this.owed += 2600 * dt * this.detail;
        for (; this.owed >= 1; this.owed -= 1) {
          const n = Math.floor(rnd() * NOZZLES), a = (n + 0.5) / NOZZLES * TAU, t = rnd() * dt;
          const x = tip.x + NOSE.r * Math.cos(a), y = tip.y + NOSE.r * Math.sin(a), z = base + NOSE.z;
          const dx = tip.x - x + (rnd() - 0.5) * 5, dy = tip.y - y + (rnd() - 0.5) * 5, dz = tip.z + 3 - z, L = Math.hypot(dx, dy, dz), v = 4200 * (0.95 + rnd() * 0.1) / L;
          this.add(this.drops, x + dx * v * t, y + dy * v * t, z + dz * v * t, dx * v, dy * v, dz * v);
        }
      }
      if (mist) for (let k = 0; k < 2; ++k) {
        const a = rnd() * TAU;
        this.add(this.mist, tip.x + NOSE.r * Math.cos(a), tip.y + NOSE.r * Math.sin(a), base + NOSE.z, -NOSE.r * 5 * Math.cos(a), -NOSE.r * 5 * Math.sin(a), -(mill.gaugeNow + NOSE.z) * 5);
      }
      for (let i = 0; i < this.mist.n; ++i) if (this.mist.state[i]) {
        const k = 3 * i, p = this.mist.p, v = this.mist.v;
        for (let c = 0; c < 3; ++c) { p[k + c] += v[k + c] * dt; v[k + c] *= 1 - 3 * dt; }
        v[k + 2] += 60 * dt;
        if (p[k + 2] < tip.z + 4 && v[k + 2] < 0) { v[k + 2] = 40; v[k] = (rnd() - 0.5) * 500; v[k + 1] = (rnd() - 0.5) * 500; }
        if ((this.mist.age[i] += dt) > 2.2) { this.mist.state[i] = 0; p[k + 2] = -1e5; }
      }
      // Chips leave the edge along its way round. Few big ones stand for many.
      if (cut.rate > 0.5) {
        this.owedChips += Math.min(220, 12 + cut.rate * 0.9) * dt * this.detail;
        const w = cut.out.onTable ? W : sp, turning = cut.out.onTable;
        for (; this.owedChips >= 1; this.owedChips -= 1) {
          const a = rnd() * TAU, r = turning ? 1 : reach, vt = Math.max(-2600, Math.min(2600, w * (turning ? 25 : reach))) * 0.6;
          const i = this.add(this.chips, tip.x + r * Math.cos(a), tip.y + r * Math.sin(a), tip.z + 2 + rnd() * 3, -vt * Math.sin(a) + (rnd() - 0.5) * 300, vt * Math.cos(a) + (rnd() - 0.5) * 300, 250 + rnd() * 900);
          this.size[i] = Math.min(2.6, 0.7 + Math.cbrt(cut.rate / 60) * (0.5 + rnd() * 0.6));
          this.spin.set([rnd() * 40 - 20, rnd() * 40 - 20, rnd() * 40 - 20], 3 * i);
          // The coolant quenches them before they can take on much colour.
          this.born[i] = AIR + (cut.out.chip - AIR) * (flood ? 0.35 : 0.65 + 0.35 * rnd()); this.hot.setXYZ(i, this.born[i], this.born[i], cut.material === "steel" ? 1 : 0);
        }
      }
      const steps = Math.max(1, Math.ceil(dt / 0.0025)), h = dt / steps;
      for (const k of [this.drops, this.chips]) {
        const chip = k === this.chips, { p, v } = k;
        let live = 0;
        for (let i = 0; i < k.n; ++i) {
          if (!k.state[i]) continue;
          ++live;
          const o = 3 * i;
          k.age[i] += dt;
          for (let q = 0; q < steps && k.state[i]; ++q) {
            const st = k.state[i];
            if (st >= 9) {                                   // on the belt, under the floor, in the bin
              if (q === 0) this.carry(k, i, dt, !!(s.coolant & 8));
              break;
            }
            v[o + 2] -= G * h;
            if (chip) for (let c = 0; c < 3; ++c) v[o + c] *= 1 - 1.6 * h;
            const x0 = p[o], y0 = p[o + 1];
            p[o] += v[o] * h; p[o + 1] += v[o + 1] * h; p[o + 2] += v[o + 2] * h;
            if (mill.keepIn(p, v, o, x0, y0) && !chip) { k.state[i] = 2; k.age[i] = Math.min(k.age[i], 1); }
            const tx = p[o] - tip.x, ty = p[o + 1] - tip.y, d2 = tx * tx + ty * ty;
            if (!chip && st === 1 && p[o + 2] > tip.z && p[o + 2] < base && d2 < reach * reach) {
              // On the turning tool: thrown off along its way round.
              const d = Math.sqrt(d2) || 1, u = Math.max(-1500, Math.min(1500, sp * reach)) * 0.35, out = 250 + rnd() * 500;
              p[o] = tip.x + tx / d * reach; p[o + 1] = tip.y + ty / d * reach;
              v[o] = tx / d * out - ty / d * u; v[o + 1] = ty / d * out + tx / d * u; v[o + 2] = -300 - rnd() * 900; k.state[i] = 2;
              ++this.hits;
              continue;
            }
            const on = this.ground(p[o], p[o + 1], p[o + 2]);
            if (!on) { if (p[o + 2] < mill.floor) k.state[i] = 0; continue; }
            if (on === 3) {
              // Down whatever it fell on, to the conveyor. Coolant carries chips along; dry
              // ones slide more slowly.
              if (chip) {
                const belt = mill.conveyor;
                if (p[o + 1] > belt.bin.y0) { k.state[i] = 11; continue; }
                if (p[o + 1] < belt.lip && p[o + 1] > -315 && Math.abs(p[o]) < 118) {
                  p[o] = Math.max(-100, Math.min(100, p[o])); p[o + 2] = belt.top + 1 + rnd() * Math.min(26, this.tray / 60);
                  k.state[i] = 9; ++this.tray; continue;
                }
              } else if (rnd() < 0.03 || k.age[i] > 3) { k.state[i] = 0; continue; }
              const [fx, fy] = mill.flow(p[o], p[o + 1], this.way), fast = chip ? (flood ? 420 : 160) : 700;
              p[o + 2] = mill.bedAt(p[o], p[o + 1]) + 0.5;
              v[o] = v[o] * 0.3 + fx * fast; v[o + 1] = v[o + 1] * 0.3 + fy * fast; v[o + 2] = 0; k.state[i] = 3;
              continue;
            }
            // On the work or the table: up, and off with whatever turns under it.
            if (!chip) cut.wetten(this.lx, this.ly, 0.05);
            const swing = st === 1 ? 0.22 + rnd() * 0.2 : 0.12;
            const speed = Math.hypot(v[o], v[o + 1], v[o + 2]), a = rnd() * TAU, side = speed * swing;
            const dx = p[o] - up[12], dy = p[o + 1] - up[13], away = Math.hypot(dx, dy) || 1;
            v[o] = side * Math.cos(a) + dx / away * (flood || !chip ? 260 : 40) - W * dy * 0.7 + (blast ? dx / away * 900 : 0);
            v[o + 1] = side * Math.sin(a) + dy / away * (flood || !chip ? 260 : 40) + W * dx * 0.7 + (blast ? dy / away * 900 : 0);
            v[o + 2] = st === 1 ? speed * (0.1 + rnd() * 0.24) : 30 + rnd() * 60;
            p[o + 2] += on === 1 ? 0.7 : 0.4;
            k.state[i] = 2;
            if (!chip && k.age[i] > 1.6) k.state[i] = 0;
            if (chip && k.age[i] > 0.7 && !flood && !blast && Math.abs(s.table_rpm) < 20) { v[o] = v[o + 1] = v[o + 2] = 0; break; }
          }
        }
        k.live = live;
      }
    }
    /** A chip rides on the belt (9), is out of sight in the tunnel (10), or lies in the bin (11). */
    carry(k, i, dt, on) {
      const belt = this.mill.conveyor, o = 3 * i, p = k.p;
      if (!on || k.state[i] === 11) { k.age[i] -= dt; return; }
      if (k.state[i] === 9) {
        p[o + 1] += belt.speed * dt;
        if (p[o + 1] < belt.lip + 8) return;
        k.state[i] = 10; k.age[i] = 0; p[o + 2] = -1e5; --this.tray;
      } else if (k.age[i] > belt.travel) {
        [p[o + 1], p[o + 2]] = belt.end; p[o + 1] += this.rnd() * 20;
        k.v.set([(this.rnd() - 0.5) * 80, 40 * this.rnd(), -100], o); k.state[i] = 2; k.age[i] = 0;
      }
    }
    draw() {
      const { mill, m, q, a, b, c } = this, tip = mill.tipWorld, Z = this.unit || (this.unit = new THREE.Vector3(0, 0, 1));
      let n = 0;
      const d = this.drops;
      for (let i = 0; i < d.n; ++i) if (d.state[i]) {
        const o = 3 * i, v = Math.hypot(d.v[o], d.v[o + 1], d.v[o + 2]), jet = d.state[i] === 1;
        b.set(d.v[o], d.v[o + 1], d.v[o + 2]).multiplyScalar(1 / (v || 1)); q.setFromUnitVectors(Z, b);
        const w = jet ? 0.95 : d.state[i] === 3 ? 1.9 : 0.6 + (i % 7) * 0.1;
        m.compose(a.fromArray(d.p, o), q, c.set(w, w, Math.max(w, Math.min(jet ? 12 : 7, v * 0.0022))));
        this.dropMesh.setMatrixAt(n++, m);
      }
      this.dropMesh.count = n; this.dropMesh.instanceMatrix.needsUpdate = true;
      const k = this.chips, last = k.state.lastIndexOf ? CHIPS : 0;
      for (let i = 0; i < last; ++i) {
        const o = 3 * i, z = k.state[i] ? this.size[i] : 0, t = k.state[i] >= 9 ? i : Math.min(k.age[i], 0.9);
        q.setFromEuler(this.e.set(this.spin[o] * t, this.spin[o + 1] * t, this.spin[o + 2] * t));
        this.chipMesh.setMatrixAt(i, m.compose(a.fromArray(k.p, o), q, c.set(z, z, z)));
        this.hot.setY(i, k.state[i] >= 9 ? AIR : AIR + (this.born[i] - AIR) * Math.exp(-k.age[i] / 0.5));
      }
      this.hot.needsUpdate = true;
      this.chipMesh.count = CHIPS; this.chipMesh.instanceMatrix.needsUpdate = true;
      this.jets.forEach((j, i) => {
        j.visible = !!this.jetOn;
        if (!j.visible) return;
        const t = (i + 0.5) / NOZZLES * TAU;
        a.set(tip.x + NOSE.r * Math.cos(t), tip.y + NOSE.r * Math.sin(t), tip.z + mill.gaugeNow + NOSE.z);
        const r = mill.held ? Math.min(mill.held.solids[0].r, 24) : 3;
        b.set(tip.x + r * Math.cos(t), tip.y + r * Math.sin(t), tip.z + 4 + r).sub(a);
        const l = b.length(), w = 0.9 + this.rnd() * 0.3;
        j.position.copy(a); j.quaternion.setFromUnitVectors(Z, b.multiplyScalar(1 / l)); j.scale.set(w, w, l);
      });
      this.mistCloud.visible = this.mist.state.some((x) => x);
      this.mistGeo.attributes.position.needsUpdate = true;
    }
  }
  return { C_DRIVE, cDuty, Cutting, Flying, MATERIAL, NOZZLES, NOSE, FRAME, SWING, NOSE_K, beam, teeth, toothCount };
})(typeof SimStock !== "undefined" ? SimStock : require("./sim_stock.js"), typeof SimHeat !== "undefined" ? SimHeat : require("./sim_heat.js"));
if (typeof module !== "undefined") module.exports = SimPhysics;
