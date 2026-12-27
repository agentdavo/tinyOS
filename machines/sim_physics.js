// SPDX-License-Identifier: MIT OR Apache-2.0
// What happens where the browser machine cuts: force, power, heat, chips and coolant,
// all from the material the tool really removed. Simple models with textbook numbers,
// good for seeing cause and effect, not for choosing cutting data:
//   power   = kc x volume per second, kc = kc1.1 / h^mc (Kienzle), h = feed per tooth
//   heat    : shares of the power go into chips, tool and work; the tool is one lump,
//             the work a sheet of 64 x 64 cells that conducts and is cooled
//   coolant : drops from the nozzles, with gravity; they bounce, run and are flung off
// The torque goes back to the emulated drives, so miniOS's panel shows it. Nothing
// here moves the tool: deflection and growth are only reported.
"use strict";

const SimPhysics = ((Stock) => {
  const TAU = Math.PI * 2, G = 9810, AIR = 20;               // mm/s2, degrees C
  // kc1.1 N/mm2, mc, heat capacity J/(mm3 K), diffusivity mm2/s, growth 1/K, density g/mm3
  const MATERIAL = {
    aluminium: { name: "Aluminium 6082", kc: 700, mc: 0.25, cap: 2.43e-3, alpha: 69, grow: 23.4e-6, rho: 2.7e-3 },
    steel: { name: "Steel C45", kc: 1700, mc: 0.25, cap: 3.7e-3, alpha: 12, grow: 11.5e-6, rho: 7.85e-3 },
  };
  const TEETH = { mill: 4, ball: 2, drill: 2, shell: 6 };
  const DROPS = 5000, CHIPS = 1400, NOZZLES = 8, NOSE = { r: 33, z: 26 };       // on the face of the ram, above the spindle face

  /** Numbers alone; needs no picture. */
  class Cutting {
    constructor() {
      this.material = "aluminium";
      this.n = Stock.FIELD;
      this.temp = new Float32Array(this.n * this.n).fill(0);  // K above the air
      this.next = new Float32Array(this.n * this.n);
      this.wet = new Float32Array(this.n * this.n);
      this.tool = 0; this.toolNo = 0; this.seen = 0; this.block = null; this.rate = 0; this.chipVolume = 0; this.energy = 0; this.speed = 0;
      this.out = { rate: 0, power: 0, torque: 0, force: 0, bend: 0, tool: AIR, work: AIR, hot: AIR, grow: 0, vc: 0, f: [0, 0, 0], onTable: false };
    }
    /** After each step of the machine. `tip`: pose() of the mill; `held`: its tool. */
    step(dt, s, block, held, tip) {
      const m = MATERIAL[this.material], o = this.out, n = this.n, size = block.size, cell = size / n;
      if (block !== this.block || block.removed < this.seen) { this.block = block; this.seen = block.removed; this.temp.fill(0); this.wet.fill(0); this.chipVolume = 0; this.energy = 0; }
      if (s.tool_held !== this.toolNo) { this.toolNo = s.tool_held; this.tool = 0; this.last = null; }
      const cut = block.removed - this.seen;                 // mm3
      this.seen = block.removed;
      this.chipVolume += cut;
      this.rate += (cut / dt - this.rate) * Math.min(1, dt / 0.04);
      if (this.rate < 0.01) this.rate = 0;
      const turn = !!(held && held.edge && s.table_turning), rpm = Math.abs(turn ? s.table_rpm : s.spindle_rpm);
      const at = tip ? tip.lathe.p : [0, 0, 0], was = this.last || at;
      const speed = Math.hypot(at[0] - was[0], at[1] - was[1], at[2] - was[2]) / dt;
      this.speed += (speed - this.speed) * Math.min(1, dt / 0.04);
      const way = speed > 0.01 ? [0, 1, 2].map((i) => (at[i] - was[i]) / dt / speed) : [0, 0, 0];
      this.last = at.slice();
      const cutter = held && held.solids[0], item = held && held.item;
      const D = turn ? 2 * Math.hypot(at[0], at[1]) + 2 * (held.edge[0][0] || 0) : cutter ? 2 * cutter.r : 1;
      let power = 0, torque = 0, force = 0, vc = 0;
      if (this.rate > 0 && rpm > 1 && held) {
        const teeth = turn ? 1 : item.teeth || TEETH[cutter.shape] || 4;
        const h = Math.min(0.5, Math.max(0.01, this.speed * 60 / rpm / teeth * (item.teeth ? 1.0 : 1.0)));
        power = m.kc * Math.pow(h, -m.mc) * this.rate / 1000;                    // W
        torque = power / (rpm * TAU / 60);                                       // Nm
        vc = Math.PI * Math.abs(D) * rpm / 60000;                                // m/s
        if (item.kind === "skive") vc *= Math.sin(20 * TAU / 360);               // it cuts by sliding
        force = power / Math.max(vc, 0.05);
      }
      // Heat. Coolant takes it from the tool first of all.
      const flood = !!(s.coolant & 1), mist = !!(s.coolant & 2);
      const h = flood ? 6e-3 : mist ? 8e-4 : 2.5e-5;         // W/(mm2 K) at the work
      const loss = flood ? 1.6 : mist ? 0.55 : 0.17;         // W/K, tool and holder
      this.tool += (power * 0.10 - this.tool * loss) * dt / 5;
      this.energy += power * dt;
      const T = this.temp, N = this.next, a = Math.min(0.24, m.alpha * dt / (cell * cell)), cool = h * dt / (m.cap * block.top * 0.6);
      if (power > 0 && tip) {                                 // 12 % into the work, under the tool
        const cx = tip.p[0] / cell + n / 2, cy = tip.p[1] / cell + n / 2, r = turn ? 1.5 : Math.max(1.5, cutter.r / cell);
        let sum = 0;
        const each = (fn) => { for (let j = Math.max(0, Math.floor(cy - r)); j <= Math.min(n - 1, cy + r); ++j) for (let i = Math.max(0, Math.floor(cx - r)); i <= Math.min(n - 1, cx + r); ++i) if (Math.hypot(i - cx, j - cy) <= r) fn(j * n + i); };
        each(() => { ++sum; });
        if (sum) { const up = power * 0.12 * dt / (sum * cell * cell * block.top * 0.6 * m.cap); each((k) => { T[k] += up; }); }
      }
      this.pace = (this.pace || 0) + 1;                      // the sheet is slow: every fourth step
      if (this.pace >= 4) {
        this.pace = 0;
        const a4 = Math.min(0.24, a * 4);
        for (let j = 0; j < n; ++j) for (let i = 0; i < n; ++i) {
          const k = j * n + i, c = T[k];
          const near = T[i ? k - 1 : k] + T[i < n - 1 ? k + 1 : k] + T[j ? k - n : k] + T[j < n - 1 ? k + n : k];
          N[k] = (c + a4 * (near - 4 * c)) * (1 - 4 * cool);
        }
        this.temp = N; this.next = T;
        const dry = 1 - 4 * dt / (s.table_turning ? 1.2 : 25);
        let total = 0, top = 0;
        for (let k = 0; k < n * n; ++k) { this.wet[k] *= dry; total += this.temp[k]; if (this.temp[k] > top) top = this.temp[k]; }
        o.work = AIR + total / (n * n); o.hot = AIR + top; o.grow = total / (n * n) * m.grow * size * 1000;
      }
      const L = cutter ? Math.max(5, cutter.to - cutter.from) : 0, d = cutter ? 1.6 * cutter.r : 1;
      o.bend = turn || !cutter ? 0 : force * L ** 3 / (3 * 6e5 * Math.PI * d ** 4 / 64) * 1000;
      o.rate = this.rate; o.power = power; o.torque = torque; o.force = force; o.vc = vc * 60; o.onTable = turn; o.tool = AIR + this.tool;
      // Force on the tool: against its way, and up along its axis.
      for (let i = 0; i < 3; ++i) o.f[i] = -way[i] * force * 0.7 + (i === 2 ? force * 0.3 : 0);
      return o;
    }
    wetten(x, y, by) {
      const c = this.block ? this.block.size / this.n : 1, i = Math.floor(x / c + this.n / 2), j = Math.floor(y / c + this.n / 2);
      if (i >= 0 && j >= 0 && i < this.n && j < this.n) this.wet[j * this.n + i] = Math.min(1, this.wet[j * this.n + i] + by);
    }
    paint(map, heat) {
      const p = map.image.data;
      for (let k = 0; k < this.temp.length; ++k) { p[4 * k] = heat ? Math.min(255, this.temp[k] / 80 * 255) : 0; p[4 * k + 1] = this.wet[k] * 255; }
      map.needsUpdate = true;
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
      this.size = new Float32Array(CHIPS); this.spin = new Float32Array(CHIPS * 3);
      const water = new THREE.MeshStandardMaterial({ color: 0xe6f4ef, roughness: 0.08, metalness: 0, transparent: true, opacity: 0.62, depthWrite: false });
      this.dropMesh = new THREE.InstancedMesh(new THREE.OctahedronGeometry(1, 0), water, DROPS);
      const curl = new THREE.TorusGeometry(1, 0.34, 3, 9, 4.6); curl.scale(1, 1, 1.9);
      this.chipMesh = new THREE.InstancedMesh(curl, new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.32, metalness: 0.75, side: THREE.DoubleSide }), CHIPS);
      this.chipMesh.castShadow = true;
      const white = new THREE.Color(1, 1, 1);
      for (let i = 0; i < CHIPS; ++i) this.chipMesh.setColorAt(i, white);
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
      this.mistCloud = new THREE.Points(this.mistGeo, new THREE.PointsMaterial({ size: 34, map: fog, transparent: true, opacity: 0.16, depthWrite: false, color: 0xf4fbff }));
      this.mistCloud.frustumCulled = false; this.mistCloud.visible = false; this.group.add(this.mistCloud);
      this.m = new THREE.Matrix4(); this.q = new THREE.Quaternion(); this.a = new THREE.Vector3(); this.b = new THREE.Vector3(); this.c = new THREE.Vector3(); this.e = new THREE.Euler();
      this.inv = new THREE.Matrix4(); this.color = new THREE.Color();
      this.owed = 0; this.owedChips = 0; this.tray = 0; this.hits = 0; this.detail = 1;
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
      if (lz < 0.6 && lz > -30 && lx * lx + ly * ly < 1e4) return 2;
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
          // Dry steel chips turn straw and blue, aluminium and wet ones stay bright.
          const hot = cut.material === "steel" && !flood ? rnd() : 0;
          this.color.setRGB(0.86 - 0.52 * hot, 0.87 - 0.45 * hot, 0.89 - 0.12 * hot);
          this.chipMesh.setColorAt(i, this.color); this.chipMesh.instanceColor.needsUpdate = true;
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
            if (st === 9) break;                             // lies in the tray
            v[o + 2] -= G * h;
            if (chip) for (let c = 0; c < 3; ++c) v[o + c] *= 1 - 1.6 * h;
            p[o] += v[o] * h; p[o + 1] += v[o + 1] * h; p[o + 2] += v[o + 2] * h;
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
              if (chip) {
                // Down the slope into the tray; coolant carries them.
                if (p[o + 1] < -330 || rnd() < (flood ? 0.02 : 0.004)) { p[o] = (rnd() - 0.5) * 360; p[o + 1] = -330 - rnd() * 165; p[o + 2] = mill.trayAt + 3 + rnd() * Math.min(55, this.tray / 90); k.state[i] = 9; ++this.tray; continue; }
              } else if (rnd() < 0.05 || k.age[i] > 3) { k.state[i] = 0; continue; }
              p[o + 2] = mill.bedAt(p[o], p[o + 1]) + 0.5;
              v[o] *= 0.8; v[o + 1] = -(chip ? (flood ? 420 : 60) : 700); v[o + 2] = 0; k.state[i] = 3;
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
        const o = 3 * i, z = k.state[i] ? this.size[i] : 0, t = k.state[i] === 9 ? i : Math.min(k.age[i], 0.9);
        q.setFromEuler(this.e.set(this.spin[o] * t, this.spin[o + 1] * t, this.spin[o + 2] * t));
        this.chipMesh.setMatrixAt(i, m.compose(a.fromArray(k.p, o), q, c.set(z, z, z)));
      }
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
  return { Cutting, Flying, MATERIAL, NOZZLES, NOSE };
})(typeof SimStock !== "undefined" ? SimStock : require("./sim_stock.js"));
if (typeof module !== "undefined") module.exports = SimPhysics;
