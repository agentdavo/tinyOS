// SPDX-License-Identifier: MIT OR Apache-2.0
// Loads miniOS.wasm and wraps its exports (hal/wasm/sim.cpp). Used by the page
// (sim.js) and by the Node test (scripts/wasm_test.js).
"use strict";

(function (root) {
  // Where miniOS stands, by the numbers of the C++ enums it reports.
  const PROGRAM_STATES = ["Idle", "Ready", "Running", "Waiting", "Waiting for macro",
                          "Dwell", "Complete", "Fault", "Paused"];
  const BUS_STATES = { 0: "Offline", 1: "Init", 2: "Pre-op", 3: "Bootstrap", 4: "Safe-op", 8: "OP" };
  const DRIVE_STATES = ["Not ready", "Off", "Ready", "Switched on", "Enabled",
                        "Quick stop", "Fault reaction", "Fault"];

  class MiniOS {
    static async load(bytes, log) {
      const os = new MiniOS();
      let line = "";
      const dec = new TextDecoder();
      const env = {
        log: (ptr, len) => {
          line += dec.decode(new Uint8Array(os.x.memory.buffer, ptr, len));
          for (let nl; (nl = line.indexOf("\n")) >= 0; line = line.slice(nl + 1)) {
            log(line.slice(0, nl).replace(/\r/g, ""));
          }
        },
      };
      const { instance } = await WebAssembly.instantiate(bytes, { env });
      os.x = instance.exports;
      os.ok = os.x.sim_boot() === 1;
      os.names = os.cstr(os.x.sim_state_names()).split(",").filter(Boolean);
      os.at = os.x.sim_state() >> 2;
      return os;
    }

    cstr(ptr) {
      const mem = new Uint8Array(this.x.memory.buffer);
      let end = ptr;
      while (mem[end] !== 0) ++end;
      return new TextDecoder().decode(mem.subarray(ptr, end));
    }

    /** Everything the kernel reports, as { name: number }. */
    state() {
      const i32 = new Int32Array(this.x.memory.buffer);
      const s = {};
      this.names.forEach((n, i) => { s[n] = i32[this.at + i]; });
      s.pockets = new Uint8Array(this.x.memory.buffer, this.x.sim_pockets(), this.x.sim_pocket_count()).slice();      // the tool in each pocket, 0 = none
      return s;
    }

    /** False while a program runs, or if the text is too long for miniOS. */
    loadProgram(text) {
      const b = new TextEncoder().encode(text.replace(/\r/g, ""));
      if (b.length >= this.x.sim_text_size() - 1) return false;
      const mem = new Uint8Array(this.x.memory.buffer, this.x.sim_text(), b.length + 1);
      mem.set(b);
      mem[b.length] = 0;
      return this.x.sim_load_program() === 1;
    }
    /** The same for a file (File or Blob) of any size up to 1024 MB. Only its
     *  beginning is read now, the rest while the program runs. */
    async loadFile(file) {
      const max = this.x.sim_text_size() - 2;
      const head = new Uint8Array(await file.slice(0, max).arrayBuffer());
      return this.openStream(file,head);
    }
    /** Generated demos already have their bytes in memory. Install the head
     * synchronously so RESET, program selection and stock changes stay atomic. */
    loadGenerated(bytes) {
      return this.openStream(new Blob([bytes]),bytes.subarray(0,this.x.sim_text_size()-2));
    }
    openStream(file,head) {
      new Uint8Array(this.x.memory.buffer, this.x.sim_text(), head.length).set(head);
      if (this.x.sim_open_file(file.size, head.length) !== 1) return false;
      this.file = file;
      return true;
    }
    /** Hands over the pieces of the file that miniOS asks for. Call it often;
     *  it does nothing while the last piece is still being read. */
    async feedFile() {
      if (this.feeding) return;
      this.feeding = true;
      try {
        for (let at; (at = this.x.sim_file_want());) {
          const [offset, size, to] = new Uint32Array(this.x.memory.buffer, at, 3);
          let ok = 0;
          try {
            const b = new Uint8Array(await this.file.slice(offset, offset + size).arrayBuffer());
            new Uint8Array(this.x.memory.buffer, to, b.length).set(b);
            ok = b.length === size ? 1 : 0;
          } catch (e) { /* the file was changed or removed since */ }
          this.x.sim_file_done(ok);
        }
      } finally { this.feeding = false; }
    }
    readProgram() { this.x.sim_read_program(); return this.cstr(this.x.sim_text()); }
    faultText() { return this.cstr(this.x.sim_fault_text()); }

    step(ms) { this.x.sim_step(Math.round(ms * 1000)); }
    reset() { return this.x.sim_reset() === 1; }
    start() { this.x.sim_start(); }
    hold() { this.x.sim_hold(); }
    estop() { this.x.sim_estop(); }
    /** Lifts the door of the enclosure or lets it down. Null, or why it stays locked. */
    door(open) { const why = this.x.sim_door(open ? 1 : 0); return why ? this.cstr(why) : null; }
    feedOverride(percent) { this.x.sim_feed_override(percent); }
    /** The work that the probe can feel: feel() of a stock, and how it stands on the table. */
    putWork(w, at) {
      const um = (v) => Math.round(v * 1000);
      const h = this.x.sim_work(w.kind, um(w.a), um(w.b), um(w.top), um(w.bore), um(at.x), um(at.y), um(at.turn), w.nu, w.nv);
      const b = w.ball;
      if (b) { const t = at.turn * Math.PI / 180, c = Math.cos(t), s = Math.sin(t); this.x.sim_ball(um(b.r), um(at.x + b.x * c - b.y * s), um(at.y + b.x * s + b.y * c), um(b.z), um(b.stem), um(b.half || 0), um(b.high || 0), t); }
      else this.x.sim_ball(0, 0, 0, 0, 0, 0, 0, 0);
      if (!w.nu) return;
      new Float32Array(this.x.memory.buffer, h, w.height.length).set(w.height);
      new Float32Array(this.x.memory.buffer, this.x.sim_work_edges(), w.edge.length).set(w.edge);
    }
    /** How the axes of this machine really are: 11 errors in mm and radians, in the order of
     *  machine/kincal.hpp, then how X, Y and Z bend: bow and S of six curves, mm, and its
     *  Errors::more: what X and Y turn by as they run, stretch and sag, rad and mm. miniOS
     *  does not know them; its calibration with a ball finds them. */
    truth(e) {
      for (let i = 0; i < 11; ++i) this.x.sim_truth(i, Math.round((e[i] || 0) * (i >= 8 || i & 2 ? 1e9 : 1e6)));
      for (let i = 0; i < 12; ++i) this.x.sim_bend(i >> 1, i & 1, Math.round((e[11 + i] || 0) * 1e6));
      for (let i = 0; i < 10; ++i) this.x.sim_more(i, Math.round((e[23 + i] || 0) * (i === 9 ? 1e6 : 1e9)));
    }
    /** The laser really is y and z mm from where the drawing has it; M37 P3 finds that. */
    setter(y, z) { this.x.sim_setter(Math.round(y * 1e3), Math.round(z * 1e3)); }
    /** What the calibration says about X, Y and Z over the space where the ball was, or null:
     *  `from` and `to` of the tool tip, mm; `before` and `after`: how far it is off at
     *  5 x 5 x 5 places, X fastest, um. `with`: `after` was measured, not only expected. */
    accuracy() {
      const m = new Float32Array(this.x.memory.buffer, this.x.sim_axis_map(), 9 + 125 * 6);
      if (!m[0]) return null;
      const at = (k) => Array.from({ length: 125 }, (_, n) => [...m.subarray(9 + 6 * n + k, 12 + 6 * n + k)]);
      return { curves: !!m[1], with: !!m[2], from: [...m.subarray(3, 6)], to: [...m.subarray(6, 9)], before: at(0), after: at(3) };
    }
    probeText() { return this.cstr(this.x.sim_probe_text()); }
    /** What the cut asks of the motors: Nm at spindle and table, N on the tool. */
    cutLoad(spindle, table, f) { this.x.sim_cut_load(Math.round(spindle * 1000), Math.round(table * 1000), ...f.map((v) => Math.round(v * 10))); }
    /** How the cut shakes the spindle, mm/s. Holds for 200 ms. */
    shake(v) { this.x.sim_shake(Math.round(v * 100)); }
    /** 0 healthy, 1 no cooling water, 2 a worn bearing, 3 out of balance, 4 weak springs, 5 a chip in the gripper, 6 a broken sensor. */
    spindleFault(n) { this.x.sim_spindle_fault(n); }
    spindleText() { return this.cstr(this.x.sim_spindle_text()); }
    slip() { this.x.sim_test_slip(); }
    squareY() { return this.x.sim_square_y() === 1; }
    fitBrake(on) { this.x.sim_fit_brake(on ? 1 : 0); }
    cutMains() { this.x.sim_cut_mains(); }
    driveFault(n) { this.x.sim_test_drive_fault(n); }
    touch(x, y, down) { this.x.sim_touch(x | 0, y | 0, down ? 1 : 0); }

    /** What is really in the pocket of tool n: its length from the face of the spindle
     *  and its radius or reach, mm, its number in the library and its extension. */
    tool(n, zeroLength) {
      const at = this.x.sim_tool(n);
      if (!at) return null;
      const [length, side, id, ext, corner, width] = new Int32Array(this.x.memory.buffer, at, 6);
      return id < 0 ? null : { length: length / 1e4 + zeroLength, side: side / 1e4, id, ext, corner: corner / 1e4, width: width / 1e4 };
    }

    /** The part of the screen drawn since the last call, or null.
     *  `pixels` is the whole 1080 x 1920 RGBA picture. */
    screen() {
      const ptr = this.x.sim_screen();
      if (!ptr) return null;
      const d = new Uint32Array(this.x.memory.buffer, this.x.sim_damage(), 4);
      return {
        x: d[0], y: d[1], w: d[2], h: d[3],
        pixels: new Uint8ClampedArray(this.x.memory.buffer, ptr, 1080 * 1920 * 4),
      };
    }
  }

  Object.assign(MiniOS, { PROGRAM_STATES, BUS_STATES, DRIVE_STATES });
  root.MiniOS = MiniOS;
  if (typeof module !== "undefined") module.exports = MiniOS;
})(typeof window !== "undefined" ? window : globalThis);
