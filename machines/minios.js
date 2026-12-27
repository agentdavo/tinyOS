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
    feedOverride(percent) { this.x.sim_feed_override(percent); }
    /** What the cut asks of the motors: Nm at spindle and table, N on the tool. */
    cutLoad(spindle, table, f) { this.x.sim_cut_load(Math.round(spindle * 1000), Math.round(table * 1000), ...f.map((v) => Math.round(v * 10))); }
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
