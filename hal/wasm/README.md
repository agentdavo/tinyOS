<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# miniOS in the browser

A second target beside RV64: the same kernel sources compiled to WebAssembly,
with a 5-axis mill in three.js around them. It needs no Linux, no Emscripten and
no server beyond something that hands out files.

```bash
sudo apt install clang lld        # once; the RV64 cross compiler's C++ headers are used too
make wasm                         # build/wasm/miniOS.wasm, copied to machines/
python3 -m http.server 8765 -d machines
```

Then open http://localhost:8765/sim.html. Press RESET, then START.

## What is real and what is emulated

| Real miniOS code | Emulated in the page |
|---|---|
| Motion kernel, path planner, G-code, ladder | Time: one call is one 250 µs cycle |
| EtherCAT master, CiA-402 state machines, PDOs | Seven ClearPath-EC drives (`ethercat/fake_slave.cpp`) that answer its frames |
| The operator panel and its touch handling | The 19 inch screen: the page shows the framebuffer and sends touches back |
| Machine view on the panel | Gravity, the brake on Z, a slipping coupling on Y |

The page draws every screw, nut and table from the **positions the drives report**,
not from what the program asked for.

## The machine

X, Y and Z run on 20 mm ballscrews with 5 mm pitch; a drive counts 51,200 per
turn, so 1 mm is 10,240 encoder counts. A and C have 90:1 worm gears.

| Axis | Motion axis | Travel | Drives |
|---|---|---|---|
| X | 0 | ±200 mm | 1 |
| Y | 1, and 5 following it | ±200 mm | 2, one per side wall |
| Z | 2 | −20..350 mm | 1, with a brake on the screw |
| A (tilt) | 3 | −110..30° | 1 |
| C (table) | 4 | ±3600° | 1 |
| Spindle | 16 | | 1 |

The brake closes when the drive's output goes off, without miniOS, as it is wired
on a real machine. The drive keeps its torque until the brake has closed (object
0x2170), so an E-stop does not let the head drop.

## Files

| File | What it is |
|---|---|
| `sim.cpp` | The simulated clock, the machine's physics and the functions the page calls |
| `hal_wasm.cpp` | The platform: timer, network, framebuffer, touch |
| `topology.tsv`, `kinematic.tsv`, `signals.tsv`, `ui.sed` | This machine, in place of the defaults the RV64 kernel embeds |
| `mesh/*.obj` | Its parts for the panel's machine view |
| `include/` | The few C headers the C++ ones ask for |
| `../../machines/sim.html`, `sim.js` | The page |
| `../../machines/sim_mill.js` | The 3D model |
| `../../machines/minios.js` | Loader; also works in Node |

The model has one source. After changing a moving part in `sim_mill.js`, run
`node scripts/wasm_machine_obj.js` and `make wasm`, and the panel shows the same
machine. miniOS takes at most 1024 points per part; the script checks.

## Test

```bash
make wasm && node scripts/wasm_test.js     # the control
node scripts/wasm_motion_test.js           # positions, feeds, look-ahead, large programs
node scripts/wasm_mill_clearance.js        # the model: nothing touches over the travel
```

The first runs the machine without a browser: straight-line paths, the demo program,
HOLD, E-STOP, the brake, both Y motors, a drive fault, a lost bus and a touch.

GitHub runs all three (`.github/workflows/simulator.yml`) before it publishes the
page at https://agentdavo.github.io/tinyOS/machines/sim.html.

## Your own programs

Paste one into the page, or use **Open a file…** for anything over 256 KB, up to
1024 MB. A large file is read in pieces while it runs and never leaves your computer.

## Known limits

- The drives, the brake and the loads behind the torque readings are models. Torque
  has no cutting forces in it. A program that runs here is not proven safe on a
  real machine.
- Limit switches, probe and door are not wired to the 3D scene.
- At the ends of X with the tool below about 100 mm above the table, the spindle
  meets the drive or the bearing of the tilting table. miniOS does not check for
  collisions.
- The block is a height field: the tool can cut from any angle, but not under an
  overhang.
