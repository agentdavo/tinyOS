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

The address follows the demo and the camera, so it can be copied as a link to what is on the screen, for
example `sim.html#demo=tools&view=pot&run=1`. `run=1` is there while the demo runs or has finished, and starts it
for whoever opens the link. `machines/sim_link.js` lists the other parts.

## What is real and what is emulated

| Real miniOS code | Emulated in the page |
|---|---|
| Motion kernel, path planner, G-code, ladder | Time: one call is one 250 µs cycle |
| EtherCAT master, CiA-402 state machines, PDOs | 15 ec0 stations including nine drives and the dual-channel EL5042 (`ethercat/fake_slave.cpp`) |
| The operator panel and its touch handling | The 19 inch screen: the page shows the framebuffer and sends touches back |
| Tool change, tool setter, gear skiving, the table as a lathe spindle | Tool chain, arm, drawbar and the laser of the tool setter, which know nothing of the control's plans: every tool is a little off its list size, and an edge breaks the beam only while it points across |
| Workpiece probing (`machine/workprobe.cpp`) and the calibration with a ball (`machine/kincal.cpp`) | The radio probe, which feels the work as the page has cut it, 10 ms late, with its ball a little off centre. The axes, which can run beside where they were drawn, out of square and along bent rails |
| Machine view on the panel | Gravity, the brakes on Z and A, a slipping coupling on Y |
| | The cut: material removed, force, heat, chips and coolant (in the page) |

The [ec0 slot plan](../../HARDWARE_PORT.md#physical-ethercat-plan-for-the-rotary-axes)
matches the physical motion bus. Slots 0–4 model the coupler, digital and
analogue I/O and a reserved X-scale region. Their process data are passive.
The machine simulation still supplies its sensor and actuator signals
separately. Slot 5 carries the two working BiSS-C inputs. Slots 6–11 carry
X, Y1, Z, A, C and S. Slots 12–14 carry Y2, the chain and the arm. The
physical auxiliary spindle on ec1 is outside this simulation.

The drive panel shows the slot, EtherCAT state, drive state, working
counter and paired-ring status. The 214-byte simulated process image
expects WKC 33, comprising 27 for the drives, 1 for the rotary EL5042 and
5 for the I/O and scale models. The simulated group uses a 250 µs cycle
and a 25 µs SYNC0 phase based on synthetic 15 µs calc/copy time. Actual
hardware timings and WKC depend on the installed terminals and PDO maps.

The page draws every screw, nut and table from the **positions the drives report**,
not from what the program asked for.

## The machine

X and Y run on 32 mm ballscrews, Z on one of 20 mm, all with 5 mm pitch; a drive counts 51,200 per
turn, so 1 mm is 10,240 encoder counts. The motors of X and Y are Teknic's CPM-ECHP-3436J,
that of Z is a CPM-ECHP-2346F with a spring brake on the screw (`machines/STRUCTURE.md`). A and C have torque motors without a gear,
A one at each end of the cradle, both on one drive. No ClearPath can run one: it needs an EtherCAT
servo drive made for torque motors. The table is 340 mm across; a part of 350 mm swings with it.

| Axis | Motion axis | Travel | Drives |
|---|---|---|---|
| X | 0 | ±165 mm | 1 |
| Y | 1, and 5 following it | ±200 mm | 2, one per side wall |
| Z | 2 | −44..326 mm | 1, with a brake on the screw |
| A (tilt) | 3 | −110..30°, up to 100 rpm | 1 with two motors, direct, with a brake |
| C (table) | 4 | ±3600°, or turning at up to 3,000 rpm | 1, direct |
| Spindle | 16 | up to 15,000 rpm, held every 22.5° | 1 |
| Tool chain, arm | 6, 7 | 28 pockets, any angle | 2 |

The spindle takes Capto C4 (PSC 40) holders. `machines/sim_tools.js` lists the tools;
`node scripts/wasm_tools.js` writes the pockets and the tool library from it. Sizes marked
`est` there are estimates, not a maker's. The arm turns in front of the chain and swaps the tool of the
spindle with the one in the pocket that swings down from the middle of the top row; its angles are taught on the panel's page Arm.
A bolt locks each of its jaws while it is down (`arm_locked`); `sim_test_arm` lets one jam.
`longest` on the `changer` line of `toolpods.tsv` is the longest tool that passes everything
(185 mm); the library refuses to load a longer one. `wide` is the diameter from which both neighbour
pockets have to be empty (54 mm), `widest` the largest (80 mm). T26 is such a tool, a face mill, so 25 and 27
are empty. It always goes back into its own pocket: such a change is two passes of the arm.

T20 is a Renishaw RMP400 radio probe on Renishaw's C4 adaptor M-4071-0141 (40 mm). `G65 P9832` switches it on, the cycles
P9801 to P9843 calibrate it and measure faces, bores, bosses, webs, pockets, corners and angles.
No ring gauge is needed: `P9801` takes the length from the bare table, and `P9802 D20 Z.. A180` touches the
ball, turns the spindle by half a turn and touches it again, which separates how far the tip is off from
where the ball stands. `P9803` and `P9804` then give the radius of the tip on the same ball.

A 20 mm ball on a block near the edge of the table, 135 mm from its middle, finds what is wrong with the axes: `G65 P9881`,
then `P9880 K1` at many angles of A and C, `K2` where it is only to be checked, and `P9882`. From
20 positions on it also finds how straight X, Y and Z run where the ball has been, and from 24 on
(three tilts or more) what X and Y turn by as they run, how much longer Y and Z are than X, and how the
cradle gives way under its own weight (`scripts/mill_sag.py` works that out). The panel's page 5-AXIS
writes the program and puts the result to use, CHARTS shows it before and after, TILTS lists the rest.

Table and spindle each carry a ring encoder (Renishaw RESA30, BiSS-C, 26 bits) on one
EL5042. M86 locks the table to the spindle for gear skiving and compares the two rings;
beyond the limit it stops both. The [rotating hob HMI](../../machines/HOBBING.md)
uses M81–M83 with T18 (Ø50 mm, 22 mm bore, module 0.5–2). Use OFFSETS →
HOBBING to write HOB.NGC or OFFSETS → SKIVE to write SKIVE.NGC. The sim.html
hob dialog runs in a separate WebAssembly instance. It uses the same feedback
link with hob starts per work tooth. The shipped native setup is unqualified and inhibits hobbing.

The drawbar of the spindle has three switches: released, closed on a tool, closed on nothing (`tool_missing`).
M6 stops if the pocket was empty, and everything stops if a clamped tool comes out. [`machines/spindle.html`](../../machines/spindle.html)
shows the spindle cut open.

Its sensors (temperatures, vibration, place of the drawbar, pressure of the release oil) are modelled by
`SpindleSense` in `sim.cpp` and reach miniOS as signals. The page's list "What is wrong" under Spindle breaks
something: no cooling water, a worn bearing, imbalance, weak springs, a chip, a broken sensor. miniOS shows it
on its page SPINDLE (SERVICE), warns, and stops the machine at the second limit.

The laser is calibrated with T15, a pin of 6.0000 mm with a certified length: `M37 P3` finds the beam's
height, its place across and the width at which it breaks, `M37 P7` only the height, for when the
spindle has grown warm. `M38 P3` and `M38 P7` compare and change nothing (`Q`: how far off it may
be, 0.01 mm unless given). No other tool may calibrate it. "A real machine" puts the beam up to
0.06 mm beside its place. For tools, `M37 P1` measures the length, `M37` length and diameter.
A cutter from 60 mm on is measured from one side, because Y ends before it is past the beam: calibrate first.

For turning, a ring with 48 teeth locks the spindle: M19 turns it to the angle and presses the
ring down with oil, M18 lifts it. The spindle cannot be started while the ring is down, and
everything stops if its two inputs do not agree.

G28 sends the axes to X0, Y190, Z326, A0 and C0, the `home=` values in `topology.tsv`: machine
zero is the middle of the table's face.

M0 pauses a program, and M1 does with the panel's M1 STOP on. A program can also be started at any
line: miniOS works out every G and M code before it, shows the result, and after START brings the
tool, spindle, table, coolant and axes to that state, with Z up first.

Each brake closes when its drive's output goes off, without miniOS, as it is wired
on a real machine. The drive keeps its torque until the brake has closed (object
0x2170), so an E-stop does not let the head drop or the table swing.

## Files

| File | What it is |
|---|---|
| `sim.cpp` | The simulated clock, the machine's physics and the functions the page calls |
| `hal_wasm.cpp` | The platform: timer, network, framebuffer, touch |
| `topology.tsv`, `kinematic.tsv`, `signals.tsv`, `toolpods.tsv`, `ui.sed` | This machine, in place of the defaults the RV64 kernel embeds |
| `mesh/*.obj` | Its parts for the panel's machine view |
| `include/` | The few C headers the C++ ones ask for |
| `../../machines/sim.html`, `sim.js` | The page |
| `../../machines/sim_mill.js` | The 3D model |
| `../../machines/sim_frame.js`, `cad/` | The welded frame, from CAD |
| `../../machines/frame.html`, `frame.js`, `sim_parts.js` | The page with the exploded view, the parts list and the flat patterns |
| `../../machines/sim_tools.js` | Holders, cutters and the tool library |
| `../../machines/sim_stock.js` | The workpieces and how a tool cuts them |
| `../../machines/sim_gear.js` | Shape of gears and skiving cutters |
| `sim_work.hpp` | The workpiece as the probe feels it |
| `../../machines/sim_physics.js` | Force of each tooth, bending, chatter, heat, chips and coolant |
| `../../machines/sim_heat.js` | Heat flowing through the work: shaders on the graphics card, or the same on the processor |
| `../../machines/sim_map.js` | The accuracy map in the 3D view |
| `../../machines/sim_water.js` | Shaders that draw the coolant as a liquid (WebGL2) |
| `../../machines/sim_surface.js` | Colours and surfaces: paint, ground and brushed steel, rubber, concrete |
| `../../machines/sim_shop.js` | The plain room, the light, what is in the electric cabinet and stands behind the machine |
| `../../machines/minios.js` | Loader; also works in Node |

The model has one source. After changing a moving part in `sim_mill.js`, run
`node scripts/wasm_machine_obj.js` and `make wasm`, and the panel shows the same
machine. miniOS takes at most 1024 points per part; the script checks.

The frame is not drawn in JavaScript: `scripts/mill_plates.py` describes every plate, fold
and tube, `scripts/mill_spindle.py` the spindle. [STRUCTURE.md](../../machines/STRUCTURE.md)
says how to change it and what the stress model found.

## Test

```bash
make wasm && node scripts/wasm_test.js     # the control
node scripts/wasm_motion_test.js           # positions, feeds, look-ahead, large programs
node scripts/wasm_tools_test.js            # tool change, tool setter and its cycles, turning
node scripts/wasm_gear_load_test.js        # loaded S and C, air reference and phase trip
node scripts/wasm_gear_test.js             # skives gears and measures them; the panel's page GEAR
node scripts/wasm_probe_test.js            # workpiece probing, the calibration with a ball, straightness, tilts
node scripts/wasm_restart_test.js          # M0, M1, G28 and starting again at every line of a program
node scripts/wasm_cut.js                   # runs each demo and measures what it cut
node scripts/wasm_mill_clearance.js        # the model: nothing touches over the travel
node scripts/sim_physics_test.js           # the physics of the cut, against what can be worked out by hand
node scripts/sim_flow_test.js              # every drop and chip, from the tool to the conveyor, behind the closed door
```

All but the first and the last two take names of single parts, so they can run side by side.
The first runs the machine without a browser: straight-line paths, the demo program,
HOLD, E-STOP, the brake, both Y motors, a drive fault, a lost bus and a touch.

GitHub runs them all (`.github/workflows/simulator.yml`) before it publishes the
page at https://agentdavo.github.io/tinyOS/machines/sim.html.

## Your own programs

Paste one into the page, or use **Open a file…** for anything over 256 KB, up to
1024 MB. A large file is read in pieces while it runs and never leaves your computer.

## Known limits

- The drives, the brake and the loads behind the torque readings are models. Torque
  includes the cutting force the page estimates. Hobbing and power skiving use a separate
  4 kHz shaft load model that disturbs both encoder positions and reports peak phase,
  droop and torque during feed. A program that runs here is not proven
  safe on a real machine.
- Force, heat, chips and coolant use textbook formulas and values (`sim_physics.js`). They
  show cause and effect and do not move the tool: do not take cutting data from them.
- The gear test measures the control and the lock of spindle and table. It knows no bending,
  heat, runout or cutter error, so it does not prove the quality of a real gear.
- The frame and the spindle are a design study with calculated stiffness. Nothing was built or
  measured. The simulator moves them as if they were rigid.
- A restart does not know what the program did to the workpiece, or what an M37 measured in a run
  before the control was switched off.
- Limit switches are not wired to the 3D scene.
- The page on github.io shows its commit and date under the title. An old copy from the browser's cache loads the newer one by itself; a page left open offers it as a link.
- The enclosure is only drawn with "Show the enclosure" ticked; its walls stop coolant and chips either way.
- The door sets `door_closed`, and its lock (`Door` in `sim.cpp`) stands for a safety relay: it is no proof of
  one. With the door open miniOS starts nothing by itself, but it can still be jogged.
- At the ends of X with the tool below about 100 mm above the table, the spindle
  meets the drive or the bearing of the tilting table. miniOS does not check for
  collisions.
- Standard gear blanks take a skiving cutter. The [axial shaping demos](../../machines/SHAPING.md)
  start with solid discs and use a virtual round button in T19.
- The block is a height field with cells of 0.25 mm: the tool can cut from any angle, but not under an
  overhang.
