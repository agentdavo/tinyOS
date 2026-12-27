<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# The frame and the spindle of the browser machine

A design study in CAD (Open CASCADE), with a finite element model of the whole
machine. Nobody has built it. [Pull it apart on screen](https://agentdavo.github.io/tinyOS/machines/frame.html):
that page has every plate with its flat pattern, the parts list and the weights.

## How it is made

- **Weldments** of laser-cut S355J2 plate for base, bridge, X carriage, Z ram and tilting
  cradle, stress relieved before the seats of guides and bearings are milled.
- **Tabs, slots and notches** on every plate of the five weldments, so that they hold
  themselves in place before welding: see below.
- **Hollow sections** for the rack behind the machine that carries the tool chain, and a welded box
  for the arm that swaps the tools.
- **Folded sheet**, 2 and 3 mm, for chip tray, drip pan, covers, motor hood, shutter and the
  trough of the chip conveyor, which runs under the table and out at the back. It carries no load. Flat lengths take the neutral line at 0.42 of the thickness.
- **Polymer concrete** in the two side walls of the base, poured through holes in the bottom.
- A **tuned damper**, 7.5 kg of lead on rubber, inside the ram around the tail of the spindle.

- **Guides**: THK SPS20LR, caged balls, rails 30 mm wide, blocks 28 mm high and 150.5 mm long, on
  X, Y and Z. They carry the same load in all four directions, which the flatter SPR does not. The
  sizes are from THK's catalogue and pages, not from its CAD files, and the shape of the ball
  grooves is only drawn after its pictures.

## Putting it together

`scripts/mill_joints.py` cuts the joints. Each tab fits its slot in one place, the long and
the cross ribs of the base are notched into each other, and inner corners are relieved so
that edges seat fully. Every plate goes on in one straight push, in the order the page shows
for each weldment; the order was tried in the CAD model and nothing blocks another plate.

- A slot is 0.3 mm plus 2 % of the plate's thickness wider than the plate, and 0.4 mm longer
  than the tab. Hot-rolled plate varies by more than that: **measure the plate you get** and
  change `play()` before cutting.
- Tabs end 0.5 mm below the outer face, for a weld in the slot. None lies under a rail, a
  guide block, the motor's bolts or the Z nut.
- The part's number is on the layer `MARK` of its DXF, to be engraved.
- It still takes clamps, a check of the diagonals and tack welds all round before the seams.
  Welding pulls the frame out of true; the seats are milled afterwards.
- The 35 and 40 mm plates are beyond most laser cutters: flame or water jet.

## What the model says

Stiffness is between spindle and table: how many newtons bend it by a thousandth of a
millimetre. 20 in X and Y and 30 to 40 in Z was the aim.

| | X | Y | Z |
| --- | --- | --- | --- |
| Stiffness, N/µm | 12.0 | 14.1 | 37.2 |
| The same with the spindle turning on its bearings | 10.6 | 12.2 | 32.5 |
| Weakest against a swinging force, N/µm | 1.2 | 0.9 | 3.2 |
| The same with the 7.5 kg damper | 2.0 | 2.8 | not worked out |

- Natural frequencies: 75, 85, 109 and 137 Hz.
- **X and Y stay below the aim.** A quarter of what gives way in X is the X guides and screw, then
  the ram (19 %), the Z guides and screw (15 %) and the cradle (10 %). The size 20 guides made the
  machine a little softer in X and Y than the larger ones before them, and stiffer in Z. Thicker plate alone does not get
  to 20: 5 mm more on the front of the bridge, the feet and the cheeks was worth 1 % in X.
- **Filling the base does little for stiffness.** On the frame before this one, side walls hollow,
  side walls filled (186 kg) and the whole base filled (625 kg) gave 13.4, 13.7 and 13.8 N/µm in X.
  Now the walls hold 179 kg. The filling is there
  for damping, which the model only estimates.
- Stress is small: 2 MPa from the weight, 6 MPa from 1,000 N at the tool.
- What its own weight does as the axes move (`python scripts/mill_sag.py`, elements of 80 mm):
  the tool hangs 22 µm lower than without weight, which changes by up to 1 µm when Y moves 100 mm
  either way and by 0.1 µm when X moves 78 mm. When Z goes up by 140 mm it shifts 5 µm in Y. The cradle twists by
  7 µrad times the sine of the tilt and droops by up to 0.5 µm. A workpiece of 20 kg with its middle
  60 mm over the table twists it by another 17 µrad: 1.7 µm at 100 mm, on its side. The ball
  calibration finds all of this but the workpiece, which is not on the table then.
- Heat: if bridge, carriage, ram and spindle get 1 °C warmer than the base, the tool moves
  3.0 µm in Y and 2.4 µm in Z.
- With the table on its side the A motor has to hold 30 Nm. Its peak is 52.7 Nm; for longer
  than a moment, the brake has to hold it.

## The spindle

`python scripts/mill_spindle.py` prints the calculation.

- 15,000 rpm on four SKF 71912 ACE/HCP4A in front and two 71909 ACE/HCP4A behind. With grease
  such a set of four reaches 14,720 rpm, so it needs **oil-air lubrication** (23,040 rpm).
- About 87 N/µm sideways at the nose, at rest. First bending at 557 Hz; it turns at 250 Hz.
- **Held for turning** by a ring with 48 face teeth that grips the shaft and the housing at once.
  Cutting forces then pass by the bearings and the motor. 120 bar of oil give 23.8 kN, 1.5
  times what 2,000 N at the edge needs. 48 teeth fit the control's steps of 22.5°. M19 presses it
  down and M18 lifts it; two inputs say where it is (`machine/spindlelock.cpp`).
- **Tool clamp** for Capto C3: segments that spread into the groove inside the holder, pulled
  with 12 kN by disc springs, so a tool stays in when power or pressure goes. Oil lets it go.

## What it does not know

- The guides, bearings, screws and feet are springs with values from handbooks and catalogues.
  Damping is the least certain of all: treat the dynamic figures as a comparison.
- Welds count as perfect. Bolted joints other than the guides are missing.
- One pose: all axes in the middle, table level. Neither the servo drives nor the magazine's
  rack are in it.
- The 12 kN of the tool clamp are scaled from a larger Capto size, not from ISO 26623. The
  lock, the segments, the shaft's fatigue and the heat of the motor have not been analysed.
- The slots count as welded shut.
- No drawing has tolerances, weld sizes or bolt holes. An engineer has to check the design
  before anyone cuts steel.

## Changing it

```bash
pip install netgen-mesher ngsolve scipy numpy
python scripts/mill_structure.py                          # solve it, two to five minutes
python scripts/mill_structure.py --set ram=20 --set fill=none   # the same with other sizes
python scripts/mill_structure.py --page machines/sim_parts.js   # solve it and write the parts page
python scripts/mill_structure.py --mesh machines/sim_frame.js   # the frame for the simulator
python scripts/mill_structure.py --step machines/cad            # the weldments as STEP
node scripts/wasm_machine_obj.js && make wasm             # the machine on miniOS's own screen
node scripts/wasm_mill_clearance.js                       # does anything touch?
```

The sizes are in `DESIGN` in `scripts/mill_structure.py`, the plates in
`scripts/mill_plates.py`, the joints in `scripts/mill_joints.py`.
