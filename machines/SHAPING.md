<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Locked spindle and axial gear root finishing

Select [spur](sim.html#demo=shape&view=work) or [helical](sim.html#demo=shape_helix&view=work)
and press RESET then START. The simulated ER holder in T19 carries an
ideal relieved circular button, nominal Ø4. The paths and pre-cut slots
use its simulated measured radius of 2.010 mm. The magazine and controller retain
the T19 slot mill record. Only these two simulated stocks substitute
the edge in the 3D model. **Never use a slot mill for this operation.**

## What the paths demonstrate

X and Y move the tool around the circumference, indexing every 18°.
A round edge has no preferred azimuth. A one-sided tool would need to
be reoriented or the work would need to index. The spindle stays locked
through all 40 downstrokes. This is intermittent axial shaping of
pre-cut spaces. Conventional hobbing needs a rotating cutter.

The examples use a 20-space, module 4 external gear with a 4 mm face.
G54 is at the centre of its top, 50 mm above the table. The stock already
has its flanks and rounded slots, with 40 µm left at each root.
The cutter feeds through Z, clears radially below the blank, rises
outside it, then moves to the next approach. The support leaves the
underside clear. Never assume a solid fixture has this clearance.

* The spur program holds A and C at zero. Each pass removes a nominal
  20 µm radially.
* The 6° right-hand example varies C by about 0.599° through the 4 mm
  face. For height h relative to the top, C in radians is h × tan(helix)
  divided by pitch radius. C returns at clearance after each stroke.
  The axis signs follow this simulator's negative table rotations.
* The helical example varies A from +0.04° to −0.04°. Y and Z compensate
  for the 25 mm trunnion pivot. X and Y program the radial relief. The
  centre retains 8 µm more material than the ends, with 16 µm radial
  cuts at the centre and 20 µm at the ends. This is an example of root
  crowning. The program does not generate or certify involute flank crown.

The blank uses polar sections sampled at 13 heights. Measured tool
positions intersect the sections on the downstroke. Each individual
space records the round edge sweep. The model checks lead, overcut,
return direction and spindle lock. It idealises the neck and corners.
Cutting forces, chip escape, relief angles, tilt-induced contact and
elastic deflection need independent validation. 20 µm is programmed
infeed, not an accuracy claim or a proven chip load.

## Codes and verification

| Block | Purpose |
|---|---|
| M85 P1 | Simulator setup guard before any motion. A native miniOS build refuses this block |
| G90 G21 G54 G94 G61 | Absolute millimetres, work coordinates, feed per minute and exact stops |
| M5, T19 M6, M37 | Stop, change holder and measure |
| M19 R0 | Orient once and engage the configured toothed lock |
| M85 | New miniOS check for a confirmed ring at the commanded angle with spindle drive off and C in positioning mode |
| G43 H19 | Apply the measured length |
| G0, G1 | Position clear, then interpolate X Y Z A C as posted |
| M18 | Release only once clear of the work |

M85 is a separate check before each downstroke. The existing ring service
monitors engagement and trips on loss. Servo orientation alone fails M85.
Program restart across this check is refused. Use a fresh blank and start
from the beginning. M86–M88 remain dedicated to skiving. P1 checks only
the virtual setup. Always use plain M85 to check engagement. Keep these
programs off hardware. Other controllers may interpret these codes differently.

## Holding torque

The [Siemens 1FE1 configuration manual](https://cache.industry.siemens.com/dl/files/294/109771294/att_1001473/v1/1FE1_config_man_0919_en-US.pdf#page=130)
lists 11 N·m at 12,500 rpm for the modelled 1FE1042-6WN. That rating
cannot establish the installed continuous standstill torque. The drive,
motor winding, low-speed current limit, feedback, cooling and duration
all matter. For water-cooled motors held at standstill torque beyond
one minute, [Siemens' thermal protection guidance](https://cache.industry.siemens.com/dl/files/294/109771294/att_1001473/v1/1FE1_config_man_0919_en-US.pdf#page=53)
warns of uneven phase heating. It calls for up to 20% reduction in
permanent standstill torque and winding protection. Do not apply this
percentage to the high-speed rating to estimate holding torque.
Check the installed system and mechanical lock independently.

The moment about the spindle axis is |x Fy − y Fx| with x and y measured
from the spindle centre in metres. The orbit radius on the blank is not
the lever arm on the spindle. A tangential 500 N at 2 mm would produce
1 N·m. The same force at 22 mm would produce 11 N·m. Axial force loads the
thrust bearings and can cause bending when offset. These are examples,
not predictions of button force. The existing 48-tooth lock sizing uses
a separate turning case of 2,000 N at 22 mm. Confirm the hardware, tooth
contact, clamp pressure, retention and monitored loss response before any
physical trial. The simulator cannot establish an allowable torque.

Regenerate with `node scripts/shape_demo.js`. Check the files with
`node scripts/shape_demo.js --check`. Build using `make wasm`, then
run `node scripts/wasm_shape_test.js` to exercise both programs.
