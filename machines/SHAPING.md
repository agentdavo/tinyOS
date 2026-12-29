<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Involute gears from solid with a locked spindle

For the rotating cutter, see [Hob HMI and M81–M83](HOBBING.md).

In [sim.html](sim.html) choose [Spur involute](sim.html#demo=shape&view=work)
or [Helical involute](sim.html#demo=shape_helix&view=work). Both start
with an unbored cylinder. The slider and Replay cuts show the planned top
section independently of the machine. Teal traces the final gap, amber the
cutter. RESET then START runs the actual streamed program. The 3D stock
changes only when the measured tool passes through it. Fit fresh stock
before restarting. The full simulated cycle is estimated at under two hours.

**Simulation only.** In the two studies T19 represents a relieved circular
button of measured radius 2.010 mm. The physical tool record is still a
slot mill. Never run the program on hardware or use that mill as a shaper.
The ideal edge has no preferred azimuth. A fixed single-sided edge cannot
follow the same XY orbit. This is axial form shaping with a stationary
tool. Hobbing requires rotation of the hob.

## Geometry and sequence

| Parameter | Spur | Right-hand helix |
|---|---:|---:|
| Normal module / teeth / normal pressure angle | 4 / 20 / 20° | 4 / 20 / 20° |
| Helix angle | 0° | 6° |
| Blank OD × face, mm | 88 × 4 | 88.441 × 4 |
| Pitch diameter, mm | 80 | 80.441 |
| Root diameter, mm | 70 | 70.441 |
| Mid-face stock above the end profile | 0 | 8 µm |
| Strokes per space / gear | 552 / 11,040 | 554 / 11,080 |
| Estimated removal, cm³ | 4.57 | 4.58 |
| Estimated controller time at 100% | 1 h 35 min | 1 h 56 min |

G54 is at the top centre of the blank, 50 mm above the table. The stand
leaves room for the button to exit. The central groove and both sides are roughed with
up to 80 µm centre spacing and 20 µm of normal stock remaining. A separate
contour finishes the root, tangent and both flanks. The finishing locations
are spaced at up to 90 µm along the offset curve. A 20 µm normal allowance
is different from a 20 µm limit on instantaneous chip thickness. At the root
transition the calculated local thickness reaches about 28 µm. Resetting
from one branch to the next happens above the work.

The [normal-system gear equations](https://www.kggear.co.jp/en/wp-content/themes/bizvektor-global-edition/pdf/9.3_Calculation-for-the-Normal-standard-helical-gear_TechnicalData_KGSTOCKGEARS.pdf)
use pitch radius r = mₙ z / (2 cos β). The transverse pressure angle
satisfies tan αₜ = tan αₙ / cos β. Base radius rb = r cos αₜ. For each
roll parameter t the radius is rb √(1+t²). The space half-angle is the
base half-angle plus t − atan(t). Offset the contact point along the
normal into the gap by the tool radius. Arc length along this offset is
rb t²/2 + Rtool t. The path samples equal arc lengths. Below the base circle
the model uses a tangent extension, round tool fillet and circular root.
This root differs from a hob-generated trochoid. Check mating tip clearance,
root strength and contact ratio for the intended pair.

C follows the helix through the face by approximately 0.599° using
C = h tan β / r in radians, where h is signed height from the top.
Across the face A varies from +0.04° to −0.04° (the exit reaches −0.053°) around a pivot 25 mm below G54. Y and Z
compensate this motion. Four linear intervals approximate the parabolic
8 µm increase in cutter offset at mid-face. This leaves extra material
on both flanks and the root. The model assumes transverse disc contact.
It omits edge-plane tilt, tool clearance angles, elastic deflection,
runout, chip packing, retention and fixture compliance.

## Force and time estimates

The simulator uses the existing material inputs in [sim_physics.js](sim_physics.js).
A [Kienzle cutting-force model](https://document.kdu.edu.ua/info_zab/131_1946.pdf#page=80)
integrates kc1.1 × h^(1−mc) × ds along the engaged edge, with h and ds in
mm. At 720 points around the button the local uncut thickness is the inward
normal distance to the nearest previous disc, clipped to the OD.
The peak is the highest predicted axial force at an end or the middle.
The mean weights each stroke equally and uses the two ends and mid-face
with Simpson weights. It excludes return and setup time.

| Material assumption | kc1.1, N/mm² | mc | Rough / finish peak Z, N | Mean Z spur / helical, N |
|---|---:|---:|---:|---:|
| C45 steel | 1,700 | 0.25 | 1,128 / 327 | 370 / 370 |
| 6082 aluminium | 700 | 0.25 | 465 / 135 | 153 / 152 |

These are screening estimates. The material constants have not been
calibrated for this edge at 50–60 mm/s. At low speeds and micron-scale
thickness, ploughing, built-up edge and edge radius can dominate.
The force is axial. It does not give spindle holding torque or the X/Y
reactions. The display reports planned load for the active stroke.
The controller dynamics receive no synthetic shaping load. No stress,
tool life or safe feed rating follows from these estimates.

The feed stroke is 5.2 mm, from +0.55 to −4.65. F3600 roughs and
F3000 finishes. At a 5 mm screw lead this requests 720 and 600 motor
rpm before acceleration limits. Nominal Z deflection under a 1,128 N
load at 34.84 N/µm would be 32 µm. The 327 N finish estimate gives 9 µm.
Validate load, duty, fixture, impact, edge and axis capacity separately.
The 0.25 mm edge leaves 0.4 mm below the face. G0 centres the neck on
wide-offset passes before radial withdrawal. Otherwise it goes directly
to 0.55 mm outside the blank. All upstrokes remain outside the OD.

The time model interpolates miniOS exact-stop intervals measured in a sparse
motion-only sample at one azimuth using quarter points of each branch. It accounts for setup, the change
between flanks, index moves and shutdown. These projections exclude
manual work, wear checks, tool changes during the cut, streaming stalls
and variation with azimuth. The helix has only 3.5 minutes of margin against a two-hour target.
The displayed times are simulated machine
time, independent of browser playback speed.

## Control and verification

* M85 P1 rejects the demo on native miniOS before setup. Other controllers
  can interpret these words differently. Unexpanded templates end at M30.
* M5, G28, T19 M6 and M37 prepare the tool. M19 R0 engages the toothed
  coupling once. G43 H19 applies the measured length. Plain M85 checks
  positive engagement before every stroke. The ring service monitors loss.
  G61 selects exact stops. G0 and G1 post X Y Z A C positions. M18 releases
  only after clearance. No servo-only holding torque is credited.
* Save full simulation G-code in the page exports the same stream used by
  START. The two checked-in templates expand with [sim_shape.js](sim_shape.js).
  `node scripts/shape_demo.js` writes the full files under `build/`.
* `node scripts/shape_demo.js --check` verifies the rounded posted vertices,
  cutter step, swept profiles at 13 heights, crown, volume and numerical
  force convergence. The ideal geometric profile calculation uses 5 µm
  radial bins. The 3D display uses 50 µm bins, with angular limits obtained
  from the encoder positions. Neither establishes machine accuracy.
* Use `node scripts/sim_shape_test.js` to replay all cuts on the 3D stock.
* After `make wasm`, `node scripts/wasm_shape_test.js` checks an open lock
  and the first five complete downstrokes in each full stream.
  `node scripts/shape_time.js` repeats the sparse timing measurement without
  stock. It deliberately skips material and cannot be used for cutting.
  A complete multi-hour controller run has not been performed.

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
