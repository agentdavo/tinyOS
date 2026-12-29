<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Rotating hob and spindle–table synchronisation

Open [spur](sim.html#demo=shape&view=work) or [helix](sim.html#demo=shape_helix&view=work)
and choose **Hobbing · T18**. The button also works from other demos.
The normal START button operates the selected main program.
The hob dialog has a dedicated controller. **Calculate** updates the geometry, phase law, feed, times
and program together. **Run miniOS** executes that program on a dedicated
WebAssembly controller, with the Curvic coupling released. Stop it or close
the dialog to discard that controller. Save the code with **Save .ngc**.
On the touchscreen use **OFFSETS → SKIVE** for power skiving or
**OFFSETS → HOBBING** for the external hob. Tap the field name, then
use the signed step keys in units of the last displayed digit.
**Write HOB.NGC** selects the program in the simulator without starting it.
**Write SKIVE.NGC** builds M86–M88 for the enabled external and/or internal
sets. The skiving page shows the selected set's cutter, signed C/S ratio,
feed, feed-only time, blank, pitch, depth and table speed. Both pages show
encoder phase error, peak, limit and active pass. LOAD shows signed S and C
torque in percent of peak in this drive profile. Missing feedback shows
dashes. Confirm drive-specific scaling before interpreting hardware data. Use the dedicated
sim.html hob dialog for the rolling contact preview. Ordinary milling
stock cannot model this cut.

**Simulation only.** Native miniOS rejects M85 P1 and the hob commands.
The virtual tool and elevated support do not change the real magazine,
H offsets or fixture. Do not send these files to a physical machine.
There is no physical clearance, retention or cutter rating approval.

## What the HMI needs

Enter normal module (0.50–2.00), gear teeth (18–32), signed helix (±10°), right-hand hob starts (1 or
2), cutting speed (10–47.1 m/min), two feeds in mm per work turn and the encoder
phase error limit in µm at the pitch circle. A positive work helix is right
handed. Changing module or starts models a different cutter in the same T18 envelope. These examples
use an external gear of normal module 2, pressure angle 20° and face width
4 mm. Check all values against the drawing and tool certificate. A photograph
cannot establish the bore, starts, module, pressure angle or lead.

The following is the default 6° program. The spur version uses J0 on M81.

```gcode
M85 P1
G90 G21 G54 G94 G49 G80
M5
G28
T18 M6
M18
M81 I20 K2 J6 R20 P1 Q10
M82 Z-2 R2 S216 F0.5 J0.3 I0.020
M83
G28
M30
```

| Block | miniOS simulation meaning |
|---|---|
| M85 P1 | Refuse a native build before any movement |
| T18 M6 | Change to the RH hob. The original spot drill remains in the library |
| M18 | Lift the toothed coupling |
| M81 | I gear teeth, K normal module, J signed helix, R pressure angle, P hob starts, Q sync limit in µm. Phase spindle and C using the existing encoder link |
| M82 | Z and R face bounds from the virtual centre, S spindle rpm magnitude, F rough and J finish feed per table revolution. I is finishing stock in mm normal to the pitch flank |
| M83 | Stop and release electronic gearing |

S rotates in the negative miniOS direction for this right-hand reference.
The physical coupling stays up. M81 uses the existing spindle orientation,
table phasing and feedback monitor. M82 checks the programmed range, waits
for synchronisation, feeds from high to low twice, and retracts radially
before returning to the high end. The tool centre is 100 mm below the
spindle gauge. Work centre is 50 mm above the simulator's default G54,
100 mm above the platter. Start a fresh instance for each job. Block
search across the hob cycle is refused. M86–M88 are for skiving only.

## Calculations and limits

* The virtual T18 has Ø50 mm OD and Ø22 mm bore. Assumed dimensions are
  40 mm overall, 32 mm cutting length and 14 gashes. The 40 mm extension
  and 40 mm carrier place the cutting mid-plane 100 mm from the gauge,
  20 mm above the tip. This is a custom envelope. The
  [ISO 2490 nominal dimensions](https://cdn.standards.iteh.ai/samples/7412/ebb64cb2824e486bba1c6612ad57b741/SIST-ISO-2490-2002.pdf#page=7)
  list Ø71/27 for module 2. The Ø22 mounting diameter of the
  [Sandvik C4-391.10-22 025](https://dcngli4g50fhp.cloudfront.net/userfiles/ad/sandvik/documents/sandvik_5757354_catalog.pdf#page=35)
  matches the requested bore nominally. Confirm pilot length, key, clamping,
  mounting faces, runout and cutting length on actual drawings.
* With gear tooth count Z, normal module m and signed helix β, the pitch
  diameter is m Z / cos β. Hob pitch diameter D = 50 − 2.5 m mm assuming
  1.25 m addendum. Lead angle λ = asin(m × starts / D). The machine tilt
  is −90° + λ − β. At one start the examples use −87.453° and −93.453°.
* Spindle rpm = round(1000 Vc / (π × OD)). C follows S at −starts/Z.
  With axial coordinate h measured from the blank centre, C in turns is
  −S × starts/Z + h sin β / (π m Z), apart from the common phase datum.
  For S = −216 rpm this gives 10.8 rpm nominal. The encoder link adds
  the differential continuously from Y and Z. For each descending pass,
  speed = F × nominal C rpm / (1 + F sin β / (π m Z)). The controller
  counts master spindle turns to retain fractional work rpm. The 14 gashes give 50.4
  edge passages per second. They never multiply the synchronisation ratio.
* At each end allow ceil(√(depth × (50 − depth))) + 2 mm with depth
  2.25 m. Both default traverses cover 38 mm each. For spur teeth, at 5.4 and 3.24 mm/min
  this is **18.77 minutes
  of feed**. The slider skips the retracted return. The live controller
  includes it. Setup, phase acquisition and return add time. See
  [Estimating Hob Times](https://www.geartechnology.com/ext/resources/issues/0789x/endoy.pdf#page=3).
* The 20 µm pitch-flank finish allowance gives 58.5 µm radial infeed.
  No flank crown is applied by the hob. The viewer displays a theoretical
  involute clipped to the tool reach. It does not simulate individual chip
  formation, generated trochoids, stock eccentricity or cutting deflection.
* A screening calculation integrates the involute tooth spaces for a solid
  blank with approximate roots. Separate the finish stock, distribute
  each annulus over its projected engagement and assume 20 µm equivalent
  chip thickness. For C45 the default rough-traverse average including air
  is about 22 N tangential and 0.55 N·m. This cannot predict individual
  gash peaks, shaft stress or required drive rating.
* The worst axial projection of the hob cylinder is 25 cos δ + 20 |sin δ|,
  where δ = λ − β. Add 19 mm travel each way for minimum centre heights
  of 44.86 and 45.16 mm in the two examples. This leaves 5.14 and 4.84 mm
  at 50 mm height for the body alone. The simulation uses 100 mm.
  Check the whole spindle, arbor, support, clamps, tilt sweep and trunnion
  against a measured assembly before considering any hardware implementation.

## Speed and torque

The dialog samples S and C ring counts over 200 ms. The commanded spindle
speed is shown separately. Compare C to the expected ratio including the
helix term, and monitor the phase error throughout both passes. At a
constant target speed, changing engagement changes the torque demand.
The dedicated dialog injects the estimated cut into the simulated spindle
load. C shows inertia and friction only. The signed drive percentages
include motor losses. The WASM load model uses peak references of 22 N·m
for S and 58 N·m for C. This telemetry does not simulate loss of speed
under torque saturation or establish the actual machine's capacity.
The touchscreen alone has no material model.

Run `node scripts/sim_hob_test.js` for the geometry and post. With a fresh
`make wasm`, test the panel with `node scripts/wasm_gear_test.js hobpage page`.
Run `node scripts/wasm_hob_test.js` for both encoder traces
and invalid inputs. `node scripts/wasm_hob_cycle_test.js` exercises a complete
accelerated 18-tooth, two-start simulation including release. Append
`spur` or `helix` to exercise a default 20-tooth C45 example.
