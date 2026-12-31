<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Rotating hob and spindle–table synchronisation

Select **Rotating hob** from the demo menu or run the [spur](sim.html#demo=hob&view=hob&run=1&speed=10)
or [6° helix](sim.html#demo=hob_helix&view=hob&run=1&speed=10) at 10×. **Hob contact** frames the
extended T18 C4 holder and the raised blank. These simulations use 45 m/min
(286 rpm), rough and finish feeds of 1 and 0.6 mm per work revolution and
20 µm normal finishing stock. The blank shows the ideal generating envelope
at each layer based on measured pose during synchronised feed. It does
not resolve individual gash impacts, runout or profile errors.

**Hobbing · T18** opens the separate setup study with the selected demo
parameters. From other demos it opens with the slower 34 m/min defaults.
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

The following is the slower default 6° setup program. The spur version uses J0 on M81.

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
spindle gauge. Work centre is 66 mm above the simulator's default G54,
116 mm above the platter. Start a fresh instance for each job. Block
search across the hob cycle is refused. M86–M88 are for skiving only.

## Stepped fixture and clearance

The simulator seats the 4 mm blank at Z114 on a hollow steel mandrel. Its Ø40 foot
extends to Z64 and the Ø22 nose carries the blank. The through bore is Ø9.6.
The [fixture](FITS.md#fixture-and-scale) requires a preformed 16 mm bore with two flats 13.5 mm apart, a drive dowel in the foot and a central draw screw. Wet slip resistance, retention and dynamic balance require proof. The physical
controller still uses the programmed work datum.

The previous 100 mm work centre interfered with a Z rail at the bottom of the
6° helical pass. At 116 mm the projected separation between the Ø260 platter
and the rail exceeds 11.03 mm throughout the helical feed and 25.56 mm on
the spur feed. The hob clears the mandrel nose by at least 6.50 mm and the
shoulder by at least 6.84 mm in both demos. The 5 mm screen is a nominal
design allowance. It does not establish a safe machine envelope.

Run `node scripts/sim_hob_test.js` for the continuous feed bounds and
`node scripts/wasm_hob_demo_test.js --full` for both replays including
returns at 40 ms intervals. The YZ test projects the head boxes and the full
30 mm rim, dropped scale and reader support onto their separating axes. It conservatively ignores X separation.
The platter is axisymmetric, so C rotation alone leaves this test unchanged.
The test excludes the work, clamps, tool, covers, runout and deflection.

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
  at 50 mm height for the body alone. The simulation uses 116 mm.
  Check the whole spindle, arbor, support, clamps, tilt sweep and trunnion
  against a measured assembly before considering any hardware implementation.

## Feedback and hardware status

The [design](STRUCTURE.md) uses Renishaw RESOLUTE readheads. The C ring has an additional, electrically independent −X head reserved for [drive commutation](C_DRIVE.md). The +X head and the spindle head continue to provide the synchronisation measurements.
The C table uses Ø255 mm on channel 1 and S uses Ø75 mm on channel 2. Each
26-bit BiSS-C link terminates at a two-channel [Beckhoff EL5042](https://www.beckhoff.com/en-en/products/i-o/ethercat-terminals/el-ed5xxx-position-measurement/el5042.html).
The terminal supplies the EtherCAT process data. See the [Renishaw ordering table](https://www.renishaw.com/resourcecentre/download/%286b1c98777ab2431a88f7e02cdc70d9d0%29?userLanguage=en#page=16)
and [simulator bindings](../hal/wasm/topology.tsv). The simulated readheads
use the 23-bit shaft counts shifted by three bits with distinct fixed offsets.
The phase loop compares the two ring readings from a common frame. The dialog
estimates speed over 200 ms from the shaft counters. Resolution, relative
sample delay, installed accuracy and mechanical runout need independent checks.

**Physical hobbing is on hold.** The [physical topology](../devices/embedded_topology.tsv)
now maps A, C and S on ec0 with both ring inputs on one EL5042 at slot 5.
The [hardware plan](../HARDWARE_PORT.md#physical-ethercat-plan-for-the-rotary-axes)
lists the proposed order and timing checks. Actual slave identities, feedback
and installed timing still need verification.

M85 P1 remains a simulation guard. Native M81–83 and HOBRUN.NGC generation
require a machine-specific [qualification](../machine/hobbing.hpp) which is
empty in this build. The first-article path is limited to a pre-staged T18,
Ø50 × Ø22, RH single start, module 2, 20 teeth, 20° pressure angle, straight
teeth, 4 mm face. G54 Z is the blank mid-plane. The physical path uses a
measured cutter mid-plane and has no virtual riser. It checks the guard,
clamp, parked changer, released coupling, spindle health, axis limits, job,
offsets and overrides. A hob link requires two fresh 26-bit feedback inputs
and torque telemetry every servo cycle. A missing pair or a qualified torque
trip requests a coordinated stop. Safety-rated guarding and stopping are
independent of these software checks.

Before release, capture a live bus inventory and verify physical input
assignment, polarity, status, timing, drive scaling and stop behaviour.
Verify spindle release and retention under load, tooling, measured runout,
fixture and complete swept envelope, including entry and withdrawal.
[Spindle review](spindle_3a2.md) and [gripper study](spindle_4a7.md)
leave physical evidence outstanding. Validate unloaded tracking, then
compare recorded drive and ring traces with a qualified first article.
No real motion, tooling qualification or production feed approval occurred here.

## Loaded simulation

Both simulator views and the WASM touchscreen run the same 4 kHz model.
Each pass integrates the change in involute space over 384 radial bins.
Estimated removal rate follows measured axial motion and engagement.
For C45, kc1.1 = 1700 N/mm², mc = 0.25 and assumed chip thickness 0.020 mm.
A ±20% sinusoid at gash or cutter-tooth frequency approximates ripple.
Resolving power along the relative pitch velocity with an assumed transverse
force of 15% gives signed cutting torques. A shaft can assist the cut.
The rough traverse mean above includes air. Peaks below are independent
absolute maxima during feed, including drag for motor torque.

S and C use a second-order disturbance response with damping ratio 0.8,
assumed natural frequencies 160 and 80 Hz and torque caps 22 and 14.2 N·m. [C motor sizing](C_MOTOR.md) uses a 0.18 kg·m² inertia budget and 2 N·m running drag.
The unloaded motion is ideal. Modelled lag moves the simulated encoders
before the controller reads them. Peak speed loss is the largest modelled
underspeed relative to unloaded motion, independent of the 200 ms display
average. The trip thresholds have not been relaxed. Results depend on
the assumed gains, chip geometry and force direction. They exclude drive
latency, structural modes, bearing compliance, start-up torque and real
chip-by-chip peaks. For context see [hobbing work torque](https://www.jstage.jst.go.jp/article/jjspe1986/54/1/54_1_132/_article/-char/en)
and [skiving forces](https://eprints.whiterose.ac.uk/id/eprint/174381/1/machines-09-00095-v2.pdf#page=4).

| C45 program | Cycle s | Motor S / C N·m | Cut S / C N·m | S drop rpm | Phase / limit µm |
|---|---:|---:|---:|---:|---:|
| demo_hob | 439.35 | 8.406 / 2.591 | 7.878 / 1.059 | 1.863 | 0.440 / 10.001 |
| demo_hob_helix | 440.40 | 8.396 / 3.353 | 7.868 / 1.798 | 1.869 | 0.413 / 9.999 |
| demo_gear | 380.50 | 0.695 / 10.183 | 1.140 / 9.197 | 0.310 | 1.636 / 2.853 |
| demo_ring | 114.50 | 1.244 / 4.023 | 0.932 / 2.343 | 0.145 | 0.281 / 2.619 |

Both hob peaks fit the 7 N·m sustained planning budget in this model. The external skive exceeds the 9.6 N·m continuous rating. Passing the phase monitor does not qualify skiving duty. Check RMS current, thermal soak and overload duration or reduce chip load before any hardware trial.

Cycle time includes setup and release, sampled at 50 ms. Q10 is rounded
to whole phase counts. Combined demo_gear_both completed 18 passes in
673.45 s. Its external operation reached 10.313 N·m on C. Peaks reset on each new cutting operation. The old external
and internal F0.4 examples tripped at 4.034 and 2.728 µm respectively.
The standalone replacements use F0.06 P10 and F0.10 P5. The external
unloaded reference gave 0.022 µm with zero droop. With 5× cutting load
and S at 30 Hz the revised external program tripped at 3.945 µm.
These are sensitivity checks on the model.

Run `node scripts/wasm_gear_load_test.js` for complete loaded programs,
an unloaded reference and deliberate loss of sync. The optional WASM hook
`sim_gear_model(kc, scalePercent, sHz, cHz, transversePercent)` only accepts
changes between operations. Geometry regressions explicitly use zero load.

Run `node scripts/sim_hob_test.js` for the geometry and post. With a fresh
`make wasm`, test the panel with `node scripts/wasm_gear_test.js hobpage page`.
Run `node scripts/wasm_hob_test.js` for both encoder traces
and invalid inputs. `node scripts/wasm_hob_cycle_test.js` exercises a complete
accelerated 18-tooth, two-start simulation including release. Append
`spur` or `helix` to exercise a default 20-tooth C45 example.
