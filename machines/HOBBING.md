<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Rotating hob and spindle–table synchronisation

Open [spur](sim.html#demo=shape&view=work) or [helix](sim.html#demo=shape_helix&view=work)
and choose **View rotating hob · S + C**. The main START button still
operates the [locked axial shaper](SHAPING.md). The hob dialog has its own
simulation HMI. **Calculate** updates the geometry, phase law, feed, times
and program together. **Run miniOS** executes that program on a dedicated
WebAssembly controller, with the Curvic coupling released. Stop it or close
the dialog to discard that controller. Save the code with **Save .ngc**.
The GEAR page for skiving remains separate.

**Simulation only.** Native miniOS rejects M85 P1 and the hob commands.
The virtual tool and elevated support do not change the real magazine,
H offsets or fixture. Do not send these files to a physical machine.
There is no physical clearance, retention or cutter rating approval.

## What the HMI needs

Enter gear teeth (18–32), signed helix (±10°), right-hand hob starts (1 or
2), cutting speed in m/min, two feeds in mm per work turn and the encoder
phase error limit in µm at the pitch circle. A positive work helix is right
handed. A different start count represents a different tool. These examples
use an external gear of normal module 4, pressure angle 20° and face width
4 mm. Check all values against the drawing and tool certificate. A photograph
cannot establish the bore, starts, module, pressure angle or lead.

The following is the default 6° program. The spur version uses J0 on M81.

```gcode
M85 P1
G90 G21 G54 G94 G49 G80
M5
G28
M18
M81 I20 K4 J6 R20 P1 Q10
M82 Z-2 R2 S120 F0.5 J0.3 I0.020
M83
G28
M30
```

| Block | miniOS simulation meaning |
|---|---|
| M85 P1 | Refuse a native build before any movement |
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

* The reference hob is Ø90 × 107 overall with Ø32 bore, 90 mm toothed
  length and 14 gashes. See [ISO 2490 nominal hob dimensions](https://cdn.standards.iteh.ai/samples/7412/ebb64cb2824e486bba1c6612ad57b741/SIST-ISO-2490-2002.pdf#page=7).
  The [Sandvik C4-391.10-22 025](https://dcngli4g50fhp.cloudfront.net/userfiles/ad/sandvik/documents/sandvik_5757354_catalog.pdf#page=35)
  has a 22 mm mounting diameter. It cannot mount this reference hob
  directly. A compatible keyed arbor, gauge length and end retention
  need engineering review. The drawing of the key is illustrative.
* With gear tooth count Z, normal module m and signed helix β, the pitch
  diameter is m Z / cos β. Hob pitch diameter is 80 mm assuming a 5 mm
  addendum. Lead angle λ = asin(m × starts / 80). The machine tilt is
  −90° + λ − β. At one start the examples use −87.134° and −93.134°.
* Spindle rpm = round(1000 Vc / (π × OD)). C follows S at −starts/Z.
  With axial coordinate h measured from the blank centre, C in turns is
  −S × starts/Z + h sin β / (π m Z), apart from the common phase datum.
  For S = −120 rpm this gives 6 rpm nominal. The encoder link adds
  the differential continuously from Y and Z. The 14 gashes give 28
  edge passages per second. They never multiply the synchronisation ratio.
* At each end allow 27 mm from √(9 × (90 − 9)) plus 2 mm margin.
  Both traverses cover 62 mm. At 3 and 1.8 mm/min this is **55.1 minutes
  of feed**. The slider skips the retracted return. The live controller
  includes it. Setup, phase acquisition and return add time. See
  [Estimating Hob Times](https://www.geartechnology.com/ext/resources/issues/0789x/endoy.pdf#page=3).
* The 20 µm pitch-flank finish allowance gives 58.5 µm radial infeed.
  No flank crown is applied by the hob. The viewer displays a theoretical
  involute clipped to the tool reach. It does not simulate individual chip
  formation, generated trochoids, stock eccentricity or cutting deflection.
* A screening calculation uses the shaper's approximate removed volume
  for the reference blank, or integrated tooth spaces for changed geometry.
  Charge that volume to the entire rough traverse at an assumed equivalent
  20 µm chip thickness. With the simulator C45 constants this gives about
  29–30 N mean tangential force and 1.33 N·m. This includes air travel and
  cannot predict individual gash peaks, shaft stress or required drive rating.
* The worst axial projection of the hob cylinder is 45 cos δ + 53.5 |sin δ|,
  where δ = λ − β. Add 31 mm travel each way to get a minimum centre height
  of about 79 mm in the default examples. The existing 50 mm setup interferes
  with the table. The 100 mm virtual fixture clears this cylinder only.
  Check the whole spindle, arbor, support, clamps, tilt sweep and trunnion
  against a measured assembly before considering any hardware implementation.

Run `node scripts/sim_hob_test.js` for the geometry and post. With a fresh
`make wasm`, run `node scripts/wasm_hob_test.js` for both encoder traces
and invalid inputs. `node scripts/wasm_hob_cycle_test.js` exercises a complete
accelerated 18-tooth, two-start simulation including release.
