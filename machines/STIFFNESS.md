<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Static stiffness of the original mill

This comparison uses the original 690 mm Z rails. The [revised four-block
design](HEAD_STUDY.md) is now the default.

These are predictions for X and Y centred, the table level and the spindle face 120 mm
above the centre of the table. The model is linear. It covers one pose with the spindle
stopped and its lock released. No physical load and displacement readings were available.

## Results

The 42 mm maximum element run reproduced the three values saved in `scripts/mill_baseline.json` within
0.001 N/µm. The project aims for 20 N/µm in X and Y and 30–40 in Z. Even the frame
alone falls short by 15.6% in X and 11.5% in Y. Z is in range with either spindle model.

| Face load case | X | Y | Z |
|---|---:|---:|---:|
| Frame between faces, N/µm | 16.87 | 17.69 | 39.85 |
| PSC 40 shaft and bearings alone, N/µm | 86.36 | 86.36 | 357.13 |
| Frame plus PSC 40, N/µm | 14.11 | 14.69 | 35.85 |
| Relative movement under 100 N along each axis separately, µm | 7.09 | 6.81 | 2.79 |

The last two rows combine the existing frame with the proposed spindle. The 100 N
example is a calculation scale. Displacement is the component along the applied force.
There is cross-axis motion too. For example a +100 N Y load between the faces gives
−1.38 µm in Z in the frame model.

Equal and opposite pure bending moments at the faces give **0.640 and 0.740 N·m/µrad**
about X and Y for the frame, **0.257 and 0.272 N·m/µrad** including the PSC 40 shaft.
Translations are free. These are relative tilts and do not rate the rotary drives or spindle lock.

The independent shaft checks and frame reciprocity and positive energy checks passed.
This run establishes numerical repeatability at one mesh size. The coarser mesh comparison
and the separate vibration run were stopped to limit memory use. Mesh convergence and
dynamic stiffness were not verified here.

## What was checked

Linear stiffness is applied force divided by relative displacement in the same direction,
in N/µm. For springs in series add the displacements per newton, then take the reciprocal.
For angular stiffness divide a moment by the resulting relative angle, in N·m/µrad.
A ratio in N·m/µm depends on the arm used to apply the force and the point measured.

The [frame study](STRUCTURE.md) distributes equal and opposite forces over the spindle
nose and table face. The two lateral forces are 120 mm apart vertically. That load case
is useful for comparing frame designs but leaves a net moment of 12 N·m per 100 N.
The simulator adds spindle springs of about 85 radial and 255 axial N/µm. Its axial
value is the front bearing set alone. Neither spring includes a speed correction.

The separate [PSC 40 phase 4a study](spindle_4a.md) includes shaft compression and
bending, with nominal preload and rigid bearing seats. Its radial stiffness was checked
by continuous beam transfer and its axial stiffness by reducing the shaft spans and
four front bearing springs in series and parallel. Both agree with the shaft finite
elements within one part per million. The subsequent gripper studies do not establish
the installed stiffness of the rotating assembly.

## At the cutting point

For each mill the force and reaction are moved to one point on the axis. A side force
of 100 N on a tool reaching 110 mm gives 11 N·m at the spindle and a further 1 N·m
from the reaction 10 mm above the table. These moments cancel the original couple.
The solution includes the resulting rotations in the measured displacement. The
same force and bending moment act on the shaft. The [simulator's stepped beam](sim_physics.js)
adds the holder and cutter bending. Only milling assemblies that fit the 120 mm gap
are included. The work and fixture are rigid.

| Pocket and mill | Face to tip, mm | X, N/µm | Y, N/µm | X, µm at 100 N | Y, µm at 100 N |
|---|---:|---:|---:|---:|---:|
| 1 · 10 mm end mill | 110 | 2.91 | 2.87 | 34.37 | 34.86 |
| 2 · 6 mm end mill | 100 | 1.82 | 1.80 | 55.03 | 55.45 |
| 3 · 8 mm end mill | 105 | 2.48 | 2.45 | 40.37 | 40.82 |
| 5 · 16 mm insert mill | 110 | 5.47 | 5.33 | 18.28 | 18.77 |
| 9 · 40 mm shell mill | 112 | 5.48 | 5.33 | 18.25 | 18.75 |
| 19 · 4 mm slot mill | 95 | 0.93 | 0.93 | 107.23 | 107.62 |
| 26 · 80 mm face mill | 85 | 7.25 | 7.08 | 13.80 | 14.12 |

For pocket 1 under 100 N in X, the frame contributes 9.19 µm, the spindle
6.90 µm and the holder and cutter 18.28 µm. Pocket 5 has the same reach but
its holder and cutter contribute only 2.19 µm. For small end mills, check the
exposed cutter length first. For the frame, the stored strain energy results
point to the ram and Z guides and screw together (43% of X and 37% of Y in
the original face load case).

This calculation omits local flexibility of the holder connection, fixture, stock and
individual inserts, off-axis contact, servo response, heating and vibration. It retains
the frame study's simplified housing, joint and guide assumptions. The tool beam uses
estimated effective flute sections. Treat the results as comparisons between setups.

## Reproducing the check

Run from the repository root with Node and the Python dependencies in [the frame study](STRUCTURE.md).

```sh
python scripts/mill_structure.py
python scripts/mill_stiffness.py --baseline --size 42
python scripts/mill_stiffness.py --baseline --size 70
node scripts/sim_physics_test.js
```

The static check tests reciprocity and positive strain energy for three forces and
four independent bending moments. Each moment is a distributed pressure with zero net
thrust. Each tool calculation uses its extension in the magazine.

## Checking the assembled machine

Use a calibrated load cell and a rigid test bar in a reviewed static test fixture.
Record pose, gauge length, holding and brake state, temperature, and measuring point.
Measure the bar relative to the work reference at the load height. Measure or account
for test bar and fixture deflection. Record several force levels in each direction,
unload and repeat. Report the slope ΔF/Δx separately for loading and unloading and
record any failure to return to zero. Compare like poses, load points and assemblies.
For tilt use two probes a known distance apart and divide their differential movement
by their separation. See the [five-axis quasi-static measurement study](https://www.sciencedirect.com/science/article/pii/S0141635920302488).
