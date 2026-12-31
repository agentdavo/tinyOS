<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Integrated fork bed at 120 mm

[Assembly](assembly.html?case=mounted#fork-study) · [Released A](assembly.html?case=free) · [Simulator](sim.html) · [Voxel coordinates](fork_hotspots.csv)

**Keep the 500 mm fork bed.** Its steel accounts for 1.84 / 1.34 µm per kN in X / Y. The machine needs to lose 23.56 / 17.69 µm per kN to reach 20 N/µm. The largest opportunities involve the spindle and its supports, the feed drives and the rotary assembly.

## Static check

Centred X and Y, Z at zero, A indexed at zero, six elastic supports. The load is 1 kN between the spindle and a workpiece reaction point 120 mm above the table. This height is a moment arm on the work side. It does not specify tool stickout. The quadratic model uses the reinforced ram, twin locks, nine-bay bridge, ribbed Y carriers and trial fill. The PSC 40 lateral spring contributes 11.58 µm/kN in series. Cutter bending and workholding compliance are excluded.

| Quadratic solution | Frame X / Y (N/µm) | With shaft X / Y (N/µm) | Total motion X / Y (µm/kN) |
|---|---:|---:|---:|
| Current | 16.14 / 17.82 | 13.595 / 14.773 | 73.56 / 67.69 |
| Four doubled support stiffnesses | 19.54 / 22.04 | 15.93 / 17.56 | 62.76 / 56.94 |
| Target with current shaft | 26.03 / 26.03 | 20 / 20 | 50 / 50 |

The second row doubles effective X and Y drive stiffness, C bearing layer stiffness and Z guide stiffness together. The Z screw stays unchanged. No parts, preload or controller gains have been changed. Even an infinitely stiff shaft in that trial leaves X below 20.

### Where the motion comes from

Equivalent µm/kN from strain energy under the actual load. The entries are coupled. Removing one part's compliance changes the load distribution.

| Assembly | X | Y |
|---|---:|---:|
| PSC 40 shaft | 11.58 | 11.58 |
| Ram and spindle housing | 11.27 | 8.23 |
| X guides and drive | 8.94 | 3.43 |
| Cradle | 8.64 | 6.43 |
| C bearing and table | 7.37 | 7.42 |
| Z guides and drive | 5.90 | 5.33 |
| Bridge | 5.15 | 4.25 |
| Carriage | 4.74 | 7.21 |
| Walls, rails, feet and residual | 3.72 | 0.56 |
| Y guides and drive | 2.23 | 9.74 |
| Base | 1.84 | 1.34 |
| A interfaces | 1.35 | 1.18 |
| Spindle flange joint | 0.82 | 0.99 |

### Trials at unchanged geometry

These are separate linear re-solves. Savings are reductions in µm/kN relative to the same linear mesh. The Y housing trial overlaps the Y drive trial. Only the combined trial received an additional quadratic solve.

| Trial | X saved | Y saved |
|---|---:|---:|
| 2× C bearing layer | 3.33 | 3.36 |
| 2× Z guide stiffness | 2.92 | 2.77 |
| 2× X drive | 3.17 | 0.01 |
| 2× Y drives | 0.76 | 4.23 |
| Halve Y housing compliance from 9.45 to 4.725 µm/kN each | 0.37 | 2.36 |
| All four 2× changes together | 10.18 | 10.36 |

## Steel to examine first

The [coordinate table](fork_hotspots.csv) gives neighbourhood centres in model mm. Each row reports separate locations for maximum local RMS von Mises stress and rotation spread. The latter measures variation of the rotation vector, so a rigid tilt of the entire neighbourhood cancels out.

1. **Cradle under X.** Stress centres near (118, −72, −90) and rotation spread reaches 8.48 µrad near (148, −8, −110). Try a deeper continuous connection from the C seat to both cheeks. Check clearances through tilt and measure C overturning stiffness separately.
2. **Carriage under Y.** Stress centres near (−107, 62, 664), with 8.43 µrad spread near (52, 227, 681). Trial a closed return between the upper X and Z block lands with access retained. For drive motion, test the Y ear compliance independently of the screw and thrust bearings.
3. **Ram and nose.** Check the rear ram web near (−74, 71, 536) for X bending and the nose near Z160 for Y rotation. Compare local rib depth and a shorter unsupported spindle span before increasing wall thickness. The high stress at Z124 lies close to load application.
4. **Bridge and base.** Bridge rotation concentrates near either side of (±229, 204, 393). Preserve the Ø60 ports for now. The base's highest neighbourhood stresses are around 0.31–0.32 MPa under these lateral loads. These loads do not assess lifting.

The offline CPU solve used 35,633,101 solid 2 mm eight-node cubes and left 42,147 thin interface cells in the parent model. Each 16 mm tile takes boundary motion from the linear global solution. For each steel component the postprocessor volume-weights tile centres within 32 mm and requires at least 1,000 cubes. Moving the indexed tile boundaries by 8 mm changed X cradle RMS from 1.059 to 1.057 MPa and Y carriage RMS from 1.104 to 1.136 MPa. Local solver relative residuals were at most 0.00001. Tile boundaries restrict deformation. Use these results to locate candidates, not to qualify weld toes, contacts or individual bolts. The browser's display pitch resamples the global field.

## Harmonics

The current modal mesh has 435,260 linear tetrahedra and 279,210 degrees of freedom per pose. Each fit retains 36 modes with a static residual. Linear indexed frame stiffness is 19.34 / 20.44 N/µm, higher than the quadratic result. Use the quadratic solution for the static target. The simulator plot uses frame response alone and the assembly explorer adds the shaft spring.

| A state | First three modes (Hz) | Largest frame response X / Y (Hz) | Minimum dynamic X / Y (N/µm) | Plot limit (Hz) |
|---|---|---|---|---:|
| Indexed | 69.46, 73.43, 99.72 | 137.47 / 99.49 | 1.72 / 2.51 | 736 |
| Released | 69.18, 72.74, 73.33 | 134.53 / 72.55 | 1.09 / 2.15 | 684 |

The previous indexed first mode was 69.42 Hz. The change is below the level worth interpreting. Damping comes from assumed material and joint losses. Confirm stiffness with relative spindle-to-table force tests and validate the resonances by impact testing before using them to select operating speeds.

## Reproduction

Run from the repository root with the structural study dependencies, SciPy, Node and an OpenMP C++17 compiler. Keep the tracked quadratic reference for the same bed. The current-only exporter preserves earlier comparison rows.

```sh
python scripts/mill_assembly.py mounted free
python scripts/mill_assembly_report.py --current
node scripts/sim_gantry_report.js
python scripts/mill_fork_targets.py linear
python scripts/mill_fork_targets.py quadratic
python scripts/mill_voxel_prepare.py mounted free
g++ -O3 -march=native -fopenmp -std=c++17 scripts/mill_voxel_full.cpp -o build/fork-voxel
build/fork-voxel build/v2_mounted
build/fork-voxel build/v2_mounted --shift
build/fork-voxel build/v2_free
python scripts/mill_fork_review.py
node scripts/sim_assembly_test.js
node scripts/sim_chassis_test.js
node scripts/sim_physics_test.js
```
