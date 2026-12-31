<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Integrated fork bed at 120 mm

[Assembly](assembly.html?case=mounted#fork-study) · [Released A](assembly.html?case=free) · [Simulator](sim.html) · [Voxel coordinates](fork_hotspots.csv)

**Keep the 500 mm fork bed.** Its steel accounts for 1.84 / 1.34 µm per kN in X / Y. The machine needs to lose 23.17 / 17.31 µm per kN to reach 20 N/µm. The largest opportunities involve the spindle and its supports, the feed drives and the rotary assembly.

## Static check

Centred X and Y, Z at zero, A indexed at zero, six elastic supports. The load is 1 kN between the spindle and a workpiece reaction point 120 mm above the table. This height is a moment arm on the work side. It does not specify tool stickout. The quadratic model uses the reinforced ram, twin locks, nine-bay bridge, ribbed Y carriers and trial fill. The PSC 40 lateral spring contributes 11.58 µm/kN in series. Cutter bending and workholding compliance are excluded.

| Quadratic solution | Frame X / Y (N/µm) | With shaft X / Y (N/µm) | Total motion X / Y (µm/kN) |
|---|---:|---:|---:|
| 260 mm platter | 16.24 / 17.94 | 13.67 / 14.86 | 73.17 / 67.31 |
| Four doubled support stiffnesses | 19.69 / 22.23 | 16.03 / 17.68 | 62.38 / 56.56 |
| Target with current shaft | 26.03 / 26.03 | 20 / 20 | 50 / 50 |

An additional geometric trial increased both U-shaped cradle profiles from 15 to 20 mm within the same envelope. Modelled cradle mass including housings rose from 68.50 to 70.35 kg. Quadratic frame stiffness rose to 16.45 / 18.01 N/µm and the result with the shaft reached 13.82 / 14.90 N/µm. This small improvement needs a mesh refinement check. The current CAD retains the 15 mm profiles.

The second row doubles effective X and Y drive stiffness, C bearing layer stiffness and Z guide stiffness together. The Z screw stays unchanged. No parts, preload or controller gains have been changed. Even an infinitely stiff shaft in that trial leaves X below 20.

### Where the motion comes from

Equivalent µm/kN from strain energy under the actual load. The entries are coupled. Removing one part's compliance changes the load distribution.

| Assembly | X | Y |
|---|---:|---:|
| PSC 40 shaft | 11.58 | 11.58 |
| Ram and spindle housing | 11.27 | 8.23 |
| X guides and drive | 8.94 | 3.43 |
| Cradle | 8.64 | 6.43 |
| C bearing and table | 6.99 | 7.04 |
| Z guides and drive | 5.90 | 5.33 |
| Bridge | 5.15 | 4.25 |
| Carriage | 4.74 | 7.21 |
| Walls, rails, feet and residual | 3.72 | 0.56 |
| Y guides and drive | 2.23 | 9.74 |
| Base | 1.84 | 1.34 |
| A interfaces | 1.35 | 1.18 |
| Spindle flange joint | 0.82 | 0.99 |

### Earlier trials at 340 mm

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

## Degrees of freedom and numerical checks

The [local fork bed](voxel.html?part=bed-fork) and [right seat section](voxel.html?part=bed-fork-bay&pitch=2) solve for three translations at each shared node. The fourth GPU vector slot is padding. Click a cell after solving to read rotation about X, Y and Z, calculated as half the curl of displacement. A rigid rotation has zero strain. Adding independent rotations to the nodes would require a different element formulation.

- A free eight-node brick has 24 scalar displacement entries, stiffness rank 18 and six rigid modes. The tests cover all three translations, three rotations, three normal strains, three shear planes, reciprocal work, thermal expansion and modulus scaling. End rotation under a pure bending moment reached 96.98%, 99.23% and 99.50% of the beam solution at 5, 2.5 and 2 mm. Those errors describe the coupon only.
- The local solve integrates the full trilinear stiffness and strain energy. Equivalent stress and rotation are cell-centre samples. The damping readout weights assumed material losses by material strain energy. It omits foot and connection damping. Thermal loading imposes a temperature per material, with perfect bonding.
- At 5 mm the integrated bed raster differs from CAD by -1.37% steel volume and +2.20% lower fill volume. Six nominal 1,000 N/µm springs act per direction over 90 mm diameter footprints, scaled by actual raster contact area. The seat section fixes its cut faces instead. A local shear plus overturning couple at the right seat omits the rest of the load path. Its stiffness cannot be compared directly to 20 N/µm at the spindle.
- With the matched fill, the isolated 5 mm bed had 4,234,350 free displacement components. Equivalent right-seat compliance was 6.661 / 3.011 µm/kN for X / Y. Both final relative residuals were below 1e-5. This is a separate single-seat load case.
- On an Intel Xe-LPG, all four combinations of packed or split buffers and standard or subgroup reductions passed CPU comparisons. At 5 mm the seat displacement vectors agreed within 0.00002% in relative norm for X and Y after tightening the residual target. Grid refinement still mattered. X compliance on the empty seat changed from 4.163 to 3.667 µm/kN between 5 and 2 mm.
- The independent whole-machine check integrates face loads from triangles. It recovered all 44 projected fields in each clamp state. Net force cancelled, with less than 0.016 N mm of residual moment per newton due to the faceted faces. All 663,438 tile and load pairs passed the local residual check. The GPU and CPU total correction work agreed within 0.00002% per axis. These checks test arithmetic and consistency. Joint properties, fixture flexibility and mesh convergence remain independent sources of error.

## Reproduction

Run from the repository root with the structural study dependencies, SciPy, Node and an OpenMP C++17 compiler. Keep the tracked quadratic reference for the same bed. The current-only exporter preserves earlier comparison rows.

```sh
python scripts/mill_assembly.py mounted free
python scripts/mill_assembly_report.py --current
node scripts/sim_gantry_report.js
python scripts/mill_fork_targets.py linear
python scripts/mill_fork_targets.py quadratic
python scripts/mill_fork_targets.py cheeks
python scripts/mill_voxel_prepare.py mounted free
g++ -O3 -march=native -fopenmp -std=c++17 scripts/mill_voxel_full.cpp -o build/fork-voxel
build/fork-voxel build/v2_mounted
build/fork-voxel build/v2_mounted --shift
build/fork-voxel build/v2_free
python scripts/mill_fork_review.py
python scripts/mill_fork_voxels.py
node scripts/sim_voxel_dof_test.js
node scripts/sim_voxel_test.js
node scripts/sim_assembly_test.js
node scripts/sim_chassis_test.js
node scripts/sim_physics_test.js
```

For the hardware checks set CHROME to a WebGPU-capable Chrome executable if the Windows default is unavailable. Allow roughly 1 GB per state for local right-hand-side data. The full browser test includes the elastic bed in X and Y.

```sh
node scripts/sim_voxel_gpu_test.js --full
build/fork-voxel build/v2_mounted --gpu
build/fork-voxel build/v2_free --gpu
node scripts/mill_tile_test.js mounted
node scripts/mill_tile_test.js free
python scripts/mill_voxel_audit.py --gpu
```
