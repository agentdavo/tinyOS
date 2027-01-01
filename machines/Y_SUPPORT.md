<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Y bearing seats and carousel cabinet

## Revised Y drives

The current [feed design](FEED.md) includes both changes. The [machine comparison](assembly.html#coupled) retains a separate carrier-only trial. Select the [Y motor view](frame.html?show=ydrive) or [housing view](frame.html?show=service) to inspect the assemblies.

### Motor and fixed bearing

The previous two front M8 access holes cross the Ø52 bearing seat. The local study now applies thrust at the actual shoulder Y521, derived from the screw layout. Y507 belonged to an earlier assembly. Preserve X ±373 and Z378. The revised one-piece mount uses four M8 screws on 76 × 48 mm centres at Y535 and Y583. The deep lugs reach the screw centre height. Two 7 mm ribs tie the rear feet to the motor flange while leaving a 40 mm overhead coupling opening. Drilled mount mass rises from 1.776 to 2.474 kg per side.

![Y bearing section](y_end_section.png)

| Quadratic steel model | X µm/kN | Y µm/kN | Z µm/kN | Motor twist µrad/Nm |
|---|---:|---:|---:|---:|
| Previous, four mounting patches | 3.48 | 5.04 | 0.85 | 2.25 |
| Wider pattern only | 1.82 | 4.55 | 1.07 | 1.15 |
| Deep lugs and rear ribs | 1.18 | 3.48 | 0.83 | 0.96 |
| Previous, bonded to wall | 6.49 | 2.51 | 0.83 | 0.65 |
| Deep lugs and ribs, bonded to wall | 5.59 | 2.17 | 0.80 | 0.57 |

The ribbed version includes the Ø38 inner-ring relief. The two earlier trials retain the original Ø34 hole for comparison only. Compare within each fixture. The first three runs hold four 1 mm thick annular contact pads under the drilled housing, with a 6 mm maximum element size. The other runs bond the smooth mount to the complete wall fixed at its bottom joint, with a 21 mm maximum size and local seat refinement. Neither models contact opening, bearing compliance or actual bolt preload. Adding the responses would double count the mount.

Both trial mounts preserve a 1.5 mm annular test strip around the entire bore. The nominal model clears the cover, bearing, coupling, motor, rear carriage and Ø14 drivers. M8 × 25 uses 10 mm grip and 15 mm nominal engagement. Verify actual blind tapping allowance, screw lengths, corner radii, dowels and bearing roundness after tightening.

Extend the local rail pad edge to |X|421. A 5 mm recess behind Y617 gives 5.57 mm below the motor. The existing cable chain at X434 intersects the wider ear at full rear travel. The trial requires a 10 mm shelf extension and chain centre X444, giving 6 mm to the pad. The check bounds the links through the fold. The animation now uses X444. Detail the moving end fastening and verify cable bends, guards and tolerances before fabrication.

### Moving nut carrier

Move the lower forward M10 × 25 from Y242 to Y182, retaining Z377. The other three centres in Y/Z are 242/420, 262/377 and 262/420. Keep the Y231 flange datum and machine the added front material back to Z416 to clear the lower X block. The nominal side drill leaves 8.25 mm to the nearest carriage counterbore. The [wrench sweep](../scripts/sim_y_access_test.js) finds that each housing blocks access to the outer guide screw at Y202. Remove that housing for service. Fit the 32 guide screws first, then the eight side screws, then the nuts. The front side screw head has only a 3 mm conservative clearance at full travel. Check real heads, covers, alignment and stop tolerances.

![Carrier stresses for 1 kN thrust](carrier_stress.png)

| Carrier | 2.5 mm µm/kN | 2 mm µm/kN | Peak cell MPa at 1 kN, 2 mm |
|---|---:|---:|---:|
| Previous | 10.39 | 8.90 | 27.29 |
| Relieved 36 mm face | 9.16 | 7.87 | 26.22 |
| Wider lower bolt spacing | 4.28 | 3.66 | 14.60 |
| Both changes | 2.75 | 2.37 | 12.64 |

The CPU voxel test integrates thrust over exposed flange faces and corrects the pressure distribution to remove both spurious moments about the screw centre. It checks resultant, work and residual. Absolute movement still changes with pitch. The matched ratios agree within 0.001. The [coupled calculation](COUPLED.md) uses only the ratio.

For a separate +10 K carrier rise against four fixed patches, with no thrust and steel expansion of 11.5 µm/m/K, the 2 mm model predicts axial motion of −3.97 / −0.62 µm and peak thermal stress of 63 / 97 MPa for previous / revised. A uniformly heated complete machine has different restraints. The local peaks depend on the patch edges and cannot rate the joint. Measure temperatures and check a preloaded contact model before release.

### Reproduce the local studies from the project root

```sh
python scripts/mill_y_end_check.py
python scripts/mill_y_support.py --local
python scripts/mill_y_support.py --local --rib
python scripts/mill_y_support.py
python scripts/mill_y_support.py --rib
python scripts/mill_y_end_plot.py
python scripts/mill_carrier.py
node scripts/sim_carrier_voxel.js deep face36 spread spread36
node scripts/sim_y_access_test.js
python scripts/mill_carrier_plot.py
```

The checks generate right-hand study files in `build/y_end_rib.step` and `build/carrier_trial.step`. Copy the resulting `y_end_section.png` and `carrier_stress.png` from `build` to `machines` after reviewing the results.

## Historical wall and cabinet study

The X ±369 layout and clearances below apply to the earlier revision.

> [Mounting details](interfaces.html) · [Whole-machine results](assembly.html) · The stepped nut plates keep X ±369 and Y231 on the back face. Both end housings retain 6 mm nominal axial clearance to the nut assembly at travel limits.

See the [service view](frame.html?show=service&apart=32#magazine), [wall plates](frame.html?show=walls), [carousel sheets](frame.html?show=magazine%20cover), [wall STEP](cad/walls.step) and [cover STEP](cad/magazine.step). Dimensions below are in mm. This is a design study. The STEP files show packaging and bearing lands. Finish machining, M8 tapping, dowelling, sheet allowances and seals still require shop drawings.

## Where the extra steel goes

Keep the Y rail axes at X ±286 and ballscrews at X ±369. Each 25 thick pad extends from |X| 250 to 403, with an integral ear reaching 413 under the motor flange. Mirror the same blank. The wall stays at 388 so the cable tray, gutter, enclosure feet and bed joint can stay put. The pair adds about 4.77 kg to the fixed structure. The carousel sheet changes are separate.

- The 60 wide front seat ends at 399. The rear bearing housing reaches 401 and its 88 wide mounting flange reaches 413. Both undersides on each side lie entirely over steel in the nominal model. The flange is flush at the edge. The outermost M8 axis at 380 has 23 to the straight edge, up from 8. Check final edge break and bearing land after profiling.
- Keep the 3 deep relief beyond |X| 324 from Y0 to Y494. Finish the rail and housing datums together. The 5 clearance envelopes for screws and nuts pass. Y travel remains −200 to +240. All 32 bridge bolt paths pass the [existing access study](Y_ACCESS.md).
- The right cable chain has 4 lateral reserve to the widest ear across the sampled stroke. The underside of each motor has just **0.57** to the top plate behind the flange. Measure actual pilot concentricity, casting, paint and pad height before release. Do not rely on that gap for cable routing.

## Magazine and access

The new inside width is 720. The trough is 6 lower, with the side edge still at Z91 ahead of Y770 to clear the electrical cabinet. The 2 thick front sheets have a valve window and an index switch hole. The rear glazing in the simulator follows the new width. Its hardware is outside the cover STEP.

| Nominal check | Remaining gap |
|---|---:|
| Ø80 swept cutter to left side, 10 outward take-up | 6.90 |
| Ø80 swept cutter to sloping floor | 7.32 |
| Carrier / pot to floor, sampled | 12.88 / 18.62 |
| Tool at 185 gauge to rear frame plane | 9.00 |
| Floor to electrical roof | 10.76 |
| Y motor to fixed cheek / removable return | 5.57 / 6.80 |
| Carrier to motor recess bounds, sampled | 6.00 |
| Roller guide to removable blade | 3.00 |

The mesh check tracks the 26 loaded tools every eighth of a pitch, the widest tool, one pot and one carrier every 1/40 pitch, and a 185 tool every 1/20 pitch around all 28 positions. The cylinder check covers cutter rotation at the low row and side. The 10 take-up case is a lateral envelope allowance. Chain sag, a re-tensioned chain path, actual runout and dynamic motion remain unverified. Leave adjacent pockets empty for the Ø80 tool.

**Motor access requires a strip-down.** The side-panel-off study checks two Ø4.5 holes per strap and a Ø12 driver. The front insert can move sideways 105, then the rear insert can slide forward 10 and outwards 105. The inserts leave only 0.5 vertical clearance at each end. Specify seal compression, captive hardware, flatness and bend allowances before cutting. The rear panel stays in place.

With the inserts removed, the installed roller track at Y737 blocks the motor after 11.8 of movement. Its shaft projects 31.7. The previous cover-only check missed this track. The 37 axial sweep clears only after removing chain and roller guide and leaves just 1.8 at the back panel. After that strip-down, a separate 35 axial stroke followed by lateral withdrawal clears the model on both sides, including a 31.7 shaft and assumed 3 pilot projection. This leaves 3.8 to the back panel and 3.3 between shaft tip and mounting face. A complete in-place motor swap has not been established. Prove the order of access to the roller track, coupling, motor bolts, hoses and cable latches before build.

## Stiffness

Local model of one unfilled wall, bonded mounts, fully fixed underside, second-order tetrahedra, E 210 GPa and Poisson ratio 0.30. Uniform force acts on the Ø52/34 bearing shoulder at Y507. Entries are displacement in µm per kN. Smaller is stiffer.

| Maximum element size | Pad | X transverse | Y axial | Z vertical |
|---:|---|---:|---:|---:|
| 34 | Earlier | 6.8062 | 2.6938 | 0.8770 |
| 34 | Extended | 6.3878 | 2.4981 | 0.8096 |
| 21 | Earlier | 6.8277 | 2.7018 | 0.8791 |
| 21 | Extended | 6.4083 | 2.5062 | 0.8114 |

The finer mesh gives 7.8% more local axial stiffness and 6.5% more transverse stiffness, using reciprocal compliance. Axial movement changes less than 0.4% between meshes for both designs.

These figures predate the [lower bed revision](BED.md). The full static model uses an equivalent drive spring and does not resolve mounting bolt or bearing contact. Keep the local change separate from the spindle-to-work result. At A zero with the reaction at 120 above the table, the 42 mm model including the PSC 40 spring gives **13.69 X / 13.88 Y N/µm indexed** and **11.99 X / 8.82 Y released**. The indexed values before and after agree to two decimals. Both remain below 20. The study excludes tool flex, joint slip, heating and the mass of the loaded magazine. Historic modal and damping predictions have not been recalculated.

## Reproduction from the repository root

```text
python scripts/mill_magazine_check.py
python scripts/mill_clearance.py
python scripts/mill_fit_check.py
python scripts/mill_tilt_check.py
python scripts/mill_z_access.py
node scripts/sim_magazine_test.js
node scripts/sim_y_access_test.js
node scripts/wasm_mill_clearance.js
python scripts/mill_y_support.py
python scripts/mill_tilt_fea.py 42
python scripts/mill_clamp_report.py
python scripts/mill_a_section.py
```

The tilt solve prints the two states and writes the indexed study. Update the state arrays in `trunnion_results.json` before using `mill_clamp_report.py --combined --publish`. Keep the independent PSC 40 springs. Regenerate the frame mesh, parts and STEP with `mill_structure.py` after a geometry change.
