<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Loaded machine and steel placement

[Whole-machine explorer](assembly.html) · [2 mm local ram](voxel.html?part=ram-mounted&pitch=2) · [Laser patterns](frame.html?show=supports&apart=48) · [R15 pocket trials](BED.md)

## Current machine · DIK X drive and C4 bearing stack

The [indexed model](assembly.html?case=mounted) and [released model](assembly.html?case=free) use the nine-bay bridge with ten Ø60 holes. The 164 × 216 mm box ram has 26 mm side plates, 24 mm front and rail plates, a 12 mm head and a full 30 mm spindle end. The lower structure stays closed. Two Ø100 front ports and four Ø68 side ports sit above the diaphragms at Z755 and Z900. Flush coolant covers still need detail design. The four SPS20LR blocks retain 370 mm travel and 5.75 mm of rail at each limit.

With the integrated 500 mm fork bed and 260 mm platter, the linear frame gives **21.10 / 25.53 N/µm** indexed in X / Y at 120 mm. Releasing A gives 18.27 / 13.74. The indexed first mode is 68.75 Hz. The [coupled study](COUPLED.md) adds five 2 mm voxel regions. Including the shaft, it predicts **17.12 / 19.97 N/µm** indexed. The independent quadratic check with shaft gives **15.00 / 18.25 N/µm** indexed and **13.23 / 10.41** released. The released model uses the drive springs in place of the indexing locks. See the [shaft and ram comparison](NECK.md). Older studies below retain their original geometry.

The revised welded plate set weighs 106.45 kg. With four fixed guide footprints, the 2 mm WebGPU comparison uses 5,535,651 free displacement components. At 1 kN the ram alone deflects 4.005 / 2.503 µm in X / Y compared with 4.162 / 3.139 µm for the previous design. Relative residuals were 9.36 × 10⁻⁶ and 2.61 × 10⁻⁶ for the new ram. Reproduce with `node scripts/sim_voxel_gpu_test.js --ram`. The full machine calculation includes these plates, so adding the local displacement again would double count them.

### Previous ram comparison

The previous 74.16 kg welded plates weighed 4.00 kg more than their predecessor. The isolated WebGPU solve at 2 mm pitch used 1,180,935 occupied cells with four fixed guide footprints. X / Y displacement under 1 kN fell from 5.187 / 5.051 to 4.797 / 4.804 µm with residual ratios 0.000522 and 0.000083. This comparison excludes the nut holder, flange joint and spindle.

The [hobbing fixture](HOBBING.md) is removable. The assembly study uses the common 120 mm reaction point for all comparisons. Tilted hobbing loads and the stepped fixture are separate cases.

The structural model substitutes twelve 2 mm deep compliant pads of radius 9 for the last 2 mm of the flange at the screw centres. Nominal individual pad stiffness is 380 N/µm normal and 145 N/µm in shear. These are engineering sensitivity inputs on the scale of E A/L and G A/L for 36 mm² and 20 mm effective length. They are not measured contact stiffness. The common body is relieved to Ø104 in the FE mesh to avoid tying the coincident pilot faces together. The nominal CAD remains Ø106. No radial support from the rear pilot is credited. The FE mesh omits the individual tapped holes. Slip, preload loss, local thread stresses, seat pressure, distortion, bearing temperature and thermal gradients require separate checks.

Each Y screw includes the plate flexibility of 5.51 µm/kN in series before distributing the drive stiffness to the two guide patches on its side. This reduces each drive path from about 136 to 78 N/µm. The ear submodel uses an ideal welded boundary. Full gantry yaw from the actual offset and non-linear nut contact remain open. Do not apply the calculator in interfaces.html again. The 86.36 N/µm lateral PSC 40 shaft spring is included once in the reported machine figures. The external C3 display hardware is a packaging reference only.

## Earlier design and decision rule

The earlier comparison used R20T. Each trunnion seat has a 20 mm transverse web at the front stud row and a short 12 mm return. Both side walls and the two boxes below them use the steel-matched mineral trial. The six feet, conveyor path, 370 mm Z travel and four SPS20LR blocks remain. The earlier reference ram had a 12 mm front and sides. Alternative steel sections keep its external envelope, rail plate and interfaces. We prioritise lower relative motion under load, peak response in each direction and response at actual forcing orders. Mass breaks ties. A small difference within the mesh sensitivity carries little weight.

The 20 N/µm goal requires no more than 50 µm/kN between spindle and work. R20T gives 13.72 / 13.93 N/µm at the 120 mm reaction height using the quadratic model and the static shaft spring. Of the roughly 73 / 72 µm per kN, the steel base contributes only 1.90 / 1.58. Ram and spindle housing contribute 12.05 / 8.72, the shaft 11.58 in each direction and the bridge plus carriage 9.25 / 19.12. See [the component budget](frame.html?flex=X). Further thickening the bed alone cannot achieve the target.

## Assembled results

At A zero and 120 mm reaction height, the quadratic static model includes a PSC 40 spring. The separate linear modal model uses 36 modes per case. All three use R20T and both levels of trial fill.

| Front and side thickness | Ram kg | X / Y N/µm | First Hz | Peak X / Y µm/kN over 0–600 Hz | X / Y peak Hz |
|---|---:|---:|---:|---:|---:|
| 12 mm | 61.34 | 13.72 / 13.93 | 76.82 | 725 / 484 | 150.8 / 112.3 |
| 15 mm | 68.27 | 13.87 / 14.14 | 75.78 | 704 / 440 | 149.2 / 110.2 |
| 16 mm | 70.54 | 13.91 / 14.19 | 75.45 | 699 / 428 | 148.7 / 109.5 |

The [16 mm bonded comparison](assembly.html?case=even) led to the current mounted design. The improvement over 15 mm is small and the first frequency drops. The X response at 151.2 Hz falls from 711 to 421 µm/kN on the comparison mesh, but even the finer 12 mm reference predicts only 482 there. The result is highly sensitive to detuning. Check an actual frequency sweep before selecting a spindle speed.

The housing and ram are bonded in this assembly and the Y drive compliance enters at guide patches. The model omits real flange and nut-plate flexibility. See the [mounting review](interfaces.html) for the CAD interferences, alternative concepts and corrections to investigate. The two new mount proposals are separate from these results.

## Local refinement

A 2 mm WebGPU solve on the right A seat gives 4.635 / 2.028 µm/kN for the original, 3.819 / 1.703 for R15 and 3.485 / 1.449 for R20T. The 210 mm lever loads four patches above a bay fixed at Y −150, Y +120 and Z −300. This is 24.8% / 28.5% less movement locally than the original. The extra local steel has a much smaller effect on the assembled mill. Keep the reinforcement and avoid further seat lightening until the weld trial.

With all four guide lands restrained, the 2 mm ram solves give 5.691 / 6.088, 5.255 / 5.313 and 5.093 / 5.028 µm/kN for 12, 15 and 16 mm skins. All three use a 12 mm head. The new 16 mm option adds 9.19 kg and about 90 N of gravity load. Allow another 9.19 N per m/s² of Z acceleration. The six-port option with an 8 mm head and 15 mm front lost stiffness on both axes against the 12 mm reference at 2.5 mm. Do not transfer those ports to the heavier variant without a new analysis.

The frame CSV command for 2 mm stock covers all 157 plate patterns, 248 pieces. It rounds each bounding dimension up independently. Fifty-three profiles still specify an odd finished gauge. For example, buy or reserve enough material for a 16 mm blank and finish a required 15 mm seat to size. Include any additional tolerance and machining allowance separately. The stock grid leaves the exact mating outlines, folds, locations and tool clearances intact. Structural results always use finished geometry.

## What runs where

1. The [component solver](voxel.html) rasterises closed solids, shares corner displacements and solves a linear elastic system on CPU or WebGPU. Use 5 mm to explore, then check selected areas at 2.5 and 2 mm. Only the cropped bed seat supports fine pitch. The full lower bed uses 5 mm. The colour layer for energy per kg uses cell-centre elastic energy divided by density. This gives a clue about placement in a particular load case. It is not an automatic removal rule. A quiet panel can carry load in shear, provide torsional closure, seal a box or stabilise a thin skin. A high stress at a constrained corner may be a discretisation artefact.
2. The assembly uses the actual structural CAD and NGSolve to resolve its flexible interfaces. Linear tetrahedra form the modal screen. Quadratic elements provide the separate static reference. Thin equivalent guide and bearing layers remain distinct even when the display pitch is coarser. The X/Y/Z screw and guide layers, A journals, annular C bearing, bolted wall footprints and elastic feet all contribute. The browser cannot remesh arbitrary welded geometry on a slider change. Rebuild the bases after changing steel, position, support stiffness or fill geometry.
3. The browser reconstructs the three-dimensional complex nodal response from a precomputed basis. WebGPU superposes the 36 mass-normalised modes and eight static load, gravity and thermal vectors. It checks the result against CPU arithmetic. Auto falls back to CPU. The scalar frequency sweep uses double precision and the original modal projections. The GPU field data use single precision. To avoid loading every large basis at once, the two current assemblies and the earlier bonded 16 mm reference carry 3D fields by default. Other cases carry the response, energy distribution and mode table. The report generator can export additional fields.
4. Cubes in the assembly viewer sample the solved linear field at their centres by tetrahedral interpolation. They can show a selected part at 2 mm. Refining these samples improves visual resolution only. The local solver independently recomputes stiffness at each selected pitch. Coarse samples can miss thin parts. Colours clip at the 99th percentile. The equivalent stress shows the largest von Mises value over a response cycle for isotropic solids. Grey bearing and guide layers have no credited stress result. Treat mineral stress as a visual diagnostic only. Check principal tensile and interface stresses before design release.

## Loads, motion and loss

An axis load acts on the spindle nose against an equal and opposite table force. An affine pressure couple carries the reaction to the same height. The centred raised case translates the ram, housing and rails 185 mm and shortens the effective Z screw span by 185 mm. Its table reaction acts at 305 mm on an ideal rigid extension. This is a sensitivity to two simultaneous changes. No such fixture or workpiece mass is included. X and Y are centred and A is level in all cases.

Static drift is the linear sum of force, gravity and initial strain. Enter temperatures relative to a stress-free baseline. The fill follows the bed with an optional offset. A temperature gradient within a group, coolant transport, curing, changing bearing preload, frictional heat and time-dependent diffusion are outside this model. The shaft spring is in series for the numerical force response. Its internal deflection, cutter flexibility, tool runout and workholding compliance are absent from the housing animation.

For mass-normalised mode i, the load projection p, angular frequency ω and frequency ratio r give the correction to static flexibility

    ΔHᵢ = pᵢ pᵢᵀ / ωᵢ² × [1 / (1 − r² + 2j ζᵢ r) − 1].

This retains unmodelled high-frequency flexibility at its static value. Each mode uses its own strain-energy weighted damping ratio. By default the welded steel has 0.20%, spindle housing and table 0.15%, Z motor 1%, equivalent joint layers 3%, mineral 1.20% and feet zero. The [techcon material data](https://www.schneeberger.com/fileadmin/documents/downloadcenter/01_product_catalogues_company_brochures/05_Mineral_casting/2023_Flyer_techcon_A4_en.pdf) support the trial values 42.5 GPa, 2.35 kg/L and 12 µm/m/K. The damping values remain unmeasured. The casting must bond continuously to participate as modelled.

The 48 mm and 36 mm linear mesh limits give first modes near 76.8 and 75.4 Hz. The strong X mode shifts from 150.9 to 149.0 Hz. At 216 rpm, fourteen cutting edges give 50.4 Hz. The third harmonic at 151.2 Hz deserves a test. A harmonic only matters to the extent that the force contains that component. The current diameter, gashes, material and cutting data do not establish the harmonic force amplitude. Compare measured order spectra and relative impact-test responses at several axis positions. Use those results with cutting coefficients for chatter stability. The graph only assesses externally forced linear vibration.

## Manufacturing checks

See the [weldment stability trial](STABILISATION.md) and [upright storage concept](carousel_study.html). The latter is a packaging option only.

The candidate rams use ten laser blanks, a 20 mm rail plate, 30 mm nose and two 15 mm motor seats. The front and side variants retain the open service corridor and main cartridge bore. The nominal CAD checks include intersections of tabbed plates and the spindle envelope. The 16 mm skin option aligns well with the 2 mm grid. Some other gauges and curved surfaces still cut cells. Compare voxel mass with the CAD mass. Allow for welds, bore finish, tab clearances, hydraulic and electrical services, the Z brake, motor thrust and extra moving weight. The R20T seat's 7 mm front margin needs a weld-access mockup. Check the casting passages and venting described in [the bed study](BED.md). No physical build, weld qualification, safe speed or cutting test has been completed.

## Reproduction

Use the Python environment for mill_structure.py with NGSolve, Netgen, NumPy and SciPy. From the repository root, run these commands in sequence. Run one assembly case at a time on memory-constrained computers.

```text
python scripts/mill_bed_check.py
python scripts/mill_levelling.py
python scripts/mill_ram_trial.py
python scripts/mill_ram_review.py
node scripts/mill_ram_patterns.js
python scripts/mill_mount_review.py
python scripts/mill_y_nut.py
python scripts/mill_nut_check.py
python scripts/mill_assembly.py mounted free full released upper lower empty r15 fine raised trial solid even
python scripts/mill_structure.py --page machines/sim_parts.js --result machines/trunnion_results.json
python scripts/mill_structure.py --mesh machines/sim_frame.js --step build/mounted-cad
python scripts/mill_clamp_study.py combined
python scripts/mill_clamp_study.py unlocked
python scripts/mill_clamp_report.py --combined --publish
python scripts/mill_clamp_study.py solid
python scripts/mill_clamp_study.py even
python scripts/mill_assembly_report.py
node scripts/sim_gantry_report.js
python scripts/mill_clearance.py
node scripts/sim_assembly_test.js
node scripts/sim_voxel_test.js
node scripts/sim_ram_study.js 5
```

Run node scripts/sim_y_access_test.js after regenerating both pages. Copy the generated spindle_mount.step and y_mount.step from build and the bridge, ram and mandrel solids from build/mounted-cad to machines/cad. The trial patterns under build/review_ram_* describe historical comparisons only. Use frame.html for the current laser profiles.

The three large display scripts load on demand. Serve the repository locally through HTTP for Web Workers. WebGPU requires a secure browser context such as localhost or HTTPS. A direct file opening can still display the assembly in browsers that allow local scripts. Local voxel solves require worker support. The earlier cutting simulation retains its own dynamic calibration.
