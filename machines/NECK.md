<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# C4 shaft and Z ram at 120 mm work height

[Compare the four combinations](assembly.html#coupled) · [Ram](frame.html?show=ram&apart=42) · [Spindle](frame.html?show=spindle&apart=48) · [Driver access](interfaces.html) · [Ram voxel map](voxel.html?part=ram-mounted&pitch=2)

At a centred cut with A indexed at zero, the new combination removes **0.63 µm in X and 1.24 µm in Y per kN** in the quadratic calculation. The machine still needs to lose 16.67 / 4.80 µm per kN to meet 20 N/µm. The 120 mm is measured above the table. The equal and opposite load acts at the C4 face. Cutter, collet, fixture and workpiece flexibility are additional.

| Indexed, X / Y | Previous | Revised |
|---|---:|---:|
| Linear frame with five 2 mm inserts, N/µm | 20.85 / 24.94 | 21.04 / 25.52 |
| Coupled frame plus shaft, N/µm | 16.93 / 19.53 | 17.12 / 19.97 |
| Quadratic frame, N/µm | 17.79 / 22.25 | 17.93 / 22.78 |
| Quadratic frame plus shaft, N/µm | 14.86 / 17.84 | 15.00 / 18.25 |
| First coupled frame mode, Hz | 70.48 | 68.75 |
| Isolated ram, fixed guides, µm/kN | 4.162 / 3.139 | 4.005 / 2.503 |
| Welded ram plates, kg | 93.44 | 106.45 |

With A released the quadratic estimate including the shaft is **13.23 / 10.41 N/µm**. Use the more compliant quadratic estimates for planning. The change in X is small relative to the difference between the two mesh formulations. No claim of measured machine performance follows from this study.

## What changed

The direct X drive, saddle, four SPS20LR blocks, guide locations, 370 mm Z stroke and 260 mm table are unchanged. The box now extends to Y−154, with the rail datum at Y+62. The side plates grow inward by 2 mm to 26 mm. The 24 mm front and back, 12 mm head and 30 mm end plate retain the closed lower section. The extra steel adds about 128 N to Z gravity loading. Recheck brake capacity, acceleration and stopping distance against the final moving mass.

The first 24 mm of rotating shaft grows from Ø46 to Ø52. The model keeps the Ø28 equivalent hollow section, C4 gauge plane and 0 / 0 / 6 mm front bearing spacers. The same-row comparison is in [bearing_study.json](bearing_study.json).

| Neck OD, mm | Gauge stiffness, N/µm | Rigid 60 mm extension, N/µm |
|---:|---:|---:|
| 46 | 90.04 | 28.72 |
| 50 | 91.29 | 29.66 |
| 52 | 91.75 | 30.01 |
| 54 | 92.13 | 30.29 |

Ø52 leaves 3 mm radially between the Ø56 labyrinth grooves and Ø62 outer diameter. A further 2 mm of shaft diameter would reduce that section to 2 mm for only 0.38 N/µm at the face. The revised shoe bore is Ø54 and the seal lands are Ø52.6. Their nominal radial gaps are 1.0 and 0.30 mm. Check runout, thermal growth, balance, shoe contact and purge performance before release. The bearing STEP shows simplified envelopes. The separate C4 model checks the socket, index pin, purge grooves and locking motion at the endpoints.

## Fits and assembly order

- The shaft and cartridge [STEP study](cad/spindle_pack.step) has 43 envelope solids. The 30 K uniform differential shaft growth screen gives 0.076 mm against 2 mm allocated float. Detailed C4 checks covered milling, locked, released, empty and the separate test rig.
- Insert from below. Keep the Ø106 bore, readhead slot to X56 and Ø108 relief for the lantern. The [mounting study](cad/spindle_mount.step) checks twelve M8 × 35 screws with 19 mm penetration. A straight Ø16 driver has 1.34 mm minimum radial margin. Verify the real socket, fastener grade, thread form, preload and torque procedure.
- Install all 24 Z screws with retained blocks before fitting X spacers. Four positions at Z618 are covered afterward. The 32 X screws and 30 ties clear in sequence with 2.58 mm minimum web. Rail runout allowance is 5.75 mm at both ends.
- The original sloping enclosure clipped the upper front corner at Y−200 and Z+326. The top fold moves from Y−312 to −360. The height stays at 1,350 mm. The normal gap is 16.17 mm after reserving 6 mm for front hardware and 2 mm for sheet.
- The optical beam moves to Y216 Z70 on two offset adapters over the original wall ports. Nominal gaps are 6.00 mm to the empty head and 5.23 mm to the swept cradle. The optical heads are packaging envelopes. Confirm supplier dimensions, alignment, cable and air connections, sealing and mounting holes. Calibrate with the master before relying on a front-only measurement. The simulator uses the actual search envelope to decide whether a rear approach fits. For M38 P1 on a measured tool with a laser, the Z traverse to 2 mm above the beam uses 110 mm/s. The search speed and stop limits are unchanged. Validate the traverse and stopping distance before hardware use.

## Reading the load path

The quadratic energy split under X load includes 10.90 µm/kN in the shaft, 9.66 in the ram and spindle housing, 8.45 in the X guides and drive, 6.99 in the C group and 6.69 in the cradle. The flange accounts for just 0.47. Eliminating even the entire shaft compliance would leave the quadratic X frame at 17.93 N/µm. Prioritise measured guide, bearing and drive flexibility before adding further moving steel.

The [coupled model](COUPLED.md) has 39,120 H8 cells in five inserts and 400,899 total displacement unknowns. The rest of the structure uses linear tetrahedra. The direct solve agreed to 3.8 × 10⁻¹⁰ relative error. The common nose load patch stays fixed. The separate bearing and beam compliance enters the static estimate once. The modal mass includes the additional neck steel and omits the small changes to the purge and shoe details. The separate full ram WebGPU calculation uses 5,535,651 free components. It omits joint slip and must not be added to the full model. Check frequencies and damping on the assembled machine.

## Verification

Run the [feed and assembly generation steps](FEED.md) and [coupled solves](COUPLED.md). Additional checks from the repository root follow.

```
python scripts/mill_pack.py
python scripts/mill_pack_fit.py
python scripts/spindle/c4_check.py
python scripts/mill_mount_review.py
python scripts/mill_z_access.py
python scripts/mill_feed_check.py
python scripts/mill_clearance.py
python scripts/mill_fit_check.py
python scripts/mill_tilt_check.py
node scripts/wasm_mill_clearance.js
node scripts/sim_hob_test.js
node scripts/sim_chassis_test.js
node scripts/sim_overhang_test.js
make wasm
node scripts/wasm_tools_test.js cycles1 cycles2 laser pin measure1 measure2 measure3 wide
```
