<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# X and Y feed revision

[Direct X drive](frame.html?show=xdrive&apart=46) · [Y fixed end](frame.html?show=ydrive&apart=46) · [Y nut](frame.html?show=service&apart=50) · [Whole machine](assembly.html#coupled)

## Fixed and floating bearings

Use the [matched pair on X](X_DRIVE.md) and one preloaded double-row angular contact unit on each Y and Z, with opposed 60° contacts for reversing thrust. Retain the 6002 sliding outer ring at the opposite end. The table lists catalogue values for the specified gap-sealed units. The last column is the required locknut force, distinct from internal bearing preload and from the mounting screw loads below.

| Axis | Selected INA unit | Envelope mm | Axial rate N/µm | Thermal speed rpm | Dynamic / static axial kN | Locknut and axial force |
|---|---|---|---:|---:|---:|---|
| X | [ZKLN2052-2RS-2AP-XL](https://www.schaeffler.de/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi123_de_en.pdf#page=86) | 20 × 52 × 56 | 1,150 | 3,000 | 46 / 94 | ZMA20/38, 8.258 kN |
| Both Y | [ZKLN2052-2Z-XL](https://www.coolenbearings.com/ina/super-precision-bearings/ball-screw/zkln2052-2z-xl) | 20 × 52 × 28 | 650 | 5,400 | 28.5 / 47 | ZM20, 8.258 kN |
| Z | [ZKLF1560-2Z-XL](https://www.coolenbearings.com/ina/super-precision-bearings/ball-screw/zklf1560-2z-xl) | 15 × 60 × 25 | 400 | 7,000 | 19.8 / 28.5 | ZM15, 5.484 kN |

The [DIK3205-8](https://tech.thk.com/en/products/pdfs/en_a15_144.pdf) DN ceiling is 2,137 rpm or 10.69 m/min on X. A 3,000 rpm bearing rating does not qualify the screw at that speed. The Z choice replaces the provisional lip-sealed PE unit. Protect the gap seals against chips and direct coolant. The bearing ratings alone do not establish life or safe continuous rapid duty. Verify actual load spectra, lubrication, bearing temperature, spindle alignment and seal drag.

A triplex would require a supplier-matched set with a defined thrust direction, new shaft lengths and a longer housing. There is only 1 mm between the Y locknut envelope and coupling, 7 mm on X. Even an ideal increase of 50% in X/Y bearing rate saves only 0.51 µm per kN per screw. The second Y screw further reduces the effect under equal load. A single matched double-row cartridge fits the current lengths.

X/Y use four M5 cover screws per bearing, a nominal Ø38 shoulder opening and Ø41 cover opening. Z uses three M6 screws at 120° on Ø46 and a Ø32 shoulder opening. Relative to the catalogue Ø34.5 and Ø28 inner-ring ribs the radial gaps at the shoulders are 1.75 mm on X/Y and 2 mm on Z. The housing openings stay below the respective Ø43 and Ø35 catalogue maxima. Maintain a minimum Ø25 shaft abutment on X/Y. Keep the Z shaft abutment at least Ø20 after grinding. Check the actual screw blank, relief and spacer with the bearing supplier. Confirm bearing fit classes, precision nut threads, radii, clamp gap, retaining torque and running torque against the ordered drawings and [Schaeffler TPI 123](https://www.schaeffler.de/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi123_de_en.pdf) before release. The CAD shows nominal envelopes and pilot drills.

## Direct X drive

The X pair sits against the shoulder at X120, with the motor face at X250 and the screw at Y204, Z546. Full-length upper and lower flanges and a 12 mm back wall brace the coupling opening. The 38 mm seat pad spans Z504–588. Install four M8 × 80 screws from the front before the saddle, with 63 mm grip and 17 mm nominal engagement. The anchors are at X107 / Z519 and 573, and X208 / Z513 and 579. The swept saddle ends at Y154, leaving 6 mm to the motor flange and 12 mm to the anchor heads.

The [THK DIK3205-8](https://www.ahrinternational.com/PDF_catalogues/THK/THK_Precision_Rotary_Ball_Screw.pdf#page=7) nut face is now at X−94. The 46 mm boss carries six counterbored M6 × 20 flange screws on Ø63. The nominal Ø46 pilot locates the nut. Confirm the ordered drawing and fit before machining. The 73 mm nut leaves 8 mm of thread at X−165 and 14 mm to the fixed mount at X+165. Pairs of 12 mm lower and 10 mm upper ribs spread thrust into the saddle. The seat and thread start move 42 mm left with the nut. Follow the [bench assembly order](Z_ACCESS.md). Finish the bore, flange and pilot holes after welding. Install the nut before closing off access with the motor assembly.

| Local axial movement at 1 kN | Previous 10 / 6 mm | Revised 10 / 6 mm | Mass change |
|---|---:|---:|---:|
| Original X motor housing | 0.247 / 0.249 µm | 0.217 / 0.218 µm | +0.71 kg |
| Previous 28 mm boss with gussets | 1.209 / 1.210 µm | 0.665 / 0.667 µm | +0.43 kg |
| 40 mm DIK boss vs 28 mm boss | 0.665 / 0.667 µm | 0.395 / 0.396 µm | see CAD |
| 24 mm DIK boss with driver access vs 40 mm | 0.395 / 0.396 µm | 0.596 / 0.597 µm | see CAD |
| 46 mm outboard boss vs 24 mm | 0.596 / 0.597 µm | 0.311 / 0.312 µm | +0.91 kg |
| 2AP mount, Ø11 driver passages | 0.217 / 0.218 µm | 0.175 / 0.175 µm | see CAD |

These quadratic solid comparisons hold the rear faces fixed and refine the load area to 3 mm. The earlier X mount omits its unspecified fastener holes. The assembled drive keeps the previous 4,250 N/µm fixed-seat assumption, giving no credit for the local improvement, and accounts for 0.313 µm/kN of X boss compliance. The series model uses a 29.2 mm screw core over 244.5 mm, a 1,150 N/µm matched set, an extra 0.424 µm/kN journal allowance and 648 N/µm for the nut using [THK’s 80% allowance](https://tech.thk.com/en/products/pdf_download.php?file=E_15_BallScrew.pdf#page=55). The [Y study](Y_SUPPORT.md) supplies the carrier ratio and a conservative factor of 0.867 on original Y mount compliance. The final shoulder relief gives a bonded ratio of 2.168 / 2.514 = 0.863. The whole-machine parent meshes retain simplified Ø34 and Ø22 bores for mesh consistency. CAD, fit checks and the local X/Y housing runs include the final reliefs. The Z head test holds the end of a 10 mm length of saddle web, keeps the three pilot holes, and distributes reversible axial thrust across Ø35 to Ø60. Enlarging Ø22 to Ø32 raises local deflection from 0.622 to 0.638 µm/kN at 6 mm mesh size (0.613 to 0.629 at 10 mm). The 2.6% increase buys 2 mm rotating clearance. The closest nominal ligament to a tapped hole is 4 mm using M6 major diameter. Check local thread stress and actual contact before release. Local fixtures have different constraints and their absolute numbers are not added together.

## Joint checks

The [preload calculation](../scripts/mill_feed_check.py) uses assumed property class 10.9 with an 830 MPa proof stress, ±20% preload scatter, a further 10% relaxation on the low side, and a fully restrained ±10 K bolt/grip temperature difference. Reversal uses the worst opening force at each fastener. The screening model assigns the entire opening demand to clamp loss and, separately, to bolt tension. Check the actual hardware and tightening method using [Bossard's preload guidance](https://www.bossard.com/ie-en/-/media/bossard-group/website/documents/technical-resources/en/f-047-en.pdf) and a joint-specific VDI 2230 assessment.

Peak estimates use 90% efficiency, 5 mm lead and 4.27 Nm for X/Y or 4.38 Nm for Z. This gives 4.83 kN per horizontal screw and 4.95 kN on Z. The model includes motor reaction torque at the mounting feet. These screening inputs are separate from the 1 kN cutting comparison.

| Joint | Assumed installed kN per screw | Lowest retained kN | Highest fraction of proof | Required friction |
|---|---:|---:|---:|---:|
| Y carrier M10 | 27 | 15.14 | 76% | 0.1181 |
| Y motor foot M8 | 17 | 9.11 | 77% | 0.1325 |
| X motor foot M8 | 17 | 10.53 | 73% | 0.1147 |
| X nut flange M6 | 9 | 5.19 | 73% | Axial only |
| Y nut flange M8 | 17 | 10.55 | 73% | Axial only |
| X/Y cover M5 | 6.2 | 2.91 | 76% | Axial only |
| Z pack M6 | 9 | 4.34 | 78% | Axial only |

The peak motor foot check assumes dry interfaces at μ = 0.15. At μ = 0.10 all three shear joints fail the slip screen. Verify surface friction with the actual coating and coolant exposure. Provide positive shear location if the required margin cannot be maintained. Check thread stripping, head seating, fatigue and joint opening with actual fasteners before manufacture. These values are modelling assumptions, not torque instructions.

## Thermal accommodation

With steel at 11.5 µm/m/K and each screw 20 K above its support, free growth is 0.112 mm on X, 0.133 mm on Y and 0.121 mm on Z. The smaller nominal floating-end allowance is 1 mm, leaving at least 0.867 mm before tolerances. Confirm the sliding fits, seals, circlips and end stops. A stuck outer ring invalidates this calculation.

A 2 K mismatch between Y screws predicts free length mismatch of 11.6 µm at Y−200, 7.0 µm at centre and 1.5 µm at Y+240. Across the 746 mm screw spacing the front value corresponds to 15.5 µrad free yaw. Guide restraint and servo correction change the resulting load. Compare left and right nut and fixed-end temperatures before applying compensation. The [carrier thermal check](Y_SUPPORT.md) also flags local restraint stress.

The earlier feed revision’s linear assembly at 120 mm predicted relative X/Y/Z displacement of −0.30 / +4.52 / +13.05 µm with the trunnion clamped and −3.67 / +4.54 / +15.14 µm released. This sums the three structural temperature groups for a common +10 K rise. The fill is already in the first group. The model excludes heat-up time, control compensation and thermal strain in the connector layers. This is a different case from the hotter screws above.

## Rebuild

Run the Y comparisons in [Y_SUPPORT.md](Y_SUPPORT.md), then use the following commands from the repository root. The coupled report also uses the earlier comparison files listed in [COUPLED.md](COUPLED.md).

```sh
python scripts/mill_x_support.py
python scripts/mill_feed_check.py
python scripts/mill_clearance.py
python scripts/mill_structure.py --mesh machines/sim_frame.js --step build/feed-cad
python scripts/mill_structure.py --page machines/sim_parts.js --result machines/trunnion_results.json
python scripts/mill_fork_targets.py span
python scripts/mill_fork_targets.py span_free
cp build/fork_span.json build/clamp_combined.json
cp build/fork_span_free.json build/clamp_unlocked.json
python scripts/mill_clamp_report.py --combined --publish
python scripts/mill_assembly.py mounted free
python scripts/mill_assembly_report.py --current
node scripts/sim_gantry_report.js
python scripts/mill_coupled_parent.py span
python scripts/mill_coupled.py prepare span 2
node scripts/mill_coupled_gpu.js span 2
python scripts/mill_coupled.py solve span 2 --check
python scripts/mill_coupled.py solve span 2 --trial yrtc
python scripts/mill_coupled_report.py
python scripts/mill_nose.py report
node scripts/wasm_machine_obj.js
python scripts/mill_balance.py
python scripts/mill_a_drive.py
```

Copy the ram, bridge, carriage, cradle, walls and y_mount STEP files from build/feed-cad into machines/cad. The joined solids are for review. Working tolerances and manufacturing drawings remain open.
