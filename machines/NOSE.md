# C table and projecting spindle study

Use the [comparison in the frame viewer](frame.html?show=ram#rail-study) and the section selector in the [helical hobbing demo](sim.html#demo=hob_helix&view=hob&run=1&speed=10). The main assembly, motion limits and tool programs stay on the existing head. The [trial STEP](cad/projecting_envelope.step) shows the welded ram and nominal housing, mounting screws and bearing envelopes. It omits spindle internals and services. Hold fabrication and powered tests.

## Bearing choices

| C bearing | Bore × OD × height, mm | Limit, rpm | Axial / radial, N/µm | Tilt, Nm/mrad |
|---|---:|---:|---:|---:|
| [Schaeffler ZKLDF120](https://www.schaeffler.fr/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi_120_de_en.pdf#page=60) | 120 × 210 × 40 | 4,300 | 1,500 / 400 | 5,500 |
| [Schaeffler YRTC120-XL](https://www.schaeffler.fr/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi_120_de_en.pdf#page=52) | 120 × 210 × 40 | 900 | 5,800 / 3,640 | 18,200 |

Keep the ZKLDF for the 3,000 rpm turning objective. The XL is a separate low-speed machine option. Catalogue limits alone do not qualify continuous turning. Check duty, grease, preload, heat rejection, balance and motor packaging. Both drawings give 26 mm H1, 135 / 195 mm pitch circles, 22 inner and 21 outer Ø7 holes and three M8 extraction positions. Verify the exact screw phases, lands, permissible adjacent diameters and ring orientation against the corresponding drawing before any substitution. The CAD rotation and driver checks cover the ZKLDF envelope only.

[Fit selection in TPI 120, pp. 32–35](https://www.schaeffler.fr/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi_120_de_en.pdf#page=33) calls for matching the Ø120 h5 pilot to the smaller measured ZKLDF bore. The 119.990 mm model pilot needs a measured bore ≥119.980 to stay within 10 µm interference at high duty. Aim for near-zero clearance. The current Ø210.10 lip has 0.10 mm nominal diametral clearance. Specify a ground Ø210 J6 register if it locates the ZKLDF. Confirm the relieved alternative with Schaeffler before use. Check both rings for runout and breakaway torque after bolting. See [existing fit review](FITS.md) for the 1.5 mm outer tap ligament, 0.5 mm nominal hub clearance and remaining 19 mm motor space.

## Front set and fit stack

[SKF 719 series tables 10 and speed factors, plus the 60 mm product rows](https://cdn.skfmediahub.skf.com/api/public/0901d19680277795/pdf_preview_medium/0901d19680277795_pdf_preview_medium.pdf#page=24) give two hybrid options in the same 60 × 85 × 13 mm size. Use the matched QBC medium-preload assumption. The 0.53 factor gives the following screening values for a four-bearing set.

| Four front bearings | Grease / oil-air, rpm | Estimated shaft at rest, lateral / axial N/µm |
|---|---:|---:|
| 71912 ACE/HCP4A, 25° | 12,190 / 19,080 | 86.36 / 357.13 |
| 71912 CE/HCP4A, 15° | 13,780 / 21,200 | 95.18 / 157.06 |

Keep the ACE set and oil-air for the 15,000 rpm target. Recalculate installed preload, rolling fatigue, oil delivery, heat and rotor response with the supplier. Both grease estimates fall short. The C4 beam uses pair stiffness 173 or 73 N/µm times 1.11 for hybrid, two pairs axially, and per-row radial stiffness estimated as hybrid pair stiffness divided by four times the squared tangent of contact angle. This conversion is approximate. The floating rear pair is unchanged. Removing all three spacers only raises the ACE lateral estimate to 87.15 and would need new lubrication paths and a rear packing ring.

At 20 °C measure actual Ø60 bores and Ø85 outside diameters before grinding. The provisional 6 µm inner interference rises to about 9.5 µm for a steel shaft 5 K hotter than the inner ring. A 10 K hotter outer ring closes about 9.8 µm of steel housing clearance. These free growth estimates use 11.5 µm/m/K. Select fits with SKF after calculating actual ring temperature and preload. Do not turn these values into shop tolerances.

The pack occupies 48.4–106.4 mm behind the C4 face, including three 2 mm spacers. The Ø104 barrel has 9.5 mm radial stock before ports. The lock reserve reaches Ø115. The 10 mm flange starts 112 mm behind the face, leaving 5.6 mm before the flange and 15.6 before the square ram. Verify the retainer shoulder, lock piston, seal lands, extraction and coolant routing. A 1 kN side load at 120 mm cutter extension raises the flange moment from 166 to 242 Nm. This leverage example is separate from the stiffness case.

## Travel and access

- The trial uses two 760 mm rails from Z242 to 1002 and four SPS20LR blocks centred at Z649 and 861. At travel limits −44 and +326 mm the rail end reserves are 21.75 and 5.75 mm. The ram top reaches 1332 under the 1350 roof. Check actual end caps, lube fittings, hoses and stopping distance.
- Retain the [bench sequence](Z_ACCESS.md). For this option eight lower Z screw paths are covered after X spacers go on. Before assembly, scallop the top of the Z674 tie at X ±44 and ±84 with R10 at Z694, keeping welds clear. Move the two upper inner spacer ties from X ±68 Z658 to X ±22 Z654. Retain an integral lug at |X| 12–34, Y154–178, Z642–669 on each spacer. Use seat Y143 and M8 × 25 for 14 mm nominal engagement. The other ties keep their old seats. The driver test assumes flush transfer jigs. The twelve Ø16 spindle driver paths have 1.34 mm minimum nominal clearance from the collar.
- The full Ø340 platter projects into YZ. For a 38 mm hob feed, expand the projection by ±19 along the work axis. The section ignores lateral separation, so positive bounds are conservative for these head envelopes. The full WASM replay samples the motion every 40 ms. Only the straight programmed feeds have continuous stroke bounds.
- At A −90° the rail starts at Z198 at full down, just 3 mm above the platter top. At A −108°, X −64, Y −70, Z −44 the point (0, 0, 199) lies inside both right rail and platter. This is a geometric counterexample, never a move to command. For tilt alone the platter never exceeds Z25 + √(170² + 55²) = 203.68 mm. With a 5 mm allowance, the trial rails alone clear for Z ≥ −33 mm. The complete head requires more retraction. Fixtures, cutters, the cradle and guarding require separate checks. No motion interlock or safety rating follows from this study.

## What the models resolve

The 120 mm case is a centred, indexed, horizontal table with a balanced load pair at the gauge height. It does not predict stiffness at A −90° or include a flexible cutter. A 20 N/µm target permits 50 µm/kN total. The 25° shaft consumes 11.58 µm/kN, so the rest must reach about 26.03 N/µm. Even an infinitely stiff shaft would leave the reference quadratic structure at 16.14 / 17.82. The bearing change alone cannot meet the target.

| 25° set, indexed | Coupled frame X / Y | Coupled with shaft | Quadratic frame X / Y | Quadratic with shaft |
|---|---:|---:|---:|---:|
| Current ZKLDF | 19.29 / 20.42 | 15.77 / 16.52 | 16.14 / 17.82 | 13.59 / 14.77 |
| Projecting ZKLDF | 14.95 / 14.65 | 12.74 / 12.53 | 12.34 / 12.31 | 10.80 / 10.77 |
| Projecting XL | 16.20 / 15.86 | 13.64 / 13.40 | 13.20 / 13.17 | 11.45 / 11.43 |

With the existing ram and XL, the quadratic frame reaches 17.63 / 19.68. Adding the 25° shaft gives 14.64 / 16.03. The 15° alternative reaches 14.88 / 16.31 and reduces complete axial stiffness from 34.89 to 31.03. The 900 rpm cap excludes either XL combination from the turning design.

Results in N/µm. The independent quadratic tetrahedral calculation is the more conservative screen. The coupled run uses a linear tetrahedral parent with 33,072 eight-node 2 mm cubes across two ram walls, two cradle walls and the saddle. WebGPU computes their interior response and the host solves the assembled system. The cylindrical housing and C interface are in the parent model. No ball contact stresses are resolved. The split annular stiffness layer scales normal and shear terms separately for XL. At 60 and 105 mm radii, limiting its normal value to 4,978 N/µm conservatively reproduces catalogue tilt without crediting all 5,800 N/µm. The trial's coupled static residual is below 6 × 10⁻¹⁰. Agreement with direct factorisation checks numerical consistency. Physical accuracy requires measurements.

The trial uses nominal stock sections, an equivalent spindle body, distributed joint layers and unchanged support assumptions. It omits the local finish cuts and spacer ears in the access model. The quadratic projecting ZKLDF calculation attributes 14.7 µm/kN in X to the ram, 15.6 in Y to the saddle, and only 6.8 / 6.9 to C. Preserve the guide span and shorten the flange lever before spending more on C. Validate with static pull and tap tests before choosing hardware.

## Reproduce from the repository root

Use the existing numerical environment and WebGPU runner. The reference 120 mm matrix is in trunnion_results.json. The report refreshes the marked tables in both viewers.

```sh
python scripts/mill_coupled_parent.py mounted nose
python scripts/mill_coupled.py prepare mounted 2
node scripts/mill_coupled_gpu.js mounted 2
python scripts/mill_coupled.py solve mounted 2 --check
python scripts/mill_coupled.py prepare nose 2
node scripts/mill_coupled_gpu.js nose 2
python scripts/mill_coupled.py solve nose 2 --check
python scripts/mill_coupled.py solve nose 2 --trial yrtc
python scripts/mill_nose.py stockxl
python scripts/mill_nose.py nose
python scripts/mill_nose.py nosexl
python scripts/mill_nose.py report
python scripts/mill_mount_review.py
python scripts/mill_z_access.py
python scripts/mill_fit_check.py
node scripts/sim_hob_test.js
node scripts/wasm_hob_demo_test.js --full
```
