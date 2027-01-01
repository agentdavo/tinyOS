<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# C4 shaft, direct X drive and C bearing support

See the [ram and spindle changes](RESTRAINT.md) and [current X support](X_DRIVE.md). The following study predates the 192 mm ram, revised X boss and 0 / 0 / 6 mm front pack.

[Inspect the stack](frame.html?show=spindle&apart=48) · [STEP envelope](cad/spindle_pack.step) · [Compare coupled runs](assembly.html#coupled) · [Joint assumptions](FEED.md)

## Results at 120 mm

At centred X/Y and indexed A at zero, apply 1 kN separately along X and Y with an opposing reaction 120 mm above the platter. The target of 20 N/µm allows 50 µm total relative motion per kN. The shaft term is evaluated at the spindle gauge face. A cutter, tool joint, fixture and workpiece will add compliance.

| Static estimate, N/µm | Previous X | Current X | Previous Y | Current Y |
|---|---:|---:|---:|---:|
| Coupled frame | 20.11 | 20.50 | 23.14 | 23.15 |
| Coupled with shaft | 16.31 | 16.63 | 18.25 | 18.33 |
| Independent quadratic frame | 17.18 | 17.47 | 20.32 | 20.34 |
| Quadratic with shaft | 14.33 | 14.58 | 16.45 | 16.52 |

With A released, the quadratic estimate including the shaft drops to 12.90 / 9.83 N/µm. The coupled calculation needs a further 10.13 / 4.55 µm per kN reduction. Plan for at least **18.58 / 10.52 µm per kN** on the more compliant quadratic model. The latter puts about 11.35 µm/kN in the shaft and 10.47 in the ram and housing under X load. The X guide and drive contribution fell by about 0.85 µm/kN. The cradle change was only 0.018 / 0.015 µm/kN, too small to distinguish from remeshing error. Measure relative motion across the shaft, ram, X support and table with reversing loads before adding more steel.

The 390,648 displacement unknowns include five local 2 mm H8 inserts with 37,104 cells in a linear tetrahedral parent. WebGPU computes the interior extensions. The global solve balances the interfaces. The static residual is 4.44 × 10⁻¹⁰ and the independent direct solve differs by 4.56 × 10⁻¹⁰ on that mesh. This checks the equations on one mesh. The independent quadratic discretisation gives a materially different result. Neither calculation resolves rolling contacts, oil films or bolt threads. The C and X joint stiffnesses enter as distributed springs. The shaft spring enters the static comparison in series. The 36-mode frame sweep retains the earlier lumped spindle mass and excludes the shaft spring. The first coupled mode is 72.32 Hz. Estimated dominant X and Y frame peaks are 139.39 and 99.96 Hz.

## Bearing and shaft decisions

* Keep the 46 mm nose, 60 mm front journal, 40 mm rear journal and 58 mm front stack. Four SKF 71912 ACE/HCP4A hybrid rows at 25° use medium preload and matched 1 / 4 / 1 mm inner and outer spacers. Row centres are 54.9, 68.9, 85.9 and 99.9 mm from the gauge face. A medium preload 71908 CE/HCP4A 15° DB pair floats at the rear, with centres at 292 and 306 mm. The [SKF data](https://cdn.skfmediahub.skf.com/api/public/0901d19680277795/pdf_preview_medium/0901d19680277795_pdf_preview_medium.pdf#page=25) supply nominal pair rates and speed factors. Radial rates are projections of the axial data. Order matched sets only after supplier review of the layout, oil delivery and hot preload.
* The [shaft comparisons](bearing_study.json) give 86.36 → 88.13 N/µm laterally and 357.13 → 357.17 axially. Reducing bearing rates to 75% brings lateral stiffness to 78.40. With a 60 mm rigid extension the selected shaft alone falls to 28.43 N/µm. A 50 mm nose gives 89.32 at the face but changes the tool transfer envelope. The 28 mm bore trial infringes the gripper cage. Retain the existing bore. Moving the beam model's internal relief from 119 to 141 mm to follow the earlier tie drawing changes the result by 0.04 N/µm. Resolve the tie position in detailed CAD.
* A 15° front set gives 96.36 lateral but only 157.06 axial. Heavy front preload gives 97.56 lateral with an estimated 11,520 rpm limit. The selected oil-air screen gives 19,080 rpm against the 15,000 rpm target. The predicted stationary shaft bending mode is 1,006 Hz with a 0.65 kg study tool. Validate speed, balance and thermal behaviour on the actual rotor.
* Keep the ZKLDF120. The two outer seat bars at ±85 mm grow from 22 to 26 mm, with the inner two at 22 mm. The nominal 0.30 kg increase fits the existing A inertia and gravity allowance. The [Schaeffler catalogue](https://www.schaeffler.fr/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi_120_de_en.pdf#page=60) lists 4,300 rpm for the ZKLDF120. The YRTC120-XL spring trial reaches 18.18 / 20.25 with shaft but its 900 rpm limit rules it out for 3,000 rpm turning.
* The [direct X revision](FEED.md) retains the motor and fixed bearing. The longer nut needs the mounting face at X−44. Boss movement under a local 1 kN test falls from 0.667 to 0.396 µm. This estimate already enters the drive spring.

## Limits and reproduction

The 44 spindle envelopes clear one another, the nose plate and the welded ram in nominal CAD. Uniform shaft heating by 30 K gives 0.076 mm differential growth over the support span against a 2 mm geometric allowance. Confirm actual sliding freedom and shoulder, spacer, seal, nozzle and cage clearances. The STEP file omits the C4 gripper mechanism, lock teeth and oilways. It is a packaging study. The C3 cutaway is historical.

Run the following from the repository root in the project CAD and solver environment. The [coupled workflow](COUPLED.md) lists the earlier results needed for comparisons. Preserve those files. After the precision runs copy build/fork_precision.json to build/clamp_combined.json and build/fork_precision_free.json to build/clamp_unlocked.json, then use the reporting steps in [FEED.md](FEED.md).

```sh
python scripts/mill_pack.py
python scripts/mill_pack_fit.py
python scripts/mill_x_support.py
python scripts/mill_feed_check.py
python scripts/mill_clearance.py
python scripts/mill_fit_check.py
python scripts/mill_tilt_check.py
node scripts/wasm_mill_clearance.js
python scripts/mill_coupled_parent.py precision
python scripts/mill_coupled.py prepare precision 2
node scripts/mill_coupled_gpu.js precision 2
python scripts/mill_coupled.py solve precision 2 --check
python scripts/mill_coupled.py solve precision 2 --trial yrtc
python scripts/mill_fork_targets.py precision
python scripts/mill_fork_targets.py precision_free
```
