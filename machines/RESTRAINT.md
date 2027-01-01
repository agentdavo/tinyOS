# Ram depth, saddle restraint and spindle overhang

This is the previous drive comparison. Use the [current X assembly](X_DRIVE.md) for the matched bearings, shifted screw, nut housing and installation checks.

[Whole machine](assembly.html#coupled) · [Saddle](frame.html?show=carriage&apart=48) · [Ram](frame.html?show=ram) · [Shaft](frame.html?show=spindle) · [Prior design](PRECISION.md)

## Indexed cutting at 120 mm

The comparison keeps the 260 mm table, A indexed at zero, X and Y centred, Z at zero and the same contact assumptions. Each test applies a lateral 1 kN gauge-face load opposed by the table reaction at 120 mm work height. No cutter or fixture elasticity is included. The shaft term uses the radial gauge-face rate in series. The target of 20 N/µm allows 50 µm/kN for the complete path.

| X / Y stiffness in N/µm | Previous | Revised |
|---|---:|---:|
| Coupled frame | 20.50 / 23.15 | 20.60 / 24.95 |
| Coupled with shaft | 16.63 / 18.33 | 16.76 / 19.54 |
| Quadratic frame | 17.47 / 20.34 | 17.60 / 22.26 |
| Quadratic with shaft | 14.58 / 16.52 | 14.73 / 17.84 |

Use the lower values for planning. The remaining quadratic gap is 17.91 / 6.04 µm/kN. The coupled run uses 37,104 two-millimetre cells across five local regions in the ram sides, saddle and cradle. The rest uses linear tetrahedra and connector springs. Its direct comparison error is below 4.1e-10 for this discretisation. This checks algebra, not physical accuracy. The independent quadratic discretisation estimates greater compliance. The small X gain is below the spread between methods.

The quadratic strain energy breakdown gives these equivalent µm/kN contributions. Connector values include load redistribution across the patch group.

| X / Y contribution | Previous | Revised |
|---|---:|---:|
| Ram | 9.67 / 6.20 | 9.27 / 4.90 |
| Saddle | 4.75 / 7.21 | 4.53 / 5.27 |
| Z guide group | 5.88 / 5.28 | 5.87 / 4.50 |
| X guides and drive | 8.75 / 3.41 | 8.96 / 3.30 |

The returns stiffen the saddle across the X rows. The narrower boss and longer screw reduce axial restraint. The [drive study](FEED.md) charges 0.597 µm/kN to the boss, up from 0.396. The coupled sensitivity attributes about 6.06 µm/kN to the X drive alone. Measure reversing compliance at the nut and across both guide rows before adding further moving steel. The first coupled mode falls from 72.3 to 70.0 Hz. Check excitation against the [response curves](assembly.html#coupled) and verify on the built machine.

## Geometric limits

- Keep the 164 mm width. At ±165 mm X and the 250 mm wall plane this leaves 3 mm nominal. A 184 mm box would intersect by 7 mm. Extend the front 26 mm to give 192 mm depth. Welded ram steel goes from 83.24 to 93.44 kg. Recheck Z balance, motor heating and stopping with the assembled mass.
- The 106 mm returns brace both X rows. The 34 mm backers retain material between Z blocks except for Ø24 driver ports. The 820 mm rails and four SPS20LR blocks retain 370 mm travel with 5.75 mm end margin. Follow the [bench sequence](Z_ACCESS.md). Keep the 1 mm gusset clearance clear of weld toes.
- Move the nut face to X−52 and start the thread at X−286. The floating support follows it. At full travel the model leaves 8 mm thread reserve and 14 mm to the motor mount. The 24 mm boss between the rear driver paths uses paired lower and upper ribs.
- The face-lock cavity reaches 45.4 mm behind the gauge face. Retain the 3 mm shoulder and first bearing start at 48.4 mm. Move only the middle two rows forward by 1 and 5 mm. Centres are 54.9, 67.9, 80.9 and 99.9 mm. A matched 6 mm spacer pair precedes the fourth row. The geometric row mean falls from 77.4 to 75.9 mm. It is not an effective spring centre.

The four 71912 ACE hybrid rows with 0 / 0 / 6 mm gaps give 90.04 N/µm laterally against 88.13 for 1 / 4 / 1. At a rigid 60 mm projection those estimates fall to 28.72 and 28.43. The viewer evaluates the quadratic tip compliance of a linear shaft under force and moment, checked at 90 mm. Adding a real holder changes the load path and requires a new machine pose.

Close rows remove former oil-feed spaces. Confirm matched preload, permissible gap arrangement, direct feeds, drain paths, seal and thermal behaviour with the supplier. The [SKF catalogue](https://cdn.skfmediahub.skf.com/api/public/0901d19680277795/pdf_preview_medium/0901d19680277795_pdf_preview_medium.pdf#page=7) describes through-ring lubrication options. These envelopes do not establish availability for this exact set. Check the lock and gripper working profiles, spacer tolerances, shoulder stresses and hot running before releasing hardware.

## Reproduction

Follow [coupled run commands](COUPLED.md) for the precision and deep cases and [report sequence](FEED.md). Run mill_pack.py and mill_pack_fit.py in scripts before publishing. Run mill_z_access.py, mill_feed_check.py, mill_clearance.py, mill_fit_check.py and mill_tilt_check.py for nominal geometry. The mesh sweeps in scripts/wasm_mill_clearance.js cover travel and programmed motion. Nominal checks exclude tolerance stacks, hoses, real retainers, weld profiles and dynamic displacement.
