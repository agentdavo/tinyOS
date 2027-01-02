<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# X guide spacing, bearing compliance and the cradle

[Assembly response](assembly.html#coupled) · [Carriage](frame.html?show=carriage&apart=42) · [Cradle](frame.html?show=cradle&apart=42) · [Previous geometry](NECK.md)

The wider guide spacing and deeper arms reduce X deflection slightly and improve both calculated peak vibration responses. Y static stiffness is marginally lower. The size of the static change is smaller than the difference between models. **20 N/µm in both directions remains unproven.**

## Static response at 120 mm

X and Y are centred with A indexed at zero. Apply 1 kN separately between the spindle nose and a work point 120 mm above the table. The shaft and bearing springs are in series with the frame. Fixture and cutter compliance are omitted.

| Model | Previous X / Y, N/µm | Revised X / Y, N/µm |
|---|---:|---:|
| Coupled frame | 21.04 / 25.52 | 21.21 / 25.45 |
| Coupled with shaft | 17.12 / 19.97 | 17.23 / 19.92 |
| Quadratic frame | 17.93 / 22.78 | 18.12 / 22.76 |
| Quadratic with shaft | 15.00 / 18.25 | 15.13 / 18.24 |
| Quadratic with shaft, A released | — | 13.34 / 10.41 |

Plan against 66.10 / 54.83 µm per kN from the indexed quadratic calculation. The remaining reductions are 16.10 / 4.83 µm per kN. The quadratic strain energy breakdown puts the X guides and drive at 8.19 vs 8.45 previously, the saddle at 4.37 vs 4.48 and the cradle at 6.62 vs 6.69 in X. In Y, the saddle rises from 5.33 to 5.45 and the cradle falls from 5.17 to 5.14. These are changes with both revisions together. Joint rates stayed fixed.

The [coupled model](COUPLED.md) uses WebGPU for five local 2 mm inserts totalling 39,120 brick cells. The surrounding structure has 448,376 linear tetrahedra. The 402,714 degree-of-freedom solve had a relative static residual below 3e-10, agreement with direct solution within 4e-10 and maximum retained mode residual below 5e-9. These checks measure numerical solution error. Contact rates, mount preload, damping, geometry approximation and mesh bias remain uncertain.

## Geometry and access

- The four X SPS25LR blocks now span 236 mm between left and right centres, up from 224 mm. The saddle foot grows from 388 to 400 mm. With the same 760 mm rails and ±165 mm travel the end margin falls from 12.95 to 6.95 mm. Verify seals, lubrication hardware, stop position and braking travel before setting limits.
- The tie and driver holes follow the blocks outwards by 6 mm. The upper Ø24 driver bores sit at X ±74 and Z 658 mm. The nominal check covers 32 X block screws and 30 ties. The tightest modelled web is 2.58 mm. Fit all 24 Z bolts before the X spacers cover four driver paths. The four SPS20LR blocks retain 5.75 mm at each end over 370 mm travel. See [access sequence](Z_ACCESS.md).
- The cradle arms grow from 54 to 60 mm inside the same outer profile. Moving the inner floor transition to |X| = 154 mm clears the C service rise and exit that interfered with earlier 141.6 and 148 mm trials. The 24 mm cheeks leave 4.5 mm from the counterbore to the weld against a 4 mm allowance. A 28 mm cheek left only 0.5 mm.
- Swept solid checks cover the full X travel. The tilt check covers 1,261 pairs. Nominal gaps include 1 mm at the face/hub, 2 mm at the rotor and 0.2 mm at each released pad. The simulator clearance cases include 6 mm at the empty head and 5.23 mm at the cradle. These are geometry screens. Check the actual tolerances, thermal growth, cables and stops on hardware.

## Bearing choices

Use the bearing selector in the simulator or frame viewer to compare static results. The 52 mm neck, four front rows and two rear rows retain their seats. All three spindle options use the same frame solution. The [SKF bearing tables](https://cdn.skfmediahub.skf.com/api/public/0901d19680277795/pdf_preview_medium/0901d19680277795_pdf_preview_medium.pdf#page=25) inform the spring assumptions. The 43 envelope checks per option and 0.077 mm growth estimate at +30 K against 2 mm float do not qualify cage clearance, lubrication or operating preload.

| Front / rear preload and angle | Coupled X / Y / Z, N/µm | Quadratic X / Y / Z, N/µm |
|---|---:|---:|
| 25° B / 15° B, retained | 17.23 / 19.92 / 38.74 | 15.13 / 18.24 / 35.94 |
| 15° B / 15° B | 17.53 / 20.33 / 34.04 | 15.36 / 18.58 / 31.86 |
| 25° B / 15° C | 17.24 / 19.94 / 38.74 | 15.14 / 18.26 / 35.94 |

Keep the 71912 ACE/HCP4A front set and 71908 CE/HCP4A rear pair for mixed cutting. The shallower front angle raises the lateral shaft rate from 91.75 to 101.08 N/µm while reducing the axial rate from 361.87 to 157.97. Heavier rear preload buys about 0.02 N/µm laterally. Check temperature and preload on a spindle test stand before changing it.

A separate C bearing solve using the YRTC120-XL stiffness assumptions reaches 18.89 / 22.20 N/µm coupled. Its 900 rpm speed limit rules it out for the 3,000 rpm turning requirement. Retain the ZKLDF120. See [Schaeffler TPI 120](https://www.schaeffler.fr/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi_120_de_en.pdf#page=52).

## Harmonic response

The first frame mode shifts from 68.75 to 68.73 Hz. The next two are 70.76 and 93.16 Hz. The 36-mode sweep to 758 Hz uses the existing damping assumptions and excludes shaft and tool dynamics.

| Direction | Previous peak, µm/kN at Hz | Revised peak, µm/kN at Hz | Reduction |
|---|---:|---:|---:|
| X | 546.03 at 132.59 | 530.32 at 132.88 | 2.9% |
| Y | 298.69 at 606.23 | 277.15 at 603.67 | 7.2% |

For a four-edge tool the tooth passing frequency crosses those revised peaks near 1,993 and 9,055 rpm. Confirm the response by impact testing in the actual cutting pose before deriving speed exclusions.

## Hardware checks still required

The [estimated machine mass](mass_budget.csv) is 2,510 kg. The cradle and C assembly reach 82.38 kg and 70.18 N·m peak gravity torque against the 71 N·m allowance. Recheck with the actual fixture and workpiece.

**Review the Z drive and brake before operation.** The existing ram, moving rails and spindle total about 135.6 kg before tooling. With a 5 mm lead and assumed 90% efficiency, steady lifting torque is 135.6 × 9.81 × 0.005 / (2π × 0.90) = 1.18 N·m. This exceeds the 0.99 N·m continuous rating in the project notes. Verify the motor curve and duty cycle, resize or counterbalance as needed and prove brake holding and stopping performance. The wider saddle moves with X and adds no Z lift mass. Controller settings are unchanged.

See [rebuild commands](FEED.md#rebuild) and [solver comparisons](COUPLED.md).
