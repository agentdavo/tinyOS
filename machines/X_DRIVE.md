# X drive restraint and installation

[Exploded X drive and stroke comparison](frame.html?show=xdrive&apart=38) · [Coupled results](assembly.html#coupled) · [Load and thermal checks](FEED.md) · [Saddle assembly](Z_ACCESS.md)

## Decision

Retain the direct 32 × 5 drive and preloaded THK DIK3205-8. Move the entire threaded section and nut datum left by 42 mm. The nut housing now clears both rear tool columns, allowing a thicker boss. A matched Schaeffler ZKLN2052-2RS-2AP-XL pair fits the 52 mm bore. Only the drive end locates the shaft axially. The opposite 6002 remains free to slide. The motor face moves 14 mm left. Its 122.2 mm body ends at X372.2, inside the ±388 mm bridge ends.

This is a design study. Confirm the shaft-end drawing, preload, installed friction, lubrication, motor torque margin and assembled temperatures before hardware release. Controller limits are unchanged.

## Machine comparison

Indexed A at zero with a centred saddle. Apply separate lateral loads at the gauge face against a reaction 120 mm above the platter. Values in N/µm exclude tool and fixture flex.

| X / Y | Previous | Matched pair and revised housing |
|---|---:|---:|
| Coupled frame | 20.60 / 24.95 | 20.85 / 24.94 |
| Coupled including shaft | 16.76 / 19.54 | 16.93 / 19.53 |
| Quadratic including shaft | 14.73 / 17.84 | 14.86 / 17.84 |

With the trunnion released, the quadratic results including the shaft are 13.12 / 10.28 N/µm. Use the quadratic comparison for planning. Meeting 20 N/µm requires a further 17.30 / 6.04 µm/kN reduction. Y is essentially unchanged. The first coupled mode shifts from 69.98 to 70.48 Hz. The strongest modelled X response is near 136.3 Hz. Check real excitation and damping before choosing cutting speeds.

The coupled run uses a tetrahedral parent and 37,104 H8 cells at 2 mm in five ram, saddle and cradle regions. The removable drive is represented by a series spring distributed across four X patches. It uses a separate quadratic housing model. The mount and rotor mass and real bolted contact are not fully resolved. The direct solve agreed within 4.1e-10 relative error for the same discretisation. Restoring the previous axial spring alone on this mesh gives 20.61 / 24.94 frame stiffness. The new spring saves 0.570 / 0.001 µm/kN on that mesh. See the xComparison field in coupled_data.js.

## Axial compliance budget

| At X zero, µm per kN | Previous | Selected |
|---|---:|---:|
| Ø29.2 screw core, 244.5 mm loaded | 1.739 | 1.739 |
| Extra 28 mm of Ø20 journal | 0 | 0.424 |
| Motor bearing | 1.538 | 0.870 |
| Ball nut, 80% catalogue rate | 1.543 | 1.543 |
| Motor mount model allowance | 0.235 | 0.235 |
| Nut boss | 0.597 | 0.313 |
| **Total** | **5.653** | **5.124** |

The 444 mm thread remains the same length. Nuts and supports move together so the core term is unchanged. The journal allowance assumes full thrust over the entire added length, conservative for load sharing. Axial stiffness of the drive alone rises from 177 to 195 N/µm at centre. The actual cutting loop contains many other compliant elements. The stroke slider changes only the loaded core length.

The local housing comparisons use a fixed rear land and an axial resultant of 1 kN with zero net moment at the axis. Results from mill_x_support.py use 10 and 6 mm maximum mesh size with local 3 mm refinement.

| Alternative | 10 mm µm | 6 mm µm | kg |
|---|---:|---:|---:|
| Previous 24 mm boss | 0.596 | 0.597 | 1.66 |
| 40 mm outboard | 0.352 | 0.353 | 2.33 |
| **46 mm outboard** | **0.311** | **0.312** | **2.57** |
| 50 mm outboard | 0.290 | 0.291 | 2.73 |
| Extended motor mount with access ports | 0.175 | 0.175 | 3.76 |

The 46 mm option keeps 15 mm of the 61 mm nut barrel beyond the boss and removes most of the earlier boss deflection. The next 4 mm saves about 0.022 µm/kN. Retain the original motor mount allowance pending joint measurements. The nominal 4.83 kN peak screw thrust screen retains 10.53 kN minimum clamp per mount screw and needs 0.115 interface friction. Validate the joint under coolant and reversing duty.

## Installation and checks

- Screw axis Y204 Z546. Thread X−328 to +116. The fixed bearing occupies X120 to 176. The ZMA20/38 locknut ends at X196 and the coupling starts at X203. Confirm the ordered 2AP set, orientation marks, outer clamp gap, fits, reliefs and abutments with [Schaeffler TPI 123, pp. 84–85](https://www.schaeffler.de/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi123_de_en.pdf#page=86). Do not substitute two independently purchased units.
- Fit four M5 × 20 cover screws through the four Ø11 flange ports before the coupling or servo. The centre lines form a 42 mm square. The Ø10 access sweep includes 0.75 mm radial allowance around the nominal heads. Fit the M8 × 80 mount screws before the saddle. The floating support uses two M6 × 65 screws and a sliding Ø32 bore.
- Bench-fit the 24 Z screws before the nut. Finish-machine the boss at X−140 to −94 with a Ø46 pilot. Install six recessed M6 × 20 on Ø63. Keep the 12 mm lower and 10 mm upper ribs clear of the driver paths. Follow the separate retainer and tie sequence in [Z access](Z_ACCESS.md).
- Full X travel leaves 8 mm thread reserve, 14 mm at the motor mount and 6 mm from the lower rib plane to the left housing. At +20 K the screw adds 0.112 mm over 488.5 mm between bearing centres. The smaller nominal float allowance is 1 mm. Validate actual axial travel, grease fittings, overtravel, weld toes, covers and cable bend radii.

## Speed and verification

[THK's DIK dimensions](https://tech.thk.com/en/products/pdfs/en_a15_144.pdf) give a 32.75 mm ball pitch diameter and 29.2 mm core. Applying [THK A15-32 and A15-33](https://tech.thk.com/en/products/pdf_download.php?file=E_15_BallScrew.pdf#page=33) gives 16,244 rpm for the ideal fixed-supported shaft using a conservative 521 mm support span, and 70,000 / 32.75 = 2,137 rpm by DN. The latter corresponds to 10.69 m/min at 5 mm lead. Treat this as a catalogue ceiling. The lower limits of the real machine still govern. The bearing catalogue friction estimate of 0.45 Nm implies about 94 W at 2,000 rpm. Check available torque and heat rejection under sustained rapid moves.

Follow the [rebuild sequence](FEED.md) and [parent and insert commands](COUPLED.md). Run scripts/mill_z_access.py for driver paths, scripts/wasm_mill_clearance.js for motion and scripts/sim_x_drive_test.js for the 331-position comparison. The fit screens use nominal CAD and cannot establish assembled preload or certify powered operation.
