# PSC 40 gripper • phase 4a.1

**Calculation only. Hold both pads.** The captive rocker is the better development candidate. It reduces edge exposure and avoids the rib root failure. The moved reaction also increases tensile stress in the support. Neither design meets all the requirements. Keep the six independent tension ties, the common pack and the laterally floating cam. No new geometry files, rig work, machine changes or release for manufacture.

[Comparison study](spindle_4a.md) · [Calculation runner](../scripts/spindle/phase4a1.py) · [Nonlinear equilibrium](../scripts/spindle/c41_solve.py) · [Numerical section](../scripts/spindle/c41_section.py) · [Contact solver](../scripts/spindle/c41_contact.py)

**Number conventions.** Standard means owner-supplied ISO 26623-1:2020 holder inputs. Catalogue means external manufacturer data. Estimate includes design choices and project screening limits, which are identified separately from product ratings. Calculated means output of the stated models. Open means no established value or verification. Dimensions in mm, forces in N, stiffness in N/µm and stresses in MPa unless indicated. Case and file identifiers are labels. Each table heading governs its numerical column.

## Decision from a single holder

**Calculated case 18554.** Both pads fail pressure without needing the most extreme tolerance stack. The standard mean bore and groove diameters are 18 and 20. Groove radius 1.0 and l14 = 0.30 are standard limits. The estimated error field has three equal-phase lobes at 30 µm total axial and 50 µm total radial runout on each diameter. Alternate seats have 10 µm internal error. Friction 0.10, new packs and 15,000 rpm are project cases.

| Calculated | Captive rocker | Compliant ribs |
|---|---:|---:|
| Axial pull, jaws 1 / 3 / 5 each | 1,897 | 2,007 |
| Axial pull, jaws 2 / 4 / 6 each | 3,198 | 3,068 |
| Total kN | 15.285 | 15.225 |
| Lateral cam displacement to resolution, µm | 0 | 0 |
| Jaw 2 normal load | 4,924 | 5,035 |
| Jaw 2 finite-width peak pressure | **2,908** | **2,934** |
| Estimated pressure ceiling, HRC 42 | 2,770 | 2,770 |

The alternating pattern has no first harmonic. Lateral force sums to zero even with large differences between individual pulls. In the rocker case, including the actual wave around the width increases the calculated pressure from 2,378 to 2,908 MPa. The fine and coarse estimates for that patch differ by about 3 MPa. The patch is away from the edge. Its finite overload is more informative than a singular corner value. See the calculated figure in `build/spindle/4a1/loads.png`.

## What changed

**Estimated common geometry.** Put the cam reaction at r 4.35, z 19.00 instead of r 4.10, z 18.00. The nominal 44° contact on a radius 1.0 seat is at r 9.719, z 19.195, calculated. The straight distance from the reaction to that point falls from 5.745 to 5.373. Both candidates have the same R0.835 circular lip and 7.4 effective contact width, a 20 µm logarithmic end crown and the same 7° cone. The old-location control uses each new pad at its former cam station, isolating the move. This differs from comparing with the original fixed lip and its 3D model.

**Estimated rocker.** A separate pad rocks in the meridian on a cylindrical concave saddle. Virtual centre lies 1.30 beyond the lip centre in the normal direction. The saddle radius is 2.23 and its projected working length is approximately 1.8 with width 6.1. Its reference normal makes 40° to radial. The model starts each engagement at the neutral angle. The pad stays there while the calculated moment about the virtual centre is within Coulomb friction. Outside that band it moves to the sliding boundary. No tangential rolling freedom across the jaw width is credited. Capture, return spring, actual saddle clearance, finish and loss of preload are open.

**Estimated compliant pad.** A stiff top shoe on two steel ribs. Each rib is 0.36 thick, 6.1 wide and 0.65 high. Centres are ±0.60 from the support centre. The coupled normal, shear and rotational deflections are calculated from 2EA/h, 2GA/h and normal stiffness times the squared half-spacing. The shear term is a uniform-shear approximation. It neglects extra bending deflection. The separate stress screen includes the bending due to side force. It is an optimistic stiffness model for a real web. Both ribs must keep positive compressive reactions at their centres.

**Estimated common mechanism.** Six Ø2.60 × 74 active ties on the pivot pitch radius 11.65 give a calculated 15.07 N/µm each. Each pivot is at z 36.5 with a Ø3.8 pin. The common yoke has a +0.32 travel stop. The delivered pack targets are 12.10 and 3.64 kN with estimated rates 1.75 and 0.27 kN/mm. The model keeps the earlier rod pilot and 0.552 to 0.542 N/µm lateral rod stiffness, guide friction, pin friction, rotating heel allowance and garter force. The extra pad retention hardware has no assigned mass. Actual balance is open.

## Effect of moving the cam

**Calculated ordinary-friction comparison using the original case grid.** Each pad uses its own solved contact angle. Values below are maxima over the usable centres at each position. The coarse section mesh is common to the comparison. The smaller admissible set for the old rib position is reported to avoid treating its missing cases as successes.

| Calculated | Rocker, old | Rocker, moved | Ribs, old | Ribs, moved |
|---|---:|---:|---:|---:|
| Usable centres, cases | 12,689 | 12,689 | 12,596 | 12,668 |
| Maximum jaw pull | 3,554 | 3,366 | 3,593 | 3,291 |
| Maximum groove normal force | 7,010 | 6,259 | 7,768 | 6,646 |
| Section peak tension | 1,655 | **1,836** | 1,993 | **2,262** |
| Neck tension | 992 | **1,281** | **1,304** | **1,673** |
| Rear blend tension | **1,205** | **1,447** | **1,379** | **1,692** |

At the moved location the cam needs more radial reaction relative to groove force to balance the shorter arm to the pivot. The internal load distribution matters. In rocker case 2043, jaw 6, the radial force pair changes from approximately +5,182 / −5,468 to +4,864 / −4,874 N. The small residual helps counter the axial load moment in the old section. Shortening the distance alone overlooks this effect. The maximum body tension rises 11% and 13% respectively. A separate estimated ten-location sensitivity includes intermediate axial and radial moves. None met the tension criterion. The smallest rocker tension among the closer trials in that subset was approximately 1,687 MPa at r 4.10, z 18.25. The analysis gives no basis to freeze the new position.

## Tolerance rerun

**Standard** dimensional inputs retained from the owner, with the 2.5 gauge plane and l11 measured to the near tangent of the gauge ball. The D2 and D3 radius, location, curve radius and l14 limits enter the reconstructed groove. The gauge ball fixes the curved seat and run intersection. The contact centre follows the curve centre plus (R − r) times the moving normal direction. The groove reaction ratio is cot(β − atan µ). The rocker moment is balanced about the virtual centre, including friction moment up to µ times resultant force times saddle radius. The rib alternative uses actual pad torque divided by rotational stiffness. The yoke either satisfies spring equilibrium or reacts at the travel stop.

**Calculated coverage.** Per pad, replayed all 17,392 earlier rows at each station. The moved design also received 1,728 nominal-mean coherent cases and 3,072 independently ordered harmonic cases. The combined main grid has 22,192 rows per pad. It includes true, one-, two- and three-lobed inputs, the 62 unequal binary own-part masks at the original reference points, dimensions at limits, independent relative phases, rest and full speed, and new and 95% delivered springs. The 10 µm seat spread is independent of the holder errors. Axial and radial harmonic amplitudes are half the specified TIR. An additional 4,096 combinations per pad uncouple the friction endpoints at the groove, cam, pin, guide and saddle. For the rib model the unused saddle coefficient gives duplicate controls. These tests are deterministic stress cases, not a statistical sample or an exhaustive proof over continuous dimensions and form errors.

All main rows converged numerically. A valid centre requires positive pull, an angle inside the curved seat and a single-valued reconstructed arc. In 453 cases per pad the independently stacked size and runout extremes give a reconstructed end past 90°, up to 91.60°. Their computed continuations are kept in the CSV and excluded from normal force claims. Whether the extreme forms can coexist and how to treat the return profile is open. Holders have not been screened out of the requirement. No conclusion depends on using those questionable combinations.

| Friction, estimate | Calculated rocker kN | Calculated ribbed kN | Rocker / rib centres past seat, calculated case counts | Maximum lateral shift µm, calculated rocker / rib |
|---:|---:|---:|---:|---:|
| 0.06 | 14.243–15.782 | 14.178–15.711 | 0 / 0 | 27.87 / 27.37 |
| 0.08 | 14.194–15.779 | 14.131–15.712 | 0 / 0 | 28.31 / 27.32 |
| 0.10 | 14.147–15.776 | 14.086–15.710 | 0 / 21 | 30.18 / 28.07 |
| 0.14 challenge | 14.052–15.773 | **13.995**–15.708 | 0 / 209 | 37.92 / 28.34 |

**Calculated examples of six pulls at ordinary friction.** Each row is a high individual load case. Cam values are X / Y in µm.

| Pad, order, case | J1 | J2 | J3 | J4 | J5 | J6 | Cam |
|---|---:|---:|---:|---:|---:|---:|---|
| Rocker true 6850 | 2591 | 2591 | 2700 | 2591 | 2591 | 2700 | 0 / 0 |
| Rocker first 3627 | 2340 | 2556 | 2680 | 2900 | 2680 | 2556 | 26.9 / 0 |
| Rocker second 16953 | 2225 | 3272 | 2215 | 2326 | 3351 | 2316 | 0.2 / 0.4 |
| Rocker third 443 | 1873 | 3366 | 1873 | 3366 | 1873 | 3366 | 0 / 0 |
| Rib true 6850 | 2585 | 2585 | 2678 | 2585 | 2585 | 2678 | 0 / 0 |
| Rib first 6827 | 2360 | 2549 | 2663 | 2854 | 2663 | 2549 | 26.6 / 0 |
| Rib second 16953 | 2230 | 3208 | 2222 | 2319 | 3291 | 2312 | 0 / 0 |
| Rib third 443 | 1953 | 3251 | 1953 | 3251 | 1953 | 3251 | 0 / 0 |

The independently varied friction subset gives calculated 14.395–15.532 kN for the rocker and 14.331–15.467 kN for the ribs. In the separate wear sensitivity 90% retention gives minima 13.299 and 13.241 kN, both failures. At nominal spring forces with a frictionless saddle, the rocker can hit the stop and lose pull down to 12.78 kN in the sensitivity set. At ordinary friction the neutral-start assumption leaves 72.6% of the rocker contacts stuck at their initial relative angle. Rocker travel is −0.60° to +2.97°, reaching +3.63° in the challenge. Compliant movement stays between about −0.11° and +0.17°. A defined reset and verified saddle friction are essential. No service threshold has been certified.

## Contact, stress and life

**Calculated centre versus patch.** A first screen interpolates centred half-widths over normal load at each trial radius. On the original ordinary-friction subset it flags 80 possible patch contacts at an edge out of 12,689 usable rocker rows and 1,201 out of 12,668 rib rows. This is a triage calculation. It cannot clear the remaining rows because it omits the change in groove position around the lip width.

[Contact calculation](../scripts/spindle/c41_contact.py) uses nonnegative elastic half-space pressures on a finite patch with the exact meridional circular gap, a logarithmic lateral crown and phase-dependent normal and tangential offsets. The harmonic field and curved-seat boundary are re-evaluated at each lateral column. The coarse and fine grids are 40 × 160 and 60 × 240 cells. Normal force comes from the equilibrium model. Patch deformation and shifted pressure centroid are not fed back into the global solve. The calculation clips the pressure domain at the curved seat and flags loaded boundary cells. Pressure at a sharp boundary depends on mesh. It signals a failed edge requirement and does not predict a physical singular stress.

| Calculated adverse results from resolved patches | Rocker | Ribs |
|---|---:|---:|
| Mean-size coherent three-lobe example 18554, jaw 2 | **2,908** | **2,934** |
| Over-limit interior example on additional grid, ordinary friction | **2,948**, case 19679 | **2,850**, case 19630 |
| Edge witness on additional grid, ordinary friction | **1,652 at the edge**, case 20743 | **2,766 at the edge**, case 18397 |
| Example peak at clipped edge, ordinary friction | **2,486**, case 6827 | **5,630**, case 8447 |
| Example peak at clipped edge, challenge | **4,202**, case 10827 | **5,709**, case 12047 |

These are selected adverse tests. The estimated 2,770 MPa holder limit applies even to interior patches. Any loaded edge fails independently of peak pressure. At the old troublesome three-lobed case 18397 the rocker now has 1,789 / 3,018 / 1,789 / 3,098 / 1,883 / 3,098 N with all contact centres inside. Other cases still govern. The HRC 42 recommendation from the owner is standard guidance. Actual groove hardness, case depth, roughness evolution, lubrication history, plasticity and residual stress remain open.

### Structural screening

**Estimated material and restraints.** Steel E = 210 GPa, Poisson ratio 0.30 and density 7,850 kg/m³. A variable-width numerical meridian mesh with constant-strain triangular elements and a fixed pin bore gives displacement and stress influence fields for cam force, seat forces and moment, garter and spin. This is a plane-stress *body* approximation. The lip pressure uses a separate finite 3D half-space solution. The local contact tractions on the new supporting section are distributed idealisations. No new solid or CAD mesh was constructed. This is not the previous 3D solid stress model. The 4a peak and these section peaks should not be used to infer a quantitative improvement without an equivalent 3D comparison.

**Calculated.** Stress maxima use the actual joint loads, with convex upper bounds to prune load boxes. The mesh check compares 0.12 and 0.073 nominal spacing. With the moved cam the body peaks change 1,836 to 1,908 MPa and 2,262 to 2,304 MPa. These peaks are local to the seat exit. The neck and rear blend alone also fail, so the decision is insensitive to a small change in the surface peak. Values past material proof are linear-elastic warnings only.

| Calculated stress, MPa | Rocker | Ribs | Criterion |
|---|---:|---:|---|
| Maximum body tension near support | **1,908** | **2,304** | 1,050 project |
| Neck tension | **1,282** | **1,632** | 1,050 project |
| Rear blend tension | **1,444** | **1,711** | 1,050 project |
| Rib root tension / equivalent | — | **1,494 / 3,520** | 1,050 project / 1,900 material screen |
| Rib direct compression / bending magnitude | — | **2,022 / 1,620** | Combined elastic screen fails |
| Supported tie including local allowance | 775 | 709 | 949 estimated axial fatigue |
| Pin nominal bending | 914 | 817 | 1,050 project |
| Mean cam surface force per projected area | 1,578 | 1,755 | Open, local cam contact qualification |
| Guide normal force, N | 606 | 699 | Open, wear and jamming |

The compliant rib check divides the normal reaction and moment between ribs at ±0.60. It includes side-force bending with a fixed-guided end moment and average shear. The high equivalent value combines the extreme fibre estimate with average shear as a conservative screen. On the additional ordinary-friction subset alone the calculated rib root tension / equivalent are **1,222 / 3,465 MPa**. The rocker saddle has a calculated maximum projected mean of 567 MPa, resultant offset up to 0.207 against a middle-third limit of 0.300 and approximately 899 MPa projected peak under a linear distribution. Actual conformity, end loading, tangential bearing and captive pad retention remain open.

**Catalogue.** [Uddeholm Caldie, p.4](https://www.voestalpine.com/highperformancemetals/india/app/uploads/sites/249/productdb/api/tech_uddeholm-caldie_en.pdf#page=4) gives tensile proof 1,900 MPa, ultimate 2,500 MPa and fully reversed reference 1,030 MPa. **Estimates** use [ground surface and size corrections](https://users.wpi.edu/~cfurlong/me3320/lect14/Lect14.pdf#page=5) from the prior study. Taking a conservative 16.32 diameter proxy gives calculated ground factor 0.813 and size factor 0.907. Corrected endurance is about 759 MPa. Zero-to-peak Goodman screen is 1,164 MPa in bending and 949 MPa in axial loading with factor 0.70 and unit small-size multiplier. No peening credit. Neither body clears the project ceiling or the bending fatigue screen. Neither has evidence of 200,000 safe cycles. The estimated 15,000 rpm supported tie calculation retains the previous mid-span steady and its 119 MPa bend allowance. The new guide forces must be included in a wear and lubrication test. Nominal guide averages over an estimated 21 × 9 area are 3.21 and 3.70 MPa.

## Remaining gripper interfaces

**Calculated tolerance checks.**

- Standard l12 endpoints 3.25 and 3.55 give at least 0.667 mm clearance of the circular lip to the tool-side 45° line in the usable projected meridians. The shortest calculated floor between the entry and the curved seat is 1.15. Minimum l15 leaves at least 1.20 after the junction. The l13 exit region is outside the working patch. The carried-forward l13 nominal has no invented tolerance. The standard l14 endpoints 0.30 and 0.50 are included in the nonlinear runs.
- With minimum effective bore radius 8.95 after eccentricity, calculated radial room at the straight neck before flexure is at least 0.827 for the rocker and 1.112 for the ribs. The reset unloaded circle projects to radius 8.717 at the edge of the 7.4 width at 4.35° fold, leaving 0.233. The prior head radius 7.8 has at least 1.112 room including lateral cam movement. These are section checks. The saddle, pad stops, retainer, crooked withdrawal and transient compliance remain open. The standard l7 shoulder at 9 ± 0.15 and the earlier assumed terminal head position 8.35 still give 0.50–0.80 ejection if a fixed absolute end stop is used. A stroke measured only from the loaded position will vary with seating.
- Estimated cam band width is 1.10 axially. Relative to the moving cam, the rocker needs z 17.897–19.935 in ordinary service and up to 20.091 at friction 0.14. The old taper ends at 20.00. **Challenge overrun is 0.091.** The rib needs z 17.874–19.809 normally and up to 19.942 under challenge. Shape, contact margin and release clearance need a fresh check before adopting a longer ramp. Pin and guide travel are model outputs in the CSV. Non-contact features of the standard shank, including the changer groove, were held unchanged. The existing receiver fit and edition questions stay open.
- **Calculated lateral stability screen.** Centred perturbations of ±1 N at 456 rotating service cases give symmetric tangent stiffness ranges 101–402 N/µm for the rocker and 121–367 for the ribs. Peak rotating shifts with the carried-forward rod model give about 0.224 and 0.177 g mm rod imbalance respectively. These are rod-only estimates excluding the pad, retainer, unbalance couples and individual jaw mass errors. Positive local tangents do not demonstrate dynamic stability or safe run-up.
- **Calculated face check.** Keep 14 kN minimum pull and estimated 4 kN taper share. Using the maximum axial jaw moment sensitivity of 7.55 / 6.63 N m and the prior annular model at LF 60 and WF 27, the face-only force at 90% closure is 1,226 / 1,239 N. Both give 100% projected contact at 1,000 N. At LF 70 the calculated closures are 97.4% and 98.1%. This conditional result cannot overcome the retention and stress failures.

## Files, limitations and recommendation

Run `python -B scripts/spindle/phase4a1.py` with NumPy, SciPy and Matplotlib. Outputs are under `build/spindle/4a1`. The original input array is checked against the 4a file when available. `rock.csv` and `rib.csv` contain the individual six forces, angles, draw and yoke movements and exclusions for each case. The separate `*_independent.csv` files contain the friction endpoint trials. Rows outside the curved seat are diagnostic continuations only. `centre_screen_only` is not an acceptance flag. Use `contact.txt` for the resolved pressure samples, `stress.txt` for the mesh envelopes, `move.txt` for the cam location and wear trials and `audit.txt` for the tolerance and face checks.

**Recommendation.** Keep the captive rocker as the preferred hypothesis. Drop the present thin-rib implementation. Give the rocker a broader, directly backed seat and restore section at the rear neck. Optimise the force line and transverse contact distribution together. The current evidence does not justify a further move towards the lip on distance alone. Before any release, the contact solve needs two-way coupling between the finite patch, pad rocking, friction history and body elasticity, followed by an independent structural check and measured forces on all six ties. The numerical failures already justify stopping before CAD.

