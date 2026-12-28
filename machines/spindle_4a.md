# PSC 40 front end • phase 4a

**Design study. Not released for manufacture.** Keep the in-house clamp as a development project. Reject this lip and cam geometry for unrestricted service. A nominal-size shank with permitted lobing can run off the curved contact. A load cell alone can miss the fault. The lock has a much better result with the new peak error cap but little margin at the stiff end.

Run `python -B scripts/spindle/phase4a.py` in the existing analysis environment with NumPy, SciPy, Netgen/OCCT, NGSolve and Matplotlib. Each job has its own interpreter. The runner writes only the new review outputs under `build/spindle/4a`. Tables use **standard** for owner-supplied ISO inputs, **catalogue** for published data, **calculated** for model results, **estimate** for provisional geometry, scenarios and empirical limits, and **open** for missing qualifications. Owner targets are marked **estimate, project criterion** to distinguish them from product ratings. Identifiers and mathematical constants are labels. All dimensions below are in mm unless indicated. The raw logs and CSV result columns are calculated, with the corresponding input labels below. No standard figures or tables are included.

## Comparison

Both result columns are calculated studies. The [previous study](spindle_3a2.md) and [earlier front stack](spindle_3a.md) remain intact. Comparison uses the same illustrative bearing duty and reference tool, with a revised mass distribution.

| Quantity | PSC 32 study | PSC 40 study |
|---|---:|---:|
| Rest face stiffness including shaft, radial / axial N/µm | 91.89 / 359.05 | 86.36 / 357.13 |
| First backward synchronous crossing, estimated 0.9 kg reference, rpm | 48,695 | 47,882 |
| Lowest individual row basic life, front / rear h | 20,954 / 535,566 | 19,568 / 544,316 |
| Pull kN, different service assumptions | 10.97–13.90 before extra stack losses | 14.30–15.80 with an assumed 95% service floor and ordinary friction, arc-centre subset only |
| Peak tensile screen MPa, different samples | 2,436 | 1,789 at loaded lip, 1,355 front blend and 1,147 rear in selected cases |
| Lock mean pressure at 100 bar, MPa | 865 sampled without peak cap | 414 sampled with cap, 643 residual-error upper bound |
| Steel volume equivalent front mass, excluding gauge, kg | 7.26 | 7.86 |
| Shaft cut-off z | 116.4 | 180, cam extends to 191 |

**Open.** Envelope masses include voids filled by the model. Different truncations prevent interpreting the difference as a complete spindle weight increase. The motor, tail, actual tool masses, modes, fits and housing flexibility need confirmation. This work changes no production machine data.

## Why total pull is insufficient

**Standard.** Owner-supplied ISO 26623-1:2020 size 40 holder, 2.5 gauge plane, gauge ball located by its near side, shank curve and internal dimensions as represented in [the gauge code](../scripts/spindle/c4_profile.py). The 45° entry is on the tool side. The open-side radius leads to the 30° run. The internal groove recommendation is HRC 42 minimum. Actual heat treatment and case depth are open. The 20 kN guidance gives at least 80% flange force under its stated conditions. It gives no guaranteed split at the project pull. **Open** receiver part 2 tolerances, functional gauges and the equivalence of the separately supplied older detail. The newer detail and owner dimensions govern. The CAD gauge omits balancing variants, the optional chip hole, detailed threads, media transfer internals and some secondary reliefs. It is not an inspection master.

**Estimate, project criteria.** Accept the whole permitted holder population. Superpose 30 µm axial and 50 µm radial total indicator readings on each applicable feature with 10 µm internal spread. Use 14–16 kN pull over life, 4 kN taper share, 1,050 MPa maximum tension, 2,770 MPa groove screen and zero edge contact. HRC alone cannot specify allowable cyclic pressure. Friction 0.06–0.10, challenge 0.14. No permanent operational limit follows from these estimates.

**Calculated counterexample.** At nominal mean bore and groove diameters, standard r3 = 0.9 and l14 = 0.5, put the three-lobed axial and both radial waves in phase, first three seats 10 µm high. At rest, 95% packs and friction 0.10 the fifth jaw would need 78.41° where its seat ends at 75.93°. The model leaves its domain. The continuation forces are deliberately excluded from the rating. This example needs neither an oversize mean diameter nor a reversed flank. Changing to a different approved holder cannot be required to solve it.

**Calculated seating results.** [Nonlinear solver](../scripts/spindle/c4_share.py), [test matrix](../scripts/spindle/c4_test.py), `cases.csv` and `review.txt`. The sweep has 17,392 input rows per cam design. It samples size corners, harmonic orders, relative phases, rest and rated spin. It includes the 62 unequal binary seat masks at central sizes for each order and friction. Additional combinations use a fixed random seed. This is a search for failures, not an exhaustive Cartesian product or a statistical population. In particular, adding full runout on top of extreme mean sizes is a bounding sensitivity. Some extremes may be geometrically inconsistent. The nominal-mean counterexample stands separately.

| Friction, estimate | Cases calculated | Usable arc centres | Centre leaves arc | Reconstructed arc past 90°, unresolved | Total kN on usable subset | Max cam shift µm |
|---:|---:|---:|---:|---:|---:|---:|
| 0.06 | 4,365 | 4,244 | 6 | 115 | 14.375–15.804 | 30.96 |
| 0.08 | 4,337 | 4,199 | 27 | 111 | 14.340–15.773 | 31.44 |
| 0.10 | 4,330 | 4,142 | 71 | 117 | 14.302–15.753 | 31.85 |
| 0.14 | 4,360 | 3,967 | 283 | 110 | 14.224–15.729 | 32.31 |

An arc-centre pass alone says nothing about finite patch width. Entries outside the arc are extrapolations for diagnostics only. Case indices below are zero-based CSV identifiers. These are selected high-load cases at ordinary friction, not a single matched set of parameters. Each jaw column is **calculated axial pull in N**, starting on +X, going round the shaft.

| Groove and case | J1 | J2 | J3 | J4 | J5 | J6 | Cam X/Y µm |
|---|---:|---:|---:|---:|---:|---:|---:|
| True 6850 | 2577 | 2577 | 2710 | 2577 | 2577 | 2710 | 0 / 0 |
| First 2027 | 2323 | 2567 | 2673 | 2922 | 2673 | 2567 | 29.9 / 0 |
| Second 16953 | 2013 | 3667 | 2003 | 2125 | 3754 | 2116 | 0.3 / 0.4 |
| Third 2043 | 1607 | 3641 | 1607 | 3641 | 1607 | 3641 | 0 / 0 |

**Calculated.** At friction 0.06 the first-harmonic jaw envelope is 2,106–2,922 N floating versus 1,461–3,854 N fixed. Second and third harmonics can balance laterally while overloading individual jaws. Over the usable-centre set jaw pulls span 1,432–3,754 N, tie forces 1,353–2,539 N, normal load up to 8,028 N. Contact angles span 29.31–86.15° measured from radial to the normal. Pivot travel is −0.087 to +0.214, jaw swing −0.474 to +0.026°, yoke −0.058 to +0.208, cam axial −0.538 to +0.635. The cam slides laterally. Heels translate independently with no common rigid tilt.

**Model.** The gauge ball contacts the floor and run junction. For each azimuth solve its intersection, then recover arc centre C and radius R. The lip centre follows C + (R − r)(cos β, sin β). Radial holder reaction is axial pull times cot(β − atan µ). Balance moments about each pin with cam friction, pin friction, garter and distributed spin. The FE compliance updates both contact locations. Solve six moving angles, six pulls, common yoke and draw motions and two lateral cam coordinates simultaneously. Use forward sliding and a guided heel friction force from the transverse pin reaction including spin and an overhang couple. Residual maximum below 2×10⁻¹¹ in scaled equations. The force applied to the structural FE basis has a fixed footprint. Contact patch compliance, stick-slip history, floating pivot bearing deformation and angular variation inside a jaw width are open. No strength claim is made beyond the curved seat.

## Geometry, friction and fatigue

**Estimates.** Six individual Ø2.60 × 74 active ties on radius 11.65 pass through a radial steady. Pins Ø3.8 centred at z 36.5. Guide blocks 6.63 × 9.10 from z 32.6 to 60, side clearance 0.015. Guide overhang model uses 2 mm over 21 mm and a 349 N equivalent rotating outward load at 15,000 rpm. The tie axis goes through each pin. A common spring pack behind the sliding yoke gives 12.10 kN at reference with 1.75 kN/mm tangent. The separate draw pack gives 3.64 kN and 0.27 kN/mm. These are required delivered characteristics, including losses, not selected discs. The cam half-angle is 7°, contact radius 4.1, hollow neck Ø4.7/2.4. Front blend R0.82, rear R2.65, neck outer radius 8.16 and inner radius 3.89 near the throat. The common pack and draw pack have independent service limits.

**Calculated.** Simultaneous 90% spring retention can give 13.45 kN in the independent sensitivity sample. This fails. A 95% replacement floor is a proposal, conditional on direct pull measurement throughout life. The nominal release path folds to 4.35°, moves pivots +0.45 and yoke +0.32, advances the cam 7.40, and ejects the gauge 0.65. With the standard 9 ± 0.15 shoulder the head finishing at z 8.35 gives 0.50–0.80 theoretical ejection. Check actual shoulder geometry, media unit, elastic travel, force and tolerance of the stroke before accepting push-out. [SPIROL's stack guidance](https://www.spirol.com/resources/white-papers/how-to-determine-the-proper-disc-spring-stack-configuration/) explains stack friction. Do not apply a second loss if the specified force is measured at the output.

**Calculated radius trade.** [Re-equilibrated radius trials](../scripts/spindle/c4_radius.py) hold the FE influence constant and change the lip centre. The estimated effective crowned width is 7.4, against calculated unrelieved widths 7.71–8.36. A logarithmic trial crown drops 0.020 at each end. It is represented in the contact calculation only. The STEP jaw is the grinding blank. Centred pressure below uses the largest corresponding normal load in the comparison subset with a centred angular position. Edge risk also grows before the centre leaves the arc.

| Trial radius, estimate | Centres beyond arc per 2,517 ordinary-friction samples, calculated | Centred peak at R0.9 / R1.0, calculated MPa |
|---:|---:|---:|
| 0.80 | 0 | 2,416 / 3,077 |
| 0.82 | 1 | 2,178 / 2,908 |
| 0.83, CAD study | 8 | 2,052 / 2,824 |
| 0.84 | 19 | 1,917 / 2,734 |
| 0.85 | 64 | 1,772 / 2,647 |
| 0.87 | 287 | 1,437 / 2,464 |

**Calculated failures.** The finite half-space model integrates a nonnegative 3D pressure field over the actual angular window. With the reduced width, case 14677 gives 2,845 MPa even away from an edge. Cases 15504 and 6892 clip the patch and give 4,205 and 3,594 MPa. At 0.14 cases 11639 and 11687 give 4,456 and 4,304 MPa. These are mesh-dependent edge warnings, not converged material peaks. The larger blank-width results in `stress.txt` are optimistic. Use `review.txt` for the reduced width. Surface roughness, plastic settling and case support are open. Estimated HRC 42 pressure limit 2,770 MPa is exceeded. A different single circular radius has not solved both criteria.

**Calculated geometry checks.** With l14 at its standard lower limit 0.30 the isolated meridian blend has 0.147 minimum sampled radial clearance after seating. The rigid translated full blank check at that limit gives small local intersections up to 0.00148 mm³ in 10 of 24 projections. It includes the intended lip contact and side conformity. Those projections cannot certify clearance over the width. Require the final ground, loaded 3D surface including tolerances. Nominal state and movement checks below are separate.

### Structural checks

**Catalogue.** [Uddeholm Caldie data, p.4](https://www.voestalpine.com/highperformancemetals/sweden/app/uploads/sites/249/productdb/api/tech_uddeholm-caldie_en.pdf#page=4) gives 1,900 MPa tensile proof, 2,500 MPa tensile strength and 1,030 MPa reversed fatigue reference. **Estimates** use ground surface and diameter corrections following [WPI fatigue factors](https://users.wpi.edu/~cfurlong/me3320/lect14/Lect14.pdf#page=5). **Calculated** surface factor 1.58 × 2500^(−0.085) = 0.813, size factor 1.189 × 16.32^(−0.097) = 0.907, corrected bending endurance 759 MPa and pulsating Goodman peak 1,164 MPa. Axial factor 0.70 and size factor 1 give a smaller peak limit of 949 MPa. These are conservative screening assumptions for the reference specimen, not measured component S–N curves. No peening benefit. The tighter 1,050 MPa project ceiling still applies.

| Location | Calculated MPa | Assessment |
|---|---:|---|
| Jaw lip at applied traction boundary | 1,789 | Fails tension and fatigue screens. Sensitive to traction discretisation. |
| Front blend, selected cases | 1,158–1,355 | Fails tension. Upper cases also fail fatigue. |
| Rear neck, largest sampled | 1,147 | Fails tension. Very little fatigue margin. |
| Tie smooth axial | 478 | Below axial fatigue proxy. End details open. |
| Tie without mid steady, axial plus bending | 953 nominal or 1,239 at estimated local factor 1.3 | Fails axial screen and locally exceeds tension. Do not omit steady. |
| Tie with functioning mid steady | 478 + 119 = 597, or 776 at factor 1.3 | Conditional. Tension stiffening neglected. Radial impact, end transition and mounting compliance open. |
| Pin bending / double shear / cheek bearing | 917 / 112 / 240 | Bending below estimated Goodman limit for ground material. Pin contact and fillet proof open. |
| Heel average pressure and rod neck | 2.10 heel average, about 327 rod combined | Edge wear, support fixity and local notches open. |

**Calculated and estimate basis.** Quadratic 3D elasticity with fixed pin bore, 210 GPa, ν 0.30 and 7,850 kg/m³ estimated. Six load fields include centrifugal force. At a comparison load vector of +2,600/+530 cam and −3,100/−2,500 lip N, plus 12 N retention, coarse R0.40 and R0.85 trials gave 1,235 and 983 MPa. R0.82 at mesh sizes 0.80 and 0.57 gave 1,068 and 1,049 MPa. The comparison vector is a geometry test, not a rated seating condition. Actual nonlinear load combinations govern. The final mesh has 12,074 tetrahedra. In case 15140 the lip patch mean deflection is about 88 µm inward and 61 µm towards the tool. Recheck with moving pressure and pin contact. A passing reference vector does not override the failures above.

**Calculated.** Each tension tie has EA/L = 15.07 N/µm. The spinning shank alone gives 88.7 N distributed transverse force. Its simple-span bend estimate drops from 475 MPa to 119 MPa with two half spans. Free and half-span deflections are about 993 and 62 µm without tensile stiffening. The 25 µm steady clearance must be taken up. Treat a support reaction of about 55 N per tie as a test sensitivity, adding about 33 N across six ties at friction 0.10 if they slide. The seating solver includes heel friction, with up to 397 N guide normal and a 56 N friction bound per guide at 0.14. It excludes the steady friction and yoke stiction. The guide couple model reacts an estimated 2 mm overhang over 21 mm. A simple drawer binding ratio 2 µ e/L is under 0.027. This does not exclude a thermal or burr jam. Full travel over 200,000 clampings implies about 180 m guide sliding at 0.45 each way. Average pressure alone cannot predict wear, fretting or contact fatigue. Require actual guide and steady wear tests and tie strain records.

### Cam centring and speed

**Calculated.** With an estimated effective fixed pilot at z 78 and 3.4 kN tension the free rod mode is about 1,838 Hz. Coupled lateral stiffness is 0.552 N/µm at rest and 0.542 at 15,000 rpm. Moving the first support to z 155 drops the mode to 443 Hz. The reduced seating model uses the close support. Centred ±1 N perturbations at 278 rotating equilibria gave positive symmetric lateral tangent stiffness of 99–463 N/µm including the contacts. These are local results for one seating direction. The actual pilot is a sliding clearance fit. Its fixity, backward whirl, damping and friction reversals remain open.

**Calculated.** The largest cam excursion is 32.31 µm. The head radius 7.8 plus that excursion fits within 8.95 effective bore radius before thermal and other eccentricities. Estimated imbalance from first-order jaw centroid motion and rod bending is at most 0.344 g mm combined in the sampled projected positions, about 0.85 N at 15,000 rpm. The key and machined nose add about 0.284 g mm nominal before trim. Add manufacturing scatter, actual steady and pilot eccentricities, tool and couple imbalance. No balance grade is claimed. No high-speed release.

## Cutting loads and front stack

**Catalogue.** [ISCAR C4 SVJNR/L-27050-12](https://www.iscar.com/Catalogs/Publication/russia_33/TURNING_CATALOG_RUSSIA_1-120/TURNING_CATALOG_RUSSIA_1-120.pdf#page=35) has LF 50 and WF 27. [C4 DDJNR/L-27060-15](https://www.iscar.com/Catalogs/Publication/russia_33/TURNING_CATALOG_RUSSIA_1-120/TURNING_CATALOG_RUSSIA_1-120.pdf#page=33) has LF 60 and WF 27. Actual insert nose position, extension, tool ratings and spindle torque capacity must be checked for every order.

**Calculated.** At minimum pull, 10 kN remains on the face under the estimated taper share. Integrate p proportional to max(0, a + x) over radii 15.8 to 19.65, allowing for the minimum flange and edge. At 90% area the centre of pressure is at 9.356 mm. For a resultant of unknown direction use F ≤ (10,000 e − M) / hypot(L, 27 + e), allowing axial separation and bending together. This is conservative for the specified resultant. Use 7.702 N m adverse axial pull moment sensitivity in place of the coupled 5.110 N m result. The taper is credited with no bending resistance. Face model assumes flat, linearly compressible faces and full annular coverage.

| LF, mm | Calculated face-only force at 90% closure | Calculated area at 1,000 N | Calculated rigid tipping threshold |
|---|---:|---:|---:|
| 50 catalogue | 1,389 N | 100% | 2,761 N |
| 60 catalogue | 1,224 N | 100% | 2,484 N |
| 70 estimate | 1,088 N | 97.25% | 2,244 N |

**Open.** Keep the 1,000 N working target. The 2,000 N overload is below the geometric tipping threshold in these cases. Neither retention nor absence of damage has been proved. No operating force is authorised. A gap test and direct flange force are essential.

**Estimated layout, z from face.** Ø46 nose, Ø32 shaft bore behind the receiver with Ø34 snap groove. Relieved orientation key Ø2.2 at z 22.4, end radius 11.52. The key is for indexing only. Key end exceeds maximum h1 by 0.42 radially at centre. Verify full slot and insertion. Purged non-contact labyrinth z 1–19.25, nominal radial clearance 0.30, feed Ø1.6 and drain Ø2.5. The shroud needs a detailed mounting, drain orientation and flexible air connection. Lock A behind the shroud. Four 13 wide rows with 2 wide spacers at z 48.4–106.4, oil-air nozzles Ø0.8 directed towards adjacent rows from outer gaps and central drain Ø1.3. Feed flow and seal effectiveness remain open. No working-pressure drilling in the thin nose. Rod pilot z 78–93, tie support z 95–99, yoke z 134–139, reaction ring z 141–144, shared pack z 147–170. Rear draw spring and actuator are interfaces, represented on the bench only.

**Catalogue.** Front SKF 71912 ACE/HCP4A QBC B and rear 71908 ACE/HCP4A DB A. [SKF 13383/2, preload](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=158) 418 and 84 N pair inputs. [Stiffness](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=180) 173 and 78 N/µm steel pair, hybrid factor 1.11. See [input records](../scripts/spindle/b_inputs.py) for ratings. **Calculated** nominal row lift 2,328–2,380 N and 83–88 N minimum remaining under 1,600 N thrust. Losing 2 µm installed approach gives 1,349–1,374 N lift and fails drilling. Basic row lives in the comparison use the previous illustrative duty in `rows.txt`. They exclude stationary vibration damage. Installed preload, bearing temperature and false brinelling are open.

**Calculated.** Nominal radial and axial stiffness clear the rest criteria of 80 and 240 N/µm. A 75% bearing support sensitivity gives 76.61 and 272.62. Only 0.92 µm/kN additional series radial compliance remains before losing the rest target. Housing flexibility and hot operating stiffness remain open. The Timoshenko beam uses estimated mass bands for the cartridge and rear hardware and a provisional motor. Tool entries below are inertia scenarios, not catalogue assemblies.

| Estimated tool mass, CG from face | Calculated first Hz | Calculated backward 1× rpm | Calculated backward 2× warning rpm | Calculated 2× at 75% support rpm |
|---|---:|---:|---:|---:|
| Empty | 1,251 | 71,058 | 36,520 | 34,234 |
| 0.65 kg, 28 | 989 | 56,692 | 28,985 | 27,404 |
| 1.50 kg, 65 | 586 | 34,495 | 17,410 | 16,614 |

Treat the second harmonic as a warning. The stationary turning tools have zero commanded tool rotation. The study ceiling for rotating tools stays 15,000 rpm. Actual C4 tool-by-tool limits are open. Do not transfer C3 tool data or the example machine rating.

## Opposed shoe lock A

**Estimates.** Keep 48 teeth and index every third pitch for 22.5° steps. Apply a 1.5 µm RMS error with a 5 µm absolute cap to the working flanks, plus 5 µm rigid misalignment which must float out. Include spring and seal losses of 3.2 kN, an assumed 98 N m resisting tilt moment, both signs of 54 N m torque, ±2,000 N axial and 2,000 N transverse force. For the longer catalogue tool charge 2,000 hypot(89.5,27) + 98,000 N mm to the overturning case. This deliberately overbounds the mixed resultant. Keep the old piston and shoe. The 70 mm sensitivity in the face table is outside this lock calculation.

**Calculated.** Active piston area 2,862.12 mm² gives 22.85 kN minimum compression at 98 bar or 23.42 kN at 100 bar. Maximum moment 284.97 N m puts the reaction 12.47 or 12.17 mm off centre, within the shoe support and tooth pitch circles. Contact springs only push. The zero-error positive equilibrium reserve is 39–45 N axial per flank. Frictionless gross climb screens are 286 and 322 N m respectively. The calculated geometric common area from intersected CAD planes is 6.0969 mm² at pitch radius 35.80. The sweep uses 46 maps, 24 directions, both torque signs and both force extremes. The loaded constraints retained full rank. There is no numerical gross tipping or disengagement in those samples. Sliding, backlash on reversal and local pressure require measurement.

| At 100 bar, estimated pair rate N/µm | Minimum pairs on both sides, calculated | Largest sampled mean pressure MPa | Calculated nominal tool stiffness N/µm |
|---:|---:|---:|---:|
| 20 | 48 | 179 | 103–105 |
| 100 | 40 | 245 | 162–173 |
| 200 | 30 | 327 | 176–202 |
| 300 | 21 | 414 | 184–216 |

**Calculated bound.** For equal rates let q be the nonnegative axial flank forces, q₀ the positive zero-error equilibrium and e the residual error vector. The equilibrium is a projection of −K e/2 onto the equilibrium set. Its variational inequality with q₀ gives ‖q − q₀ + K e/4‖ ≤ K ‖e‖/4. Removing the six freely seated coordinates leaves coordinate projection length √(90/96). If the 5 µm cap is measured **after** seating, each component is bounded by q₀ᵢ + K(5 + 1.5√90)/4. Normal pressure is twice axial force over the common area. At K = 300 this tightens the earlier loose 893 MPa norm bound to 643 MPa at 100 bar, 641 at 98. For an unprojected raw cap use √96, giving **654.5 and 652.5 MPa**. These bounds exceed the 650 MPa static proxy, so the raw specification alone does not certify pressure. The 643 MPa result requires 98.9% effective area at unit factors. Even a 75% area sensitivity gives 552 MPa in the largest sampled case. Require an actual loaded patch map. The cap is an error limit, never a contact-count criterion. See [bound calculation](../scripts/spindle/c4_flank.py).

**Catalogue and estimate.** The [GWJ pressure method](https://www.eassistant.eu/fileadmin/dokumente/eassistant/etc/HTMLHandbuch/en/eAssistantHandbch21.html) and [Ovako 42CrMo4 M +QT, p.3](https://steelnavigator.ovako.com/steel-grades/42crmo4/pdf#page=3) support a preliminary unfactored 650 MPa static comparison for the stated stock size. Require proof properties on both finished parts. The piston blank may fall outside the cited stock range. Cyclic pressure, galling, actual grade, support and peak factors remain open.

**Calculated and open.** The bearing-only stiffness at the 60 mm tip is 27.85 N/µm. Locked estimates assume rigid support after guides take up. The retained 0.10 and 0.04 mm total play assumptions at radii 44 and 55.5 allow about 81 µm reversal at WF 27. This can dominate elastic motion. At estimated shoe sector stiffness 100 N/µm the inherited 5 µm pitch slope gives about 273 N m excitation against 98 N m breakaway. [Hot alignment assumptions](spindle_3a1.md) require direct confirmation. Hold 98–100 bar behind a pilot-operated check at the lock with downstream monitoring, relief and controlled bleed. A loss of supply must initiate controlled feed stop while trapped pressure holds the shoe. A downstream rupture can release it. Never infer fail-safe retention from the check alone. Prove stopping time, pilot release, leakage, hot float and fault containment. Maximum working pressure is 120 bar. No control or safety circuit was installed.

## CAD and disposition

**Calculated.** The four states and bench have respectively 104 milling, 104 locked, 104 released, 103 empty and 46 rig solids. OCCT readback retained positive volumes, closed shells, zero unmatched edge uses, relative volume error below 1.5×10⁻⁹ and sampled box differences below 0.000005 mm. The common-volume checks tested 1,218 unique candidate pairs with zero nominal clashes. The repeated-jaw motion used 17 samples with no nominal intersecting volume against cam, neighbour, guide, heel or gauge. The conservative 8.95 radius passage clears before push-out. The empty state needs sustained release pressure. It is not a safe state for rotation. There is no validated pressure-loss stop for an empty spindle.

**Estimate and open.** Assemble the pin, heel and jaw sets in the slotted cage with the draw head forward. Register the ties through the steady and common yoke. Insert from the rear with jaws folded. Fit the headed tie retainers, split stops and reaction ring, then compress the pack with captive tooling and retain its nut. Keep the nose key clear during insertion. Thread geometry, service joints, cage and steady retention, purge cover fasteners, seal supply, port access, driver clearances, rear assembly and guard need detailed drawings and physical checks. STEP files are installed design envelopes. No assembly proof or pressure-rated bench hardware is claimed.

The benchmark machine's parts list identifies a separate automatic spindle clamp, axial pull rod, coupling components and dedicated nozzle hardware. Borrow the packaging principle. Provide a removable, bench-calibrated cartridge and separate clamp, orientation and lock checks. A quoted machine speed cannot qualify this design. At 15,000 versus 12,000 rpm, identical rotating mass and radius give **1.5625 times** centrifugal load, calculated.

### Decisions in risk order

1. **Hold the jaw geometry.** The design team should move the cam reaction closer to the groove load line, shorten the unsupported web and investigate a pivoting or locally compliant contact pad before selecting another radius. Require a full-width contact calculation including the groove end, independently measured holder data and traceable coupon and component fatigue evidence. Keep the in-house concept and use the bought-set enquiry for comparison only.
2. **Hold the springs and retention.** Establish delivered versus commanded force, hysteresis, independent wear, steady contact, ejection, loss of oil, tie ends and real flange force on the stationary bench. Directly measure individual loads. Require 200,000 cycles before overload and separately contained spin qualification.
3. **Hold turning and speed.** Require flank metrology at all index registrations, shoe response hot, backlash and reversal tests, installed preload, support compliance, tool data, balance and rotor tests. Confirm receiver and media transfer interfaces with the gauge and spindle suppliers. No supplier enquiry has been sent. Stop at this phase.

