# miniOS milling spindle • Front end review

**[Calculation 3a.2, holder runout, compliant carrier and lock](spindle_3a2.md)** is the current design review. [Correction 3a.1](spindle_3a1.md) remains the front-end geometry and bench reference.

**[Step 3a calculation, CAD, tolerances and failures](spindle_3a.md)** supersedes the design choice below. The in-house gripper, 48-tooth opposed shoe and B/A bearings are under review. The 2× crossing is a review flag. Neither rotation nor manufacture is released. See the [qualification plan](spindle_3a_test.md).

## Phase 2b calculation review · historical

**Hold before CAD.** The recommended study is a purchased automatic PSC 32 set, an externally actuated radial brake on a smooth collar, front SKF 71912 ACE/HCP4A QBC B and rear 71908 ACE/HCP4A DB A. The bearing seats carry side load and bending. Retain the face, 12 M8 flange positions, ram, rear relief and 120 bar maximum working pressure. This is a calculation for engineering review. No load, pressure test or run-up is released.

[Calculation entry point](../scripts/spindle/phase2b.py) · [Input register](../scripts/spindle/b_inputs.py)

| Question | Accepted phase 2 baseline | Phase 2b decision |
|---|---|---|
| Turning | 2 kN at 100 mm, 22 mm off axis | 1 kN at 70/22 mm, simultaneous 70 N·m bending and 22 N·m torque. Double as an overload. Stock turning tools reach 90…110 mm. Restrict reach or reduce force. |
| Pull | Fixed 12 kN floor. Trial custom 12.37…24.68 kN | **11.75 kN preliminary short-tool floor**, including direction uncertainty. Nominal bought point 13 kN. Automatic upper open, provisionally ≤16 kN. Overload damage and retention unproven. |
| Long tools | Reference skive reach 90 mm | 800 N at stocked 130 mm with 250 N separating requires **16.41 kN** without taper credit. Restrict the cut. |
| Release | 13.98 kN, 102.3 bar | Preliminary 8.33 kN, 60.9 bar at the piston, same 1,366.6 mm² area. Actual ejection and opening curve open. |
| Lock | Two-track bridge rejected | B radial brake preferred. 75.4 N·m at 100 bar if dry μ = 0.05. **Fails overload at μ = 0.02 even at 120 bar**. Oil-loss protection unproven. |
| Front rows | A, about 786 N ideal lift | B, first lift 2,332…2,379 N nominal. At −2 µm effective approach change B fails 1,600 N. C speed guide fails. |
| Face stiffness, shaft included | 83.63 radial / 245.41 axial N/µm | B/A **96.74 / 358.80** at rest with rigid seats, requirements 80 / 240. At 15,000 rpm the 85% sensitivity gives 90.41 / 308.01. Installed values open. |
| Rotating tools | 2 kg guess | Longest 185 mm, heaviest steel proxy 1.171 kg. Different tool governs 2×. Provisional study caps **13,700 rpm stocked / 10,200 rpm full library** pending measurements. |
| Motor | 22 N·m simulator estimate, Pt1000 requested | 20 N·m peak. Request 1FE1042-6WN10-6BA0 with two Pt1000, subject to confirmation. |
| Oil wall | 159 MPa outer hoop, local wall 3.7 mm | Delete annular oil cavity and inner sleeve. Eight individual Ø14 bores, smooth wall 35.1 MPa hoop at 120 bar. New ports and retention open. |

### Stress exceptions and unresolved stresses

The only numerical wall screen inherited is a **trial 150 MPa**. No supplier allowable has been established for the other parts. In particular, a contact pressure cannot be checked against a tensile yield value. No material pass is claimed.

- **Removed pressure walls.** Outer hoop 158.7 MPa working and 238 MPa proof exceed 150 if applied to hoop. Closed-end equivalent 147.8 working falls just below the trial equivalent limit, **221.7 proof exceeds it**. The old inner sleeve reaches **−179 / −269 MPa** compressive hoop, both above 150 in magnitude. All are eliminated from the proposed pressure path. The 180 bar comparison throughout is an isolated hypothetical static test calculation only. It supplies zero extra operating force.
- **Discarded custom gripper.** Up to **1,375 MPa segment bending and 1,547 MPa mean holder contact**, disc edges 1,262/1,099 MPa. Material, local pressure, wear and endurance limits open. The **23.94 kN** result only concerns the earlier **10° cone**, 45° flank, specified friction range, 80% retention and former 12 kN target.
- **Still open.** Bought set internal stresses and pull rating unknown. Trial disc edges peak at 874/832 MPa, draw tube up to 339 MPa stalled, M8 group 281 MPa, rotor hoop 87.5 MPa, shaft alternating local sensitivity 55.3 MPa, lock land 74.4 MPa compressive hoop. Nominal 13 kN overload face peaks at 164.5 MPa transverse and 200.4 MPa for a mixed direction. At the derived lower bound the mixed case reaches 323 MPa. At just 1% above the transverse tipping threshold the ideal elastic model predicts **14.36 GPa**. Reject that operating point, where the edge model has lost physical credibility. No permissible PSC pressure or opening supplied.
- **Alternatives.** A tooth mean flank pressure reaches 414 MPa on a trial 2 mm² patch with 5 µm error. Diaphragm link bending reaches 1,109 MPa before membrane and stress concentrations. No valid strength or fatigue limit for either. No new smooth pressure wall exceeds the trial screen. The previous M5 joint and its 332 MPa screen are retired.

## 1. Bought clamp and required pull

[Contact and spring calculation](../scripts/spindle/b_clamp.py). All distances use the gauge face. The [simulated PSC](sim_tools.js#L24) and [flange mesh](sim_tools.js#L318) give an estimated contact annulus with inside radius r = 12.6 mm and outside R = 16 mm before, 15.5 mm after the chamfer. These are model dimensions. ISO 26623 profile, face limits, contact fraction, tolerances, taper interference and holder-specific pull remain **open**.

Let P be holder pull, S separating axial force, M overturning moment and N = P − S residual compression. A rigid annulus on uniform normal springs gives A = π(R²−r²), I = A(R²+r²)/4, pressure N/A ± MR/I. Full closure requires P ≥ S + M/k with kern k = I/(AR). The resultant of compression must remain inside R, so P > S + M/R is **necessary only** for finite contact. At equality a point reaction would be needed.

| Effective R | k | 1 kN transverse, full face | 2 kN transverse, pivot | 1 kN any resultant direction, full face | 2 kN any direction, pivot |
|---|---|---|---|---|---|
| 16 mm | 6.481 mm | 10.801 kN | 8.750 kN | 11.661 kN | 9.956 kN |
| 15.5 mm | 6.436 mm | **10.877 kN** | **9.032 kN** | **11.740 kN** | **10.247 kN** |

For a tangential load the 22 mm offset produces torque. For arbitrary direction with fixed magnitude F, take the maximum of FᵣL + S(e+k) under Fᵣ²+S² = F². This gives F√(L²+(e+k)²)/k for closure with L = 70 and e = 22. Replace k by R for the pivot. This extreme is in the radial/axial plane. It does not simultaneously generate peak torque. If axial force is additional, enter it independently. If the taper takes β of bending and diverts η of pull, test (1−η)P − S ≥ (1−β)M/k. For the transverse case, 20% moment support alone lowers 10.88 to 8.70 kN, 20% lost face compression alone raises it to 13.60. No taper support assumed in the table.

**Opening under overload.** Solve p(x) = c max(0,x−x₀) by integrating strip widths of the annulus for force and moment. Find x₀ from the centre of pressure. The unloaded edge gap is c(R+x₀)/K. K = 50,000…10,000 N/mm³ is a bedding sensitivity, not measured compliance. Elastic rigid-plane assumptions omit edges, local plasticity, sleeve and taper deformation, drawbar unloading and fretting.

| Actual pull | Working area in contact | Area at 2 kN transverse | Peak transverse MPa | Edge gap µm | Worst mixed overload peak MPa / maximum gap µm |
|---|---|---|---|---|---|
| 10.40 kN | 98.3% | 24.5% | 332.4 | 31.2…156 | Working closure already fails |
| 11.740 kN | 100% | 42.0% | 191.0 | 6.0…30.1 | 323.2 / 27.8…139.0 |
| 13.00 kN | 100% | 53.3% | 164.5 | 2.7…13.7 | 200.4 / 6.5…32.4 |
| 16.00 kN | 100% | 72.5% | 153.5 | 0.8…4.0 | 162.0 / 1.4…7.1 |

The mixed columns separately maximise peak and gap. At 13 kN the working transverse peak is 93.3 MPa. At overload even pure shear would require μ ≥ 0.154, pure torque μ ≥ 0.218 using the outer radius as an optimistic lever. Combined traction is harder. Require verified polygon drive for the 2 kN side load and 44 N·m torque (4 kN circumferential at an illustrative 11 mm drive radius). Verify retention under opening, ejection security, slip, edge damage and repeatability after unloading. **The no-damage minimum cannot be inferred from the pivot.** The eventual floor is the maximum of working closure, approved overload retention and damage thresholds, and all approved cutting cases.

| Earlier load assumptions unless specified | P for full closure using 15.5 mm edge | Implication |
|---|---|---|
| Milling 500 N plus 150 N separating at 60 / 145 / 183 mm | 4.81 / 11.42 / 14.37 kN | 145 mm stocked passes the preliminary floor. Longest library mill at 13 kN limited to 452 N. |
| Skiving 800 N plus 250 N separating at 90 / 130 / 150 mm | 11.44 / 16.41 / 18.90 kN | At 13 kN allow 631 / 547 N at 130 / 150 mm as closure boundaries. At the lower bound about 569 / 493 N. |
| Drill 100 N side at 80 mm plus 1,600 N thrust | 2.84 kN if thrust reversed | Normal drill thrust compresses the joint. Torque 13.4 N·m needs positive drive. |
| Stock turning 90…110 mm | 13.98…17.09 kN transverse | With 22 mm offset and direction uncertainty the 13 kN working reach limit is 78.7 mm. Fit a short holder or derate. |

The milling table assumes centred axial load. Add |S| times the cutter eccentricity to M if appropriate. Check every extension joint. These boundaries have no dynamic margin. At 500 N even the 183 mm case cannot be approved on the nominal bought point. The 16 mm drill is a separate requirement. The largest stocked twist drill is 12 mm.

### Sourcing, springs, release and monitoring

[RÖHM historical catalogue, p.28](https://www.metalia.es/data/empresas/RohmIberica/pdf/Amarradores.pdf#page=28) lists type 287-65, complete 1191003, clamping set 1202748 and sleeve 1202749 on request. A/B/C/D/E/F = 32/28/16/8/36/57 mm, G M10×1, I/J/K = 12.1/23/6, L 77.2 max 78.5 mm. Reserve Ø28 through z78.5 as a **shaft compliance sensitivity**, with Ø19 farther back through the nut. This leaves 9 mm radial material at Ø46 before holes. Datum, installation bore, mounting sleeve, M10 root and coolant tube are open. [OTT-JAKOB automatic PSC](https://www.ott-jakob.de/en/psc/) offers a sleeve and central coolant concept. Ask specifically for C3 availability. Neither source establishes this assembly's 15,000 rpm rating.

- Historical 4.0 kN input to 13 kN pull is one point. Linear gain 3.25 would require ≥3.612 kN draw force or 90.31% retained, before rounding the floor up to 11.75 kN. 80% retention gives 10.4 kN, with a further 5% gain loss 9.88 kN. **Fails.** At 80% retention even ideal gain needs 4.515 kN new and 14.68 kN pull. No permission to overdrive the 4 kN point. Require measured lower and upper force curves or replace springs earlier. The [EWS example, p.15](https://contentservicestrg.ews-tools.de/assets/EN%20Download-Centre/Manuals/EWS_Manual_Driven%20and%20Static%20Tools_EN.pdf#page=15) beside bolt torque supports only the user's provisional 16 kN cap.
- Use H = 10.2 clamped, 5.3 open, 11.5 max as trial relative positions. Travel 4.9 mm from clamped, 6.2 from max. Confirm empty and ejection separately. A **trial** 35 series groups × 3 nested Ø28/14.2 × 1.5 discs with 0.65 cone height gives 0.176/0.213/0.353 mm deflection per disc, 3.34/4.00/6.37 kN empty/tool/open. Tool height 172.79 mm, 0.565 kg, empty pack clearance 14.91 mm. Old disc equations below give II 404/497/874 MPa and III 435/521/832 MPa. Validate nested friction, guidance, set, fracture containment and fatigue for 200,000 example changes. The draw tube Ø8.4/3 sees nominal 83/132/339 MPa draw/open/full stall. Check threads and buckling.
- Floating claw reaction to the shaft only. Seal diameters 44/14 give one area 1,366.59 mm². Trial need 1.15 × 6.37 + 1.00 = 8.33 kN. 9.5 mm total less 1.5 gap, 1 float and 4.9 travel leaves 2.1 mm unallocated. Empty gap just 0.2 mm. Fit positive travel stops and a separate force limit. Full 120 bar gives 16.40 kN, potentially destructive. Require proof of stopped shaft, captured tool and engaged reaction before release. Spring retention remains on loss of pressure when clamped. Assess interrupted change separately.
- **Provisional direct-gauge rule.** Assume ±0.30 kN total reading uncertainty plus up to 0.30 kN change before retest, both to be proven. For 11.75…16.00 kN, warn at or below **12.65**, inhibit at or below **12.35** or at or above **15.40 kN** indicated. Warning provides an extra 0.30 kN. Without any drift allowance, the instantaneous lower threshold alone would be 12.05 kN. Increase thresholds for longer tools or overload criteria. Inhibit if proof is missing, stale, uncalibrated, or the interval becomes empty. Pressure at first motion cannot substitute for a pull gauge without a bounded correlation.
- **Custom fallback only if sourcing fails.** Page 28 defines input, output and external positions. A material choice needs the internal load path, root section and radius, flank contact distribution, pin reactions, friction range, hardness profile, residual stress, core toughness, wear and fatigue evidence. Bending scales as moment divided by section modulus, mean pressure as normal force divided by loaded area. A harder surface alone changes neither demand. Request certified properties after heat treatment, local elastic-plastic contact analysis and life tests before considering a custom design. No custom gripper was designed in this phase.

## 2. Lock and stationary cutting

[Lock calculation](../scripts/spindle/b_lock.py). Common side force 1 / 2 kN, torque 22 / 44 N·m, bending at z34 of 104 / 208 N·m. Use the same shaft model for comparison. Only A receives additional tilt and lateral support. Values below are **design trials**, including guide stiffness and friction. Retain a stationary reaction structure independent of the bearings for the radial brake. Exclude simultaneous powered rotation and locking.

| Feature | A, teeth with opposing shoe | B, diaphragm tooth ring | **B, radial shaft clamp** |
|---|---|---|---|
| Load path and parts | Floating yoke, opposed annular shoe, shaft collar, one guided toothed ring, antirotation guides, equaliser, return and lift sensing | One ring, 8 tangential flexure links, fixed carrier, reduced pressure actuator, stops and release sensors. Axial tooth thrust reaches bearings. | Smooth Ø76 collar, split dry collet with opposed sectors, axial stops, tangential keys to housing, wedge sleeve, eight pistons, returns, independent pressure and open/closed sensing. |
| Axial budget, mm | z24…28 shoe, 28…34 collar, 34…46 ring and drive. 22 mm target, **space not closed**. | z24…34 collar and track, 34…46 diaphragm and drive. 22 mm target, **space not closed**. | z24…34 land and tapered sleeve, 34…46 short-stroke cylinders. 22 mm nominal. Ports, sealing, assembly and returns open. |
| Force | 12.78 kN net at 120 bar, the same opposing force on the shoe | 2.16 kN at 35 bar after return and flexure | 10.32 kN axial on stationary wedge at 100 bar gives 39.67 kN integrated normal load |
| Pressure needed work / overload | Teeth carrying entire moment 66.4 / 116.5 bar. Shoe alone 72.5 / **128.8 bar**. | 20.3 / 23.2 bar excluding further margin | 40.7 / 65.1 bar at μ = 0.05. At μ = 0.02 need 77.4 / **138.5 bar**. |
| Torsional stiffness, MN·m/rad | 1.140 after guide take-up | 0.334 | 0.433 before slip |
| Tilt stiffness added | Ideal track 3.067 MN·m/rad, excludes guide and housing compliance | None credited | None credited |
| 22.5° | Every third tooth of 48 | Same, with no sliding guide clearance | Encoder orientation at any of 16 positions, verify after locking. No mechanical detent. |
| Oil lost during cut | Tooth preload decays, separation possible | Flexure returns ring, positive restraint lost | Wedge back-drives on assumed friction, brake releases. All three require protective measures. |

**A.** The shoe must take up its clearance before clamping, with equal/opposite reactions through the yoke. A fixed shoe with gap would drive the shaft into the bearings. At R = 35.75 mm the total tangential tooth load is 615 / 1,231 N, 12.8 / 25.6 N per tooth if equally distributed. For 30° half angle the axial separating component is 355 / 711 N. For full contact use F ≥ 2Mₜ/R + T tan(30°)/R on teeth and F ≥ 2Mₛ/30 on the shoe with Mₜ + Mₛ = M. Equal moment sharing needs 72.5 bar at overload. Real sharing depends on pad, ring, guide and housing stiffness. Assuming the shoe alone reacts overload bending is infeasible.

At 120 bar with 2 kN losses, ideal peak axial load 387 / 509 N per tooth, peak flank normal 395 / 523 N. At overload for 0 / 2 / 5 µm first-harmonic residual height error in a constrained parallel guide, 48 / 31 / 25 teeth remain seated on both flanks. Peak normals 523 / 681 / 829 N give 262 / 340 / 414 MPa on 2 mm² or 105 / 136 / 166 MPa on 5 mm². These are mean pressures. The error adds a guide couple, giving total contact moments 208 / 303 / 350 N·m. A floating tilting guide changes the result. Actual flank pressure, root stress and shoe edge bearing remain open.

Use 100 N/µm per tooth axial, Kθ = ΣkR²/2 for tilt, Kφ = ΣkR² cot²30° for torque, in series with 600 N/µm tangential guide stiffness at R45. 10 µm total guide play gives 222 µrad reversal or 4.89 µm at the tool offset. The same transverse allowance over a 10 mm guide permits 1 mrad tilt or 35.75 µm tooth-height change at the rim. A 500 N/µm centring path at z30 with 5 µm mismatch already induces 1.23 kN side reaction and 3.93 µm tip shift without cutting. A is potentially much stiffer, but requires precise equalisation, centring, guidance and space for two moving faces. Do not use the old bridge.

**B, toothed option.** With zero moment credited to the lock the ideal peak flank normals are 52 / 60 N. All 48 teeth engage in the perfect case. At 35 bar this leaves only about 11 N in the lightest front row in the adverse direction, with roughly 6 µm linear axial movement. Eight tangential fixed-guided strips at R45, 25 × 5 × 0.5 mm, give combined axial stiffness 67.2 N/mm and 148 N at 2.2 mm travel. Axial bending 3Etδ/L² = 1,109 MPa. Tangential link loads 61 / 122 N give another 24 / 49 MPa direct stress, versus 173 N ideal pinned buckling load. Link fatigue, runout, tooth mismatch, nonlinear stretching and overload stability are unresolved. The diaphragm removes guide backlash but the teeth still need axial reaction.

**B, recommended radial brake.** Integrate the actuator carrier into the front flange and eliminate the old annular pressure shell, its thin inner sleeve and the 16 M5 pressure-cover pattern. Use eight separate axial Ø14 × Ø20 outside diameter envelopes on R45. Gross area 1,231.5 mm². Net force = pA − 2 kN with p in MPa. Stationary axial stops take the wedge reaction. Keep the brake axially floating relative to the rotating land during engagement. The split ring must be radially compliant and torque-keyed to avoid forcing an eccentric centre. Imposing just 5 µm lateral shift at z30 would need 1.16 kN from the bearings.

- 10° half taper and sliding μ = 0.08 give N = F/tan(10°+atan 0.08). Allow 0.15 mm radial take-up or 0.85 mm axial motion, leaving 1.65 mm of a trial 2.5 mm for elastic compression and tolerances. Allow 4 mm piston floor and 5 mm piston/seal length within 12 mm, just 0.5 mm spare. At 100 bar μ must exceed 0.0292 for 44 N·m. At 120 bar capacity at μ = 0.02 / 0.05 / 0.10 is 37.4 / 93.4 / 186.8 N·m. No credit above 120 bar. At 100 bar and 0.05 even a further 2× overload shock (88 N·m) exceeds capacity. Verify dry and contaminated friction, contact compliance, shaft ovalisation, axial drag and key shear under reversal. The assumed tangential stiffness is 300 N/µm at R38.
- Maximum 49.15 kN integrated radial force over 8 mm and 80% circumference gives 32.2 MPa mean pressure and a uniform external-pressure screen of 74.4 MPa compressive hoop at the Ø28 bore. Smooth piston walls at 120 / hypothetical 180 bar give hoop 35.1 / 52.6, closed-end equivalent 40.8 / 61.1 and ideal clamped-disk end bending 27.6 / 41.3 MPa. Ports, seals, retention, wedge, slot roots and flange stress concentrations open. R35…55 clears the Ø66 shoulder by 2 mm and nearest M8 head envelope by 2.01 mm. An old M5 hole at the same azimuth would overlap by 4.3 mm. Verify actual nozzle routing, return springs, sensor space and 45° changer sweep. No claim of complete packaging.
- Preserve a monitored holding supply through the verified time to stop work motion. Size isolated energy storage from leakage, fluid compliance and measured stopping time. Include a hose rupture downstream and a stuck valve. A pressure switch cannot maintain torque. Require independent standstill and drive inhibit before engagement, retention and angle proof before cutting, verified release before spin and no automatic engagement during coast-down. A pressure failure must stop feed and work rotation while retention persists. **None is inherently fail-safe.** Confirm release under contamination and ensure the clamp cannot rub at 15,000 rpm. No controller changes.

### Deflection and bearing damage while stationary

The shaft and bearings alone give 0.639 MN·m/rad under a pure couple at z30. With a transverse cut, evaluate y(0) − 70θ(0). A adds lateral and rotational springs at z30. The same reference shaft is used for A even though a real shoe needs a shorter collar. The diaphragm and radial clamp receive no bending credit.

| Working / overload | A supported | B radial | B diaphragm |
|---|---|---|---|
| Face displacement µm | 3.67 / 7.34 | 18.74 / 37.48 | same as B radial |
| Rigid-tool tip µm | 9.31 / 18.62 | 37.85 / 75.69 | same as B radial |
| Tangential error from torque including 24 mm of shaft, µm | 0.80 / 1.61 plus play | 1.50 / 2.99 | 1.83 / 3.65 |
| Minimum C₀/P₀ at zero speed | 43.7 / 28.7 | 8.71 / 4.36 | 8.71 / 4.36 |

For B radial the six linear working reactions are +1,285 / +631 / +43 / −508 / −287 / −164 N. Double for overload. An additional 2× shock sensitivity on overload gives a 5.14 kN peak row, static ratio 2.18. A carries 785 N side and 90 N·m at the extra support during normal cutting. Its 4 kN linear shock result is outside the full-tooth model. Do not rely on that extrapolation.

A second model integrates circumferential Hertz contact at the four front supports and permits load-zone redistribution, with rear linear springs. For B it gives rigid-tip 40.09 / 81.95 µm and minimum static ratios 9.73 / 4.82. A trial solid steel Ø25 × 70 mm tool adds 31.6 / 63.2 µm including shear. Thus the B working estimate is about **73 µm** including twist before joint rotation, or **77…92 µm** adding the full-contact bedding sensitivity of 3.8…19.2 µm. At overload about **148 µm** precedes the opening contribution. Tool section, housing, holder and permissible cut error are open. Choose A for further study if the accuracy requirement rules out B.

Static ratios screen permanent indentation only. [SKF on false brinelling, p.179](https://cdn.skfmediahub.skf.com/api/public/0901d1968020b9ca/pdf_preview_medium/0901d1968020b9ca_pdf_preview_medium.pdf#page=179) describes damage from small repeated motions at loaded stationary contacts. Neither C₀ nor rotating life qualifies this duty. Maintain validated oil-air supply, isolate vibration during dwell, change race contact position between jobs where permitted and never index during a cut. Test the actual interruption spectrum, locked dwell and lubrication at temperature. Measure slip, runout, vibration and residual preload and inspect raceways at rolling-element pitch. Obtain SKF limits for impact, micro-motion and repeated dwell. No allowable dwell count or false-brinelling life is known.

## 3. Preload, drilling, life and heat

[Row calculation](../scripts/spindle/b_rows.py). SKF catalogue inputs are [pair preload, p.158](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=158), [QBC preload factor 2, p.163](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=163), [stiffness factors, p.175](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=175), [steel pair stiffness, p.180](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=180), [load coefficients, p.193](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=193), [speed reduction, p.194](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=194), [front ratings, p.228](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=228) and [rear ratings, p.218](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=218). A/B/C pair axial preload is 139/418/836 N front, 84/250/505 rear. Steel pair stiffness 115/173/228 and 78/117/153 N/µm. Apply 1.11 hybrid factor, 2 for QBC and 1 for DB. Single oil-air speeds 36,000 and 52,000 rpm times 0.64/0.53/0.32 and 0.80/0.65/0.40. These are guidance for the catalogue arrangements. No spacer speed bonus. Installed preload and high-speed data require SKF.

| Front / rear | First front row lifts, two directions N | Oil-air guide front / rear rpm | Face at rest radial / axial N/µm | At 15k, 85% trial N/µm | Shortest front / rear basic row life h | Bearing heat front + rear W at 15k, trial |
|---|---|---|---|---|---|---|
| A / A | 789 / 779 | 23,040 / 41,600 | 82.63 / 243.88 | 77.16 / 208.70 | 41,810 / 446,973 | 377 + 126 |
| **B / A** | **2,379 / 2,332** | **19,080 / 41,600** | **96.74 / 358.80** | **90.41 / 308.01** | **21,244 / 571,906** | **468 + 126** |
| C / A | 4,766 / 4,644 | **11,520** / 41,600 | 107.82 / 463.18 | 100.64 / 398.78 | 6,006 / 707,635 | 606 + 126 |
| B / B | 2,379 / 2,332 | 19,080 / 33,800 | 97.67 / 358.80 | 91.42 / 308.01 | 21,506 / 71,763 | 468 + 144 |
| B / C | 2,379 / 2,332 | 19,080 / 20,800 | 98.16 / 358.80 | 91.94 / 308.01 | 21,640 / 11,106 | 468 + 172 |

- **Drilling.** Per-row compression model q = p max(0,1+(Δ±u)/h)³ᐟ², h = 3p/(1.11 kpair), p initial row force. Equilibrate four axial springs through each stepped EA/L shaft span and find when the first approach reaches zero. Equal rigid tandem groups would lift at 2 × 2³ᐟ²p. With B at 1,600 N, row forces are 890/886/88/88 N or 83/85/885/883 in reverse. Adding the example 100 N side force at 80 mm and solving circumferential contact using the 25° angle gives 892/886/88/90 N or 91/86/890/888. This checks whole rows. Individual balls may unload. No ball count inferred from integration points.
- **Conditional only.** At Δ = −2 / 0 / +2 µm effective approach, B adverse lift = 1,351 / 2,332 / 3,475 N. Loss of 1.46 µm in the adverse direction consumes the nominal thrust margin. This is effective approach per contact direction, not a spacer tolerance. Front A unloads two rows. C fails 15,000 rpm. Rear preload increases add little stiffness and cut rear life. For B/A, 70…100% tangent sensitivity at 15k gives 83.30…96.74 radial and 256.21…358.80 axial. Actual operating stiffness and lift are **open**. Allow only 2.16 radial and 1.38 axial µm/kN of extra series compliance at rest before losing the face targets.
- **Basic life.** Each row uses the SKF coefficients and [basic ball life expression, p.91](https://cdn.skfmediahub.skf.com/api/public/0901d196802809de/pdf_preview_medium/0901d196802809de_pdf_preview_medium.pdf#page=91) given in the historical calculation below. Front and rear C/C₀ = 15.3/11.2 and 9.23/5.85 kN. Use the lesser life over thrust senses, linear lateral reactions with stiffness interpolated to 85% at 15k and nonlinear axial sharing. Time fractions 35/20/15/30% at 15k/6k/3k/12k rpm for the 60 mm mill, 80 mm drill with 1.6 kN, 90 mm skive and idle. Basic row lives are illustrative. They exclude longer arms, induced axial forces from radial load in the damage sum, set reliability, shock, static cuts, speed-dependent preload, minimum loading and contamination. At +2 µm B/A minimum falls to 11,580 h. The C/15k entries are extrapolations beyond its guide.
- **Heat.** Standstill rotational loss zero. Retain the earlier A trial drag of 0.06/0.04 N·m per front/rear row and add a sensitivity ΔM = 0.5 μ d × 0.87 Δp in N·mm, with μ = 0.002 from the [SKF General Catalogue, friction table 1](https://studylib.net/doc/27170990/skf---general-catalogue---2008). That simplified reference assumes normal lubrication and P near 0.1C, outside this high-speed preload case. Only the coefficient is catalogue data. The table is a comparison, **not a heat rating or bound**. Obtain measured rolling, sliding and oil-air drag. At B/A, 594 W plus 1,400 W reference motor losses gives 1.994 kW, 5.72 L/min at 5 K if all heat reaches water. At the existing 8 L/min, 3.58 K bulk rise. Verify local temperatures, minimum jacket flow, pressure drop and loss of cooling. The earlier 25.9 µm shaft growth and 38.6 µm relative support travel remain temperature scenarios.

## 4. Inventory and speed exclusions

[Beam and inventory calculation](../scripts/spindle/b_beam.py) reads [tool definitions and extension options](sim_tools.js#L24), [collision solids](sim_tools.js#L238), all 30 actual pockets and [changer longest = 185 mm](../hal/wasm/toolpods.tsv#L36). 113 base tools, 452 combinations before the length cut, 450 within it. Of these 144 are milling, drilling or skiving combinations, 19 stocked. Length alone does not establish changer clearance or ratings. Probe, master and turning holders are not included in the rotating sweep. The 135 mm stocked probe gives the largest overall stocked solid proxy at 0.874 kg.

There are no measured masses in these definitions. Fill the axial tool cylinders at 7,850 kg/m³, exclude spindle solids and add one hollow Ø22/16.5 × 19 mm shank. Sum first moments and polar and transverse inertias. Include extensions. This neglects internal bores, groove removal, missing turning inserts, material changes, overlap detail, joint and flute flexibility. Neither a measured maximum nor a rigorous upper bound follows. Weigh and balance complete assemblies and measure compliance and CG.

| Assembly, library ID + extension | Face to tip mm | Estimated kg / CG mm | First stationary Hz | 2× BW / FW rpm, nominal | BW rpm with 70% bearing stiffness | BW rpm with 70% bearings and 50% tool stiffness |
|---|---|---|---|---|---|---|
| Longest stocked, ball mill 10, 6 + 60 | 145 | 0.728 / 53.8 | 803 | 23,779 / 24,401 | 22,517 | 21,191 |
| Heaviest rotating stocked, skive M2, 35 + 60 | 130 | 0.805 / 65.3 | 676 | 20,096 / 20,468 | 19,249 | 17,143 |
| Longest library, drill 12, 12 + 80 | 185 | 0.883 / 67.0 | 649 | 19,306 / 19,614 | 18,498 | 16,509 |
| Heaviest proxy, Weldon mill 12, 20 + 80 | 183 | 1.171 / 77.8 | 529 | 15,769 / 15,981 | 15,184 | 13,314 |
| Lowest crossing, skive M3, 37 + 80 | 150 | 1.068 / 81.3 | 517 | **15,417 / 15,616** | **14,897** | **12,804** |

Extend the Timoshenko shaft FE through each solid cylinder, with a common rigid interface and added hollow shank inertia. Use catalogue axial stiffness with radial row estimate kpair × 1.11/(4 tan²25°). At twice running speed solve Kq = ω²(M ∓ J/2)q for both circular polarisations, n = 30f. Speeds are crossings at frozen tangent cases. Zero gyro alone would miss the split. A rigid M3 would predict 18,974 rpm backward and miss the flexible tool risk. Shaft-only and 0.9 kg reference rest modes are 1,207 and 851 Hz. Independent continuous transfer and FE agree in face radial stiffness to numerical precision and in these modes within 0.009%. For selected rigid assemblies the script checks transfer vs FE within 0.2% and for flexible assemblies checks mesh refinement within 0.3%.

**Speed decision.** At 15,000 rpm the second harmonic is 500 Hz. The long M3 can cross it below target. For screening only use the lesser of 15k, all component ratings and 80% of the lowest modelled crossing for that tool. The 20% separation is an engineering assumption. Rounding the soft-case results down gives 13,700 rpm for the stocked rotating group or 10,200 for the full set. Individually the longest drill gives 13,200 and the Weldon 10,600. Other lighter tools may qualify for 15k. These caps do not authorise operation. Obtain jointed modal and balance data, run-up response and limits for 1×, 2×, tooth pass, chatter and changer mass.

## 5. Drive, fits and fatigue

Use **20 N·m peak** from the [6WN10-1BA0 specification, p.1](https://my.goagilix.com/assets/3d/8e/3d8e03f5-5c82-4628-946c-79902c45467e/Siemens_1FE10426WN101BA0_Specification_Sheet.pdf#page=1). That sheet specifies KTY84. The [Siemens 1FE1 order structure, PDF p.44](https://cache.industry.siemens.com/dl/files/294/109771294/att_1001473/v1/1FE1_config_man_0919_en-US.pdf#page=44) gives position 13 = 6 for the complete assembly with two Pt1000. Enquire for **1FE1042-6WN10-6BA0**. Exact availability, wiring, KTY/Pt1000 evaluation, cable option and equivalence of stator jacket and rotor remain open. Do not apply a KTY84 curve to Pt1000. At 6,000 rpm the example 16 mm drill at 0.2 mm/rev takes 8.42 kW and 1,200 mm/min feed. 13.4 N·m exceeds 11 continuous and is below 14 S6-40% and 20 peak. Verify the actual speed-duty curve and losses. Peak motor torque cannot react the 44 N·m locked cut.

- Retain the earlier motor interface evidence and discrepancies below. Reconfirm for the ordered variant. Ø54 × 100 mm rotor remains an estimate around Ø44. With the historical 25 µm interference trial, μ = 0.06, full estimated contact, torque factors at cold rest / cold 15k / warm rest / warm 15k are **14.72 / 13.68 / 10.25 / 9.21**. At warm speed 10 / 15 / 35 µm give **0.38 fail** / 3.33 / 15.10. A shorter effective seat reduces capacity proportionally.
- Front Ø60 seat now spans two equivalent bore sizes. For 6 µm trial cold fit, the Ø19 / Ø28 sections leave 0.82 / 1.30 µm cold at speed and 4.27 / 4.75 µm warm. Both give 9.45 µm warm stationary. Thin contact reserve and unequal support stiffness near z78.5 require a real receiver and ring calculation. Rear fits and slide assumptions unchanged.
- Recovered rotating bending for the example duty peaks at z24 and z114, nominal 11.06 / 11.03 MPa, up to 55.31 / 55.13 for Kf = 5. Nominal shear at z114 is 1.45 MPa at peak drive. Locked overload z24 equivalent 23.27 MPa on Ø46/28. At mounting mid-plane z41 the 2 kN cut gives 222 N·m. With the earlier M8 group assumptions the peak external tensile increment before load sharing is 616 N, joint stress 281 MPa, friction capacity 13.69 kN versus 2.69 kN. The new pressure modules must close locally. Recheck flange and pressure retention if they do not. None of these are fatigue qualifications. Obtain notch, surface, heat treatment, residual stress, S–N, mean load, housing, screw and cycle evidence.

## 6. Recommended layout and outstanding decisions

| z from face, mm | Calculation envelope |
|---|---|
| 0…24 | Ø46 nose, actual PSC profile open. Machine Z = z + 120. |
| 24…34 | Ø76 smooth land, 8 mm effective dry band, stationary split collet and wedge. No annular oil chamber. |
| 34…46 | Ø66 shaft, eight stationary piston modules. Fixed flange 36…46. Preserve the ram and 12 M8 positions. |
| 46…104 | Ø60 QBC B, four 13 mm rows centred 52.5 / 67.5 / 82.5 / 97.5, three 2 mm matched gaps. |
| 104…118 | 9 mm nut, 5 mm motor clearance. Bore changes to 28.5 at z114. |
| 114…278 | Ø44 rotor seat envelope. Stator 118…275. Spring pack inside from 127 to 299.8 nominal. |
| 278…286 | Ø42 shaft transition, rear housing flange 279…286. |
| 286…312 | Ø40 DB A, centres 292 / 306, one 2 mm gap, antirotation sliding carrier. |
| 312…336 | Encoder sleeve to 332 and shaft end 336. |
| 341…405 | Lantern steps to Ø80 at machine Z461, ends Z497. Union Z499…525. Existing nominal wall clearances 11 / 2 mm, damper 3 mm. No ram cuts. |

Oil-air gaps have only the arithmetic 0.8 mm feed plus two 0.6 mm lands. Verify separate feeds, end access and drains before fixing spacers. Retain the earlier guide estimates 0.510 mL/h oil and 100…150 normal L/min transport air. Recheck sealing air for the dry brake. Total mass and inertia remain open pending the purchased unit, piston housing, tool data and disputed motor masses.

**Before CAD, in risk order**

1. RÖHM, alternate set and holder makers to close actual geometry, automatic upper and worn lower pull, overload opening and no-damage limits, ejection, speed and gauge proof. Restrict long tools immediately in the design load list.
2. Mechanical and safety review to demonstrate brake friction when contaminated, holding through loss of oil, independent release proof, torque and tool-point accuracy. Decide if the bearing-only deflection is acceptable. Otherwise revisit the opposed support.
3. SKF to confirm preload class, minimum installed drill load, speed, static interruption tolerance, false-brinelling tests, heat, life and lubrication. Measure tool masses, stiffness and modes before accepting speed.
4. Siemens to confirm the Pt1000 article number, interference, air gap, temperatures and continuous duty. Then qualify materials, fatigue, pressure modules, all service clearances and ram interfaces.

**Reproduction.** From the repository root run `python -B scripts/spindle/phase2b.py` with Python, NumPy, SciPy and Node available. Add `--inputs` for the combined register, sources and tool geometry. Rows labelled 2b take precedence over earlier scenarios. The accepted phase 2 suite remains separately runnable via `python -B scripts/spindle/checks.py`. The current calculation writes no files. Everything below is historical, including the old pull, 22 N·m simulator input, bridge, custom gripper, and earlier holds.

---

# miniOS milling spindle • Phase 2 calculations

**Design study. Not released for manufacture. Hold before CAD.** The existing bridge lock fails the intended full-contact check. Neither clamp has demonstrated the required pull window. The revised shaft meets the two rest stiffness targets in the model with rigid housing seats. These results support a packaging study and identify tests. They do not authorise machining, pressure tests or a run-up.

The revised instructions supersede the historical phase 1 targets and any conflicting values in the simulator. The earlier review and untouched baseline follow this section. Phase 2 uses an isolated calculation model. No production parameters have been changed.

| Measure | Phase 1 baseline | Phase 2 result and disposition |
|---|---|---|
| Lock at 120 bar | Claimed 2.89 safety | **Fail** for equal-height tracks. Only 13/48 shaft teeth touch in the central example, even with zero losses. No validated safety factor. |
| Worn pull at μ = 0.14 | 9.62 kN with 80% effective spring force | 12.37 kN custom trial at nominal geometry. 11.49 kN with 43° flank. **Conditional only.** |
| Highest pull | 19.20 kN new | 24.68 kN custom trial. Holder limit **open**, possible overload. |
| Release | 846 mm² computed, three inconsistent areas | One effective area 1,366.59 mm², 9.5 mm piston travel, 102.3 bar predicted need, **120 bar maximum working pressure**, with no credit for higher pressure. |
| Rear and ram | 10 mm back and 1 mm front overlap | 2 mm back, 11 mm front nominal clearance above relief, no additional wall cuts. |
| Shaft length / overall to union | 332 / 401 mm | 336 / 405 mm. Extra 4 mm at rear, face and flange unchanged. |
| Rest radial / axial | 84.706 / 255.3 N/µm, axial set only | **83.632 / 245.405 N/µm** including shaft versus 80 / 240 minima. Housing and joint compliance still open. |
| First tool-on bending mode | 827.44 Hz stationary | 805.02 Hz stationary with 0.9 kg tool. |
| First critical | No rotating calculation | Typical tool forward 50,070 rpm, backward 46,681 rpm for frozen nominal supports. Heavy proxy 27,191 / 26,332 rpm. Actual heaviest tool open. |
| Bearing life | Unknown | Lowest individual basic L10 about 55,940 h on assumed spectrum, 7,029 h with forces doubled. Drilling case unloads opposing rows. Actual duty and service life open. |
| Mass with typical tool | 22.845 kg steel-envelope model | 20.63 / 22.53 / 22.63 kg under three motor mass interpretations. Final lock and clamp remain unselected. |

### How to reproduce and interpret the numbers

From repository root, with NumPy and SciPy installed, run

```text
python -B scripts/spindle/checks.py
python -B scripts/spindle/inputs.py
```

The first command runs all calculations and assertions in order and prints results. The second prints the [input register](../scripts/spindle/inputs.py) with units, provenance and status. No OCCT, network or file output is required. Existing numerical literals are read via Python syntax parsing. The [check runner](../scripts/spindle/checks.py) also shows the mass ledger. Each module can run separately. Values labelled trial, proxy or sensitivity are estimates chosen to expose dependencies. Missing limits stay open. A passing assertion can confirm a predicted design failure.

## 1. Lock • reject the existing reaction path

[Lock calculation](../scripts/spindle/lock.py) uses 48 teeth on each track. The 2 kN tangential cutting force acts 100 mm below the coupling and 22 mm off axis, giving 200 N·m bending and 44 N·m torque. The shaft is pushed toward the tool. Its entire net axial force goes through the front bearing set. The rear is free axially. Assume the full overturning couple and torque must cross each tooth track, equal and opposite on the bridge. This tests the intended lock load path. Real lateral shear sharing, guide reactions and simultaneous bending through the bearings require measured joint stiffness. No use is made of the motor to supplement the lock.

| Ideal requirement | Shaft track | Housing track |
|---|---:|---:|
| Mean radius mm | 35.75 | 40.75 |
| Tangential force N | 1,231 | 1,080 |
| Separation at 30° half angle N | 711 | 623 |
| 2M/r to prevent lift N | 11,189 | 9,816 |
| Minimum full-contact axial force N | **11,899** | **10,439** |

For uniform stiffness, the first circumferential harmonic carries bending and the difference in flank forces carries torque. Keeping both flanks compressed everywhere requires at least 22.339 kN total **with the right split**. Annular area 2,868.27 mm² gives 34.419 kN gross at 120 bar. A trial 2 kN return and seal loss leaves 32.419 kN, making 84.86 bar a necessary pressure for an ideally divided load. Pressure alone cannot secure that division.

**Shaft movement.** 11,899/255.3 = 46.61 µm at the bearing support under a linear extrapolation. Each of the two loaded rows would take about 5.95 kN axial after the opposing pair lifts. This is far beyond the small-displacement preload range. The bearing-only displacement excludes axial deformation of the shaft, rings and housing.

Let k be axial stiffness per tooth including both flanks, K = 48k, B = 255.3 N/µm, h positive for shaft teeth standing proud and F net piston force. Before lift, equal track stiffness gives Fi = (F + Kh)/(2 + K/B), Fo = F − Fi. With zero height offset and lossless hydraulics even k above **4.75 N/µm per tooth** makes Fi inadequate for full contact under the specified moment. This is a calculated threshold, not a measured tooth stiffness. At k = 100 the unloaded equal-height split with trial losses is just 1.559 / 30.861 kN.

The numerical model solves closing travel, axial bearing motion, two relative tilts and two twists. Each flank carries k/2 times its positive axial closure. The six residuals enforce total thrust, shaft reaction, both moments and both torques. Lift is allowed in the solution to diagnose failure. For k = 100 N/µm per tooth and 2 kN losses, the turning load produces

| Relative shaft track height µm | Shaft / housing kN | Bearing movement µm | Loaded shaft teeth | Peak axial N per tooth, shaft / housing | Inner / outer relative tilt µrad |
|---:|---:|---:|---:|---:|---:|
| −10 | 5.88 / 26.54 | 23.0 | 11 | 833 / 758 | 1,002 / 50 |
| 0 | 5.96 / 26.46 | 23.3 | 13 | 747 / 756 | 707 / 50 |
| +10 | 6.14 / 26.28 | 24.0 | 15 | 637 / 752 | 417 / 50 |
| +30 | 8.55 / 23.87 | 33.5 | 33 | 435 / 702 | 80 / 50 |
| +50 | 13.10 / 19.32 | 51.3 | 48 | 506 / 607 | 65 / 50 |
| +70 | 17.71 / 14.71 | 69.4 | 48 | 602 / 511 | 65 / 50 |

- All 48 outer teeth remain in contact in this table. At zero offset only 24 of 96 inner flanks touch. The full-contact height band is +44.8 to +88.5 µm for constant k = 100 and the selected net thrust. This is **not a tolerance recommendation**. At k = 20, 100 and 300, zero-offset loaded counts are 25, 13 and 9. Ideal full-contact torsional stiffnesses are 2.08, 10.40 and 31.20 MN·m/rad from two tracks in series. They cease to describe the lifted state.
- At zero offset and k = 100 even **without** return losses the split is 5.962 / 28.457 kN and movement 23.35 µm. Partial contact explains why this is smaller than the full-contact displacement. For the nominal loss case the two loaded bearings each take roughly 2.98 kN axial. With +50 µm they each take about 6.55 kN. The corresponding axial-only static C₀/P₀ ratios are 9.90 and 4.50 under equal sharing. These exclude radial loads, impacts, moment sharing and race deformation. There is no finding of guaranteed static bearing failure.
- A nonlinear comparison matches the tangent with opposing 3/2-power contacts and a trial 139 N initial preload per row. Zero offset gives 5.97 / 26.45 kN and 21.98 µm. At +50 µm it gives 17.94 / 14.48 kN and 49.28 µm. The linear model therefore cannot set an intentional tooth height.
- With +50 µm overall offset, a further 0 / 5 / 10 µm on one heavily loaded shaft tooth gives peak flank normal forces 521 / 990 / 1,459 N. On assumed effective **individual flank** areas 2–5 mm² the last case implies mean pressure 292–730 MPa. These averages exclude edge contact. Local curvature, contact pattern, material, finish, wear, stiffness and allowable pressure are open.

**Compare alternatives.** Prefer a housing-guided positive index ring with a floating opposed reaction shoe capturing the shaft collar. Put the equal and opposite axial clamp forces directly on the two sides of that collar. The housing key/guide must carry torque and the reaction frame must carry tilt. With one toothed track and the same trial net thrust, the ideal ratio to inner demand is 2.72. At exact balance axial bearing reaction from engagement is zero. A 5% mismatch still gives 1.62 kN and 6.35 µm on the linear model. A second option uses paired opposed radial locking dogs or pins in an indexed collar. It removes intentional axial clamp load but needs backlash, pin bending, engagement and rim fatigue checks. At the old inner radius two equally sharing pins would each see 615 N from torque alone. The bearings would carry cutting bending unless a separate moment restraint is proven. Neither alternative has a verified package. Require verified standstill, pressure supervision, disengaged clearance and a controlled unloading strategy on oil loss.

## 2. Tool clamp • retention window is the deciding constraint

[Clamp calculation](../scripts/spindle/clamp.py) treats 80% as a **test assumption for the minimum effective delivered spring force**, including degradation and any loss from scatter or friction in the stack. The revised requirement does not specify an end-of-life force distribution. Measure that bound. The 15 kN target remains desirable.

**Bought reference.** The historical [RÖHM type 287-65 table, PDF p.28](https://www.metalia.es/data/empresas/RohmIberica/pdf/Amarradores.pdf#page=28) lists complete PSC-32 set 1191003, 4 kN drawbar pull, 13 kN pull-in, H positions 10.2 clamped, 5.3 open and 11.5 maximum. H changes are 4.9 and 6.2 mm. Confirm the reference and eject stroke with RÖHM before assigning piston travel. At an illustrative constant 3.25 gain, 80% gives 10.4 kN. Retention would need at least 92.31% of nominal even without extra friction loss. Do not overdrive the set. Obtain a guaranteed force band for a spring-retained 15,000 rpm set, through coolant, release curve, empty position, replacement threshold and current interface drawings. Also seek a supported [OTT-JAKOB PSC option](https://www.ott-jakob.de/en/psc/).

**Highest permitted holder pull remains open.** The [machine tool inventory](sim_tools.js#L2) spans several manufacturers, extensions and cutting heads. The [Sandvik technical guide G83](https://theengineer.markallengroup.com/production/content/uploads/2011/10/MTG_G.pdf#page=83) gives a manual C3 minimum, not a universal automatic upper limit. [EWS manual §6.3, PDF p.15](https://contentservicestrg.ews-tools.de/assets/EN%20Download-Centre/Manuals/EWS_Manual_Driven%20and%20Static%20Tools_EN.pdf#page=15) specifies **16 kN maximum for its EWS.PSC 32 application**. That would exclude the custom trial on that interface. It is not authority for SYIC, Sandvik, Walter or other installed tools. A measuring device's full scale and the old 13–20 kN guide cannot establish a limit. Use the lowest documented maximum across every approved shank, receiver and clamping set. Obtain holder-specific speed and moment interaction limits as well as the applicable ISO 26623 documents. No ISO values are assumed.

| Custom comparison | New pull kN | Worn pull kN | Cone / holder mean contact MPa |
|---|---:|---:|---:|
| μ = 0.06 | 24.68 | 19.74 | 793 / 1,547 |
| μ = 0.10 | 19.33 | 15.47 | 678 / 1,266 |
| μ = 0.14 | 15.46 | **12.37** | 593 / 1,059 |

For sliding on both contacts use gain g = tan(flank − atan μ) / tan(cone + atan μ). Friction extremes are simultaneous. The smallest possible new high-side pull for a fixed spring setting **only for the historical 10° cone, 45° flank, μ = 0.06…0.14, 80% retention and 12 kN floor** is 12 × g(0.06)/(0.8 × g(0.14)) = **23.94 kN**. If the permitted maximum is below this, changing spring count alone cannot work. With the trial springs, 43°, 45° and 47° assumed holder flanks give worn minima of 11.49, 12.37 and 13.29 kN and new maxima of 22.99, 24.68 and 26.47 kN. Treat all three angles as sensitivities. The original gripper has no proven reaction, pivot or return geometry.

- Trial stack uses 29 groups of 4 of the original assumed discs, 0.270 mm each on-tool, height 185.02 mm. Seat starts at z114 and pack at z127. Empty / on tool / open forces are 5.697 / 6.646 / 11.286 kN. Travel 6.2 mm from tool to open and 7.4 from empty includes 0.5 ejection. Peak s/h = 0.7443. The original 28×3 arrangement misses the worn minimum. The trial consumes the available spring space and increases rotating mass.
- For six equally loaded segments assume 6 and 4 mm² effective cone and holder patches. Resolve normal and sliding components at both interfaces. Trial root 6 wide × 3 thick with 2 mm lever gives 942–1,375 MPa nominal bending under flank normal load. **High risk**, actual section, joint, contact areas and allowable stresses open. Drawbar Ø8.4/3 gives 137 MPa tension on tool and a bounding 339 MPa compression at full piston stall if transmitted to the thin section. Buckling, local seat, threads and hook loads need defined constraints.
- **One trial actuator.** Effective hydraulic seal diameters 44/14 mm give 1,366.59 mm². 120 bar gives 16.40 kN. With 1.15 times open force and a further 1 kN drag/ejection budget, require 13.98 kN or 102.3 bar at the piston. That leaves 2.42 kN before unbudgeted losses. Provide 9.5 mm relative stroke for 1.5 running gap + 6.2 travel + 1 float + 0.8 reserve. From empty the gap is 0.3 and travel 7.4. Verify seal lands, axis alignment, actual ejection force, empty gap and reaction pick-up before accepting these dimensions. The supply must stay within the ceiling including transients.
- **Custom monitoring proposal only.** Ideal onset 48.63 bar. Needed delivered spring force 5,159 N. If a calibrated pressure reading can overstate available on-tool spring force by at most 300 N including the 0.1 mm sampling movement, use the lower bound g_min × (p_bar A / 10 − 300). Warn at or below **43.6 bar** (85% plus bias) and inhibit at or below **40.0 bar** (required force plus bias), rounded upward. Inhibit on missing, stale or implausible proof. This bound only holds for the tested gain range, available force until the next check and verified bias. Until demonstrated, require direct pull verification with measurement uncertainty and degradation allowance deducted, inhibit below 12 kN or above the approved maximum, and do not rely on the oil proxy. There is no approved pressure-only limit for the bought set.
- At 10 changes/h, 4,000 h/year for 5 years the example demand is 200,000 cycles. Each disc sees 1,424 / 1,662 / 2,822 N empty / tool / open. Using the baseline cubic and [disc geometry and edge stress equations](https://www.roymech.co.uk/Useful_Tables/Springs/Springs_disc.html) with the baseline K1 convention, plain discs and no flats gives tensile II 537 / 646 / 1,262 MPa and III 557 / 651 / 1,099 MPa. Compare the worst ranges to supplier fatigue curves and test the lubricated guided stack for set, breakage, friction and retained force. [SPIROL's deflection discussion, p.2](https://www.spirol.com/assets/files/dsc-wp-how-deflection-range-affects-the-performance-of-disc-springs-us.pdf#page=2) supports checking the high-deflection end. Achieved life is **open**. No S–N curve or actual cycle history is available.

## 3. Rear housing • clear the existing ram

[Envelope and stack](../scripts/spindle/layout.py) uses positive z toward the rear from the unchanged face, machine Z = z + 120 mm. No further ram wall or damper cuts. At Z461, 4 mm before the existing bore ends, reduce the lantern from Ø104 to Ø80. The uncut walls begin at y −51 and +42. The new radius 40 clears by 11 and 2 mm respectively. With Ø66 internal relief the wall is 7 mm, Ø60 actuator leaves 3 mm radial space. A Ø46/58 claw envelope lets the Ø44 piston pass with 1 mm nominal radial gap and starts after the encoder sleeve. Actual hook section, retention and motion remain open.

The revised lantern ends at Z497, 3 mm short of the damper. Ø30 union spans Z499…525 through the existing Ø40 opening with 5 mm radial allowance. The rear seat ends at Z425 and encoder centre is Z442. Keep the readhead below the step. The old drawbar sensor extending to x45 must be repackaged or mounted externally within the side space. Its reach and clearance are open. Spring cap to plug clearance is 2.78 mm at empty. Include growth, runout, tool access, union hoses, cables and tolerances before freezing. This resolves the specified rigid-envelope clash only.

## 4. Bearing space and mechanical calculations

### Packaging and motor evidence

| From face in mm | Calculation proposal |
|---|---|
| 0…46 | Retain face, mounting interface and nose space for lock redesign |
| 46…104 | Front centres 52.5, 67.5, 82.5, 97.5, three 2 mm spacer pairs |
| 104…113 | Front locknut, followed by 5 mm to jacket |
| 118…275 | Stator jacket, 4 mm nominal to rear flange |
| 279…286 | Rear housing flange |
| 286…312 | Rear centres 292, 306 with 2 mm spacer pair |
| 312…332 | Shorter encoder sleeve, shaft ends at 336 |

Allow six independent feeds. A trial Ø0.8 drilled gallery with two 0.6 mm side lands exactly fills 2 mm. This is a minimum envelope with no tolerance reserve. Stagger separate azimuths or feed outer rows through end pieces. No injector body, jet direction, bearing shoulder clearance, drainage or spacer stiffness is verified. Seek supplier feed drawings or bearings with integrated feed. A larger gap requires another axial stack and mode calculation.

Motor inputs remain labelled **catalogue, sister variant** for [6WR drawing, sheet 1](https://my.goagilix.com/assets/8e/94/8e944bf6-7866-465a-a60b-2de63c50e15c/Siemens_1FE10426WR301BA2_Full_Engineering_Drawing.pdf) and [6WR data sheet, p.1](https://my.goagilix.com/assets/f5/dc/f5dc7337-ff19-43e3-882e-b631a86389bd/Siemens_1FE10426WR301BA2_Specification_Sheet.pdf). In addition, the indexed [Siemens 1FE1042-6WN10-1BA0 stator drawing, p.1](https://my.goagilix.com/assets/d6/0e/d60e52fe-abcf-4706-bdb4-6a9317415d7b/Siemens_1FE10426WN101BA0_Full_Engineering_Drawing.pdf#page=1) corroborates the following for **that** 6WN version.

- Bore (Ø55.1) reference, core 100 ±1.5, length 157 ±0.4, housing Ø95 H7 cable end and Ø93 H7 other end, 0.03 runout to A–B. Six M4 holes 8 deep on Ø89. Coolant holes Ø12 maximum 90 apart, drains Ø5 maximum 124 apart. Retain the cable end as datum. If cables exit to rear, transform the axial dimensions accordingly. The calculation centres the 100 mm rotor proxy in the jacket, not an assembly alignment specification.
- The [6WN10-1BA0 sheet, p.1](https://my.goagilix.com/assets/3d/8e/3d8e03f5-5c82-4628-946c-79902c45467e/Siemens_1FE10426WN101BA0_Specification_Sheet.pdf#page=1) lists Ø44 rotor bore without sleeve, 0.6 kg rotor, 3.3 kg·cm² = 0.00033 kg·m², 4.0 kg stator and 4.6 kg total. Its **20 N·m maximum**, KTY84 sensing and 1,500 mm leads require reconciliation with simulator peak 22 N·m, Pt1000 expectation and 500 mm sister leads. Use 22 only as a higher mechanical demand. No change to controller.
- Ø54 × 100 on Ø44 as uniform steel gives 0.604 kg, consistent in mass only. The reference diameter difference implies 0.55 mm nominal radial gap if concentric. Actual OD, length, fit, eccentricity, electromagnetic gap limits and ordered suffix **open**. The 6 kg stator drawing label and 6.5 kg NC 61 claim conflict with the sheet. The calculation replaces the original filled-steel motor proxy with alternative total masses 4.6, 6.5 or 6.6 kg (6 plus rotor). The resulting mass range is a sensitivity, not a tolerance. The ledger also adjusts shaft, bearings, stack, spacers, housings and actuator. It excludes unresolved lock changes, cutouts and service hardware.

### Shaft and rotordynamics

[Beam and FE comparison](../scripts/spindle/shaft.py) includes the revised steps, a circular socket envelope, shaft bending, shear, distributed mass, rotary inertia, rotor and clamp masses, bearing rotating fractions, nut, tail and tool CG offset. It excludes rotor stiffening. Use projected 25° bearing springs, fixed housing nodes and equal front axial row stiffnesses. The rear floats axially. A 1 N perturbation gives the tangent at rest. At **1 kN** the linear compliance equivalent is 11.96 µm radial and 4.075 µm axial. Only **0.543 and 0.092 µm/kN** additional compliance remain to meet the targets. These are small-signal figures. At significant axial load the opposing contacts may unload.

| Tool case | First three stationary modes Hz | Backward / forward Hz at 15,000 rpm, nominal supports | Backward / forward 1× crossings rpm |
|---|---|---|---|
| Empty | 1,155 / 1,824 / 1,981 | 1,143 / 1,166 | 66,125 / 72,410 |
| Typical 0.9 kg, CG 45 mm out | 805 / 1,465 / 1,828 | 796 / 814 | 46,681 / 50,070 |
| Heavy **proxy** 2 kg, CG 90 mm out | 446 / 1,410 / 1,827 | 442 / 450 | 26,332 / 27,191 |

- Gyroscopic equation for each circular direction is (K − ω²M ± ΩωJ)q = 0. J includes polar inertia. Use 32 rest modes for the FE whirl solve, then set Ω = ω for synchronous intersections. Forward 1× is the primary imbalance comparison. The extrapolated crossings at frozen properties exceed the intended range. They are **not permissible operating speeds**. The highest tool mass, inertia, eccentricity and permissible speed are unknown. The heavy trial can meet 2× excitation below 15,000 rpm. Check actual cutter orders, forced response and measured modes.
- Independent continuous Timoshenko propagation uses span matrix exponentials with point spring, inertia and gyro jumps. Compare against two-node shear-flexible finite elements up to 3 mm long with consistent linear mass interpolation. Radial 83.631937 N/µm agrees within 0.0001%. Stationary transfer solutions 1,154.441 / 805.000 / 445.865 Hz differ from FE by 0.0082 / 0.0022 / 0.0004%. Largest first synchronous comparison difference 0.0083%. This checks numerics in the same one-dimensional idealisation. Local three-dimensional stresses remain unresolved.
- Varying the socket proxy from Ø21.4 to 25.4 gives radial 83.78 to 83.45 and axial 245.66 to 245.10. If running support tangents are 100 / 85 / 70% of nominal, the corresponding quasi-static face stiffnesses are 83.63 / 78.04 / 71.65 radial and 245.41 / 209.81 / 173.80 axial. The 70% heavy forward crossing falls to 25,854 rpm. Actual speed effects are **open**. The minima apply at rest only.

### Bearing loads, speed and life

[Row calculation](../scripts/spindle/bearings.py) uses the [SKF front](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=228) and [rear](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=218) ratings C/C₀ = 15.3/11.2 and 9.23/5.85 kN per row. Oil-air guides from the phase 1 sources give 23,040 and 41,600 rpm. Do not credit higher speed for spacers. The [preload A pair values, p.158](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=158) are 139 / 84 N. Applying each as an initial row force in the tandem model is an assumption. For an effective axial approach change −2 / 0 / +2 µm the Hertz surrogate gives front 34 / 139 / 285 and rear 15 / 84 / 184 N per row. The predicted front lift load is 786 N. Real installed preload requires matched-set, spacer, speed and temperature data.

| Illustrative time share | rpm | Fr / Fa at tool N | Arm mm | Peak individual radial reaction N | Highest equivalent row load N |
|---|---:|---:|---:|---:|---:|
| Mill 35% | 15,000 | 500 / 150 | 60 | 475 | 475 |
| Drill 20% | 6,000 | 100 / 1,000 | 80 | 110 | 480 |
| Skive 15% | 3,000 | 800 / 250 | 90 | 932 | 932 |
| Idle 30% | 12,000 | 0 / 0 | 0 | 0 | 121 |

Use reactions from the shaft with the 85% speed sensitivity interpolated from rest. For [SKF table 37, p.193](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=193) individual load factors, P = Fr below Fa/Fr = 0.68, otherwise 0.41Fr + 0.87Fa. P₀ = max(Fr, 0.5Fr + 0.38Fa). Use the [ISO 281 basic ball life form as published by SKF, p.91](https://cdn.skfmediahub.skf.com/api/public/0901d196802809de/pdf_preview_medium/0901d196802809de_pdf_preview_medium.pdf#page=91) with reciprocal hours Σ(time fraction × 60n × (P/C)³)/10⁶. Limit the interpretation to individual rows. With thrust reversed the front minimum shifts from 55,940 to 63,774 h. The rear minimum is 446,845 h. At 1.5× / 2× applied forces the governing estimates drop to 16,645 / 7,029 h. These numbers exclude locked static exposure, contamination, minimum loading, race misalignment, shock, unbalance and radial-to-axial induced loads.

**Failure risk.** At 1 kN drill thrust the two front loaded rows take 500 N axial each and their opponents unload in the surrogate. The scalar radial springs remain active, which may overstate stiffness. Check minimum load/skidding, operating preload and contact sharing with SKF before relying on life or stiffness. A guided rear cartridge needs a retained matched pair, positive anti-rotation, measured slide friction and travel for differential growth. No bearing rating for the assembled spindle is asserted.

### Fits and rotor transmission

[Fit study](../scripts/spindle/fits.py) combines open-ended Lamé compliance, free expansion of rotating annuli and thermal diameter change. Trial interference is diametral. For the rotor, hub and shaft use steel E = 210 GPa, ν = 0.30 and α = 11.5 µm/m·K. Warm trial rises are shaft 30 K, rotor 45 K, bearing rings 25 K and housing 15 K. Bearing inner radial sections 5 and 4 mm are sensitivity proxies. No manufacturer fit has been assigned.

| State | Rotor / front inner / rear inner effective interference µm | Rotor pressure MPa | Rotor torque N·m at μ = 0.06 | Ratio to 22 N·m |
|---|---|---:|---:|---:|
| Cold assembly, stopped | 25 / 6 / 5 | 16.13 | 294 | 13.38 |
| Cold at speed | 23.24 / 0.70 / 3.87 | 15.00 | 274 | 12.44 |
| Warm stopped | 17.41 / 9.45 / 7.30 | 11.23 | 205 | 9.32 |
| Warm at speed | 15.65 / 4.15 / 6.17 | 10.10 | 184 | 8.37 |

Torque = 2πμpR²L over the assumed full 100 mm. Halving contact length halves capacity. At warm speed with 10 / 15 / 25 / 35 µm initial interference the factors become **0.35** / 3.02 / 8.37 / 13.73. An estimated 10 µm trial slips. Predicted peak hub hoop in the 25 µm cases is 87.5 MPa. The 0.70 µm cold front remainder is particularly fragile. Ideal relative rises just to remove interference are 49.4 / 8.7 / 10.9 K, with no assembly clearance. These are not heating instructions. A nominal 20 µm sliding clearance on Ø62 falls to 12.87 µm warm if the sliding member follows the ring. Actual carrier diameter, outer fits, hot distortion, finish, magnetic rotor construction, permitted pressure and speed-dependent preload remain open.

### Shaft fatigue, hydraulics and joints

[Strength checks](../scripts/spindle/strength.py) reconstruct bending at every step and support from the radial reactions. A rotating shaft under a fixed transverse load sees reversing bending. The example duty contains 12.6 billion revolutions over 20,000 h including idle. Use M/Z with Z = π(D⁴−d⁴)/(32D). Estimated fatigue concentration factors 1.5 / 3 / 5 expose the effect of unspecified fillets and surface condition.

| Location | Nominal alternating MPa | Local sensitivity MPa |
|---|---:|---:|
| End of receiver z20.4 | 9.91 | 14.9 / 29.7 / 49.5 |
| Nose shoulder z24 | 9.83 | 14.7 / 29.5 / 49.2 |
| Front bearing shoulder z46 | 5.16 | 7.7 / 15.5 / 25.8 |
| Nut end z104 | 5.31 | 8.0 / 15.9 / 26.5 |
| **Bore opening and Ø44 step z114** | **12.51** | **18.8 / 37.5 / 62.6** |

At z114 the example peak torsion gives 1.60 MPa nominal shear. The mean-stress contributions include reaction to the drawbar, interference, speed, residual stress and temperature. A full-pull axial envelope there is 28 MPa, not a resolved load transfer. At the receiver, varying equivalent ID 21.4…25.4 shifts the middle local estimate 29.1…30.6 MPa. Polygon lobes, pin hole, thread roots, grinding damage and case depth could dominate. The separate locked 200 N·m and 44 N·m screen gives 23.4 MPa nominal equivalent stress at Ø46/25.2. Do not count locked bending as rotating cycles. Obtain corrected endurance and mean-stress data for the actual steel and process, local stress concentration and duty spectra before fatigue sign-off. Consider separating the coincident internal and external step at z114.

**120 bar maximum working pressure.** The sole higher calculation is an isolated, hypothetical **180 bar static proof load** (1.5× trial assumption required for the study). It supplies no operating force or margin. No test is authorised. Engineering review must set the applicable proof basis, isolation, pressure ratings, relief tolerances and test method. The thin lock region already raises concerns.

| Smooth-wall pressure model | Wall mm | At 120 bar MPa | At hypothetical proof MPa |
|---|---:|---:|---:|
| Release Ø44 in Ø60, closed-end equivalent | 8 | 45 | 67 |
| Lock R47 to R50.7, local ligament proxy, equivalent | 3.7 | 148 | 222 |
| Lock R47 to R57.5, continuous rim sensitivity, equivalent | 10.5 | 63 | 94 |
| Lock inner R33.5…36, external pressure, compressive hoop | 2.5 | −179 | −269 |

Using a **trial** equivalent stress ceiling 150 MPa gives minimum smooth external walls 1.70 / 2.72 mm for release and 3.64 / 5.81 mm for the lock at working / proof pressure. The 3.7 mm proxy to a nearby bolt clearance hole fails that proof screen. Neither proxy is the real locally ported chamber. Calculate the cover, seals, external-pressure stability, cross-drillings, bolt holes, shoulders, claw reaction and actual end-plate bending after the lock choice.

For the existing 16 M5 and 12 M8 patterns the script uses trial tensile areas 14 / 36 mm², initial clamps 4 / 10 kN, joint fraction 0.2 and friction 0.12. Actual thread areas and strengths are open. A separating-force envelope applies full pressure thrust to each joint separately, with 200 N·m bending at work. The cartridge normally closes its internal thrust locally. Maximum external demand per fastener is 2.62 / 3.51 kN working and 3.23 / 4.43 kN proof without cutting. Minimum residual preload at proof is 1.42 / 6.45 kN and calculated stress 332 / 302 MPa. Trial flange friction capacity 10.36 kN exceeds 2.69 kN demand. Thread stripping, head seating, fatigue, prying, assembly scatter and the phase 1 head clashes remain open. The M4 jacket fixings need the actual jacket differential pressure and retention load. They are not part of the lock pressure joint.

### Heat balance and services

[Heat and flow calculation](../scripts/spindle/thermal.py) uses the [Siemens 6WN losses at rated and maximum speed, p.67](https://cache.industry.siemens.com/dl/files/294/109771294/att_1001473/v1/1FE1_config_man_0919_en-US.pdf#page=67) of 1,400 W as a reference. A full-speed trial with front / rear drag 0.06 / 0.04 N·m **per bearing** adds 377 / 126 W from torque × angular speed.

- If all 1.903 kW reaches water, the heat-capacity minimum for a 5 K rise is **5.46 L/min**. The existing 8 L/min gives 3.41 K bulk rise. A separate 90–97% efficiency sweep at 14.4 kW gives 2.72–6.04 L/min including the same bearing losses. The bulk heat balance cannot verify wall temperatures, transient duty, coolant pressure drop, flow division or the Siemens minimum. Confirm water quality, available pressure and trip thresholds.
- At the trial temperatures the shaft from front support mean to tool grows **25.9 µm toward the tool**. Subtracting housing growth to the flange gives 20.9 µm relative displacement. Differential growth between supports is 38.6 µm. Add assembly tolerance, housing deformation and transient gradients to rear travel. Temperature rises are independent scenarios, not results of the bulk heat balance.
- [SKF oil-air guideline, p.118](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=118) gives 1.3 times mean diameter in mm³/h per angular-contact row. Front 94.25 each, rear 66.30 each, **0.510 mL/h total**. [SKF transport guidance, p.60](https://cdn.skfmediahub.skf.com/api/public/0901d19680212df3/pdf_preview_medium/951-170-004-EN_pdf_preview_medium.pdf#page=60) for six 2.3 mm ID transport lines suggests **100–150 normal L/min total**. This is a transport-line estimate, not proof of flow through the proposed outlets. A seal-air scenario πDgv for Ø76, gap 0.1 and outward velocity 10 m/s gives 14.3 local L/min. Actual labyrinth, losses, air condition and chip exclusion tests remain open.
- Validate independent oil delivery to each row, sealing pressure, drain condition and water flow. Establish the coast-down supply and inhibit criteria before commissioning. Loss of coolant, oil-air, release or lock pressure needs a risk-assessed response. No changes to the existing control logic are included.

### Verification record

Two successive runs of the calculation suite took about two seconds each and produced identical 154-line outputs under Python 3.14.7, NumPy 2.5.3 and SciPy 1.18.1 with one OpenBLAS thread. An independent series/parallel axial spring reduction gives 245.405272 N/µm, matching the FE result. At the rounded 40.0 bar inhibit boundary the assumed lower bound is 12,016.8 N. An ideal 80% worn reading is only 38.91 bar, so some still-acceptable stacks could be inhibited by design. Neither the positive bias bound nor the actual friction range is established. The scripts assert equilibrium, consistency, expected failures and repeatable numerical comparisons. They cannot qualify hardware.

## Recommendation before CAD

1. **Mechanical and controls leads** should reject the unbalanced bridge and calculate the opposed reaction path, torque guide, tilt stiffness, net bearing force and pressure-loss behaviour within the nose envelope. Require practical clearance and measured engagement.
2. **Tooling suppliers** must establish a compatible PSC-32 set and the minimum of the permissible upper pulls across all approved holders. Require guaranteed ≥12 kN through wear and worst friction, supported maximum pull, ejection and monitoring data. Obtain controlled ISO 26623 geometry. The custom trial is a feasibility bound, not the selected clamp.
3. **SKF, Siemens and the machine owner** should close operating preload, lift and minimum load, actual service spectrum, heavy-tool inertia, motor variant, fit, temperature limits and spacer/nozzle geometry. Validate the very small remaining rest compliance budget including the mounted housing.
4. **Structural, fluid-power and test engineers** should close shock, fatigue, pressure wall and joint limits, actual assembly mass, sensor packaging, service losses and qualification tests. Retain the uncut ram, unchanged mounting centres, face and working-pressure ceiling.

**Phase 2 stops here. No CAD has been started.** The following phase 1 document is retained as history. Its original targets, provisional catalogue gaps and proposed next actions are superseded where this review differs.

---

# miniOS milling spindle • Phase 1 review

**Design study. Not released for manufacture.** The spindle has never been built. Hold the concept for calculation and test. The immediate decisions are how to guarantee retention, where the lock reaction goes and how to fit a lubricated bearing set and rear actuator inside the existing ram. No CAD, source, generated page or controller change is proposed for implementation in this phase.

Reviewed at `84b323f50aadabdd6f4a31047e97b3c1dbc502c4` with the supplied working-tree brief. References S are line numbers in [mill_spindle.py](../scripts/mill_spindle.py), P in [mill_plates.py](../scripts/mill_plates.py), F in [mill_structure.py](../scripts/mill_structure.py), D in [STRUCTURE.md](STRUCTURE.md#the-spindle). Requirements come from SPINDLE_BRIEF.md lines 24–52. The [repository rules](../CLAUDE.md) govern integration. All axial coordinates below are in mm from the face towards the motor unless marked machine Z. Machine Z = 120 + z.

## Decision summary

| Measure | Existing claim | Independent check and disposition |
|---|---|---|
| Radial face stiffness, stopped | 85 N/µm | **84.70634** on ideal supports. Misses the literal floor by 0.294 before housing compliance. |
| Axial face stiffness, stopped | 255 N/µm | 255.30 for the bearing set alone. Even a favourable series check gives about **248.09** at the face under the stated assumptions. |
| First critical speed | 827 Hz cited against 250 Hz running | **Open.** 827.44 Hz is a stationary natural frequency. No rotating critical speed was calculated. |
| Bearing life | None | **Open** for both sets. No duty spectrum or applied bearing load history. |
| Pull | 15 kN, range 12–19 | Selected setting predicts **12.029–19.200 kN** new. At 80% spring force the low end becomes **9.623 kN**. Retention unproven. |
| Lock safety | 2.89 | Gross force divided by one ideal interface demand. Both contacts, load split and net pressure margin remain **open**. |
| Mass with tool | About 22 kg | Published model 22.845 kg, independent triangle sum 22.688 kg. Both use steel-filled envelopes. Actual mass **open**. |
| Length | 332 mm | Shaft 332, through rear union 401. Rear housing extension clashes with ram. |

These are checks on the existing concept. No new design has been sized. Treat the stiffness limits as unrounded minima at the face relative to the mounted housing, with the lock up. Confirm datum, load range and fixture compliance before acceptance.

## Baseline before changes

Ran `python scripts/mill_spindle.py` without page output, Python 3.14.7, NumPy 2.5.3, exit 0. Script SHA-256 `7cbde9af615edad76e9ab72ce79efb82a7414ee81d5b97cb19421b335e41da58`.

```text
bearings: 4 x SKF 71912 ACE/HCP4A in front, 2 x 71908 ACE/HCP4A behind; speed factor 1.09 million mm/min at 15000 rpm
  the front set in preload A: 14720 rpm with grease, 23040 with oil-air
  one of them sideways: 147 and 100 N/um; the front set along the axis: 255 N/um
motor: Siemens 1FE1042-6WN, 11 Nm all day and 14 for 40 % of the time, 14.4 kW from 12500 rpm on
shaft: 332 mm; stiffness at the face, sideways: 85 N/um
natural frequencies with a tool: 827, 1583, 1993 Hz; it turns at 250 Hz
lock: 34.4 kN at 120 bar; 2000 N of cutting force needs 11.9 kN (0.7 against the teeth climbing, 11.2 against tilting): safety 2.89
clamp: 5.2 kN from 28 groups of 3 disc springs, 136 mm long, become 15.0 kN on the tool, 12.0 to 19.1 with friction from 0.14 to 0.06; 10.2 kN to release, 846 mm2 at 120 bar
```

The default rerun matched the printed baseline and all 24 figure fields in [sim_spindle.js](sim_spindle.js#L3) exactly. An additional strict comparison with `OPENBLAS_NUM_THREADS=1` returned `AssertionError`. Only `k_face` (84.70633591818792 versus 84.70633591820521) and `hz` differed, by at most 0.000013 Hz for the frequencies. The printed baseline was unchanged. Pin the numerical environment for deterministic exports and check engineering results separately against documented tolerances.

## Requirements and input register

Each row records a related set of inputs in the order shown. Dimensions are mm unless stated. **R** marks a fixed project requirement or target, distinct from evidence about hardware. For the five evidence statuses, `estimate` includes concept choices and simulator settings, `calculated` denotes a derived quantity, and `open` includes every unverified standard, catalogue or installation claim. Numbers in open rows identify the baseline assumption only. No standard has been used as a dimensional authority. Supplier links below identify public evidence by PDF page or named HTML section. Unknown issues, pages, tolerances and order codes stay open.

| Input | Value and unit | Origin | Status |
|---|---|---|---|
| R1 duty | Mill, drill and gear skive at up to 15,000 rpm. Stationary turning | Brief 28–29, S27 | R |
| R2 tool | Capto C3 / PSC 32, ISO 26623 requested, through coolant. Swing arm. Spring retention without power or oil. Hydraulic release 120 bar | Brief 30–32 | R |
| R3 pull | Aim 15,000 N, minimum 12,000 N, replace springs at limit | Brief 31, S30 | R |
| R4 turning | 2,000 N, 100 axial and 22 eccentric from coupling, 22.5° increments | Brief 33, S31–32 | R |
| R5 stiffness at rest | Radial ≥85 and axial ≥255 N/µm at face | Brief 34 | R |
| R6 interfaces | Ø106 housing inside ram, preserve flange, 12 M8 and face. Target about 22 kg with tool | Brief 35–36 | R |
| Machine datums | Face Z120 relative to T1 tip, flange x ±74, y −66…62, Z156…166. M8 centres x ±66.5 at y −45, −15, 15, 41 and x ±28 at y −58.5, 57 | S26,41,218–223, F148, [tool zero](sim_tools.js#L32) | R6 |
| Ram | Half width 74, front and side 15, back 20, radius 53 cut Z165…465, front pocket width 30 to y −53.5, damper Z500 with Ø40 passage | P73,507–526,975–979, F56–59 | estimate |
| Steel model | E 210,000 and G 81,000 N/mm², density 7.85×10⁻⁹ t/mm³ = 7,850 kg/m³, shear factor 0.55 | S28,88–96,113, P71 | estimate |
| Shaft length/OD/ID | 24/46/19, 6/76/19, 16/66/19, 52/60/16, 10/56/16, 166/44/28.5, 8/42/28.5, 26/40/28.5, 24/40/28.5 | S35 | estimate |
| Shaft details | Case hardening, G1, round 65 stock, M56×1.5 nut Ø72×9, M30×1.5 plug Ø28.4/16×12. Actual material, case, balance, threads and fits unresolved | S200–201,229,259 | open |
| Bearings as proposed | 4 × 71912 ACE/HCP4A 60×85×13 QBC at 52.5, 65.5, 78.5, 91.5. 2 × 71908 ACE/HCP4A 40×62×12 DB at 288, 300. Both preload A, 25°, oil-air | S38,227–234, brief 40–41 | estimate |
| Static pair inputs | Steel A, 71912 = 115, 71909 = 85, 71908 = 78 N/µm. Hybrid multiplier 1.11 and QBC multiplier 2 | S44–46, [SKF table 29a, PDF p.180](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=180), [table 26, PDF p.175](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=175) | catalogue, static guidance only |
| Rear substitution | 71909 × 0.92 for stiffness, 30,000/47,000 rpm grease/oil-air for speeds | S44–46,56,157 | estimate, wrong speed row for assembly |
| Single bearing guides | Front 23,000/36,000 rpm, 0.16 kg. Rear 34,000/52,000 rpm, 0.088 kg. Set factors 0.64 QBC A and 0.80 DB A | [SKF front, PDF p.40](https://cdn.skfmediahub.skf.com/api/public/0901d19680277795/pdf_preview_medium/0901d19680277795_pdf_preview_medium.pdf#page=40), [rear, PDF p.38](https://cdn.skfmediahub.skf.com/api/public/0901d19680277795/pdf_preview_medium/SuPB_ACBB_High_speed_E_design_10112_6_EN_pdf_preview_medium.pdf#page=38), [table 39, PDF p.194](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/Super-precision_bearings_catalogue_-_13383_2_EN_pdf_preview_medium.pdf#page=194) | catalogue, installed limits open |
| Motor speed and torque comparison | 1FE1042-6WN□0 rated/max 12,500/18,000 rpm. 1FE1042-6WR□0 rated/max 10,000/15,000 rpm. Both 11/14/16 N·m at S1/S6-40%/S6-25% | [Siemens SIMOTICS M-1FE1 configuration manual, 09/2019, PDF p.130](https://cache.industry.siemens.com/dl/files/294/109771294/att_1001473/v1/1FE1_config_man_0919_en-US.pdf#page=130), S39–40 | catalogue, installed operating envelope open |
| Motor candidate | Siemens 1FE1042-6WN incomplete code. 0.00033 kg·m², 6.5 kg for motor, winding sensors ×2 | S39–40,231, [D360–362 manual and NC 61 links](STRUCTURE.md#L360), exact matched assembly open | open |
| Motor envelopes | z112…269, Ø85 stator, Ø95 jacket, Ø44 rotor seat, 0.5 radial gap, 150 assumed rotor length, 6 inset each end in parts, housing z107…275. 95 H7, 8 L/min claimed | S39,88–90,224–232, supplier pages open | open |
| Supplied stator only | Siemens `1FE1042-6WR30-1B_2`, 6 kg, 157 ±0.4 overall, 100 ±1.5 core length, (Ø55.1) reference bore, free cables 500 | User-supplied Siemens stator sheet, print date 26 Jan 2018, zones A–C and title block F, referred to as M1 below | catalogue for depicted stator only |
| M1 end interfaces | Ø95 g7 cable end, Ø93 g7 opposite end. Mating housing Ø95 H7 stepping to Ø93 H7 at 135 from cable-side jacket face. Runout callouts 0.03 to common bearing-seat datum A–B | M1 axial section and interface detail, zones A–C and D–F | catalogue for depicted stator only |
| M1 fastening and services | Six M4 tapped holes 8 deep on Ø89 ±0.25 pitch circle. Coolant connection Ø12 maximum, drain Ø5 maximum. O-ring seals included | M1 end view, interface notes and delivery note, zones A–C and D–E | catalogue for depicted stator only |
| Applicability to 6WN | Matching stator and rotor article numbers, interchangeability of housing, alignment marks, full tolerances, rotor OD and seat, allowable installed air gap and cooling limits | Siemens matched drawings or written cross-reference required. M1 is a different winding designation | open |
| Beam and polar proxies | Nominal 6 mesh pitch, 4 decimals. Added internals 0.55 kg, tail 0.35 kg, tool 0.9 kg at −45 with inertia multiplier 1.3. Polar proxy 0.7 kg at solid radius 12 | S87–97,104–130 | estimate |
| Lock | 48 teeth, 60° included, shaft radii 33.5…38, housing 38.5…43, oil radii 36…47, ring height 8.5, collar z30, lift 2.2 by 8 springs, pressure 120 bar | S29,59–62,142–146,207–216 | estimate |
| Nose and housings | Nose Ø100/115 z24…36, 16 M5 on radius 53.4, 8 nozzles. Cover Ø98. Rear flange ID52 z275…282, housing ID62 to 310, lantern Ø104/88 to 373, union Ø30/6 z375…401 | S207–226,265–269 | estimate |
| Disc data | OD28, ID14.2, thickness 1.5, free cone height 0.65. DIN 2093/2092 cited in S63,79,244. Part, edition, force bands, stresses and life unknown | S63,78–83,244, supplier and standard pages open | open |
| Disc calculation | E 206,000 N/mm², ν 0.30, 3 parallel, 0.001 increment, 78% cone limit, 1.15 release allowance, seat z108…134 | S64,83,147–154,239–245 | estimate |
| Gripper | 6 segments, cone 10°, flank 45°, μ 0.06/0.10/0.14, head z10.7, radii 6.6→4.2, rod radii 4.2/7, coolant radius 1.5, flange radius 13 | S67–69,248–257 | estimate |
| Motion and release | From released 6.2 on tool, 7.4 empty, ejection 0.5. Piston radii 6/20 z345…357, cylinder radii 20/26, gap 1.5, float 1, claws z328…344 | S68–69,258–264, [state offsets](spindle.js#L24) | estimate |
| Receiver assumptions | Width 22 at 2.3, taper 1:20, lobe 0.7, 48 samples. Mouth Ø25.2, pin radius 1 at z16.5. Quoted 13–20 kN guide unverified | S11–13,162–186, [holder](sim_tools.js#L22), D372–375, ISO 26623 and maker pages open | open |
| Encoder assumptions | RESOLUTE, RESA30-75A Ø75/55×10, 15° sleeve Ø55/40×22, 6 M3 on Ø65, 3 µm centring, BiSS-C 26 bit to EL5042. 25,000 rpm and ±9.5 arcsec quoted | S235–237, D343–344, [Renishaw reading speed and typical accuracy, PDF p.9](https://www.renishaw.com/resourcecentre/download/%28e35769e7ec5140a99f46be0f9595183f%29?userLanguage=en#page=9), mechanical installation page open | open for installed system |
| Sensors | Pt1000 at front z79, rear z294 and winding, front vibration z58 (10 kHz label), drawbar 0.01 resolution, release oil, lock up/down | Brief 50–52, S217,231,262,270–272 | estimate |
| Controller settings | 16 orientations, M6 at 45°, longest 185. Bearing 60/70 °C, winding 150/160 °C, vibration 2.8/4.5 mm/s, 6.2 ±0.3, release reference 62.5 bar, weak 80% | [toolpods](../hal/wasm/toolpods.tsv#L36), [topology](../hal/wasm/topology.tsv#L38), [generator](../scripts/wasm_tools.js#L35) | estimate for design, current software settings |
| Simulator assumptions | Tool polar allowance 0.0003 kg·m², peak 22 N·m. Release onset 61.5 bar, full-open pressure tends to 140 bar, travel time 150 ms. Release oil graphic radii 7/20 | [LOADS and clamp](../hal/wasm/sim.cpp#L190), [pressure model](../hal/wasm/sim.cpp#L334), [graphic](spindle.js#L60) | estimate |
| Monitoring logic | Lock position window ±0.3°, 2 s timeout. Empty trip after 10 ticks. Oil sampled after 0.10 mm motion | [Lock](../machine/spindlelock.cpp#L18), [changer](../machine/toolchanger.cpp#L34), [health](../machine/spindlehealth.cpp#L22) | estimate for design, current software settings |
| Missing inputs | Load vectors and duty by mode, peak transients, allowable deflections, life and reliability, clamp cycles, tool masses/CG/inertias, service conditions, pressure bounds and proof basis, material allowables, fits, flow and safety requirements | Brief 54–70, risks below | open |
| Derived inputs | Pressure 12 N/mm², spin 250 Hz, shaft 332, front mean diameter 72.5, lock mean radii 35.75/40.75, spring count and stiffness below | R1–R4 and dimensions above | calculated |

## Independent calculation audit

The checks used separate numerical work in memory, reading the listed inputs and existing page data. No model geometry was generated. Arithmetic agreement only establishes what follows from those inputs.

### Bearings, stiffness and frequencies • S42–56,100–135,156–157

- SKF uses QBC for two tandem groups opposed back-to-back and DB for a back-to-back pair. Resolve the brief's “face to face” wording. Touching side faces say nothing about contact direction. The six scalar springs cannot distinguish orientations. See [SKF designation system, matched sets](https://www.skf.com/group/products/super-precision-bearings/angular-contact-ball-bearings/designation-system).
- Mean diameter × speed is 72.5 × 15,000 = 1.0875 million mm/min front and 51 × 15,000 = 0.765 million rear. The hard-coded 72.5 happens to agree. The front speed products 14,720 and 23,040 rpm check. Grease falls short by 280 rpm under these assumptions. **Wrong bearing in the rear speed result.** Iterating the dictionary returns 24,000/37,600 rpm for 71909. The 71908 catalogue row and same DB factor give 27,200/41,600 rpm for comparison only. Preload, fits, lubrication, heat and installed operating limits remain open.
- Independently projected equal contact springs around a full circle. Mean squared radial projection is cos²(25°)/2 and axial is sin²(25°). Dividing pair axial stiffness by two before projection gives 146.7627 and 99.7986 N/µm per bearing using the script inputs. The rear proxy amounts to 78.2 N/µm per steel pair. Using the 78 entry in SKF table 29a instead gives 99.5434 per rear bearing and 84.6997 at the face with all else fixed. Neither projection includes contact-centre offsets, angular stiffness, preload loss or housing compliance.
- **Axial result is misidentified.** Two equivalent pairs in parallel give 2 × 115 × 1.11 = 255.30 N/µm. With a floating rear, even the first 46 mm must compress. From the first three uncut annuli, Σ L/(EA) = 0.000113914 µm/N. In series, 1/(1/255.3 + 0.000113914) = 248.085 N/µm. This favourable screen omits the socket and all joint compliance. It assumes the set rate holds and no other axial path. An assembled face test is still needed.
- Rebuilt the 63-station, 126-unknown beam from end flexibility. For tip shear and couple use diagonal terms L/(0.55 GA) + L³/(3EI) and L/(EI), cross term L²/(2EI). Remove rigid translation and rotation, then invert that two-by-two compliance. Integrate the cubic displacement basis with four Gauss points per span for mass. Use tonnes with N, mm and seconds. The offset tool contributes kinetic energy from lateral velocity at y − 45θ plus centroid inertia 0.00054675 kg·m². The sign and 1.3 multiplier are consistent with that assumption. A unit face load and symmetric generalized eigensolve reproduce 84.706336 N/µm and 827.4432, 1,582.8959, 1,993.1215 Hz.
- Second check without elements. Propagate displacement y, rotation θ, shear V and moment B by the matrix exponential of y′ = θ + V/(0.55 GA), θ′ = B/(EI), V′ = −ρAω²y, B′ = −V. Add spring jumps +ky and end inertial reactions. For free vibration bracket zeros of the free-tail force/moment determinant in 10 Hz intervals and refine. Same loaded spans give 84.706336 and **827.4415, 1,582.8421, 1,993.0975 Hz**. Largest difference 0.054 Hz.
- **Mass placement error.** S116 selects elements by midpoint. The multiplier 2.044303 covers z113.9286…268.0714, missing 0.02067 kg of the intended 1.13594 kg addition. Putting the same line density across 112…269 gives 827.1742, 1,580.3305, 1,991.5606 Hz by propagation. Insert actual mass boundaries. S105 has a redundant branch but gives the right stations here.
- Stiffness includes shear flexibility. The cubic translational mass omits distributed cross-section rotary inertia. S134 discards imaginary parts without a residual check. The frequency ratio to 1× spin is 3.31 for the first mode. It cannot exclude whirl, tooth-pass or structural resonances. Check forward and backward modes versus rpm, tool extremes, changing bearing properties, unbalance response and the measured support. No life, full-speed stiffness or critical-speed margin follows from this calculation.

### Motor, rotating inertia and mass • S35–40,86–97,116–130,156,224–237

**Drawing check added after the baseline.** M1 identifies the 6WR stator. Keep 6WN as the baseline pending a selection decision. The Siemens speed table above puts 15,000 rpm at the listed maximum for 6WR. At its 10,000 rpm rated point and 11 N·m, power is 11.52 kW. The 6WN rated point of 14.40 kW cannot be transferred to 6WR. Neither point gives available power at the requested speed by itself.

S231 builds a bore of 2 × (25.3455 + 0.5) = Ø51.691 mm. M1's parenthesised Ø55.1 differs by 3.409 mm on diameter. This comparison cannot establish an air gap. The Ø83 callout is a separate feature from that bore. The single Ø95 housing bore in S224 would omit M1's Ø93 end support, leaving 1 mm nominal radial clearance there. If M1 applies, the stepped bore, port locations, drain paths, screw access and insertion direction must follow its cable-end datum. The nominal lengths check independently as 30 + 100 + 27 = 157 and 135 + 22 = 157. Confirm the installation orientation before assigning spindle coordinates. Keep M1's stator-only mass separate from the combined mass in S40. No supplier image is stored in this public tree.

At 12,500 rpm, 11 × 2π × 12,500 / 60 gives 14.39897 kW. S156's rounded divisor gives 14.39941. This supports one point. Constant power to 15,000 would mean 9.167 N·m there. The torque curve, burst intervals, cooling and drive limits are open. The 16 N·m entry is unused by the calculation.

For each annulus use mass = density × volume and polar inertia = mass × (OD² + ID²)/8 with diameters in metres. Solving for a uniform 150 mm rotor on Ø44 gives R25.3455 and 0.58594 kg. **Three lengths disagree.** S232 uses 145, yielding 0.56641 kg and 0.000319 kg·m² for the same material. The beam nominally spreads it over 157. Inertia alone cannot determine the rotor OD, stator ID, air gap, sleeve or shrink interference.

| S93–97 contribution | Independent kg·m² | Limitation |
|---|---:|---|
| Plain stepped shaft, 3.54362 kg | 0.001541905 | Full annuli ignore receiver and details |
| Ring, sleeve and third annulus | 0.000336334 | Third term Ø52/40×14 differs from claws Ø52/40.4×16 |
| Motor | 0.000330000 | Assumed input |
| Solid internal proxy | 0.000050400 | No item-by-item rotating inventory |
| Total without tool | **0.002258639** | With simulator tool allowance 0.0003, rounds to 0.0026 in [LOADS](../hal/wasm/sim.cpp#L190) |

Ring and sleeve alone give 0.35358 kg before the drawbar end. The stack and drawbar total about 0.74 kg in the existing mesh versus the 0.55 kg distributed allowance. Reconcile allocation among the tail, shaft and internals, including nut, plug, bearing inner rings and claws. Tool polar inertia and transverse inertia serve different purposes.

P149–150 uses steel density for every envelope. F147–150 adds 0.9 kg for a tool and smears the total over a tube and nose. The [published parts data](sim_parts.js#L6) give 22.84451 kg with tool. Summing signed tetrahedra, Σ det(a,b,c)/6, over the 137 existing spindle meshes at 0.1 mm resolution gives 21.78816 kg before tool, 0.15635 kg below the corresponding solid estimate. Faceting and coordinate rounding limit this check. Replacing only the six filled bearing annuli in the solid estimate with the cited catalogue masses would give 22.1663 kg. The script's 6.5 kg motor entry is unused. Steel rotor, stator and jacket envelopes give 0.566, 4.407 and 1.742 kg respectively. Clarify jacket inclusion and obtain actual masses and centres before changing the damper or claiming a mass target.

### Clamp and release • S63–83,147–159,238–264

Resolving the two sliding contacts, let a = tan(10°). For a 45° flank the ideal forward gain is (1−μ)(1−aμ)/[(1+μ)(a+μ)]. This checks S75 for the assumed slip directions. It assumes equal friction at both contacts, equal segment loading and frictionless support elsewhere. The reverse and breakaway forces remain open.

| μ | Gain | S158 pull, kN | Selected stack pull, kN | At 80% force, kN |
|---:|---:|---:|---:|---:|
| 0.06 | 3.71270 | 19.1461 | 19.2000 | 15.3600 |
| 0.10 | 2.90871 | 15.0000 | 15.0423 | 12.0338 |
| 0.14 | 2.32596 | 11.9948 | 12.0286 | **9.6229** |

- Checked the disc law as a dimensional cubic. With outer D, inner d, thickness t and height h, take b = π[(D+d)/(D−d) − 2/ln(D/d)]/(D−d)². Single-disc force is 4Etb[(t²+h²)s − 1.5hs² + 0.5s³]/(1−ν²). This reproduces K1 = 0.688511 and verifies the algebra only. Qualification to a disc standard, production scatter, guidance, set and life are open. [SPIROL's disc stack guidance](https://www.spirol.com/product/disc-springs/) discusses parallel-stack friction on loading and unloading.
- **Target used as achieved force.** Solving the cubic for 15,000/2.90871 = 5,156.93 N gives s = 0.280142. S149–150 steps to 0.281, which gives 1,723.82 N per disc and 5,171.45 N total. S158 reports the target instead. The printed low value hides a 5.21 N shortfall in the target calculation. The selected ideal stack clears 12 kN by just 28.58 N at μ = 0.14. That case needs 5,159.16 N, about 99.76% of the selected new force. **The 80% warning cannot guarantee the floor.** Also obtain the allowed maximum pull.
- With 0.507 maximum deflection, 6.2/(0.507−0.281) rounds up to 28 series groups of 3, or 84 discs. Free height 144.200, on tool 136.332, empty 137.532, released 130.132. Empty s = 0.238143 gives 4.438 kN. Actual released s = 0.502429 gives 8.757 kN. Applying 1.15 gives 10.070 kN and 839.19 mm². At the chosen limit S154 gives 8.828 × 1.15 = **10.152 kN**, hence 846.03 mm². This is a conservative endpoint choice within that model. The allowance has no demonstrated basis for ejection, stiction, seal and spring losses. The search needs an infeasible-input guard if required force cannot be reached below the limit.
- **Three area interpretations.** At 120 bar the ideal area requirement above is distinct from the part annulus π(20²−6²) = 1,143.54 mm² (13.722 kN) and [page oil band](spindle.js#L60) π(20²−7²) = 1,102.70 mm² (13.232 kN). Sealing diameters are absent. For the selected stack the three areas respectively imply 61.13, 45.22 and 46.90 bar at onset, or 61.84, 45.75 and 47.45 after 0.1 mm, ignoring losses. Resolve the actual wet area, backpressure, float travel and instrumentation before setting thresholds.
- **Stroke inconsistency.** The illustrated piston must move 1.5 + 6.2 = 7.7 mm from home even though S263 labels it 7.4. Empty adds 1.2 to drawbar height, leaving only 0.3 nominal rotating gap. Account separately for cylinder float. The cone length is 13.611 and theoretical radial change is 1.093 over 6.2, or 1.005 before the final 0.5. A translating segment retracted by the page's 1 mm would put its rear inner radius at 3.3 against the 4.2 stem. The 0.21 outward empty shift follows 1.2 tan(10°). Define a real pivot, retention and reaction path.
- **Envelope gaps invalidate force transfer as drawn.** S253 makes square outer steps, lacks the 45° flank and leaves 0.1 radial cone clearance. The gripper has no defined axial anchor. The 1.4-thick display washers differ from t = 1.5. The upper flange starts at stack top +0.2 and the washer envelopes stop below that top. The claw bore clears the shaft by 0.2 radially and no hooks are formed. The claim that release bypasses the bearings needs a load path and measured residual thrust.

### Turning lock • S57–62,140–146,157–158,207–217

A tangential 2,000 N at both stated offsets gives 44 N·m torque and 200 N·m bending about the specified coupling. Confirm the reference plane and other force components. The two tracks have mean radii 35.75 and 40.75. Pitch is 360/48 = 7.5°, three pitches per control step and six for 45°. Arc pitches are 4.680 and 5.334 mm.

For a narrow continuous ring with load per angle c + b cos θ, incipient lift has c = |b|. Integrating gives F = 2πc and M = πbr, hence 2M/r. The inner tangential load is 1,230.77 N. A frictionless 30° half-angle gives separation 710.58 N. Tilt needs 11,188.81 N under that idealisation. Pressure on circumference at mean radius 41.5 times width 11 gives 2,868.27 mm², or 34,419.29 N gross. Thus 34,419.29/11,899.40 = **2.8925** checks arithmetically.

**This ratio overstates what has been proved.** The same torque crosses a second interface with 1,079.75 N tangential and 623.40 N separating under the same assumptions. If that track also transfers the full moment, its own ideal tilt term is 9,815.95 N. The piston thrust must be shared. Neither its division nor the moment carried by the bearings follows from these scalar terms. Shaft-side clamping itself needs an axial reaction. Include return springs, seals, pressure decay, individual tooth errors, net engaged depth, side force, joint deformation and mounting bolts. No proof of bearing bypass, no-lift margin, contact stress or reliable disengagement at 2.2 lift exists.

## Interface and controls audit

### Envelope, parts and output • S162–312

These are dimensional checks against existing source and page data, without a new CAD or swept-volume test.

| Location | Finding |
|---|---|
| Receiver S162–186 | The support function r and derivative r′ = 2.1 sin(3(a−π/2)) give the same continuous curve as [PSC.lobes](sim_tools.js#L24). Opposite support distances sum to 22 at the gauge and fall by 1/20 per mm. At gauge, extrema are 10.3 and 11.7. The 48 straight chords deviate by up to 0.0352 mm at half-steps. Loft z0.4…18.6 overlaps the mouth to 0.5 and relief from 18.4. The browser uses a lead to 1 and 96 samples. The original Ø19 bore already removes the centreline tip of the proposed pin down to radius 9.5 versus intended 9.4. No verified mating clearance, key recess, face contact or standard conformity. |
| Shaft S35,195–201 | Cumulative ends 24, 30, 46, 98, 108, 274, 282, 308, 332. **Round 65 cannot yield Ø76 or Ø66.** Parts metadata says 60×60. Nominal walls at the mouth, rotor and rear are 10.4, 7.75 and 5.75 before threads and reliefs. Check local transitions, keying and fatigue. The Ø28.4 plug envelope cannot represent its stated Ø30 external thread. |
| Bearings and assembly S207–236 | Four front widths exactly fill 46…98. Pairs behind fill 282…306. No inter-row space. Lock ring Ø66.4 can nominally pass Ø66 from behind, leaving only 0.2 radial. Front nut ends at 107 before motor start 112. Rotor and rear bearing nominal diameters clear earlier assembly steps from behind, subject to the unknown fits. No practical nut access, spacer, outer-ring retention, rear anti-rotation, sliding preload or expansion stroke is demonstrated. |
| Nose and flange S207–223 | Ring and chamber both use radius 47, inner guide and piston both 36. No running/seal specification. Only one lock switch is present, embedded in uncut nose material. Nose has 16 clearance holes but mating threads and fasteners are absent. **All 12 M8 heads Ø13 occupy z36…40 within a flange having only Ø9 holes.** Shanks run 26 despite the ×30 label. At y57 the head extends to 63.5 past edge 62. Ram threads are absent. Keep centres fixed and resolve bearing area, access and head form. |
| Ram P507–526, S235–269 | Ø106 in a nominal Ø106 bore has no defined fit. The Ø104 lantern spans machine Z430…493. Above Z465 the back plate resumes at y42. At Z485 the lantern extends to y52, **10 mm into the back wall**. The front plate resumes at y−51, giving 1 mm overlap too. The readhead reaches x54 at Z431…447, outside the nominal radius 53 but above the last seat (ends Z425) and inside the side wall at x59. Check insertion separately. Union Z495…521 nominally passes the damper through Ø40 with Ø30, leaving 5 radial before hoses. |
| Sensors and services S258–272 | Target reaches radius 13, sensor starts at x27. No sensing axis, reach or mount is demonstrated. Temperature and vibration bodies occupy housing material with no pockets. Rear sensor straddles the bearing junction. No pressure transducer part, return springs, winding wiring, continuous union-to-bar path, seals, drains, labyrinth, monitored air, water, oil-air metering, balancing planes or cable routing. Check the eight coolant exits against [NOSE](sim_physics.js#L33). |
| Output S276–333, F597–632 | Both committed page datasets have matching figure dictionaries. S281 slices at ±0.02 and rounds to 0.01. Straight chords and a loop walk that can stop early cannot verify a profile. The section omits all off-plane M8s and shows two of six segments. Counting begins only after a visible occurrence. Raw floating thickness splits identical discs across S20/S21/S22 as 1+47+36. Bought masses are blank on the list. Use stable part identifiers and whole-assembly quantities. S312 repeats spring origin 134. Printed rounding obscures margins. |

### Signals and failure behaviour

- [Lock service](../machine/spindlelock.cpp#L32) and [motion hold](../motion/motion.cpp#L1272) request orientation, check tooth divisibility and position within 0.3°, then hold commands before oil. Complementary up/down inputs, a 2 s timeout and trip on unexpected loss are useful. M19 engages, M18 lifts, M3/M6/M37/M86 require lift. A position and a zero command cannot independently prove safe standstill or engaged force. A missing signal read maps to false. A stuck valve could engage before a software stop takes effect.
- [Changer](../machine/toolchanger.cpp#L190) expects clamped, released and closed-empty states. M6 waits for lift, orientation and arm grip before release, then checks the target against empty. Unexpected empty with a known tool outside an active change trips after 10 ticks. Manual unclamp checks commanded motion and can release without arm support. A lost tool signal after separation cannot prevent ejection. Specify independent standstill, tool support, pressure isolation and restart conditions for automatic, manual and interrupted changes.
- [Health](../machine/spindlehealth.cpp#L80) samples release pressure after 0.10 mm motion. Its reference can be relearned. A weak ratio strictly below 80%, out-of-window drawbar and bad sensors warn. Temperature stops and latched vibration assert inhibit. The pressure proxy mixes spring load with breakaway friction, pressure ramp, sampling and effective area. It does not measure tool pull. [Simulator](../hal/wasm/sim.cpp#L334) assumes 61.5 bar onset, rises toward 140 bar after full stroke and generates positions and heat. The 62.5 reference is a simulated detection value. No pressure above the 120 bar requirement may be credited.
- The [health header](../machine/spindlehealth.hpp#L15) explicitly disclaims personnel protection. Treat the safeguards below as proposals for machine risk assessment. Include containment and isolation of electrical, hydraulic, spring and pneumatic energy. See [HSE machinery safety, controls and guarding](https://www.hse.gov.uk/work-equipment-machinery/introduction.htm). Actual safety functions, required performance, diagnostic coverage and validated stop times are open.

## Open points in order of risk

Priority reflects consequence and unresolved evidence. No failure rates are available.

| Priority and failure | Present indication and residual risk | Who can close it and evidence needed |
|---|---|---|
| 1. Tool ejection, wrong holder or release during rotation | Empty and stroke checks can act too late. Loss of supply should retain a seated tool, but trapped oil, jammed segments and worn springs are unresolved. | Tooling supplier, mechanical lead and safety engineer. Obtain controlled PSC receiver/holder data, permitted pull range, complete clamp curves and speed rating. Verify direct pull new and worn, extremes of friction, speed, temperature, contamination, cycles, loss of power and unintended valve operation. Require verified standstill and release isolation. |
| 2. Lock strikes rotating shaft or lets go under cut | Two switches cannot show contact load. Oil loss lifts the ring while the edge may still be loaded. | Hydraulics, controls and lock supplier. Prove independent enable and mutual exclusion, pressure supervision, return clearance and unloading sequence through power loss. Analyse stuck/spurious valves and false switches. Test load sharing, tilt and indexing under combined load. |
| 3. Bearing seizure, rotor slip or rotating fracture | Heat and vibration can lag lubrication loss. No direct oil-air, cooling water or sealing-air proof on the health line. | SKF, Siemens and rotor engineer. Obtain exact set and motor drawings, speed/preload/fit maps, loss maps, material data and duty. Verify life, shrink torque, burst/overspeed basis, fatigue at steps and polygon, balance and containment. Define flow monitoring, controlled stop and run-down supply. |
| 4. Release overload, leakage or clamp fatigue | Gauge alone cannot detect broken reaction path or overpressure. Coolant ingress could damage bearings. | Fluid-power and clamp engineers. Establish min/max delivered and transient pressures, effective areas, proof pressure basis, net stroke, relief, claw and segment stresses, wall and joint loads, spring test data and leak/drain detection. Test residual bearing load and union separation. |
| 5. Assembly clash or loss of accuracy | Rear and bolt conflicts are already present. Thermal growth, drawbar gaps and service access remain unknown. | Packaging and manufacturing leads. Preserve ram interfaces, resolve lantern and head interference, obtain encoder installation drawing and true motor envelope. Sign off datum stack, hot gaps, gauges, access and all four states including transitions. |
| 6. Chatter, premature wear or excess head mass | Simulated readings and stationary beam modes cannot qualify the machine. | Machine owner supplies cut spectra, tool extremes, life, duty, service limits and mass budget. Analyst and test lead close stiffness, Campbell diagram, bearing loads, heat growth, modal and run-up tests, actual mass, inertia and damper retuning. |

## Choices to carry into calculation

| Choice | Trade and recommendation |
|---|---|
| Front bearings | **Start with QBC and matched inner/outer spacers with individual oil-air feeds.** Keep the first support close to the face. Any added total width moves the nut or consumes adjacent space. Compare a compact QBC with supplier-approved direct feeds and a spaced DB pair with fewer heat sources but reduced nominal axial stiffness. At unchanged pair rate one hybrid pair gives only 127.65 N/µm. Compare installed preload, moment stiffness, heat, feed access and life against the same duties. [SKF spacer and preload guidance](https://www.skf.com/ca/en/products/super-precision-bearings/principles/bearing-selection-process/bearing-execution/bearing-preload). |
| Rear support | Compare a matched DB set retained in a guided, anti-rotation sliding cartridge with a non-locating cylindrical roller support permitting internal axial movement. The former preserves the concept but needs friction and preload control. The latter changes radial stiffness, minimum load and speed checks. Keep the cartridge as the first study, subject to space. [SKF cylindrical designs](https://www.skf.com/us/products/super-precision-bearings/cylindrical-roller-bearings/designs-and-variants). |
| Clamp | **Seek a supported PSC clamping set and matching receiver first.** [OTT-JAKOB's PSC family](https://www.ott-jakob.de/en/psc/) is a real candidate with central coolant. C3 availability, stroke, pull, rpm and fit here are open. A custom six-segment unit offers packaging freedom but needs proven pivot and reaction, force limits, coating, wear, retention, fatigue and pull-gauge tests. Keep it as fallback only. |
| Turning lock | **Retain positive indexing as the lead study.** Compare the two-track bridge with a guided, housing-keyed axial dog ring engaging only the shaft. One engagement removes the two-track height match but transfers backlash, torque and tilt to the guide and housing. A friction brake offers arbitrary angles but needs validated hot/contaminated holding torque and separate bending support. A motor alone would face 44 N·m against even the simulator's 22 N·m peak. [Voith face serrations](https://www.voith.com/corp-en/products-services/connection-components-couplings/hirth-serrations.html) are a supplier route, with size and ratings open. |

## Proposed work and file layout • awaiting approval

1. **Phase 2 after approval.** Place the parameter and provenance records in `scripts/spindle/inputs.py`, with units, source page, revision, status and explicit unknowns. Keep the existing script as the baseline. Define load cases and acceptance conditions in `cases.py`. Resolve the rear envelope, reaction paths and spacer length budget numerically first. Use `bearings.py`, `shaft.py`, `fits.py`, `clamp.py`, `lock.py`, `thermal.py`, `joints.py` and `checks.py` for the brief's calculations. Include ISO 281 once sourced, independent finite-element comparison, gyroscopic modes for empty/typical/heaviest tools, cold/hot fits, rotor retention, fatigue, services, pressure proof basis and uncertainty sweeps. Record differences and failures in this report. Keep each calculation near a minute. Flag decisions blocked by missing data.
2. **Phase 3 only later.** Check Python and OCCT binding compatibility. Use `scripts/spindle/cad/` and `assembly.py` from the same inputs. Validate solids, four states, motion paths, hot clearances, connected services, assembly/tool access and STEP round trips. **Stop for approval after phase 3.**
3. **Phases 4–5.** Compare shaft drafting methods before choosing. Use `drawings.py`, `bom.py` and `report.py` for checked model-derived sheets, material and purchase records, failure analysis, assembly and qualification instructions. Deliver exports under `machines/cad/spindle/`. Mark every sheet “Design study. Not released for manufacture.” Keep restricted drawings and standard text out of the public tree.
4. **Phase 6.** One deterministic `scripts/spindle/build.py` entry point with repeat-build comparison. Preserve `pieces()`, `figures()` and `page()` in the existing wrapper. Regenerate both pages from source. Reconcile F, `LOADS`, `SpindleSense`, `NOSE_K`, `NOSE`, flange, nozzles, tool library and health/lock/changer generators, then D and the card image. Run the [simulator workflow](../.github/workflows/simulator.yml) including clearance, change, clamp, lock, health/health2, turning, skiving and restart tests. No hand edits to generated data.

**Phase 1 ends here.** Approval sought for calculation only. No supplier selection, data download, hardware operation or manufacturing release is implied.
