# Front spindle • Correction 3a.1

**Hold for engineering review. No manufacture or machine rotation.** Retain the floating carrier, reaction pack and opposed lock A. The new geometry reduces bending and removes the sharp contact ends. A 10 or 20 µm mismatch still fails the face and preliminary fatigue screens. The lock can meet the engagement requirement below 100 bar only with controlled errors. It has no verified flank rating or hot test yet.

The [previous study](spindle_3a.md) describes the unchanged B/A bearings and rear boundary. The 2.5 mm gauge, Ø28 cartridge bore, M10×1 draw interface and reference spring settings are retained. [Run the correction](../scripts/spindle/phase3a1.py) with `python -B scripts/spindle/phase3a1.py`. Outputs are local to `build/spindle/3a1`. The 67 superseded STEP files are in `build/spindle/3a`. The four old spindle assemblies describe the earlier revision. This correction supplies changed parts and a separate bench assembly. No legacy machine generator changes.

## 1. Principal tension and fatigue

The original root mask stopped at z = 15.9. It missed the rear concentration. The corrected [quadratic FE calculation](../scripts/spindle/c31_fe.py) evaluates the largest eigenvalue of the full stress tensor throughout the jaw. The table compares the same high-load reference at rest, with the prescribed traction band and fixed pivot bore of the previous study.

| Profile | Front tension MPa | Rear tension MPa | Largest displacement µm |
|---|---:|---:|---:|
| Original, 0.42 mm mesh setting | 1,305 | **2,110** at r 7.10, z 19.83 | 136.2 |
| Change rear blend only | 1,322 | 1,236 | 103.9 |
| Revised web and both blends, 0.48 mm | 1,155 | 1,015 | 83.1 |

[Jaw geometry](../scripts/spindle/c31_shape.py) uses R2.20 from z 17.90 to 20.10, R0.62 tangent to the lip, 6.70 mm working width and the thicker inner web to z 19.7. The R0.72 trial fouled the front by 5.2 µm. R0.62 clears by 39 µm at the front and 545 µm at the rear in the [clamped tolerance sweep](../scripts/spindle/c31_fit.py). Folded radial reserves in the Ø14.95 passage are 226 µm overall and 941 µm for z 17–19.1. The 25 release, 23 withdrawal, 25 empty return and seven lock samples clear on the rigid envelope. These checks do not include deflected shape, wear or actual closure history.

For comparison the 0.7 mm mesh gives 1,987 MPa original rear, 1,191 MPa with R2.2 and 1,186 MPa at the revised front. Neither the pin constraint nor the load band is an exact local contact solution. The rear peak and its reduction agree in location and order with the review. The mesh spread matters close to yield.

### Six-segment calculation

[Sharing model](../scripts/spindle/c31_share.py) · [Principal tension search](../scripts/spindle/c31_peak.py) · [Contact solver](../scripts/spindle/c31_contact.py)

Four independent unit tractions provide the FE compliance matrix C for radial/axial cam and lip loads. For force vector v per unit pull use tangent stiffness k = 1/(1000 vᵀCv) in N/µm. At each geometry and friction equilibrium the six compressive branches give Pᵢ = k max(0, y − gᵢ). Balance their sum against both preloaded packs, including their local rates. Gaps are peak-to-peak axial differences with zero mean. A proud jaw engages earlier. An inactive jaw carries zero pull.

The 7⁴ grid covers d2, d3, r3 and l11 including all corners. Independent cam, pivot and holder friction endpoints, both pack ages, speed and cam load station give 307,328 service equilibria before distributing the load. The other groove and lead dimensions enter clearance checks. For six equal nominal branches all binary patterns reduce by symmetry to seven counts. A single early or late jaw bounds the individual forces while all remain active. Three adjacent high jaws maximise the first harmonic of axial pull. No fixed sharing multiplier is imposed.

The [stress search](../scripts/spindle/c31_peak.py) recombines unit tensors including return and centrifugal loads. Convexity of principal tension and displacement norm bounds intermediate loads by box vertices. Branches within 0.5 MPa or 0.5 µm of the incumbent are pruned. This numerical bound applies only to the sampled linear model. No error bound on the physical assembly is implied.

| Effective spread µm | Largest load / mean | Largest lip normal N | Peak rest tension MPa | Rear rest MPa | Max displacement at 15k µm | Goodman usage |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 1.000 | 4,161 | 1,214 | 1,018 | 83.4 | 0.832 |
| 1 | 1.035 | 4,233 | 1,241 | 1,037 | 85.0 | 0.850 |
| 10 | 1.352 | 4,888 | **1,548** | 1,208 | 98.8 | **1.061** |
| 20 | 1.705 | 5,751 | **1,895** | 1,398 | 114.2 | **1.299** |

These are separate maxima. Revised whole-jaw tension peaks near r 7.06, z 15.36. The 15,000 rpm maxima are 1,213 / 1,240 / 1,543 / 1,887 MPa respectively. The reference calculation gives about 55 N centrifugal load per jaw. Total axial pull spans 11.023–13.970 kN for the common geometry grid. Stiffness spans 45.3–78.4 N/µm per jaw. At the highest relative overload, the six axial loads at 10 µm are five times 1,723 N and one 2,507 N. At 20 µm they are five times 1,593 N and one 3,160 N. All six remain engaged in those cases. See `sharing.csv` for the individual loads, reactions, geometry and carrier positions.

**Independent runout can be worse.** As a stress test, superimpose an aligned 30 µm axial and 50 µm radial peak-to-peak first harmonic on 20 µm mismatch. Project radial errors onto the inclined seat. In this coarser sweep some jaws unload, one case reaches 9.53 kN normal and a recovered local tension of **2,906 MPa** exceeds the tensile yield reference. That elastic solution is a rejection indicator only. Independent local form, mixed stick/slip, changing angle, pin clearance, elastic carrier and holder deformation still require measurement and coupled contact modelling. The linearised sharing model cannot certify every conforming holder.

**200,000 clampings.** [Caldie mechanical properties, p.4](https://www.voestalpine.com/highperformancemetals/sweden/app/uploads/sites/249/productdb/api/tech_uddeholm-caldie_en.pdf#page=4) give reference Rp0.2 1,900 MPa, Rm 2,500 MPa and fully reversed fatigue limit 1,030 MPa. The earlier 2,350 MPa value was compressive. For proportional zero-to-peak tension S, amplitude and mean are both S/2. The unfactored Goodman screen gives S/2060 + S/5000 ≤ 1, or S ≤ 1,459 MPa. The 10 and 20 µm cases would need fully reversed strengths at 200,000 cycles of at least 1,121 and 1,525 MPa respectively. The original rear also exceeds tensile yield. The 20 µm result has just 5 MPa nominal yield margin, far smaller than model uncertainty. The screen uses specimen endurance as a conservative comparison. Actual life, release stress reversal, finish, size, residual stress and coating effects are open. Repeat the [qualification plan](spindle_3a_test.md) on finished parts. No cycles have been run.

### Lip

The [grind model](../scripts/spindle/c31_grind.py) specifies a symmetric logarithmic crown across the 6.70 mm chord. Relative setback at lateral y is 20 ln(1 − 0.985(2y/6.70)²)/ln(0.015) µm. A uniform 0.4 µm process relief avoids coincident cutter faces. Re-establish the central size on the gauge. The STEP surface agrees within 0.52 µm at 62,375 sampled points. Bench assemblies use the larger blank as a clearance envelope. Use the ground part and verify the exit blends before any physical test.

The separate frictionless **3D normal contact** calculation integrates the Boussinesq elastic half-space kernel over rectangular cells, enforces nonnegative pressure and the given total normal force, and clips the usable meridian at the groove boundaries. Steel E = 210 GPa, ν = 0.30, estimated for both bodies. The exact circular free gaps and finite crown replace a constant contact area. Friction enters the driving equilibrium. Local tangential tractions, plasticity, layering and interaction with bulk jaw deformation remain open.

At the maximum-normal 20 µm case, 40 × 160 and 80 × 320 grids give 3,422.3 and 3,422.4 MPa. With the old sharp 6.30 mm ends, the same load gives 9.63 then 13.32 GPa at the edge. This is mesh divergence at an ideal sharp end. The crown removes that singularity in this case. The estimated patch is 2.20 mm². At 0, 1 and 10 µm the high-normal cases give 2.987, 3.008 and 3.194 GPa. **The 20 µm tight-radius corner still reaches the meridian boundary. Reject edge-clipped cases, including the 0.14 excursion.** These values are evaluated cases, not universal peak bounds.

At friction 0.14 the clipped patch gave 3.90 GPa on the 48 × 192 grid. In the separate adverse runout case at 9.53 kN normal load, the computed peak reached 4.27 GPa with 1.23 GPa still present at the lateral edge. The crown therefore does not eliminate end loading for that case. Neither result provides a converged edge rating.

Actual holder hardness, case-depth profile, core strength and allowable repeated contact are open. [Hardness conversions](https://www.struers.com/-/media/Struers-media-library/Knowledge/Hardness-Testing/Hardness-conversion-table.pdf#page=1) give illustrative 58/60 HRC indentation scales of 6.40/6.84 GPa. The 3.42 GPa result is 53%/50% of those scales. Neither ratio proves safety. A [line-contact depth estimate](https://files.engineering.com/files/f358b7ab-b255-4296-b1ac-18b88b5750f6/6177-4_Hertz_Contact_Stresses.pdf#page=5) gives a shear-depth scale near 0.12 mm using 0.78 × the effective half-width. This is not a minimum case specification. Obtain a traverse through and beyond that zone and check both contact partners for indentation and rolling/sliding fatigue.

## 2. Lock A, revised acceptance

[Unilateral contact and proof calculation](../scripts/spindle/c31_lock.py) · [Revised hardware](../scripts/spindle/c31_hardware.py)

Retain 48 teeth, 22.5° indexing in three pitches, piston Ø77.2/98 and 2,862.12 mm². Target 98–100 bar at the chamber. The calculation gives **94.24 bar rounded upward for at least 36 teeth on both flanks under the following acceptance condition**. A heat-cycled matched set must demonstrate Kσ ≤ 30 N. K is the axial stiffness of a two-flank tooth pair in N/µm. σ is the RMS axial-equivalent residual per flank in µm after removing correctable rigid motion. This is a proposed measured acceptance condition, not a catalogue capability. For K = 20, 100 and 300 the limits are 1.50, 0.30 and 0.10 µm. Measure the 16 required registrations under load. Reject a set that cannot meet the condition or directly demonstrate the load and pressure requirements.

**The old 1.5 µm residual cannot be accepted across the entire stiffness range.** With 5 µm correctable slope and sampled independent patterns, the minimum counts at 100 bar are 48, 42 and **21 of 48** as K rises from 20 to 300. With the revised budget the same pattern sweep gives 48. The analytical bound guarantees only 36. This is conditional on the linear equal-stiffness, free-motion model. A jam, unknown stiffness distribution or local high spot can defeat it.

### How the bound works

- Use 96 independent pushing flank springs. Each axial component is (K/2) max(0, Hᵢd−eᵢ). H contains constant, cosine, sine and their sign-reversed counterparts for the opposing flanks. Solve force, two overturning moments, torque and the two shears together. No tensile springs. A tooth counts only if both components are strictly positive.
- At 100 bar lower axial load is 23,421 N after 3,200 N losses and a full adverse 2,000 N axial allowance. Bound overturning by 2,000 hypot(100,22) + 98,000 = 302,783 Nmm, charging the full drag moment. Bound side load by 2,000 N and torque by 44,000 Nmm simultaneously. This conservatively covers direction and either face taking the entire bending load.
- In axial components the reaction is the nearest nonnegative vector satisfying those six equilibrium equations to the elastic preload/error vector. Euclidean projection cannot increase distance. The departure from the positive zero-error solution has norm at most √96 Kσ/2. To lose 13 distinct teeth at least one component on each must go to zero. Lower-bound those 13 components by subtracting the worst shear and torque and sorting distances to the moment minimum, using angular distances at least jπ/48, j = 0…12. The resulting bound allows 41.86 N at 100 bar and 37.69 N at 98 bar. Solving for the specified 30 N gives 94.2305 bar.
- The maximum eccentricity at 100 bar is 12.93 mm. This slightly exceeds the continuous shoe's full-contact kern 12.88 mm but lies inside the convex hull of the 25–32 mm annulus and inside the tooth support polygon. Partial opening is permissible. The positive-force model equilibrates without tipping. Demonstrate actual engagement, hysteresis and rocking under interrupted load.
- Using zero drag credit for the high-force side, the bound is 1,348 N normal on one flank. A trial 4 mm² effective area and factor two for local concentration give **674 MPa**. Require verified effective area, local pressure distribution, material limits and pitting/fretting life. The pressure condition is **open**. Neither a 4 mm² patch nor 674 MPa allowable has been established. Working pressure above 100 bar supplies no design credit.

### Alignment and pressure retention

Increase the shell pilot to Ø113.60 around Ø113.44, guide holes to Ø4.10 around Ø4 and dog slot travel to z 37.45–42.20 with 4.04 width. These remove stock. The former dog slot bottomed at the extremes. The new end allowance is 0.25 mm each way. Recheck tangential free play. Diametral clearances can contribute 0.10/44 + 0.04/55.5 ≈ 3.0 mrad total reversal or 66 µm at a 22 mm offset. This is a penalty of the thermal correction. It needs a cutting-accuracy review.

At 100 N/µm per shoe sector, the 5 µm slope at the tooth pitch corresponds to 3.99 µm at the shoe, providing about 273 N·m aligning torque against 98 N·m assumed breakaway. The 5 µm shoe case gives 341 N·m. The motion can stop short by 1.43 µm at the shoe. The tooth calculation already charges the resisting moment. This is not an additional independent form error. The positive alignment result requires the indicated minimum shoe stiffness and maximum breakaway to be demonstrated.

A conservative motion estimate including the softest teeth is 0.89 mrad, or 8.0 µm over the 9 mm guide. Take a **trial** 40 K differential, steel α = 11.5 µm/(m·K) and a 10 µm allowance per fit. Remaining radial margins are 35.9 µm at the pilot, 11.7 at the guide and 22.1 at the piston. At radius 56.8 the tilt uses about 51 µm of the 250 µm axial allowance. This establishes geometrical room in that thermal scenario. It cannot prove actual hot friction, differential distortion, contamination tolerance or seal tracking. Check on hot hardware with displacement probes and pressure film.

Fit a normally seated pilot-to-open check directly on the lock port. Charge A→C, block reverse flow with the release pilot vented, monitor C downstream, provide independent trapped-volume relief and a safe service bleed. Release only after work motion is verified stopped, with A routed to tank. The fourth drawing shows this circuit. [Sun Hydraulics, p.5](https://www.sunhydraulics.com/sites/default/files/media_library/tech_resources/TT_US_Ctrbal_POCk_Jun2023_Final_0.pdf#page=5) discusses local mounting, leakage and pilot release. The valve, pilot supply, relief dynamics and manifold interfaces require selection. A 10 mL rigid volume, 1,500 MPa bulk modulus and two-second stop are example inputs only. Holding 100 to 98 bar would allow just 0.04 mL/min total leakage. Measure hot decay, stop time and any required reserve. The check cannot retain pressure across a failed seal or broken downstream port. Limit all working transients to 120 bar. No physical valve or controller has been installed.

## 3. Holder face at 1,000 N

Use annular radii 12.6 and 15.65…15.75, no taper credit, and a compression-only elastic foundation. Integrate p proportional to max(0, a+x) for pressure, area and first moment. In the adverse direction solve P e = 1,000 hypot(70,22+e) + Mᵤ in Nmm. Mᵤ is the first moment of axial jaw loads. The smaller outside radius governs. A second 34,560-cell calculation independently returns 92.32% for the centred floor case.

| Pull | Centred | 1 µm spread | 10 µm | 20 µm |
|---|---:|---:|---:|---:|
| Required 10.400 kN floor | 92.32% | 90.50% | **75.01%** | **62.58%** |
| Calculated 11.023 kN minimum | 97.30% | 96.10% | **80.73%** | **68.05%** |

The combined bounds pair minimum pull with worst measured-model axial moment. They are conservative screens. Jaw radial resultants, taper bedding, elastic face rotation and local profile must be measured. A 90% closed flat face allows e = 7.455 mm and at the specified floor just **1.586 N·m** adverse pull moment. One micrometre equivalent mismatch gives 1.265 N·m. Treat 1 µm as a trial matching target including the holder. A 3 µm peak-to-valley two-lobe face error at trial bedding 10,000–50,000 N/mm³ reduces even the centred floor result to 74.1–56.9%. Thus pull and moment alone cannot guarantee closure. Require an instrumented area check at the actual 70/22 mm load and worst registration. The goal remains unproved for unrestricted holders.

## 4. Static test bench

Four A3 review sheets in `C3_bench.pdf`, clamped and released STEP models, individual changed parts, and `bench_clamp.csv` and `bench_open.csv` are under the local build directory. [Drawing generator](../scripts/spindle/c31_sheet.py) · [Rig and parts list](../scripts/spindle/c31_rig.py). Use the verified real C3, actual six jaws, carrier, cams and both packs. The CAD proxy represents the holder. The local 3107193 NOCUT file lacks the recess. Use the separate ground-jaw STEP and crown schedule. The rig models use the larger unground envelopes to check assembly.

The separate gauge head bears on a three-channel annular cell between z 20.4 and 36.4. The dummy shaft takes the spring reactions. Radial guide clearance 0.20, keeper axial clearance 0.50. Verify that neither the guide, cables, key, cradle nor capture fixture bypasses the cell under load. A trial ≥25 kN total instrument is specified by performance only. On an assumed 22.5 mm sensing radius, a 1.586 N·m moment at 16 kN changes sector readings by only about ±47 N. Calibrate all channels for known eccentric loads and derive a transfer matrix. Tare gravity, compute force and both moments with uncertainty. Three channels cannot identify six independent loads. Add separately calibrated strain measurements on each segment or pin for the sharing test.

Use measured 0/1/10/20 µm stacks, rotate mismatch patterns and repeat at friction, wear and holder corners. Record face area independently with calibrated contact mapping and multiple displacement probes. Vented oil gives the clamped reading. The rear annular release trial has area 1,366.6 mm², nominal demand 8.65 kN or 63.3 bar before extra drag and up to 16.4 kN if stalled at 120 bar. The gross four-stud increment then averages 52.2 MPa without thread reduction or preload. Validate studs, joint separation, plates, clips, pressure-rated hardware, burst containment, safe spring compression, mechanical stops and the cell overload path before powered work. Verify isolation and capture after oil loss. No spinning on this fixture.

**Stop after 3a.1.** First close the holder and jaw case-depth/contact limits, individual stiffness and face-area evidence. Then verify hot lock engagement, tooth ratings and pressure retention. No tool is cleared for machine rotation.
