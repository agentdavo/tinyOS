# PSC 32 • Final gripper calculation 3a.2

**Reject the present six-jaw load path for unrestricted holders.** Keep the 3a.1 parts and bench as study references. The compliant seat, guides and alternative blends here are calculations only. The lock fails the pressure screen at high tooth stiffness. No machine rotation, powered rig operation or manufacture is released.

[Previous geometry](spindle_3a1.md) · [Calculation entry point](../scripts/spindle/phase3a2.py) · [Rig instrument list and procedure](../scripts/spindle/bench_3a2.md)

Run `python -B scripts/spindle/phase3a2.py` with the existing 3a and 3a.1 STEP files. New results go to `build/spindle/3a2`. No machine or prior STEP output is regenerated. Open the logs there alongside the sections below. Limits stated as trial values are engineering choices. The standard material stays outside the repository.

## What governs

A centred holder can overload opposite jaws equally. Neither sideways movement nor tilt changes this pattern. The axial pull moment then reads zero even when individual jaws exceed tensile yield. Increasing guide play cannot fix this. A summed pull measurement or three-point gap reading alone will miss it.

| Check | 3a.1 | 3a.2 calculation | Decision |
|---|---:|---:|---|
| Face closed at 10.4 kN and 1 kN mixed cut, 10 µm internal spread only | 75.01% | 92.31% free cam, 85.30% trial drag, both with 100% force on flange | Conditional, 90% unproved |
| Peak front tension at 10 µm, before holder errors | 1,548 MPa | 1,452–1,454 MPa with ideal levelling | Fails 1,250 MPa target |
| Two-lobed axial and radial holder error plus 10 µm | Previously omitted | 2,436 MPa on a centred example | Fails 1,900 MPa reference yield |
| Spring pull at nominal l14 | 11.023–13.970 kN | 10.973–13.899 kN before additional stack friction | Low estimate 10.085 kN with hysteresis |
| Lock at 100 bar | 674 MPa trial local estimate on assumed area | 865 MPa mean on measured common flank in adverse sample | Fails 650 MPa static screen |
| Stationary stiffness at cutting point | Bearing path only 25.67 N/µm recalculated | 88–180 N/µm after guide take-up on ideal rigid mount | Actual mounting and tool compliance open |

The external load, 70 mm reach and 22 mm offset, pull floor 10.4 kN, provisional ceiling 16 kN, 200,000 changes, 15,000 rpm and 100 bar lock check are project requirements. The 2 kN case is overload. No change to the bearing set, rotor, machine speed limits or controller.

## Holder inputs and assembly tolerance

**The supplied drawings and first numeric column define the nominal internal PSC 32 shank geometry needed here.** The 2020 column and the clearer V resolve the gauge-ball identifier for this calculation. The edition check concerns the older drawing only. The holder data and the scope of the implemented model are separate.

The supplied B–B, V and W locate the main bore, internal pulling seat and approach, cross hole and mouth break. W gives the Ø3.6 ±0.1 cross hole at 8 ±0.2 from the face with the 0.4 ±0.1 edge break at 45°. The small-size R detail supplies the Ø12.3 H10 counterbore, its shoulder radius 0.1 and lead, the 3.9 length and relation to the M12×1.5 thread with 6 minimum engagement. The 6 ±0.15 shoulder station is distinct from that engagement. The old 3a.1 gauge proxy simplifies the thread, transfer passage and small edge details. This calculation uses the functional groove and shoulder rather than remodelling that proxy. H10 and the thread callout are known. Applying their referenced limit tables, confirming the physical medium-transfer accessory and defining the separate spindle-side receiver are different checks. No further holder table is requested.

The owner supplied the 2020 PSC 32 column, the A–A interpretation, V, R and the profile. The 2014 detail uses different ball numbering. The clear V and 2020 column agree on **d9 = 1.5 mm** for the internal gauge, distinct from the 5 mm arm gauge. Use the near tangent for l11, the tool-side 45° approach and the opening-side 30° exit. Contact is solved along r3 = 0.65…0.75 mm. The exit angle is not a prescribed constant contact angle. Cross-edition equivalence is open. See [local mathematical inputs](../scripts/spindle/psc_profile.py).

- The profile check at 720 parameters agrees with the supplied equations after the installation quarter turn. The gauge is at 2.5 mm and radii span 10.3–11.7 mm. The local 3107193 model's 28.30 mm arm flat corresponds to the supplied b2 alternative. The simulator uses b3 = 27.9. Check which contact the changer actually uses.
- The size-32 shoulder uses the first R variant. l20 is now 3.9 mm, d6 is 12.3 H10, with a 0.06 mm diametral concentricity zone to B. That zone is separate from groove runout. The Ø13.44 button has nominal radial overlap 0.57 mm before eccentricity, edge radius and bore allowance. At 5.5 mm stroke its end is at z 5.35 against a shoulder at 5.85–6.15. This permits 0.50–0.80 mm geometric push-out. Actual margin, controlled fit and the medium transfer unit called for in §5.1 remain open. Section 5.2 links clamping to face contact. The separate Annex A sensitivity below uses the owner-supplied 15 kN guidance.
- The supplied §4.3 general tolerance on an unqualified 0.30 mm feature makes l14 = 0.20…0.40 mm in this interpretation. No unsupplied ISO 2768 or thread limits are assumed. Confirm the construction and edition before making a gauge. [Sensitivity calculation](../scripts/spindle/c32_iso.py) uses 307,328 equilibria per l14 and a separate three-level rigid clearance sweep. At the small end the retained front blend interferes by 25 µm. At the large end a tight-radius contact reaches the end of the arc even with only 10 µm internal error. The loaded shoulder transition needs a new profile.

| Source | Allowed variation at the six load stations | Process and status |
|---|---:|---|
| Matched jaws | 4 µm peak to peak, effective axial | Trial. Finish grind on one indexed fixture after heat treatment and verify under the same measuring load |
| Loaded pivots, pins and cage | 4 µm effective | Trial. Jig grind cheeks as a set, select pins, gauge loaded centres after seating |
| Seat heights and assembly repeatability | 2 µm effective | Trial. Lap and sort under load, recheck after bedding |
| Groove position | 30 µm TIR to A, additional | Owner-supplied standard limit. Includes whichever combination of eccentricity and axial form produces that trace |
| d2 and d3 | 50 µm TIR each to B, additional | Owner-supplied limits. Independent phases and common eccentric shift considered |
| Groove form | Full TIR may be lobed | No new holder restriction. Do not add a second 30 µm allowance to the same trace |

The 4 + 4 + 2 µm budget is arithmetic, measured in equivalent pull displacement. For example, 4 µm axial and 6 µm radial spread of the **loaded** pin centres contribute at most 0.742×4 + 0.157×6 = 3.91 µm. The old 12 µm radial pin clearance can defeat this if load direction changes. Require positive seating and reversal measurements. [STUDER's production example](https://www.studer.com/en/fritz-studer-ag/news-topics/studer-newsletter/studer-newsletter-03/2026/news/attraktive-technologie-rundum-attraktiv/) supports few-micrometre grinding as a process scale. These are selective assembly goals, with supplier capability and gauge uncertainty still open. No conforming holder is screened out.

## Coupled motion and sharing

[Solver](../scripts/spindle/c32_share.py) · [Centred examples](../scripts/spindle/c32_detail.py) · [Draw rod](../scripts/spindle/c32_rod.py)

The six unit directions are nᵢ at 60° spacing. There is one axial motion q, two slopes t, two rear translations r and two transverse cam translations v with flexural slopes v′ from the beam. Units are µm, mrad, mm and N. The carrier translation at the pivot is r + 45t. Let a and b be radial and axial cam reactions per unit pull, s the inward radial holder reaction per unit pull. The work-conjugate branch model is

    g = s − a
    h = 8.5(1 − b) + 45g
    xᵢ = q + nᵢ · (gr + ht + av − 4.3bv′) − gapᵢ
    Fᵢ = K max(0, xᵢ)
    1/K = 1000 Vᵀ C V + (1 − b)² / kseat
    ΣFᵢ + kpack,total q = P₀

C is the quadratic 3D compliance at the cam and lip. V = (a,b,−s,−1). The seat carries the pin fraction of pull. A 100 N/µm physical seat gives **37.64–57.75 N/µm** combined per jaw. The two-axis resultant ΣFᵢ nᵢ drives cam bending, carrier tilt and lateral motion. Isotropy reduces each incremental balance to the resultant direction. The solver applies hard end stops, removes inactive contacts, checks force residuals and takes friction from a centred start. It does not solve reversal histories, six independent wedge angles, pin reseating, local slip or changes to the contact patch under bending.

For a common radial shift the axial error is δZ + cot(β)δR. For unequal d2 and d3 the gauge-centre derivative adds the differential radial term. The maximum linear sensitivity sums the absolute coefficients, covering arbitrary relative directions in the first-harmonic travel bound. Binary internal offsets have 62 uneven masks. Their maximum first harmonic is 2Δ/3. With perfect first-harmonic compensation the largest residual at a jaw is also 2Δ/3, from the row sums of the six-point residual projection.

The size/friction grid covers seven levels each of bore, depth, radius and gauge station, friction endpoints at three interfaces, spring ages, speed and cam contact station. Full-grid ideal stress extrema are separate from the motion sweep. The latter checks all 62 masks at seven governing states, three spreads and nine error families. Each nonzero holder combination uses 12 phases for each harmonic, including alignment and opposition. Negative order in the CSV denotes opposed d2/d3 derivative sensitivity. The stored pattern row maximises a single jaw over sampled phases. Columns in the summary can come from different cases. Combined size and form extremes are sensitivities. The centred examples below avoid double charging size limits. Sampling does not certify continuous nonlinear contact.

### What the six jaws do

| Own spread | Free-cam peak/mean, own only | Face at floor | Ideal peak S1, own only | With 15 µm axial lobe amplitude | Centred two-lobe example including radial error |
|---:|---:|---:|---:|---:|---:|
| 5 µm | 1.098 | 92.32% | 1,351 MPa | 1,806 MPa | 2,346 MPa |
| 10 µm | 1.195 | 92.31% | 1,452 MPa | 1,908 MPa | 2,436 MPa |
| 20 µm | 1.391 | 92.31% | 1,654 MPa | 2,110 MPa | 2,616 MPa |

At centred sizes with 10 µm internal spread, a 30 µm TIR axial second harmonic alone gives two opposite jaws at 3,422 N and four at 1,585 N, with 1,836 MPa tension in the maximum-force sample. With common d2/d3 radial lobing of 50 µm TIR added in phase, that becomes **4,947 / 829 / 829 / 4,947 / 829 / 829 N**. For a third harmonic, **4,419 / 0 / 4,419 / 0 / 4,419 / 0 N** gives 2,176 MPa. This uses mean d2 = 15.025, d3 = 16.50, r3 = 0.75 and l11 = 13.5. Alternating 25 µm radial excursions stay within the stated diameters. Equal opposed jaw forces cancel exactly. Changing tilt stiffness cannot remove this counterexample.

The wider sensitivity grid found up to 5,264 N on one jaw at 10 µm and 2,500 MPa in sampled two-lobe cases. These elastic extrapolations above yield indicate failure. Actual redistribution after yielding is unknown. With all pull applied to the face at the 1,000 N working load the flat, compression-only annulus gives 92.27% at the floor for the sampled free-cam eccentric cases. With a separate trial side drag of 0.06×2P/π the figure falls to **85.19%**. The first-harmonic moment alone must stay under 1.586 Nm at the floor. The previous face waviness sensitivity still applies. Three displacement probes cannot certify 90% area.

## Guide, centring and cam travel

At axial TIR alone the geometric slope is 1.84–1.89 mrad. Adding same-direction radial eccentricity gives 4.24–6.45 mrad before internal error. Including independent d2/d3 phases and 10 µm internal variation gives an adverse equivalent slope up to 8.22 mrad across the tested l14 endpoints. This is the geometric demand if tilt at the lip did all the work. Mechanical tilt effectiveness depends on the force arms in the solver.

**Proposed trial arrangement.** Machine six pivot cartridges located circumferentially and radially by a common cage. The cage has a continuous hoop behind the heel pockets and an integral flexure sleeve with a common rear collar. Separate cassette keepers retain pins during insertion. Each cartridge follows the common cage plane plus its small individual elastic stroke. The old six loose cheeks and an axially loose flange cannot enforce rigid-body tilting. Provide positive anti-rotation, a captive rear stop and a second compliant centring support. A sliding cassette can bind under the pin moment. The load path below needs a moment-resisting flexure before a build.

The 3a carrier radius 13.93 in the Ø28 bore gives 70 µm radial clearance from z 24.5 to 38.5. The tie nut radius 13.90 gives 100 µm at the rear ending at z 73. The spacer radius 6.82 leaves 180 µm at the disc seat and 280 µm at the disc ID. With 70 µm at both ends the tilt limit would be 2.89 mrad. The two actual limits give 3.51 mrad. The short-guide calculation uses a crowned 4 mm land centred at z 28 with front limiting edge z 26 and relief behind. The relief must clear both ends of the crown. A straight land has less freedom. The 300 µm rear stop in that comparison requires a relieved sleeve at the pack, including tolerance and hot reserve.

| End limits, radial µm | Tilt limit mrad | Minimum face, cam stuck and free pack, 10 µm plus adverse eccentricity | Imbalance at opposite stops, g mm | Maximum same-side offset, g mm | 15k load at same side |
|---|---:|---:|---:|---:|---:|
| Existing 70 / 100 | 3.51 | 29.77% | 1.46 | 7.60 | 18.8 N |
| Wide 150 / 150 | 6.19 | 37.55% | 5.10 | 14.31 | 35.3 N |
| Short 70 / 300 | 7.87 | 59.75% | 3.92 | 13.27 | 32.7 N |

These are separate geometric extremes and jam sensitivities. The 95.4 g moving mass uses 3a STEP volumes with the revised jaw. Opposite-stop couples about z 28 are 67, 87 and 237 g mm². If the entire 85 g reaction-pack envelope follows, same-side unbalance becomes 15.24, 27.06 and 31.93 g mm. Actual discs move differently. No balance grade is assumed. Recheck two planes through repeated clampings with each holder. Full stop travel is not usable under cut. At z 15 the opposite-stop offsets can reach 103, 209 and 157 µm respectively before the holder limits motion. The nominal 39 µm front reserve disappears. The guide is not the only constraint.

For pure eccentric axial drive, the opposing contact friction ratio 2μe/L is about 0.035 with μ = 0.10, e = 8.5 and L = 48.5 mm. Across a 4 mm land alone it becomes 0.425. Neither alone implies self-locking. At 10.09 kN the latter can cost 4.29 kN. Canted shoes, friction, thermal closure, chip ingress, sleeve clearances and square stop contact on release remain possible jam paths. Limit stops cannot provide a repeatable neutral position. Prefer controlled cam compliance with a close centred cage over either extra-play option.

**Reaction stack.** Differentiating the existing 4-series × 4-parallel disc equation at every operating position gives 5.11–5.81 N/µm and force 7.84–10.09 kN. Integrating a distributed ring at r = 10.4 mm gives 276–314 Nmm/mrad. Using the inner and outer radii alone gives a wider 129–546 Nmm/mrad sensitivity. Actual ring rocking stiffness depends on which edges bear and slide. [SPIROL, parallel stacks](https://www.spirol.com/resources/white-papers/how-to-determine-the-proper-disc-spring-stack-configuration/) suggests 2–3% force allowance per sliding surface. Applying the high end to three interfaces gives ±9% force and a first-moment estimate 2×0.09×Fc×10.4/π = 4.67–6.01 Nm. A 0.08 lateral friction coefficient at the rear is a trial. The free cam takes nearly all first-harmonic correction with that moment threshold. The pack stays stuck in that branch. A sliding pack and a stuck cam are different histories. A separate ±9% reaction and ±6% main stack allowance gives a 10.085–15.028 kN force sensitivity. Do not count friction a second time if measured installed forces already include it. Measure hot and cold force, moment, tangential breakaway and reversal loops on real packs. The parts list contains envelopes, so the actual tilt law is open.

**Cam.** The stepped prestressed beam uses the 3a Ø5.5/2.8 neck, Ø8 shank, M10 joint envelope, collar and Ø8.4/3 tube through the proposed first support at z 127. The receiver bore at the button has 755 µm nominal radial room at minimum d2. The Ø10.30 sleeve over Ø8 has 1,150 µm. The nearby Ø9.30 carrier opening allows 650 µm over Ø8. These gross clearances do not represent assembled free travel through the six contacts. A 150 µm design stop was included in the reduced calculation. The first-harmonic requirement at 10 µm is at most **53.1 µm** in the linear free-cam estimate. The sampled cases at nominal l14 needed up to 42.1 µm. Exact hot sliding clearance at all positions remains open.

| Assumed first fixed support | Static lateral stiffness N/µm, 4 kN | First isolated frequency | Side force for 50 µm with pad moment |
|---|---:|---:|---:|
| z 80 | 0.481 | 1,468 Hz | 23.5 N |
| z 127 | 0.161 | 637 Hz | 8.0 N |
| z 300, unsupported extension | 0.023 | 130 Hz | 1.14 N |

At z 127 the synchronous estimate at 15,000 rpm is 0.138 N/µm. A 60 µm shift takes about 8.2 N and 0.86 mrad slope, adding 1.03 g mm or 2.53 N. The unsupported extension crosses a mode before operating speed. The real rear pilot and threaded-joint compliance have not been specified. The calculations bracket them. The isolated rod is not a rotor qualification.

[Spin check](../scripts/spindle/c32_balance.py) subtracts the rigid mass centrifugal stiffness from the released lateral and tilt system. With only a trial 1 N/µm rear centring support, the condensed tilt tangent at speed is **−116 to −62 Nmm/mrad** even excluding pack mass. Including the pack envelope gives −320 to −263. A trial additional 1 N/µm radial support at the pivot plane restores at least +1,196 Nmm/mrad in this sensitivity. The free-cam sharing results are centred static solutions. They cannot establish stable running. A preloaded pair of symmetric centring flexures at the pivot and rear planes is the preferred bench hypothesis. Recheck assembled modes, support cross-coupling, gyro effects, spring participation and balance before spinning.

## Elastic seats and 200,000 cycles

Trial slotted tie, six 47° tensile sectors at r = 5.2…6.8 with free length 16.54 mm between z 40 and 56.54. Area 7.875 mm², minimum circumferential slot chord 1.18 mm, E = 210 GPa. This gives EA/L = 100 N/µm per pin seat. Keep the slots open toward the individual seats with one common rear collar. The free length is an equivalent elastic length, and the slot terminations and restraint need a local FE model. For comparison at 10 µm, 1,906 N pin load stretches a sector 19.1 µm. The force arms are critical.

The sector centroid is at r 5.868, second moment 1.756 mm⁴, extreme fibre 1.099 mm. Use multiplier 2 as an unverified notch sensitivity on F/A + Fec/I. At residual e = 0.05 mm the peak stresses are 520 MPa equal, 603 MPa with 10 µm, 794 MPa with added axial lobing and **1,129 MPa** in a high radial-lobe sample. Trial axial Goodman screen 949 MPa. The last case fails. If the cage cannot react the offset from r 8.5, calculated elastic peaks are **5.83–12.66 GPa**, far beyond yield. Reject a simple slotted tube alone. An 8 mm anti-rock guide would lose up to 235 N per seat at μ = 0.10 in this example. The ideal 100 N/µm calculation gives the design the benefit of frictionless local motion.

On the centred two-lobe example, reducing physical seat stiffness to 25, 10, 5 and 2 N/µm gives 1,812, 1,429, 1,208 and 963 MPa respectively at the same force-direction sample. The respective minimum total pulls fall to 10.83, 10.54, **10.10 and 8.98 kN**. A single softer unpreloaded seat cannot solve both problems with these packs.

### Front blend comparison

[Shape and FE runs](../scripts/spindle/c32_fe.py) · [Stress recovery](../scripts/spindle/c32_stress.py)

| Variant | Equal tension MPa | 10 µm ideal tension MPa | Rigid front clearance at l14 = 0.20 / 0.30 / 0.40 mm, µm |
|---|---:|---:|---:|
| R0.52 | 1,265 | 1,458 | +51 / +92 / +92 |
| Retained R0.62 | 1,254 | 1,452 | **−25** / +39 / +50 |
| Tangent R0.50 into R0.76 | 1,185 | 1,357 | **−30** / +33 / +50 |

The last variant lowers stress but consumes clearance. The R0.62 search uses all integration points, six influence loads and convex load-box pruning to 0.5 MPa on the sampled force grid. An independent remesh changes the previous 1,214 MPa result. The present 13,938 and 24,777 element meshes give 1,254 / 1,254 MPa equal and 1,452 / 1,454 MPa at 10 µm. Treat the earlier mesh variation as uncertainty. The same pin fixation and prescribed traction bands remain approximations. These loads are projected onto unground structural models with separate contact calculations.

At 12.5 and 11.5 kN ideal caps the compound blend reaches 1,284 and 1,196 MPa at 10 µm before holder error. The retained blend reaches 1,371 and 1,278. Even at 11.5 kN it reaches **1,737 MPa** with the 15 µm axial lobe. The hypothetical limiter preserves the force directions and clips the mean only. It is not an installed regulator.

[Uddeholm Caldie p.4](https://www.voestalpine.com/highperformancemetals/usa/app/uploads/sites/294/2025/05/tech_uddeholm-caldie_en.pdf#page=4) gives 1,900 MPa tensile proof, 2,500 MPa tensile strength and 1,030 MPa fully reversed reference. Using the [WPI fatigue factors, pp.5–8](https://users.wpi.edu/~cfurlong/me3320/lect14/Lect14.pdf#page=5), ground surface factor 1.58×2500^(−0.085) = 0.813, trial size factor 1.189×14.16^(−0.097) = 0.919. The circumscribed neck diameter is a conservative size proxy. Extrapolation to hardened tool steel and the specimen reference are uncertain. Corrected bending endurance 769 MPa gives zero-to-peak Goodman limit **1,177 MPa**. All three variants fail even at equal load by this screen. The seat axial comparison uses a 0.70 loading factor and unit small-size factor. No endurance test or specific 200,000-cycle S–N curve is available.

[Tool-steel peening study](https://www.jstage.jst.go.jp/article/matertrans/advpub/0/advpub_MBW200922/_article/-char/en) motivates a trial, without assigning its process to Caldie. A retained −200 MPa mean shift at the critical depth would raise the calculated peak screen to 1,271 MPa. It would not reduce applied stress or restore clearance. Mask lip, cone and pin bore. Require residual-stress depth, relaxation, distortion and fatigue measurements before any credit.

## Annex A, roughness and contact

[Force and hardness sensitivities](../scripts/spindle/c32_annex.py) use the supplied 2020 Annex A. PSC 32 guidance is 15 kN and at least 80% of that force at the flange for the stated mating tolerance conditions. The fraction describes axial force. The project separately requires 90% closed area. Use neither as a substitute for the other. The guidance permits application-dependent force. 16 kN remains an unverified automatic ceiling.

| Total pull | If full pull acts on face, centred | If 80% acts on face, centred | At 80% plus adverse 4.40 Nm |
|---:|---:|---:|---:|
| 10.4 kN | 92.32% | 68.42% | 63.13% |
| 10.973 kN | 96.98% | 73.46% | 68.21% |
| 11.5 kN | 99.55% | 77.98% | 72.61% |
| 12.5 kN | 100% | 87.62% | 80.74% |
| 15 kN | 100% | 100% | 98.95% |

Below 15 kN the 80% cases are sensitivity estimates. There is no guaranteed minimum fraction available here at lower pull. This conservative moment allocation puts the full cutting moment on the flange and gives no restoring moment credit to the polygon. With actual face force Q and adverse pull moment M, solve Qe = 1,000 hypot(70,22+e) + M and integrate only compressed area on r = 12.6…15.65 mm. For 90% closure the minimum face force is 10.187 kN centred or 10.778 kN with 4.4 Nm imbalance. At 10.4 kN even the centred case needs 97.96% of pull at the flange. With an assumed 80% force share the implied total thresholds are 12.734 and 13.472 kN. Actual taper and flange sharing require measured joint compliance and fit.

For a hypothetical 15 kN total and the same jaw force directions the highest computed tensions are **1,411 MPa equal, 1,605 MPa at 10 µm and 2,064 MPa with the additional axial lobe**. Smooth contact estimates at the maximum normal force in each case are 3.20, 3.34 and 3.62 GPa. At the absolute 10.4 kN floor plus the axial lobe and 10 µm mismatch the stress is still **1,634 MPa**. This excludes a force-only fix within the present design. The model has no qualified 15 kN setting. With both packs at 90% even proportional variation alone would require 16.67 kN new to retain 15 kN, above the provisional ceiling.

**Hardness.** The owner's Annex A.4 recommendation for the internal groove, polygon and face is HRC 42 minimum. HRC 51 concerns the separate external changer groove. [Industeel hardness comparison, p.88](https://industeel.arcelormittal.com/wp-content/uploads/2021/02/Industeel-Superplast-mould-steels-user-guide-EN-1.pdf#page=88) gives roughly 412 HV at 42 HRC or a 4.04 GPa indentation scale. The centred two-lobe case reaches 3.95 GPa at the smooth surface. Even that is approximately 98% of the illustrative indentation hardness. The assumed 60 HRC jaw has an approximate 6.84 GPa indentation scale per the [prior comparison](spindle_3a1.md). Neither scale is a cyclic contact allowable. Actual hardness, case depth, residual stress, contact strength, lubrication and permitted holder loads are open. An indicative shear depth for the 2.60 mm² patch over about 7 mm is 0.145 mm. Require a hardness traverse beyond that depth, including the transition to core. No minimum case has been inferred.

**Ra 1.6 µm sensitivity.** Roughness alone cannot give an asperity pressure or friction coefficient. Use an illustrative transverse sinusoid of amplitude πRa/2 = 2.51 µm and pitches 100, 250 and 500 µm. [Westergaard sinusoid model](https://www.frontiersin.org/journals/mechanical-engineering/articles/10.3389/fmech.2020.00045/full) gives full contact pressure scale p* = πE* a/λ. At mean local pressure p use 2√(p p*) for p below p* and p + p* otherwise. At smooth 3.40 GPa, ideal elastic peaks are **11.13, 7.04 and 5.22 GPa**. These exceed the HRC 42 indentation scale. Expect flattening and redistribution. The estimates cannot predict the plastic peak, particularly when wavelength approaches patch width.

As a friction scenario allow one quarter of the mean absolute surface slope as additional ploughing resistance. This gives +0.025 / +0.010 / +0.005, so a 0.08 baseline could exceed 0.10. A holder-only change 0.06→0.14 shifts the nominal angle 41.8°→46.0° and pull 13.456→13.434 kN in the rigid equilibrium. Full-system friction and seating history have much greater uncertainty. [Running-in evidence](https://iopscience.iop.org/article/10.1088/2051-672X/ae0058) supports peak flattening, without supplying a PSC-specific rate. A trial 25–75% peak loss is 0.63–1.88 µm normal, about 0.8–3.4 µm equivalent axial settling. Record friction, force, gap and profiles on first, second, fifth, tenth, fiftieth and hundredth clampings. Do not count wear-in as a designed equaliser.

## Opposed lock A

[Flank and tool stiffness solver](../scripts/spindle/c32_lock.py) · [Paired height error and carrier stability](../scripts/spindle/c32_balance.py)

**No tooth-count acceptance or stiffness-times-error criterion.** Use push-only normal springs and 1.5 µm RMS axial-equivalent residual after common rigid modes. Intersecting shaft and revised piston STEP faces gives individual surfaces 12.518 and 8.588 mm² but only **6.0969 mm² common per flank** at radius 35.80 mm. This is the geometric maximum. Peak pressure within a flank depends on measured profile, actual bedding and edge contact.

The 98–100 bar calculation includes 3,200 N losses on the low side, no loss credit on the high side, ±2,000 N axial, 2,000 N lateral, 44 Nm torque and 2,000 hypot(99.5,22) Nmm plus 98 Nm drag. These simultaneous extremes deliberately overbound the mixed load. Use 24 directions, both torque signs, both load bounds and 46 error maps including smooth, paired, isolated and seeded random errors. The first 5 µm slope is free to align. A jam invalidates that assumption.

| Pair stiffness N/µm | Fewest both flanks at 100 bar, diagnostic only | Largest flank mean MPa at 100 bar | All-map upper bound MPa at full area | Tool tangent stiffness N/µm at 100 bar |
|---:|---:|---:|---:|---:|
| 20 | 48 | 211 | 221 | 88–89 |
| 50 | 45 | 281 | 293 | 116–120 |
| 100 | 39 | 398 | 414 | 134–144 |
| 150 | 32 | 515 | 534 | 142–159 |
| 200 | 29 | 632 | 655 | 146–168 |
| 250 | 24 | **748** | 775 | 151–175 |
| 300 | 21 | **865** | 896 | 154–180 |

Pressure is normal force divided by measured overlap. The bound uses the distance of the nonnegative equilibrium projection from the zero-error solution, ≤ √96 × 1.5 K/2 in axial force norm. It does not bound a local edge spike. A separate case uses the **same height error on both sides** of each tooth. A single proud tooth, residual 10.06 µm at the high location and 1.5 µm RMS across all 48, gives **660 MPa** at K = 300 with all 48 pairs engaged. A high count does not ensure acceptable pressure. At 98 bar the isolated-flank case still reaches **863 MPa**.

**Pressure comparison.** [GWJ Hirth strength method §21.3](https://www.eassistant.eu/fileadmin/dokumente/eassistant/etc/HTMLHandbuch/en/eAssistantHandbch21.html) uses the [parallel-key ductile pressure method](https://www.eassistant.eu/fileadmin/dokumente/eassistant/etc/HTMLHandbuch/en/eAssistantHandbch16.html). Use a candidate [Ovako 42CrMo4 M +QT, mechanical table p.3](https://steelnavigator.ovako.com/steel-grades/42crmo4/pdf#page=3) with minimum proof 650 MPa for the specified 40–100 mm stock range. Require that strength on both members after processing. With support, hardness and peak factors all set to unity, the unfactored reference pressure is 650 MPa. This is a sourced static screening basis. It is not a vendor cyclic flank rating. Larger stock, grade, hardness, interrupted load, galling, proof factors, real patch and contact fatigue need qualification. At K = 300 the sample needs 8.11 mm² even before a safety factor. Actual area cannot reach it. Even 75% area as a sensitivity gives 1,153 MPa. No permission to increase oil pressure.

**Tipping and slip.** At 98 bar the worst eccentricity is 13.21 mm, within the support polygon. The zero-error equilibrium stays strictly compressive with 30.9 N minimum axial component per flank after torque. All sampled active contact matrices retain rank six. Allowing for moment and shear gives a frictionless form-lock torque capacity lower screen of 228 Nm at 98 bar and 264 Nm at 100 bar against 44 Nm. These results exclude gross tooth climb in the stated rigid model. No verified local Coulomb stick margin, no wear proof and no guarantee through torque reversal. Pins and dogs allow up to 65.9 µm reversal travel at the 22 mm offset. A no-slip lock in use is **unproved**. Retain the local pilot check, pressure sensing and independent relief in the previous schematic. Hot pressure retention remains a physical test.

**Tool stiffness.** Condense the 3a Timoshenko shaft with B/A bearings at z 0 and 29.5. Add the 6-DOF tangent stiffness of active contacts, allowing axial piston motion. Project lateral translation, slope and twist to the rigid 70/22 point. The table assumes take-up complete, fixed lock backing and an infinitely stiff tool and holder joint. Free bearing path gives 25.67 N/µm at the point. The table excludes yoke, hose, housing, dog and actual tool compliance. The calculated elastic range corresponds to about 5.5–11.3 µm per kN. Dead travel can dominate. No minimum installed stiffness is certified.

**Manufacturing.** [FLOHR ground Hirth serrations](https://www.flohr-industrietechnik.de/en/products/gears/hirth-tooth-profile-ground.php) lists ±2 arcsec typical and ±3 guaranteed indexing. At this pitch ±3 arcsec is ±0.521 µm circumferential. Indexing accuracy cannot establish individual axial tooth-height RMS or patch area. Request matched grinding, loaded contact maps and metrology at every one of the 16 required registrations and at temperature. The 1.5 µm RMS here is the specified analysis case. Its process capability for this part remains open.

## Disposition

1. The gripper fails the universal holder requirement with an allowed load pattern. Keep the four 3a.1 reference features. Do not release the proposed simple slotted seat or either enlarged guide. A compatible future clamp needs independent low differential stiffness at high common preload and a verified reaction path.
2. The rig should resolve individual loads and distinguish taper and face reactions before a life test. Qualification of real holders and of the hydraulic and stored-energy safeguards remains essential.
3. Lock A needs measured topography, elastic backing, backlash and pressure evidence. A pressure-limited design at the high stiffness end needs more true contact area or controlled load redistribution. The former 94.24 bar threshold no longer applies.

**Stop at 3a.2.** Calculations only. No standard pages, sourced drawings or external CAD have been added.
