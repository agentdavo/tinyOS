# PSC 40 gripper · 4a.6

**Keep the revised crown for testing. Nominal pressure and edge checks pass on both finer jaws for 22572 and in all 145 outstanding three-lobed rows on the direct batch grid. Manufacturing robustness remains open.** A 0.050 µm high spot amplitude at a 0.30 mm wavelength gives **2,780.3 MPa**, exceeding the estimate by **10.3 MPa** on 22572. The ideal ground shape clears the tool envelope in the numerical screen. Demonstrate the surface on a coupon before relying on that result.

![Mesh comparison, ranked peaks and crown modification](../build/spindle/4a6/convergence.png)

[Mesh and contact results](../build/spindle/4a6/direct.csv) · [Every flagged holder](../build/spindle/4a6/holders.csv) · [Form error trials](../build/spindle/4a6/form.csv) · [Numerical procedure](../scripts/spindle/phase4a6.py)

**Scope and status.** Calculation only. Case numbers are zero-based input rows, jaw numbers start at one. Dimensions are in mm unless marked. Counts, numerical settings, mesh sizes, pressures, margins and residuals below are **calculated**. Candidate dimensions, process settings, material and friction models and error disturbances are **estimates**. Owner-supplied holder sizes, runout and the internal HRC 42 recommendation are **standard** inputs. The 2,770 MPa pressure screen at that hardness is an **estimate**. Zero loaded edge cells and the 1,050 MPa tension ceiling are project requirements. Manufacturer data are marked **catalogue**. Anything unverified stays **open**.

## 22572 and discretisation

Case 22572 uses new springs, 15,000 rpm, 10 µm spread, three-lobed positions and radii, 0.06 at groove, cam and pin and 0.10 at the guide. The peak occurred on jaw 2. Same-grid comparisons give the following peak cell pressures in MPa.

| Local lip size | Tetrahedra | 30 × 72 | 36 × 88 | 44 × 120 | 54 × 144 |
|---|---:|---:|---:|---:|---:|
| 0.130 | 24,639 | — | **2,796.6** | **2,818.5** | — |
| 0.085 | 45,661 | 2,683.7 | 2,678.0 | 2,713.8 | — |
| 0.065 | 61,245 | — | 2,715.9 | 2,692.7 | 2,707.5 |

Dashes mean untested combinations. The coarse jaw exceeds the limit by 26.6 and 48.5 MPa. Refining the volume at 44 × 120 changes the peak by −104.7 then −21.1 MPa. At 36 × 88 the changes are −118.6 then +37.9 MPa. On the finest jaw, refining the contact grid changes the peak by −23.2 then +14.8 MPa. The last shift is 0.55% of the finest result. The last two jaws span 2,678.0–2,715.9 MPa, leaving at least 54.1 MPa on the tested grids. Those are observed differences, with no assumed order of convergence. The sign reversal precludes a reliable single extrapolation. The peak is numerically stable enough for a nominal design comparison. A certified upper bound remains open.

The force field independently approaches agreement. At 36 × 88 the sum of absolute cell force differences divided by total normal load falls from 4.45% to 1.51% on volume refinement. At 44 × 120 the last volume change gives 1.76%. The last grid change gives 3.11% using area-overlap projection onto the smaller grid. The maximum change in any one jaw’s total normal load is then 0.45 N. No smoothing or projection enters the peak criterion. [Force differences](../build/spindle/4a6/changes.csv).

On the finest pair the six axial contributions are 1,947.5 / 2,573.9 / 1,947.5 / 2,622.1 / 2,000.2 / 2,622.1 N, totalling 13,713.2 N before rounding. Cam offset is 1.18 µm. The nearest loaded centres are 357 µm from the open break, 447 µm from the floor and 197 µm from a side. At 44 × 120 on this jaw the maximum sampled first principal tension is 502 MPa. Tension was not recomputed on every grid.

**What was refined.** The 4a.5 volume model has quadratic tetrahedra, a fixed pin, a distributed forward cam reaction and a 0.52 background size. Only the local lip size changes along the volume refinement axis. Contact cells cover the 90° blank quadrant by local azimuth. Each cell's displacement and force use the same area-averaged transfer, using 3 × 3 quadrature. The 3D solve acts on the nominal jaw with the crown applied to the initial gaps. The holder retains its elastic half-space. The six jaws, floating cam, six ties, guide drag, sliding direction, spring reactions and moving normals are solved together. A spline compliance accelerates the iterations. At each outer iteration the volume solution supplies a correction for the actual force vector, with no pressure rescaling. The direct test includes active normal error, potential penetration of detached allowed cells and the cam projection. The stop is 1.6 nm for new direct fields. Residuals describe iteration accuracy only.

## The three-lobed rows

I reran all 38,894 inherited rows at both jaw spreads. All 77,788 converged. The 21 × 20 screening grid has no centres in the altered band, so it provides a consistency check only. At 10 / 5 µm spread through 5% spring loss and 0.06–0.10 friction, the full matrix still has 707 / 675 high-pressure, 484 / 474 open-end and 4,364 / 4,353 side flags. That includes legacy extreme stacks with runout added to limit sizes. The bounded diagnostic retains 8,824 operating rows per spread and has 226 / 225 high pressures, 4 / 5 open ends and 1,989 / 1,984 side flags. Counts overlap.

I repeated the flagged bounded rows and controls at 27 × 32, which puts the outer columns in the modified shoulder. No side or arc flags remained there. There were 77 / 68 high pressures. The same IDs were still high on the condensed 44 × 36 repeat, with no edge flags. All 145 went to the direct 3D check. The direct batch uses the 45,661-element volume at 30 × 72, the same local compliance and full feedback as the 22572 refinement test. The [screen results](../build/spindle/4a6/confirm.csv) remain separate. No general pressure offset has been subtracted.

| Jaw spread | IDs | Distinct equilibria | Pressure range MPa | Least margin MPa | Closest open / floor / side centres µm | Total pull kN |
|---|---:|---:|---:|---:|---:|---:|
| 10 µm | 77 | 19 | 2,638.9–2,683.7 | 86.3 | 194.5 / 444.5 / 168.5 | 13.066–13.946 |
| 5 µm | 68 | 16 | 2,648.2–2,675.8 | 94.2 | 248.8 / 447.5 / 168.6 | 13.427–13.947 |

22572 is the highest-pressure representative at each spread. All rows have zero force in the boundary cells and in the last 50 µm of the open end. Maximum loaded |v| is 0.960675. The maximum direct displacement residual is 1.54 nm. The independent equilibrium check gives force errors below 0.011 N and pivot moment errors below 0.153 N mm. The 30 × 72 result for 22572 is 23.8 MPa below its finest value. The other rows do not have individual convergence studies.

The previous refined fields for 21210, 20743 and 18554 remain admissible on the revised shoulder. On their 44 × 120 grids the greatest loaded |v| is 0.945, 0.913 and 0.945 respectively, all inside the join. The loads transmitted to the 3D domain are unchanged. I recomputed the gap and force checks with the new profile, including unloaded cells. The respective peaks remain 2,461.3, 2,217.3 and 2,504.8 MPa. The same check on the prior 22572 field gives |v| up to 0.9607 and 2,713.8 MPa. Its new independent direct iteration agrees within 0.01 MPa.

**Traceability.** The 4a.5 list covers the surviving pressure flags from the bounded operating screen. It does not span every possible three-lobed waveform. It uses the owner’s 30 µm axial and 50 µm radial indicator ranges. Every listed ID remains in the [index](../build/spindle/4a6/index.csv). Exact repeats share a calculation. For these R1 grooves the two radius-dependent square roots that locate the arc centre cancel. Varying the groove break can still clip the patch. The [audit](../scripts/spindle/c46_audit.py) reconstructs the groove, allowed cells, free gaps, normals, loads and pivot moments for each ID separately. It requires positive loads to lie on the allowed arc and checks for penetration on newly available cells. A failed check requires a separate solve. Spreads are never pooled.

**Edge definition.** An arc edge is the first or last available cell on each meridian, a side is the outermost column. Distances refer to loaded cell centres. There is no extrapolation to a continuum gap, and the neighbouring straight run is outside this contact model. No conforming holder has been excluded to meet a criterion.

## Grinding the variable crown

The design keeps the R0.83 one-piece jaw and 7° floating cam at z 14.5. The pack, draw and tie rates remain 11,700 N, 2,300 N and 6.5 N/µm respectively. Preserve the [4a.5 meridian and angular coefficients](spindle_4a5.md). Let v be signed chord position divided by local blank half-width. Retain the quadratic term A(γ)v² across the full width. Modify only the shared logarithmic term L, in µm, outside |v| = 0.962.

* At the join retain L = 11.716374, first derivative 161.488682 with respect to |v|, second derivative 4,407.848120.
* Over the next 0.006 of half-width, ramp the second derivative to 21,004.832188 with 3t² − 2t³, where t runs from zero to one. Hold that second derivative constant to the side. Integrate twice from the join. This matches depth, slope and curvature there and keeps L(1) = 31.216. Use [the function](../scripts/spindle/c46_profile.py) at full precision.
* The changed band is about 139–155 µm wide. The maximum additional removal is 3.686 µm. The smallest transverse radius of the **depth graph** rises from 0.0241 to 0.645 mm and maximum end slope drops from 38.27° to 14.25°. The graph radius alone cannot determine gouging on a convex workpiece. [Transverse results](../build/spindle/4a6/curvature.csv).

**Access screen.** Grind the loose jaw. As a **catalogue** dimensional reference, [PFERD, p. 30](https://assets.pferd.com/pfd/products/pdfs/wzh25-catalogue-5-web-int-en.pdf#page=30) lists BKU-A 1,0/3 B 64, order 36301006, spherical head Ø1, shank Ø3, L4 10 and L2 44. The assumed full-radius point and neck envelope need verification. This reference establishes no form accuracy.

The first 30° trial interfered with the conservative rear shoulder envelope. The revised calculation offsets the surface by 0.50 along its outward normal and aims the point axis 48° toward decreasing blank angle from that normal. Carry the relief through the tangent into the R0.82 neck fillet, then fade it to zero over 65° of fillet angle with a quintic smoothstep at the same normalised chord station. At the other end continue into the unused front band. These are estimated finishing allowances outside the contact domain. No stress credit is taken for the blend change.

Across the sampled lip the principal curvature range is −1.719 to −0.0016 per mm in the outward-normal convention. The normal offset stays regular and the sampled sphere does not gouge. Model the neck by a radius 0.5 envelope to 7.5 from sphere centre and a radius 1.5 shank thereafter, deliberately bringing the larger shank forward. At sampled tool locations from 0.25 along the axis, estimated clearance exceeds 0.17 mm including the axial station correction. [Surface checks](../build/spindle/4a6/access.csv) and [sampling equations](../scripts/spindle/c46_grind.py). This tests ideal geometric access over the working band. Actual grit envelope, tip-to-neck transition, fixture, wheel wear, travel through the lead-outs, achievable finish and gauging uncertainty are **open**.

### Sensitivity to grinding error

The [form screen](../scripts/spindle/c46_form.py) perturbs normal depth on all six jaws together, updates contact and the spring equilibrium, and holds the previously converged volume correction fixed. It tests the fine 22572 volume and the other three refined targets at 44 × 120. Each error is applied separately, in both directions. Smooth errors include a change to the coefficient of v², a transverse bias proportional to v and a linear slope along the meridian. Waves are cosines versus developed R0.83 arc length at the original hot spot. Amplitudes here are one-sided, half the peak-to-valley value.

On 22572, changing the v² coefficient by ±0.50 µm gives 2,683.9–2,701.5 MPa. The adverse 0.80 mm wave at 0.10 µm amplitude gives 2,737.7 MPa. At 0.30 mm wavelength the adverse 0.020, 0.050 and 0.100 µm amplitudes give 2,739.2, **2,809.0** and **2,925.4 MPa**. The latter two exceed the limit by 39.0 and 155.4 MPa in this sensitivity model. No edge cells carry force in these trials.

Across 108 perturbation and control runs, the only two pressure failures were the adverse short waves on 22572. The other peak values were 2,655.7 MPa on 21210, 2,418.3 MPa on 20743 and 2,750.9 MPa on 18554. Every boundary remained unloaded. The smallest open-end centre distance was 60.4 µm on 20743. The 19.1 MPa remaining margin on 18554 warrants a direct check if the measured trace shows short-wave error.

**Direct ripple check.** I then let the jaw deflect again for every iteration of the adverse 0.30 mm meridional wave on the 0.085 lip mesh at 44 × 120. The high spot is centred on 31.70° on every jaw. These are project challenges, with no supplier tolerance implied.

| Amplitude µm | Peak MPa | Margin MPa | Loaded edge |
|---:|---:|---:|---:|
| 0 | 2,713.8 | +56.2 | none |
| 0.020 | 2,740.2 | +29.8 | none |
| 0.050 | **2,780.3** | **−10.3** | none |
| 0.100 | **2,844.4** | **−74.4** | none |

The fixed-correction trial gave 2,809.0 MPa at 0.050 µm on the finer volume. Use the [fresh 3D results](../build/spindle/4a6/ripple.csv) for the adverse wave. Linear interpolation of the two closest direct trials puts the crossing near 0.042 µm amplitude, about 0.085 µm peak to valley. It is conditional on wavelength, phase, the tested mesh and contact model. Even the passing 0.020 trial leaves less margin than the 37.9 MPa change between the last two volume meshes at 36 × 88. A drawing tolerance cannot be inferred.

**Process recommendation, estimate.** Use a sacrificial jaw or matched hardened coupon first. Finish loose from a repeatable pivot and side datum, map the actual point radius, compensate its offset, keep the finish motion continuous across the join and verify both shoulders after dressing. A 5 µm transverse step gives an idealised geometric scallop of about 0.012 µm using (2 + 1.719) × 0.005² / 8 mm. This is at the pitch of the step. It places no bound on ripple at 0.30 mm. Measure meridional traces through and alongside the hot spot with 0.015 mm sampling or finer, separate form, waviness and roughness, and document repeatability against the 0.020 µm trial amplitude. Use the measured 3D residual map in the coupled calculation before assigning any manufacturing allowance. Neither a generic roughness limit nor the catalogue grit designation proves that surface.

## What remains open

The direct result closes the outstanding **nominal batch** in the stated model. It does not establish universal acceptance. The original full-stack screening flags and 0.14 friction challenges remain separate from bounded operating rows. A coarse pass elsewhere does not preclude a finer-grid peak. The numerical pressure criterion does not establish groove life or prevent local yielding in every holder. Actual hardening depth, the holder wall and adjacent straight, mixed sliding, rough contact, manufacturing errors, release and fatigue remain open. No tool-running approval, CAD change or new standard value.

**Reproduce.** Run `python -B scripts/spindle/phase4a6.py` from the repository root with the prior 4a.2 seating arrays, 4a.3 basis, 4a.4 solver and 4a.5 reference fields. Requires the existing Windows Python, NumPy, SciPy, Netgen/NGSolve, Matplotlib and g++ with OpenMP. The [runner](../scripts/spindle/phase4a6.py) processes mesh factors serially. It reuses completed direct NPZs. For a fresh run use an empty 4a6 output directory. [Direct solver](../scripts/spindle/c46_solve.py) · [Ripple trials](../scripts/spindle/c46_wave.py) · [All raw fields](../build/spindle/4a6/) · [10 µm population](../build/spindle/4a6/summary10.csv) · [5 µm population](../build/spindle/4a6/summary5.csv).
