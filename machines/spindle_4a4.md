# PSC 40 gripper · Phase 4a.4

**Both profiles clear 20743 and bring 18554 below 2,770 MPa. Neither passes the full holder requirement. Keep the narrow relief as a calculation reference and hold CAD.** Calculation only. The one-piece jaws, six independent ties and floating forward cam are unchanged. [Pressure maps](../build/spindle/4a4/contact.png) · [Direct checks](../build/spindle/4a4/checks.csv) · [Narrow population](../build/spindle/4a4/summary10.csv) · [Wide population](../build/spindle/4a4/wide/summary10.csv)

**Status key** — Results, counts and numerical settings below are **calculated**, including the reported mesh and search sizes. Shape and mechanical inputs are **estimates**. The supplied PSC 40 dimensions, size limits and runouts are **standard** inputs as interpreted by the owner. The HRC 42 internal-groove recommendation is **standard** and the 2,770 MPa ceiling based on it is an **estimate**. Pull, closure and tension thresholds are owner criteria. **Open** means no acceptance credit. No new catalogue inputs. Case IDs are zero based, jaws numbered from one. Unless indicated, units are mm, N and MPa.

## Decision by case

| Calculated direct result at 10 µm own error | 4a.3 | Narrow relief | Wide relief | Decision |
|---|---:|---:|---:|---|
| 20743 open-end row load, N | 291 | 0 | 0 | Clear on both |
| 20743 six-jaw peak | 2,034 | 2,281 | 2,689 | Both under estimate |
| 18554 six-jaw peak | 2,832 | 2,610 | 2,675 | Margins 160 and 95 |
| 19301 six-jaw peak | 2,661 | 2,328 | — | Narrow passes |
| 22572 six-jaw peak | — | **3,060** | **2,788** | Over by 290 and 18 |
| 21210 six-jaw peak | — | **2,805** | **3,084** | Over by 35 and 314 |
| 21416 six-jaw peak | — | 2,586 | **2,824** | Wide over by 54 |
| Highest jaw tension in selected direct checks, criterion 1,050 | — | 682 | 618 | Sampled only |

Dashes mean no matching direct calculation here. The broad relief cuts 22572 by 272 MPa, yet jaw 2 is still 18 MPa high and jaws 4 and 6 are 14 MPa high. This small excess is within numerical sensitivity, so it has no positive margin. Row 21210 independently rules out the wide profile. It combines third-order axial variation, second-order groove variation, a true bore, nominal mean sizes, R1.0, l14 of 0.5, new springs, 15,000 rpm and friction 0.10. Jaws 2 and 5 reach 3,084 and 2,825 MPa at mean angles 56.54° and 57.24°. The largest axial pull is on jaw 4. Peak pressure cannot be inferred from the largest pull alone.

**Recommendation.** Keep the end roll-off. The two tested profiles trade pressure at 38° against pressure at 57°. If the study continues, vary the crown with meridian position and include the mixed-order holders directly in the search objective. Require a direct crossover check on 22572 and 21210 alongside the two original holders. Tightening the jaw set to 5 µm alone leaves pressure exceedances.

At 10 µm spread, the original and narrow results for 20743, 18554 and 19301 use 45,661 tetrahedra and 44 × 120 contact cells per jaw. On 20743 the open-end pressure falls from 1,368 to 0, the last-row force from 291 to 0 and the final 50 µm load from 507 to 0. The closest loaded cell centre is 61.5 µm inside the arc. On 18554 the peak drops by 222 MPa to 160 MPa under the estimated limit. The intermediate 24,639-tetrahedron 32 × 88 narrow check gave 2,460 and 2,645 respectively with unloaded ends. The finer result is the nominal comparison. The spread between grids is a sensitivity, not a safety factor.

The other direct comparisons use 24,639 tetrahedra at 36 × 88 unless indicated. On the narrow profile, all five bounded in-band end flags (20743, 21416, 21215, 21182 and 20841) clear at 44 × 36 with both jaw spreads in the reduced model. Direct feedback on 21416 still puts 16.1 N within the last 50 µm and the nearest loaded centre is 45 µm from the end. The boundary row itself is unloaded. [Dense rechecks](../build/spindle/4a4/edges.csv).

**Why the extra case matters.** Row 22572 has an R1.0 groove, l14 of 0.3, three aligned third harmonics at mean sizes and a 10 µm mismatch on jaws 1–3. New springs, 15,000 rpm, groove, cam and pin friction 0.06, guide 0.10. Its local bore diameter varies from 17.95 to 18.05, groove diameter from 19.95 to 20.05 and axial position from 17.485 to 17.515. These fit the supplied limits. On the narrow profile jaw 2 carries 2,588 N axial, 4,576 N normal at a mean angle of 38.09°. Jaws 4 and 6 each reach 3,028 MPa too. The failure is inside the patch. At the same 44 × 36 reduced resolution the narrow profile increases the 22572 peak from 2,880 to 3,161 while unloading the edge on 20743. That trade prompted the second search.

| Narrow profile, 10 µm | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| 20743 axial N | 2,002 | 2,610 | 2,021 | 2,476 | 1,919 | 2,398 |
| 20743 peak MPa | 2,255 | 2,026 | 2,281 | 1,911 | 2,138 | 1,902 |
| 18554 axial N | 1,955 | 2,643 | 1,955 | 2,643 | 1,955 | 2,643 |
| 18554 peak MPa | 2,236 | 2,610 | 2,236 | 2,610 | 2,236 | 2,610 |
| 22572 axial N | 1,931 | 2,588 | 1,931 | 2,636 | 1,984 | 2,636 |
| 22572 peak MPa | 1,961 | **3,060** | 1,961 | **3,028** | 2,013 | **3,028** |

The peak moves from jaw 2 to jaw 3 on 20743. The price of removing the edge load is an increase of 247 MPa in the six-jaw maximum. The narrow 20743 solve gives 13.426 kN pull and 4.93 µm sideways cam travel. On 18554 pull is 13.794 kN and cam travel is effectively zero by symmetry.

## Two lip profiles

**Estimated geometry.** Retain the R0.83 blank about (r,z) = (9.12229,18.61809). The 7° cam acts at z 14.50, r 4.10. Keep the 11,700 N common pack, 2,300 N draw and 6.5 N/µm ties. Only the normal gap function changes. For meridian angle γ in degrees from radial, let v be the signed transverse chord coordinate divided by local half width. Remove the following depth in µm along the blank normal.

```
depth = A exp(−0.5 ((γ − c)/σ)²) + D t³(10 − 15t + 6t²) + C ln(1 − k v²)/ln(1 − k)
t     = clamp((γ − start)/span, 0, 1)
```

| Estimated profile | A µm | c ° | σ ° | D µm | start ° | span ° | C µm | k |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [4a.3](spindle_4a3.md) | 0 | — | — | 0 | — | — | 32 | .985 |
| Narrow | 2.5 | 43 | 9 | 7 | 61 | 27 | 38 | .96 |
| Wide | 4 | 39 | 18 | 8 | 60 | 25 | 32 | .94 |

Narrow and wide refer to the width of the meridional relief. Both retain the full available jaw width. The central relief divides load across adjacent angles. The smooth open-end relief unloads the break. The logarithmic lateral crown changes the load at the two sides. The depth function covers the modelled quadrant. Tangency into the rest of the toe and a tolerance for grinding it remain **open**.

The first screen evaluated 1,802 entries on eight seats, retained 100 for a 27 × 24 grid and checked the leading three directly at 32 × 88. A second grid explored 2,592 combinations with lower crowns on three seats and retained 90. The narrow profile gave the lowest worst direct pressure among the first three finalists. After the population sweep exposed 22572, a further 1,400 samples plus the control targeted 20743, 18554, 22572, 21416, 19679 and 19301. The last pass compared the best 15 and the control at 44 × 36, penalising high peaks, end load and small margins. This is a sampled search. Global optimality is **open**.

## All inherited tolerance rows

Both profiles use the same 38,894 input rows at each of 10 and 5 µm jaw-length spread. Each set comprises 22,192 inherited rows, 4,096 interface-friction combinations and 12,606 additional 10% wear repeats. Includes the true and one-, two- and three-lobed cases, separate bore and groove phases and orders, all 62 uneven masks, rest and 15,000 rpm. Some combinations repeat. Counts describe solver rows, not production probabilities. There is no claim to enumerate every continuous surface or phase. No holder was excluded from the rerun.

For each profile and spread, all rows converged. The operating group below contains 20,728 rows with friction 0.06–0.10 and new or 5% reduced springs, including extreme stacks. The bounded diagnostic uses 8,824 of those rows. Counts overlap. Pressures are cell averages on the population grid. The open and side columns count loaded end and lateral rows. No closed-end flags occurred.

| Profile / own spread | Full over 2,770 | Full peak / case | Full open / side | Bounded over 2,770 | Bounded peak / case | Bounded open / side |
|---|---:|---:|---:|---:|---:|---:|
| Narrow 10 µm | 2,000 | 3,129 / 6847 | 424 / 0 | 625 | 3,116 / 22572 | 5 / 0 |
| Narrow 5 µm | 1,904 | 3,107 / 1667 | 419 / 0 | 580 | 3,105 / 22572 | 5 / 0 |
| Wide 10 µm | 1,385 | 3,358 / 17388 | 271 / 528 | 463 | 3,306 / 21210 | 1 / 241 |
| Wide 5 µm | 1,298 | 3,352 / 17388 | 260 / 513 | 415 | 3,311 / 21407 | 1 / 232 |

**Refinement.** I reran every bounded working row flagged for pressure or any edge on a 27 × 32 grid. All converged. On narrow, 474 of 630 flagged rows at 10 µm and 472 of 585 at 5 µm remained above the pressure limit. The only remaining end flag was 21416. On wide, 124 of 614 and 119 of 591 remained high, with no edge flags. The lateral flags disappeared with finer lateral sampling. The wide peak among the rechecks moved to 21216 at 3,066 and 3,069 MPa respectively. These counts cover only the flagged rows. For example, the wide 21416 result at 10 µm moves from 2,920 to 2,680 and then to 2,824 with direct volume feedback. Jaws 2, 4 and 6 in that direct solve reach 2,813, 2,798 and 2,824. A passing reduced result cannot establish compliance near the threshold. [Narrow rechecks](../build/spindle/4a4/flags10.csv) · [Wide rechecks](../build/spindle/4a4/wide/flags10.csv).

| Profile / own spread | Minimum new pull | Minimum −5% | Minimum −10% | Largest cam shift µm, new or −5% | Minimum face threshold N at 70 mm, new or −5% |
|---|---:|---:|---:|---:|---:|
| Narrow 10 µm | 13,120 | 12,468 | 11,817 | 36.02 | 1,080 |
| Narrow 5 µm | 13,127 | 12,475 | 11,823 | 35.43 | 1,080 |
| Wide 10 µm | 13,114 | 12,462 | 11,810 | 36.45 | 1,079 |
| Wide 5 µm | 13,121 | 12,469 | 11,817 | 35.83 | 1,080 |

**Pull passes at −5%** by only 62–75 N across the four sweeps. Row 7508 controls each minimum. At −10% row 29796 is 577–590 N short of 12,400 N. At 10 µm spread with new or −5% springs, individual pulls range from 1,656 to 2,793 N narrow and 1,660 to 2,783 N wide. The conditional face model retains at least 90% contact under 1,000 N at both 50 and 60 mm. These are estimated thresholds for the interface only.

**Interpreting the flags.** The first and last admissible meridional cells follow the local arc at each lateral position. A positive end-cell force is a flag requiring refinement. The nearest loaded centre distance is along the arc, not a certified strip of free surface. At 44 rows the nominal meridional cell pitch is 29.6 µm on the blank. The final 50 µm force counts cells by centre. In particular, the narrow 21 × 20 grid gives 100 MPa on the last row of 20743 even though both direct grids unload it. Do not count each coarse flag as a proven failure.

The bounded subset keeps sizes inside the specified intervals even at wave extrema and checks a conservative independent-extremes bound on reconstructed end angle. The full set also retains legacy stacks where combining the maximum mean diameter with runout can go beyond the local size limits. For example 6847 superposes a 25 µm radial wave on bore radius 9.05 and groove radius 9.975. Its narrow direct end load is 660 N. Keep it as a warning, separate from the evidence for in-limit holders. The subset is a diagnostic, never a holder rejection rule.

**Friction 0.14 challenge, separate.** With new or −5% springs the 10 µm narrow and wide cases peak at 5,615 and 5,736 MPa on the extra stack 16031. Minimum −5% pulls are 12,396.5 and 12,392.5 N respectively. With 5 µm spread the corresponding values are 12,403.3 and 12,399.3 N. At 10 µm the narrow bounded subset still reaches 3,229 MPa on 21978 and the wide subset reaches 3,535 on 21606. At 44 × 36 the narrow 21978 case reaches 2,980 MPa, and 21504 carries 10.7 N on the end row. Friction 0.14 fails the pressure and edge checks.

## What the calculation proves

- [Coupled population solver](../scripts/spindle/c44_batch.cpp) uses the existing quadratic 3D jaw compliance condensed onto 13 × 34 transverse and meridional basis functions per displacement component. At every iteration the active cells, geometry, friction directions, six axial and angular jaw positions, six cam reactions, common pack, draw and both cam translations are re-solved. Each jaw can deform asymmetrically. The older loads only initialise the solve. Holder compliance is the integrated elastic half-space kernel, estimated E 210 GPa and ν 0.30. The jaw compliance already contains the jaw’s local elasticity.
- The full matrix uses 21 × 20 contact cells per jaw and one width metric at 50°. [Independent Python comparison](../build/spindle/4a4/compare.csv) uses an individual width metric at each starting angle. On 20 comparisons per profile the largest individual pressure differences were 95.1 MPa narrow and 91.8 MPa wide, with individual force differences below 0.62 N and cam differences below 0.014 µm. These are implementation sensitivities. Mesh and compliance errors can be larger. All 155,576 population solves returned positive cam, tie and normal forces. Maximum yoke displacement was 0.188 mm against the 0.32 mm model stop. Reconstructed pack, draw, transverse and tie equilibrium errors were below 0.000001 N. [Wide comparison](../build/spindle/4a4/wide/compare.csv) · [Narrow residuals](../build/spindle/4a4/residuals.csv) · [Wide residuals](../build/spindle/4a4/wide/residuals.csv).
- [Direct correction](../scripts/spindle/c44_direct.py) feeds back the difference between the volume and condensed solutions until the normal and cam residuals fall below 2 nm. Contact cell loads and displacements use conjugate area averaging. The original structural mesh is held fixed while the micron-scale relief changes the free gap. The direct checks are selected solves, not a full volume refactorisation on every row. All 19 direct runs in this phase passed the independent force and pivot checks. Maximum residuals were 0.0074 N in force, 0.157 N mm about the pin and 1.16 nm in normal displacement transfer. No tensile cells or loaded cells beyond the modelled arc were accepted. Maximum first principal tension was 682 MPa on case 21215 jaw 1, 368 MPa below the criterion. This is a sample maximum. Population-wide tension is open.
- Face closure is an **estimate** using a compression-only annulus from radius 15.8 to 19.65, 4,000 N taken by the taper, 9.3555 mm eccentricity at 90% closure and a common estimated 9.7 mm radius for jaw loads. For the stationary rows subtract the magnitude of the first harmonic jaw moment from (pull − 4,000) × 9.3555, then divide by reach. This checks pure overturning only.
- **Open** — continuous edge shape including the adjacent straight run, holder wall deformation, roughness, residual stress, coating, hardness and case depth, friction history, yielding, pin and cam contact compliance, and manufacturing scatter in the relief itself. The groove is clipped at the available arc. A loaded edge cannot be assigned a physical peak by refining that clipped surface alone. Stress and pressure are elastic estimates. Release, folding, fatigue, retention and running safety remain unqualified. No CAD, machining or spin approval.

## Reproduction and data

Run `python -B scripts/spindle/phase4a4.py` from the project root with the saved 4a.2 fine and tight arrays, 4a.3 compliance bases and direct reference fields, NumPy, SciPy, Matplotlib, Netgen, NGSolve and Windows g++ with OpenMP. [Runner](../scripts/spindle/phase4a4.py) · [Gap function](../scripts/spindle/c44_profile.py) · [Narrow cases](../build/spindle/4a4/cases10.csv) · [Wide cases](../build/spindle/4a4/wide/cases10.csv) · [Dense edge comparisons](../build/spindle/4a4/wide/edges.csv) · [Equilibrium](../build/spindle/4a4/equilibrium.csv).

The [results folder](../build/spindle/4a4/) holds narrow outputs at top level and wide outputs under `wide/`. Files `cases5.csv` and `cases10.csv` include all six pulls. The compressed arrays preserve all inputs, states and per-jaw force, pressure and boundary data. In `edges.csv`, revision 0 means the original and 1 the candidate in that directory. Use `direct_*` for corrected fields. Files ending in `_552` are initial estimates only.
