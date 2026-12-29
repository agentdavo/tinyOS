# PSC 40 gripper · 4a.7

**Both specified cases pass the numerical waviness challenge.** At the worst direct phase tested, 22572 peaks at **2,555.6 MPa**, leaving **214.4 MPa**. Case 18554 reaches **2,623.6 MPa**, leaving **146.4 MPa**. Neither loads a boundary cell. Retain the revised profile for a ground-surface trial. This is a calculation result only.

[Direct fields and loads](../build/spindle/4a7/direct.csv) · [Population results](../build/spindle/4a7/matrix.csv) · [Profile samples](../build/spindle/4a7/profile.csv) · [Calculation runner](../scripts/spindle/phase4a7.py)

![Profile changes, matched pressure comparison and phase checks](../build/spindle/4a7/pressure.png)

**Status.** All pressures, residuals, dimensions of numerical grids and result counts are **calculated**. Holder geometry, tolerances and the internal HRC 42 recommendation are owner-supplied **standard** inputs. The 2,770 MPa ceiling is the owner's **estimate**. The waviness amplitude, wavelength and zero edge load are project requirements. Crown and process dimensions are design **estimates**. No new catalogue values. Unverified effects are **open**. Row IDs are zero-based, jaws numbered from one.

## Direct 3D results

**Test definition.** The imposed waviness is a cosine on the developed meridian of the R0.83 blank. Amplitude 0.100 µm is one-sided, 0.200 µm peak to valley. Wavelength 0.300 mm corresponds to 20.709° of blank angle. One common phase acts across each lip and all six jaws. This is the 4a.6 challenge, with crest position now varied. The hot spot may switch cells or jaws. All six loads, cam movement and contact are recalculated. The two targets have new springs, 10 µm own spread and the speed term at 15,000 rpm.

| Direct run, MPa | 22572 | 18554 |
|---|---:|---:|
| 4a.6 smooth, same mesh | 2,713.8 | 2,504.8 |
| 4a.7 smooth | 2,424.7 | 2,485.2 |
| Crest 31.705° | 2,408.9 | 2,623.6 |
| Crest 36.882° | 2,547.9 | 2,483.9 |
| Crest 42.059° | 2,525.7 | 2,413.3 |
| Crest 47.237° | 2,399.0 | 2,550.6 |
| Fitted worst crest, direct repeat | **2,555.6** | **2,623.6** |
| Margin at the highest tested pressure | +214.4 | +146.4 |

At the direct worst-phase repeats the closest loaded centres to the open end are 365.5 and 286.3 µm respectively. The new direct peaks agree with the corresponding cellwise estimates within 0.21 MPa.

The same-crest comparison for 22572 is 2,844.4 → 2,408.9 MPa at 31.705°. The smooth hot spot moved from 31.70° to 39.89°. Checking only the old crest would overstate the margin. The previous 18554 result of 2,750.9 MPa used a fixed volume correction. For that reason the table compares smooth direct results and reports the new wave solves independently.

**Finding the crest.** The [phase search](../build/spindle/4a7/phases.csv) first checks 24 uniformly spaced crest positions on a 44 × 36 condensed contact grid. Its maximum on 22572 changes from 3,093.9 to 2,587.6 MPa. On 18554 it changes from 2,625.7 to 2,630.1 MPa. These values are screening results only. On the direct grid, fit a constant, cosine and sine to the four quarter-period pressures at **each cell**. Maximise the fitted pressure over angle for each cell, then take the highest of those maxima. The [estimates](../build/spindle/4a7/envelope.csv) are 2,555.8 MPa at phase 17.302° and 2,623.6 MPa at 10.976° respectively, with phase given modulo one period. The largest fit residuals on the four training phases in cells predicted above 2,400 MPa are 0.274 and 0.132 MPa. The extra direct rows above use fresh 3D feedback at those angles. Training residuals do not bound the unsampled continuum.

## Selected crown and grinding check

Keep the [4a.6 shoulder](spindle_4a6.md), including its constant-curvature-coefficient continuation after the transition. Keep the one-piece jaw, six ties and forward floating cam. In the following formula γ is the original blank angle in degrees, v the signed chord station divided by local half-width. Add the following **normal removal in µm** to the smooth 4a.6 surface before imposing any error.

```
G1 = exp(−0.5 ((γ − 31.2)/6.1)²)
G2 = exp(−0.5 ((γ − 52.0)/4.8)²)
ΔD = (1.10 − 0.10 v²) G1 + (0.10 − 0.70 v²) G2
Dtest = D4a6 + ΔD − 0.100 cos(2π 0.83 (γ − crest) π/180 / 0.300)
```

Some stations near the sides of the second band keep more metal than 4a.6. Start from an unground blank. Do not assume the profile can be cut into an already finished 4a.6 jaw. The [first search](../build/spindle/4a7/search0.csv) tested 205 smooth profiles at 31 × 24. The [second](../build/spindle/4a7/search1.csv) retested the reference and 18 leading candidates at 44 × 36. Ranking used pressure changes relative to the same-grid baseline, referenced to previous direct peaks, and penalised edge load and loss of clearance on 20743. Round the winning shape parameters, then assess that actual rounded candidate with shifted waves. The ranking is a design search, not a proof of global optimality.

**Grinding geometry.** The nominal transverse removal remains monotone at every sampled station. The minimum quadratic coefficient is 0.073 µm. The smallest depth-graph radius stays at 0.645 mm and peak end slope at 14.25°. Repeating the loose-jaw offset check with the 4a.6 estimated 0.50 mm radius point tilted 48° gives no sampled lip gouge and over 0.17 mm neck/shank allowance in that envelope. [Offset checks](../build/spindle/4a7/access.csv). This tests access to the nominal surface. The ripple is a disturbance, not a commanded grinding path.

## Holder replay

Every replay used the complete 38,894-row inherited set at each of 10 and 5 µm jaw-length spread. The three replays therefore give **233,364 converged row results**. A bitwise-equivalent input and starting vector can share the same calculation. The audit compares every original row and verifies the flagged IDs. The 21 × 20 condensed grid has only about five cells per wave period. It finds cases for review. It cannot resolve the edge transition or establish final pressure.

The original full matrix includes legacy superpositions where a limit mean dimension and runout can together exceed the permitted local size. Keep all rows. A second diagnostic checks the size and open-angle limits even at independent extrema. The latter is sufficient for this screen and is not a rule for rejecting holders. Operating rows use 0.06–0.10 friction, new or 5% weaker springs. The full and bounded operating counts are 20,728 and 8,824 per spread respectively. Counts below are paired **10 / 5 µm**, flags can overlap.

| Surface | Full over limit | Full open edge | Full side | Bounded over limit | Bounded open edge | Bounded side |
|---|---:|---:|---:|---:|---:|---:|
| Smooth | 337 / 311 | 416 / 411 | 4,351 / 4,326 | 27 / 26 | 2 / 2 | 2,002 / 1,990 |
| Crest at 31.705° | 10 / 10 | 433 / 421 | 4,323 / 4,311 | 0 / 0 | 5 / 5 | 1,998 / 1,997 |
| Crest at 39.886° | 454 / 442 | 369 / 357 | 4,412 / 4,395 | 61 / 61 | 2 / 2 | 1,994 / 1,992 |

No floor flags. The largest full operating screening peak is 3,146.1 MPa on 6847, 376.1 MPa above the estimate. The bounded coarse screen reaches 3,095.9 MPa on 21210 with the shifted crest. No pressure correction is subtracted to make these rows pass.

**Resolution checks.** Re-solve every flagged bounded operating row at 27 × 32, plus controls and all 145 previously outstanding 4a.6 rows. This gives 12,102 rechecks including controls. The prior 145 reach at most 2,629.5 MPa here across the three surfaces. All six groups have zero open, floor and side flags on the recheck grid.

| 27 × 32 replay | Rows 10 / 5 | Highest MPa 10 / 5 | Remaining over limit 10 / 5 |
|---|---:|---:|---:|
| Smooth | 2,018 / 2,006 | 2,702.1 / 2,703.8 | 0 / 0 |
| Crest at 31.705° | 2,003 / 2,002 | 2,583.5 / 2,578.2 | 0 / 0 |
| Crest at 39.886° | 2,037 / 2,036 | 2,878.1 / 2,879.8 | 13 / 14 |

The additional direct 44 × 120 checks at the screening phase maxima on 21210, 21216, 21407 and 20743 return 2,570.4, 2,610.8, 2,488.7 and 2,305.8 MPa. All have zero edge load. The smallest open-end distance among these is 64.1 µm on 20743.

**All 27 remaining flags passed direct 3D feedback.** Every flag received a separate solve at 30 × 72 on the same 45,661-element jaw. On 21218, highest at both spreads, a repeat at 44 × 120 reduces the peak by 15.6 and 16.3 MPa respectively. Neither this difference nor a fitted correction was applied to other rows.

| Shifted crest, direct | Rows | Highest MPa | Margin MPa | Least open / side centre distance µm |
|---|---:|---:|---:|---:|
| 10 µm, 30 × 72 | 13 | 2,580.9 | 189.1 | 104.5 / 278.0 |
| 5 µm, 30 × 72 | 14 | 2,581.5 | 188.5 | 104.0 / 278.0 |
| 21218 only, 10 µm, 44 × 120 | 1 | 2,565.3 | 204.7 | 256.1 / 233.6 |
| 21218 only, 5 µm, 44 × 120 | 1 | 2,565.2 | 204.8 | 255.9 / 233.6 |

**Equilibrium and edge audit.** All 45 direct fields satisfy the pressure screen. Boundary load and force in the last 50 µm of the open end are zero across all 45. Maximum residuals are 0.00621 N in force, 0.126 N mm in moment and 1.598 nm or less in the direct displacement update. For the target wave trials the smallest loaded-centre distances to the side are 168.6 µm on 22572 and 166.7 µm on 18554.

| Predicted worst crest, direct axial pull in N | J1 | J2 | J3 | J4 | J5 | J6 | Total | Cam shift µm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 22572 | 1,948 | 2,573 | 1,948 | 2,621 | 2,001 | 2,621 | 13,711 | 1.16 |
| 18554 | 1,971 | 2,628 | 1,971 | 2,628 | 1,971 | 2,628 | 13,798 | 0.00 |

Totals precede rounding. [All direct results](../build/spindle/4a7/direct.csv) include individual forces, displacement and pressure residuals. The two target minima occur at different combinations of crest position and jaw. Use the row labels when comparing pressure and total pull.

**Pull and diagnostics.** Minimum operating pull over all three matrices is 12,470.6 N at 10 µm spread and 12,477.4 N at 5 µm. That leaves only 70.6 N in the worse case over the 12,400 N project minimum. The 4,000 N assumed taper share gives at least 1,080 N at 70 mm in the existing 90%-face screen at rest. At 10% spring loss, pull drops to 11,818.8 N, 581.2 N short. Separate 0.14 challenge rows through 5% loss reach 5,189.6 MPa in the full condensed screen, and minimum pull at 10 µm is 12,399.32 N. No pressure or pull reserve is claimed for that challenge.

## Numerical limits and decision

Each target uses the 45,661-tetrahedron quadratic 4a.6 jaw, local lip size 0.085 mm, and 44 × 120 contact cells. The mesh domain is unchanged. Relief and ripple enter the initial normal gaps. Individual jaw twist, contact migration, compressive-only loading, sliding direction, the six 6.5 N/µm ties, 11,700 N spring pack, 2,300 N draw and laterally floating 7° cam are coupled. The solver returns the actual 3D displacement field to the active contact solution until the direct residual is below 1.6 nm. No post-hoc pressure scaling is applied. A loaded edge is any force in the first or last allowed meridional cell or the outermost lateral column. Clearances are to loaded cell centres.

**Open.** Finite phase samples and the first harmonic fit do not certify all phases, independent jaw errors or arbitrary roughness spectra. The full matrix was replayed at the three stated surfaces. The finer checks cover flagged bounded rows and controls only. No conforming holder is rejected. The full-stack flags remain a limitation. The nominal volume mesh does not include the small removed stock. The model retains an elastic half-space holder and prescribed friction. Actual case depth, local plasticity, the adjacent straight transition, ground form, wheel runout, individual jaw errors, retention and life still need measurement or qualification. There is no new fatigue, tension or release approval. Check a measured finished profile before relying on this prediction.

[Runner](../scripts/spindle/phase4a7.py) · [Crown and search](../scripts/spindle/c47.py) · [Phase fit](../scripts/spindle/c47_phase.py) · [Raw files](../build/spindle/4a7/). Run `python -B scripts/spindle/phase4a7.py` with the previous seating arrays, compliance bases and 4a.5–4a.6 fields, the same Python/Netgen/NGSolve environment and g++ with OpenMP. Use a fresh 4a7 output directory for a rebuild. Existing matching fields are reused. No CAD files are written.
