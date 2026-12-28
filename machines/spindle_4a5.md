# PSC 40 grip · Phase 4a.5

**All four targets are below 2,770 MPa on the refined jaw. The 22572 result changes verdict with mesh resolution, and the full holder requirement remains unproven. Hold CAD.** Calculation only. The one-piece jaw, forward cam and narrow centreline relief are unchanged. No holder selection rule or limit was changed.

[Pressure fields](../build/spindle/4a5/pressure.png) · [Lateral crown](../build/spindle/4a5/crown.png) · [Per-case direct results](../build/spindle/4a5/direct.csv) · [All cases, 10 µm](../build/spindle/4a5/cases10.csv) · [All cases, 5 µm](../build/spindle/4a5/cases5.csv)

**Status key.** Results, grid sizes and counts are **calculated**. Candidate geometry and material models are **estimates**. Holder dimensions, supplied tolerances and the HRC 42 internal groove recommendation are **standard** inputs as supplied by the owner. The 2,770 MPa limit is the owner's **estimate** at that hardness. Other thresholds are project requirements. No catalogue values added. **Open** means no qualification credit. Case numbers are zero-based row identifiers and jaws are numbered from one. Dimensions in mm unless marked otherwise.

## Direct contact results

| Case | 4a.4 narrow peak MPa | 4a.5 intermediate MPa | 4a.5 refined MPa | Refined margin to 2,770 | End load |
|---|---:|---:|---:|---:|---:|
| 22572 | 3,060 | **2,797** | 2,714 | +56 | 0 N |
| 21210 | 2,805 | 2,752 | 2,461 | +309 | 0 N |
| 20743 | 2,281 | — | 2,217 | +553 | 0 N |
| 18554 | 2,610 | — | 2,505 | +265 | 0 N |

The **matched-mesh** reductions are 263 MPa on 22572 and 53 MPa on 21210. These two original 4a.4 results use the intermediate 24,639-tetrahedron jaw with 36 × 88 pressure cells. The originals for 20743 and 18554 use 45,661 tetrahedra with 44 × 120 cells, matching the refined column. Dashes denote tests omitted on the intermediate mesh. On 20743, the nearest loaded centre is 62 µm inside the open arc end and no force reaches the last 50 µm.

**22572 remains unresolved.** On the intermediate mesh jaw 2 exceeds the criterion by 27 MPa, and jaws 4 and 6 by 2 MPa each. The 83 MPa shift on refinement is larger than the 56 MPa refined margin. For 21210 both direct meshes are below the limit but the smaller margin is only 18 MPa. The grid and volume mesh changed together, so these differences do not establish a convergence rate.

All four use new springs and 10 µm jaw-length spread. In the 4a.4 narrow solution, the hot spot on 22572 was close to the middle of the width at 31° around the original blank. On 21210 it was partway across the chord at 64°. These are blank coordinates. The solved force direction varies within each contact patch. The two pressure maxima need different crowns.

| Refined direct pull, N | J1 | J2 | J3 | J4 | J5 | J6 | Total N | Cam offset µm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 22572 | 1,947 | 2,574 | 1,947 | 2,622 | 2,000 | 2,622 | 13,713 | 1.15 |
| 21210 | 2,427 | 2,165 | 2,262 | 2,573 | 2,017 | 2,357 | 13,801 | 0.93 |
| 20743 | 2,008 | 2,607 | 2,026 | 2,471 | 1,927 | 2,391 | 13,430 | 4.76 |
| 18554 | 1,967 | 2,633 | 1,967 | 2,633 | 1,967 | 2,633 | 13,800 | 0.00 |

Totals are summed before rounding. Jaw 2 has the highest pressure on both 22572 and 21210 even though another jaw carries more axial load. The nearest loaded centres to either lateral side of the lip are 170 and 235 µm respectively on the refined mesh.

**Tension.** The largest sampled first principal tension on the selected crown is 671 MPa on 21217 jaw 5, 379 MPa below the 1,050 MPa criterion. The refined maxima on 22572, 21210, 20743 and 18554 are 502, 594, 608 and 530 MPa respectively. None of those direct solves loaded either end or either lateral boundary. The final 50 µm carried zero load on all four refined cases.

**Decision.** The crown is worth retaining for calculation. The 22572 result needs independent refinement of the pressure grid and volume mesh, followed by a check of the achievable ground shoulder. Resolve this before moving to CAD. No conforming holder is rejected.

## Selected crown

**Estimated geometry.** Use the [4a.4 narrow](spindle_4a4.md) R0.83 blank at r 9.12229 and z 18.61809. Retain the 2.5 µm Gaussian removal centred at 43° with σ 9°, plus the 7 µm smooth open-end roll-off starting at 61° over 27°. The cam acts at z 14.50 and r 4.10, with 7° slope, 2,300 N draw, 11,700 N pack and six independent 6.5 N/µm ties. The cam still floats in both transverse directions.

For blank angle γ from radial and signed chord coordinate v divided by the local half-width, add this normal removal in µm to the unchanged meridian.

```
u = 0.995 v²
crown(γ,v) = A(γ) v² + 31.216 [−ln(1 − u) − u] / [−ln(0.005) − 0.995]
```

| Estimated γ | 26° | 37° | 48° | 57° | 65° | 75° |
|---|---:|---:|---:|---:|---:|---:|
| A in µm | 0.174 | 0.736 | 4.331 | 7.540 | 9.152 | 10.965 |
| Total lateral removal at side, µm | 31.390 | 31.952 | 35.547 | 38.756 | 40.368 | 42.181 |

Interpolate A by cubic spline with zero slopes at both ends and constant continuation outside. Every coefficient is positive, including between knots, as checked at spline extrema. The crown increases symmetrically away from v = 0. At v = 0 the additional removal vanishes exactly. Most of the lateral removal near 31° is now concentrated at the sides. The model uses changes in the unloaded gap on the same structural domain. **Manufacturing risk.** At |v| = 1 the slope of the removal depth versus physical chord distance rises from 0.139–0.154 to 0.703–0.789. The calculated curvature radius of that depth trace falls from 0.50–0.62 mm to 24–26 µm. This is the curvature of the relief graph alone, excluding blank curvature. It is not a specified edge radius or a grinding instruction. The side transition, achievable profile error and measurement method remain **open**. [Edge calculation](../build/spindle/4a5/edge_shape.csv). [Profile samples](../build/spindle/4a5/crown.csv).

**Search and controls.** First vary all six coefficients, the logarithmic shoulder magnitude and the shape coefficient. Reject non-monotone crown candidates. Evaluate the four targets together, penalising peak pressure, end loading and small 20743 margins. Add independent guard cases, including 19301, 21416 and 21215. Repeat with flatter low-angle sections, then concentrate on 22572 while retaining the other limits in the final ranking. Select the best candidate of the final 44 × 36 comparison for the full replay. The search is sampled and the weighted score is only a ranking. All hard limits apply separately.

The separate [shoulder sensitivity](../build/spindle/4a5/shoulder.csv) also varied the exponent and magnitude of lateral relief below 53°. The first 44 × 36 comparison reduced 22572 from 2,888 to 2,869 MPa but increased 21210 from 2,703 to 2,706 MPa and required about 44.7 µm at the low-angle side instead of about 31.5 µm. I kept the simpler constant logarithmic term for the full replay. The 19 MPa difference is smaller than the observed resolution sensitivity. Neither the shoulder sensitivity nor the initial search is the direct verdict.

## All holder rows

The population solve uses the same 38,894 rows twice. The inherited 22,192 rows include true, one-, two- and three-lobed features, independent harmonic orders and phases, all 62 uneven jaw masks, rest and 15,000 rpm. The additional 4,096 rows vary the interface frictions independently. Another 12,606 rows replay 10% spring loss. Duplicate inputs are retained for traceability. Counts are solver rows, not probabilities or a continuous proof.

All 77,788 solves converged. The operating columns below combine new springs and 5% loss at friction 0.06–0.10. Each full set contains 20,728 rows, including legacy extreme stacks. The bounded columns use the 8,824 rows within the conservative size and angle checks. Flag counts can overlap.

| Profile / own spread | Full >2,770 | Full peak | Full open / side | Bounded >2,770 | Bounded peak | Bounded open / side |
|---|---:|---:|---:|---:|---:|---:|
| 4a.4 narrow 10 µm | 2,000 | 3,129 | 424 / 0 | 625 | 3,116 | 5 / 0 |
| Variable 10 µm | 707 | 3,147 | 484 / 4,364 | 226 | 2,957 | 4 / 1,989 |
| 4a.4 narrow 5 µm | 1,904 | 3,107 | 419 / 0 | 580 | 3,105 | 5 / 0 |
| Variable 5 µm | 675 | 3,103 | 474 / 4,353 | 225 | 2,955 | 5 / 1,984 |

These are screening results at common resolution. No closed-end row carried load. The full maximum was 6847 at both spreads. The bounded maximum moved to 21029. The large increase in side flags is material to the decision because the selected shoulder drops rapidly just before the edge. [10 µm summary](../build/spindle/4a5/summary10.csv) · [5 µm summary](../build/spindle/4a5/summary5.csv).

**Reading a flag.** The full set retains legacy combinations where adding runout to extreme mean sizes can exceed local size limits. The bounded diagnostic requires the dimensions to stay in range even at wave extrema and applies the prior independent-extremes check on the arc. All rows enter the solver. Neither category is a policy for rejecting holders. A loaded last admissible cell requires refinement. Arc distance here means distance to the closest loaded cell centre. It is not a guaranteed strip of free surface. At 44 rows the blank pitch is 29.6 µm. The final 50 µm force uses the centre of each loaded cell.

### Pressure and edge refinement

Re-solving every bounded operating flag at 27 × 32 left 77 of 2,011 rows above 2,770 MPa at 10 µm, and 68 of 2,006 at 5 µm. All flagged lateral and arc edges unloaded on that grid. The remaining high rows were each solved again at 44 × 36 with the same condensed compliance. All 77 and 68 still exceeded the pressure criterion. Peak values were 2,888 and 2,875 MPa respectively, with no loaded boundary cells. These are rechecks of flagged rows. An unflagged coarse row can still have a finer-grid peak.

All remaining high rows shared three conditions — an R1.0 groove, three-lobed axial position and groove radius, and 0.06 friction at both groove and cam. The 77 and 68 rows reduce to 41 and 36 distinct input vectors respectively. The problem also occurs at rest. Halving the jaw mismatch does not remove it. On 22572, moving from the original narrow crown to the selected crown at the same 44 × 36 resolution lowered the peak from 3,161 to 2,888 MPa. On 21210 the change was 2,792 to 2,703 MPa.

[10 µm flags](../build/spindle/4a5/flags10.csv) · [5 µm flags](../build/spindle/4a5/flags5.csv) · [Remaining high rows](../build/spindle/4a5/confirm.csv) · [Matched comparison](../build/spindle/4a5/controls.csv).

The direct intermediate recheck of 21029 gave 2,750 MPa against the population estimate of 2,957, leaving only 20 MPa nominal margin. Case 22574 differs from 22572 in l14 (0.5 versus 0.3) but repeats the same 2,797 MPa result on jaw 2 and 2,772 MPa on jaws 4 and 6. The patch remains away from the changed break. Case 21217, the highest bounded open-edge flag at 10 µm, reached 2,629 MPa in the direct recheck with zero end-row force. Its nearest loaded centre was 52 µm from the end.

The legacy 6847 stack still carries open-edge pressure of 2,810 MPa on the 44 × 36 grid at 10 µm. Its bore radius of 9.05 and groove radius of 9.975 each have another 25 µm radial wave superposed. It remains in the full replay and is reported separately from the in-range evidence.

### Pull and face closure

| Calculated, operating friction | 10 µm | 5 µm |
|---|---:|---:|
| Minimum new pull, N | 13,125 | 13,132 |
| Minimum pull at 5% loss, N | 12,473 | 12,480 |
| Margin above 12,400 N | 73 | 80 |
| Minimum pull at 10% loss, N | 11,821 | 11,828 |
| Shortfall at 10% loss, N | 579 | 572 |
| Largest cam shift, new or 5% loss, µm | 36.03 | 35.45 |
| Minimum lateral load at 90% closure, 70 mm reach, N | 1,080 | 1,081 |

The new, 5% and 10% minima occur on 6708, 7508 and 29796 respectively. The stationary face screen gives at least 90% closure under 1,000 N at 50 and 60 mm through 5% loss. It retains the **estimated** 4,000 N taper share, 15.8–19.65 radius annulus, 9.3555 mm eccentricity at 90% closure and 9.7 mm common jaw arm. Subtract the worst first-harmonic jaw moment from (pull − 4,000) × 9.3555 before dividing by reach. This only estimates pure overturning.

**Separate 0.14 friction challenge.** Through 5% loss at 10 µm spread, the full set peaks at 5,282 MPa on the 16031 stack. The bounded set peaks at 3,212 MPa on 22190 and still has 103 open-end flags. The full minimum pull is 12,399.94 N at 10 µm and 12,406.77 N at 5 µm. A nominal 0.06 N shortfall has no physical precision. There is no demonstrated pull reserve at the larger spread or pressure qualification at either spread.

## Method, checks and limitations

Every population solve iterates unilateral pressure, sliding direction, angle, heel position and jaw rotation for six jaws together with yoke travel, draw and lateral cam motion. The 21 × 20 grid per jaw uses the condensed 3D finite-element response and an integrated elastic half-space for the holder. The angular errors are evaluated across the width. Prior solutions supply initial values only. Independent cam, guide and pin friction inputs are retained. The geometry of the free gap changes in each solve. The 3D volume and pin restraint remain fixed.

The independent Python replay on 20 rows uses an individual reference width in place of the batched 50° reference. The maximum differences were 90 MPa in individual peak, 0.585 N in individual pull and 0.011 µm in cam displacement. Across the full population, the reconstructed pack, transverse, draw and tie force errors were below 0.000001 N. All cam, tie and contact normal reactions stayed positive. Maximum yoke travel was 0.186 mm versus the 0.32 mm model stop. [Width check](../build/spindle/4a5/compare.csv) · [Force residuals](../build/spindle/4a5/residuals.csv).

The direct checks feed the differences between the condensed and full volume displacements back into each jaw's pressure solve, including twist. The 13 direct checks comprise four seats on the initial candidate, four selected-profile refined seats, two matched intermediate repeats and three population checks. They met the contact iteration criteria and independent equilibrium checks. Maximum residuals were under 0.011 N in force, 0.164 N mm in pivot moment and 1.05 nm in normal displacement transfer. The [equilibrium file](../build/spindle/4a5/equilibrium.csv) records each run. The initial profile gave 2,840 MPa on 22572 and 2,767 MPa on 21210. It is kept only as search history.

A live tool-changer dependency in the earlier front-end import stopped a repeat run when it encountered an empty pocket. The 4a.5 calculation now loads only the required legacy material properties, the study speed, root path and unused legacy pivot defaults for that import. The old pivot values do not enter the PSC 40 calculation. This keeps the structural domain independent of changes to the current simulator library.

**Open.** Neither the pressure estimate nor the linear-elastic half-space establishes actual holder life. Local case depth, yielding, roughness, the transition onto the adjacent straight run, full holder wall flexibility, circumferential sliding and true pin and cam compliance remain unverified. The computed meshes cover selected first-principal stresses. No population-wide tension, release, folding, speed, retention or fatigue qualification follows from these results. No CAD, tool-running or manufacturing approval.

**Reproduce.** Run `python -B scripts/spindle/phase4a5.py` with the 4a.2 seating arrays, 4a.3 compliance bases and existing 4a.4 calculation modules. Requires Python, NumPy, SciPy, NGSolve, Netgen, Matplotlib and Windows g++ with OpenMP. [Runner](../scripts/spindle/phase4a5.py) · [Crown function](../scripts/spindle/c45.py) · [Matrix replay](../scripts/spindle/c45_sweep.py) · [Raw data](../build/spindle/4a5/). The `primary` folder is the first candidate. The `repeat` and `refined` folders are the selected profile. Use `direct_*` for corrected fields. In `controls.csv`, revision 0 is the narrow baseline and revision 1 is the selected crown.

