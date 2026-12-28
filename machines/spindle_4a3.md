# PSC 40 one-piece jaw | Phase 4a.3

**Hold the current geometry.** Coupling the jaw to the groove changes the verdict on case 19301. The lip twists enough to redistribute the load and the original neck overstress disappears in this model. Case 20743 still loads the open end of the groove on two jaws. The additional rotating case 18554 also exceeds the estimated groove pressure ceiling by **62 MPa**. These are separate failure modes.

Calculation only. The existing z 14.50 cam, R0.83 one-piece lip, 32 µm logarithmic crown, six individual 6.5 N/µm ties, floating cam, 11.70 kN common pack and 2.30 kN draw are **estimates** retained from [4a.2](spindle_4a2.md). No shape, stroke, spring, material or tolerance changes. **Standard** means owner-supplied PSC 40 holder inputs. **Calculated** applies to every result below. Dimensions in mm, forces in N and stresses and pressures in MPa unless noted. Limits are owner criteria. The 2,770 MPa ceiling is an **estimate** for the standard HRC 42 recommendation. Case numbers are zero-based input row identifiers. Jaw numbers start at one.

## Decision from the two requested holders

Both are inside the supplied size and total-indicator limits. Both use new springs, 10 µm internal length spread, and standstill. Their calculated pull does not establish the 5% worn-spring floor over the holder population.

| Calculated on the locally refined jaw | 19301 at µ 0.06 | 20743 at µ 0.10 |
|---|---:|---:|
| Original 4a.2 pressure on the requested jaw | 3,300 on jaw 1 | 1,498 on jaw 3 at the edge |
| Coupled pressure on that same jaw | 2,432 | 1,368 at the edge |
| Coupled maximum across all six | **2,661 on jaw 4** | **2,034 on jaw 2** |
| Margin to estimated pressure ceiling | 109 | 736 |
| Largest first principal tension, limit 1,050 | 584 at rear blend | 619 at rear blend |
| Total pull, kN | 13.440 | 13.430 |
| Cam lateral movement, µm | 0.035 | 4.65 |
| Open-side arc boundary | Unloaded | **Fail, jaws 1 and 3** |
| Other arc end and lateral edges | Unloaded | Unloaded |

[Pressure maps for the two original jaws](../build/spindle/4a3/comparison.png) · [All mesh checks](../build/spindle/4a3/checks.csv)

### Where the load went

| Jaw | 19301 pull | 19301 peak | 20743 pull | 20743 peak | 20743 force in last open-side cell row |
|---:|---:|---:|---:|---:|---:|
| 1 | 2,193 | 2,432 | 2,000 | 1,341 | 129 |
| 2 | 2,309 | 2,638 | 2,616 | 2,034 | 0 |
| 3 | 2,127 | 2,410 | 2,017 | 1,368 | 162 |
| 4 | 2,374 | 2,661 | 2,477 | 1,996 | 0 |
| 5 | 2,127 | 2,410 | 1,921 | 1,288 | 0 |
| 6 | 2,309 | 2,638 | 2,397 | 1,983 | 0 |

**19301.** The three-lobed groove shifts where each jaw bears across its width. Jaw 1's pressure centroid moves from −2.548 to −0.690. Its loaded area grows from 1.54 to 2.15 mm². Its average transverse slope of normal displacement is about 6.16 mrad, including the pivot motion. That is a local lip slope, distinct from the cam translation. The previous one-way calculation put this jaw at 1,057 MPa in the neck. The coupled value there is 453 MPa. The highest pressure shifts to jaw 4.

A control keeps the same contact law and suppresses the antisymmetric part of the jaw's elastic response across its width. With the richer reduced basis and 32 × 88 cells, jaw 1's centroid changes from −2.487 with twist suppressed to −0.690 with twist permitted. Its peak changes from 3,943 to 2,291 MPa. This is a mechanism check only. The direct volume solves correct the basis approximation before making the decision above. The difference from 4a.2 also includes changed normal direction, curvature mapping and six-jaw re-equilibration.

**20743.** The pressure centroid on jaw 3 moves from −0.762 to −0.129. The patch still runs into the open end along the meridian. The outermost admissible cells carry 1,341 and 1,368 MPa on jaws 1 and 3. The integrated force in the final 50 µm of groove arc is 198 and 309 N respectively. Force in the last discrete row changes with grid spacing. Loaded boundary cells persist at both contact resolutions and on every tested jaw mesh. The model cuts off the arc at the break, so the corner pressure itself is unresolved. The consistent edge loading is enough to fail the owner's criterion.

### Tension by region

The following calculated maxima include the contact zones and all six jaws. The pin column measures the jaw at the restrained pin bore. The pin itself was not redesigned.

| Case | Neck | Rear blend | Inner wall | Toe | Lip | Pin bore |
|---|---:|---:|---:|---:|---:|---:|
| 19301 | 453 | 584 | 407 | 322 | 219 | 429 |
| 20743 | 570 | 619 | 395 | 328 | 342 | 185 |

## Numerical checks

| Quadratic tetrahedra | Estimated lip mesh target | Contact cells per jaw | 19301 peak | 20743 peak | 20743 largest open-edge cell |
|---:|---:|---:|---:|---:|---:|
| 10,427 | 0.190 | 32 × 88 | 2,847 | 2,100 | 1,121 |
| 24,316 | 0.130 | 32 × 88 | 2,708 | 2,018 | 1,222 |
| 24,316 | 0.130 | 44 × 120 | 2,705 | 2,031 | 1,396 |
| 45,661 | 0.085 | 44 × 120 | 2,661 | 2,034 | 1,368 |

The coarsest mesh exceeds the pressure criterion on 19301 by 77 MPa. The last two meshes at identical contact resolution differ by 44 MPa. The 109 MPa final margin is a calculated screen with limited headroom. There is no demonstrated material safety factor.

**Internal spread sensitivity.** At 5 µm with 24,316 elements and 32 × 88 cells, the peaks are 2,702 and 2,016 MPa, compared with 2,708 and 2,018 at 10 µm on that same discretization. The 20743 open-edge pressures remain 1,192 and 1,220 MPa. Grinding the set closer leaves this failure.

**Additional prior witnesses.** At 15,000 rpm, case **18554 fails pressure**. This nominal-diameter holder has aligned three-lobed errors, the minimum 0.30 run and alternate jaw lengths. Friction is 0.10. Pull alternates between 1,965 and 2,636 N. Jaws 2, 4 and 6 each carry 4,103 N normal, with a nearly centred footprint and essentially zero transverse slope. There is little twisting moment available to redistribute their load. Peak pressure is 2,832 MPa on the intermediate mesh, 2,858 on the locally refined mesh with the same 32 × 88 cells, and **2,832 on the locally refined mesh with 44 × 120 cells**. Those exceed the limit by 62, 88 and 62 MPa. The final tension maximum is 531 MPa. The extra stacked 15780 sensitivity reaches 2,692 MPa on the locally refined mesh, compared with 2,756 on the intermediate mesh at the same 32 × 88 resolution. The separate µ 0.14 challenge 21606 gives 2,378 MPa and 652 MPa maximum tension on the intermediate mesh. These individual calculations establish no general friction or speed rating.

## Coupling and reproducibility

1. Replayed the old pressure solver at 48 × 192 and 72 × 288 cells for 19301 jaw 1 and 20743 jaw 3. Used the old seat only to initialize the next calculation.
2. Reused the 4a.2 jaw as a finite-element domain, with fixed pin bore, distributed cam load and garter. Estimated linear steel properties are E 210 GPa and Poisson ratio 0.30. Curved quadratic tetrahedra carry bending, torsion, local compression and centrifugal body load in the rotating checks.
3. Represented the groove as one elastic half-space with the owner-supplied local radius, axial and diameter waves, gauge-ball position and arc limits. The integrated rectangular influence kernel uses the holder compliance once. The jaw side is supplied wholly by the volume solve. See the [KTH treatment of contact influence coefficients](https://kth.diva-portal.org/smash/get/diva2%3A899731/FULLTEXT01.pdf#page=30) for the half-space formulation.
4. Solved the compressive contact set with six pivot rotations, heel translations and cam reactions plus common yoke, draw and two lateral cam coordinates. Recomputed local normals from the displaced surface. Applied closing-direction friction, guide drag and pin friction. Negative contact forces detach cells and negative free gaps engage cells. The yoke stop stayed inactive.
5. A spline surface basis accelerates the load solve. Applied the current cell forces to the full volume mesh using nine quadrature points per cell and returned cell-average radial and axial displacements plus cam motion. Iterated the difference between the direct and reduced solutions, including the cam feedback, until they agreed. The direct results use integration-point principal stresses. No empirical load-sharing factor was applied.
6. Residuals across the saved direct solves were below 0.007 N in force, 0.17 N mm in pivot moment and 1.5 nm in the active normal displacement transfer check. The 16 direct runs all retained nonnegative contact loads and no loaded cells beyond the allowed arc. These test numerical consistency, separate from the uncertainty in discretization, contact geometry and material properties.

**Open.** The holder is locally elastic. Full holder-wall flexibility, yielding, case depth, roughness, edge rounding and actual continuation onto the adjacent straight run remain unverified. The jaw has small rotations and a restrained pin bore. Contact uses locally radial and axial displacement, a nominal unwrapped patch metric and friction along the closing direction. Circumferential slip, local cam-edge pressure, pin compliance and static friction history are open. The crown enters the contact gap on the existing unground structural domain. No new shape files were made. This focused calculation does not replace the complete population, wear, release, spin or fatigue studies.

**Recommendation.** Retain the one-piece jaw as a study. The next design question is how to move the patch away from the open break while spreading pressure on the symmetric loaded jaws. More transverse freedom alone has little leverage on the latter. Keep the hold on manufacture and running a tool.

Run `python -B scripts/spindle/phase4a3.py` with the existing NumPy, SciPy, NGSolve, Netgen and Matplotlib environment and the saved 4a.2 fine and tight inputs. [Runner](../scripts/spindle/phase4a3.py) · [Surface equilibrium](../scripts/spindle/c43_contact.py) · [Direct feedback](../scripts/spindle/c43_direct.py) · [Fields, per-jaw CSVs and checks](../build/spindle/4a3/). Files beginning with `direct_` govern. The other arrays are initial approximations or diagnostic controls.

