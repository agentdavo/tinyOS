<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->

> The [500 mm fork bed and support record](LEVELLING.md) supersedes earlier base geometry, foot coordinates and static results below. Earlier modal studies remain comparisons.
# Lower welded bed

**Current build** · [R20T assembly study](ASSEMBLY.md) · [Interactive comparison](assembly.html). The frame, plate list, base STEP and simulator use the 20 mm front webs with returns, six adjustable support positions and 42.5 GPa mineral trial. The original R15 development study below uses 15 mm webs and 35 GPa in the static comparisons. The R15 pocket screen uses 42.5 GPa.

[Explore pocket damping](bed_modes.html) · [Open the support cutaway](frame.html?show=supports&apart=48) · [Base STEP](cad/base.step) · [Right seat voxels](voxel.html?part=bed-r15-bay&pitch=2.5&axis=Y) · [Levelling](LEVELLING.md) · [Whole machine](TRUNNION.md#static-estimates)

The R15 revision moves existing steel under the mounting pads. It keeps the coolant slope, 268 × 156 conveyor opening, 30 mm seats, 20 mm bottom, 15 mm skins and all 52 seat holes. Dimensions are nominal in mm. The STEP represents the weldment with eight blind A pilot bores. Use the frame page to inspect the laser patterns and the wall screw and dowel locations.

## What changed

- On each side, move the ledge rib from Y −130 at its front face to Y −49 at its centre. Use a 15 × 114 × 460 web between the skins, excluding locating tabs. Its top supports both front A studs. The original ledge back at Y 77 supports the rear of the seat. Three Ø70 holes leave 22 mm to each straight side and 75 mm of steel above the first hole.
- Under each side wall use three identical 12 × 127 × 460 webs centred at Y 136, 397 and 608. Leave the upper fill hole at Ø48 and enlarge the two lower holes to Ø72. Keep the load path near the seat solid. The minimum nominal side ligament there is 27.5 mm. Upper wall construction stays unchanged.
- The laser model goes from 35 to 33 base blanks, 41 to 37 internal slot contours and 110 to 108 circles. The smooth welded model goes from 711.04 to 699.75 kg of steel. Lower mineral fill rises from 150.87 to 154.62 kg. Net mass falls 7.54 kg. These comparisons exclude weld metal and hardware.
- Leave the tray open. The sloping structural floor remains welded. The stainless covers carry no credited load. The conveyor trough has 6 mm per side, 8 above and 3 below before tolerances and weld distortion. Check the actual cover heads, weld toes, trough sag and withdrawal path.

## Comparison at the lower joint

A linear elastic screen applies opposing wrenches at the A carriers and wall mounts, transferred to the same nominal cutting point at Z +120. X goes through the right locating bearing with a vertical couple across the two seats. Y divides equally across the seats with both sides reacting overturning. The upper structure is represented by distributed reactions on 10 square wall patches. Results are equivalent movements from work per force squared. Lower is better.

| Bed load case, µm per kN | Previous | Revised | Revised, middle pair unsupported |
|---|---:|---:|---:|
| X cutting load | 3.122 | 2.861 | 2.863 |
| Y cutting load | 1.450 | 1.229 | 1.240 |
| Opposed axial loads at A centres | 5.519 | 4.944 | 4.949 |
| Opposed fore/aft loads with wall yaw reaction | 1.985 | 1.727 | 1.737 |
| Right carrier alone, X at pivot | 4.498 | 4.199 | 4.915 |
| Right carrier alone, Y at cutting height | 3.881 | 3.463 | 3.602 |
| Front right wall patch, vertical | 0.662 | 0.642 | 0.989 |
| Rear right wall patch, vertical | 0.980 | 0.944 | 1.180 |

The revised bed reduces the X and Y cutting movements by 8.4% and 15.2%. The right wall end groups pitch less under 100 N·m, from 7.60 to 7.09 µrad in front and 7.71 to 7.19 at the rear. There is a cost to dropping a web per side. The two intermediate groups at Y 287 and 507 pitch about 5% more, from 7.22 and 7.23 to 7.62 and 7.61 µrad. Their vertical compliance changes by less than 1%. All six feet matter for vertical and unbalanced loads. The four-foot column omits both middle supports and holds the remaining contact regions linear.

### Openings and other trials

Closing the four conveyor apertures artificially adds 16.74 kg. In the previous bed it lowered the X cutting response to 3.088 µm/kN and gave 1.450 in Y. A 15 mm diaphragm across the tray, adding 15.63 kg, gave 2.787 and 1.439. It would obstruct chip flow. These additions estimate sensitivity for these loads only. They do not measure the effect of cutting an opening in a solid casting. A 12 × 90 × 268 return above the first aperture produced only 3.119 and 1.450, so omit it.

Keeping four lower wall ribs per side and using the enlarged lower windows gave these results with the relocated front web.

| Ledge thickness | Bed steel kg | X µm/kN | Y µm/kN | Local 2.5 mm bay Y µm/kN |
|---|---:|---:|---:|---:|
| 12 | 706.95 | 2.903 | 1.260 | 1.864 |
| 15 | 708.88 | 2.870 | 1.236 | 1.831 |
| 20 | 712.09 | 2.826 | 1.204 | 1.785 |

The 15 mm web shares stock with the skins and leaves 9.5 mm to the front edge of the seat. A 20 mm web leaves 7 mm and adds 3.21 kg per pair. A separate T underneath each A carrier gave 2.820 and 1.123 with four additional pieces, 716.30 kg of steel and restricted access for the return welds. The R15 revision favours fewer welds and lower mass.

![Comparison of original and relocated ledge rib](bed_section.png)

The gap through the revised rib in this slice is the Ø70 hole. Select the original or revised A seat in the voxel viewer and move the section along X to see both side ligaments. The quarter-load patches include a vertical couple for a 210 mm lever. The local steel model fixes the cropped faces at Y −150, Y +120 and Z −300. The whole steel voxel model fixes the six annular footprints. The whole bed accepts a bonded core in selected lower bays. The cropped seat stays unfilled. Both voxel fixtures omit the elastic feet. Use the same fixture and pitch for comparisons. CPU conjugate gradients use a relative residual limit of 0.00105. The graphics solver independently checks its residual.

## Fabrication checks before release

1. Trial-fit the skins, outer locating tabs and the seat with a weld-access mock-up. The ledge rib is directly under two blind holes. The 21 mm nominal drilling depth in the welded model leaves 9 mm before machining allowances and drill-point geometry. The circles on the laser view show centres. Reserve the precision lands for machining after welding. Confirm the wall and pin hole depths as well.
2. Keep both faces of the rib accessible for the top joint. Close the outer skins and the front slopes only after checking the joints inside. Recheck the longer unsupported span of the sloping ledge under handling or impact. Keep coolant welds sealed and isolate the levelling bores from fill.
3. Check the welding procedure, heat input, distortion, machining stock and access with the fabricator. Machine both seats in one setup. Recheck contact, rail alignment and twist on the actual feet. Verify static displacements with opposing test loads before accepting the estimates.

## Model limits and reproduction

The solid comparison uses quadratic tetrahedra with maximum element size 46 mm and 8 mm on the eight A load patches. The earlier and revised meshes have 85,796 and 75,648 elements. The earlier 36 mm check gave 3.126 and 1.451 µm/kN. Bonded fill is modelled at 35 GPa and steel at 210 GPa. Six distributed springs use the same density as the machine model. Welds are continuous ideal bonds. This static comparison excludes thermal loads, preload, local screw flexibility, separation, fatigue, vibration and impact strength. Do not add these figures to the full machine model, which already includes its bed.

From the repository root run the following.

```text
python scripts/mill_bed_check.py
python scripts/mill_levelling.py
python scripts/mill_bed.py --before
python scripts/mill_bed.py
python scripts/mill_bed.py --four
python scripts/mill_structure.py --bed-voxels machines/voxel_bed.js
node scripts/sim_voxel_test.js
```

## Stiffness per kilogram and seat rotation

At a 1 kN cutting force the revised 15 mm bed weighs 854.37 kg including the nominal lower fill. For comparisons the specific static stiffness is 1000 divided by compliance in µm/kN and then by mass in kg. It rises from 0.372 to 0.409 N/µm/kg in X and from 0.800 to 0.952 in Y. This division applies only to this lower structure and fixture.

| Lower structure | kg including lower core | X µm/kN | Y µm/kN | Roll X | Pitch Y | Yaw Z | Opposed seat twist |
|---|---:|---:|---:|---:|---:|---:|---:|
| Previous | 861.91 | 3.122 | 1.450 | 2.821 | 0.190 | 0.0940 | 10.66 |
| R15 as modelled | 854.37 | 2.861 | 1.229 | 2.324 | 0.170 | 0.0944 | 8.72 |
| R15T | 856.38 | 2.803 | 1.119 | 2.033 | 0.164 | 0.0925 | 7.57 |
| R20T | 859.55 | 2.764 | 1.092 | 1.977 | 0.161 | 0.0924 | 7.35 |

Angles are µrad under 100 N·m. The twist case applies equal and opposite 100 N·m couples at the seats. Yaw barely changes. With stiffness the priority, trial R20T with one perpendicular 12 × 116 × 90 return per side and a 20 mm front web. It retains the original blank count and reduces movement 11.5% in X and 24.7% in Y from the previous design. The 7 mm front margin merits a weld access trial. Run python scripts/mill_bed.py --web 20 --returns to reproduce. The table above compares only the isolated bed. The [assembled model](assembly.html) includes R20T and the earlier R15 under identical mineral assumptions.

## Damping and harmonics

[Compare pockets and adjust damping](bed_modes.html) for the complete bed plus both upper side walls. The R15 steel structure in this screen weighs 962.04 kg. The wall joints are bonded and the reactions are distributed over four Y guide footprints. Compare only within this screen. These boundary conditions and linear elements differ from the quadratic lower bed tests above. They also exclude the moving assemblies and real joint damping.

The [techcon sheet](https://www.schneeberger.com/fileadmin/documents/downloadcenter/01_product_catalogues_company_brochures/05_Mineral_casting/2023_Flyer_techcon_A4_en.pdf) gives 40–45 GPa, 2.3–2.4 kg/L and thermal expansion around 12 µm/m/K. The trial uses the midpoints, Poisson ratio 0.22, full adhesion and uniform material. Steel at 11.5 and core at 12 µm/m/K differ in free growth by 2.97 µm over 593 mm for a 10 K rise. This excludes cure shrinkage, thermal gradients and differential heating. Use the voxel specimen to explore imposed temperature changes. CPU and WebGPU gave 23.24 µm of axial growth and about 0.94 MPa peak cell von Mises stress on the 5 mm, 35 GPa reference specimen heated by 10 K. This checks the numerical implementation only.

The voxel viewer uses centre strain energy in a static load case as a placement clue. The separate tetrahedral model solves Kφ = ω²Mφ and uses [modal strain energy weighting](https://ntrs.nasa.gov/api/citations/19890013584/downloads/19890013584.pdf#page=6) to estimate light damping. Each mode has its own steel, core and foot fractions. Steel ζ = 0.20%, core ζ = 1.20% and undamped foot springs are assumptions. The supplier does not specify those damping ratios. The tool sums 28 complex modal responses with constant residual static compliance above the retained modes. Search peaks over 0–1 kHz with 1 Hz samples plus local fine sampling around each mode. Rebuild from scratch with python scripts/mill_bed_report.py --solve and check with node scripts/sim_bed_modes_test.js.

On the 36 mm mesh, filling both levels shifts the first mode from 147 to 133 Hz. The dominant X response moves from 517 to 487 Hz and its peak falls from 339 to 252 µm/kN. The estimated X damping ratio at the respective peaks rises from 0.143% to 0.213%. Time to 10% amplitude falls from 0.50 to 0.35 s. Only 6.3% of the filled X mode's elastic energy reaches the mineral. In Y the main peak moves from 877 to 896 Hz and falls from 50.4 to 28.0 µm/kN. The corresponding filled mode stores 10.9% in the core. Changing the mesh limit from 46 to 36 mm shifts the filled X peak by 9 Hz. It changes the predicted response at exactly 500 Hz from 74 to 22 µm/kN. Use this result to flag possible crossings, never to set an RPM exclusion band.

### Pour review

- Lower boxes lie at |X| 246–373, Y92–685, Z −580 to −120. Both together take a theoretical 65.8 L. Use the four nominal Ø60 floor ports at Y287 and 507 with the bed inverted, subject to supplier process approval. Keep the four leveller locations in the fill zone isolated. Design dams for selective pours because ribs have communicating holes. Check the 38 mm short compartment against the supplier's 40 mm example and provide high-point vents for trapped air.
- The two upper side walls together take a further 35.0 L between the sloped nose and rear. Retain accessible bolt pockets, pins and rail machining stock. The Ø48 pocket roof holes open into the core with the walls inverted. Verify the aggregate can pass, vent the nose and any isolated high points, and confirm bond preparation, cure conditions, shrinkage and flatness before final machining. Volumes exclude sleeves, actual welds, voids and waste. The openings and service spaces do not constitute a qualified casting process.
- For a first article, tap-test the empty structure and compare each fill stage or a representative pair of welded test boxes. Use an instrumented hammer, two simultaneous sensors and repeat impacts in each direction. Check frequency, phase, coherence, damping and relative displacement per force. Repeat with assembled tool, representative overhang, workpiece, several Z and Y positions, A clamped and released, and all feet seated. Log coolant and structure temperatures. For a cutting force pair use the two direct responses minus the two cross responses. Measure with the machine stationary and safely isolated for the impact test.
- Check spindle orders at rpm/60, gash or tooth passage at edges × rpm/60, harmonics and measured drive orders. The hob demo gives 216 rpm and 14 gashes, or 3.6 and 50.4 Hz. Higher orders need measured force content. The 500 Hz marker is a four-flute example at 7,500 rpm. A crossing alone cannot predict chatter. Use the assembled complex directional response, engagement, cutting coefficients and tool geometry for [stability lobes](https://www.nist.gov/publications/receptance-coupling-high-speed-machining-dynamics-prediction).

### Selection and uncertainty

Results at 36 mm with the default loss assumptions. X and Y peaks are independent maxima in the same 0–1 kHz band. The steel geometry and fixtures are identical. Both sides receive the indicated pour.

| Lower / upper | Added kg | Static X / Y µm/kN | Peak X / Y µm/kN | X at 500 Hz µm/kN |
|---|---:|---:|---:|---:|
| Empty / empty | 0 | 4.975 / 1.397 | 339 / 50.4 | 14.8 |
| Full / empty | 154.6 | 4.628 / 1.327 | 314 / 38.8 | 18.5 |
| Empty / full | 82.2 | 4.627 / 1.285 | 269 / 35.9 | 16.2 |
| Front / full | 150.6 | 4.418 / 1.257 | 278 / 32.4 | 18.5 |
| Central pair / full | 205.8 | 4.351 / 1.249 | 270 / 30.4 | 22.7 |
| Full / rear | 207.8 | 4.404 / 1.265 | 249 / 30.2 | 87.8 |
| Full / full | 236.8 | 4.277 / 1.215 | 252 / 28.0 | 21.6 |

Trial the two upper walls first for benefit per kg. For the stiffness priority, carry both full levels forward subject to the casting details above. The 29 kg saving from limiting the upper pour to the rear brings its X peak very close to 500 Hz. Its 1% advantage in peak X over full fill is smaller than mesh sensitivity. If the effective core damping is only 0.20%, full fill predicts 353 µm/kN peak X, worse than 339 for empty. At 0.60% it predicts 304. A coupon or welded-box ring-down measurement should precede any irreversible pour.

### Target for the assembled machine

A [published compact machine-tool study](https://www.mdpi.com/2504-4494/3/1/24#sec2dot1-jmmp-03-00024) reports 100–150 Hz for dominant frame modes. Use 100 Hz as a development checkpoint for the first substantial relative structural mode across axis positions, then compare compliance and damping against the actual force spectrum. At the nominal hob speed the second and third gash orders are 100.8 and 151.2 Hz. Around 125 Hz is a reasonable trial point between them for that single job. A speed sweep and measured tool-to-work response matter more than hitting a specific frequency. The earlier whole-machine estimate of 76 Hz belongs to another revision. The current subassembly screen cannot certify the assembled frequency.

For example, allocating 2 µm of relative motion to a measured 10 N harmonic sets a 200 µm/kN compliance budget at that order. This is an illustrative budget. Set real limits from part tolerances and measured forces. The static machine goal of 20 N/µm corresponds to 50 µm/kN at zero frequency. The R15 indexed estimate including the spindle at 120 mm is 13.69 / 13.91 N/µm. Neither the full-machine static calculation nor the separate frame dynamics includes cutter bending.
