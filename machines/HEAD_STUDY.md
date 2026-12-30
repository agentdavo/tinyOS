<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Four SPS20LR blocks on Z and simplified bridge feet

> Current design · [A and C fit review](FITS.md) · [Z mounting sequence](Z_ACCESS.md) · [Current static estimates](TRUNNION.md#static-estimates). The historical vibration and mass comparisons below predate the ribbed ram and C cartridge.

**Current saddle.** See [the indexed and released results](TRUNNION.md) and
[the comparison](clamp_study.html). The continuous saddle replaces the split
plate and four spacers below. The rail positions and stroke are unchanged.
The vibration study below describes the earlier assembly.

**Gantry update.** Both Y nut plates now have an 8 mm front step.
See the [assembly, weld and torque checks](Y_ACCESS.md) for the revised
machining, local compliance change and installation order. The original
full-machine stiffness and modal results below predate this change.

The 820 mm design uses two standard 820 mm
SPS20 rails on the moving ram and two **SPS20LR** blocks per rail on the saddle.
X and Y retain SPS25LR. The 25 mm Z alternative described later was rejected.
The controlled stroke remains −44 to +326 mm. All dimensions below are in mm.
This is a virtual design review. Confirm the actual hardware before cutting.

## Comparison at the spindle face

The same second-order solid model, support laws, 42 mm maximum element size
and centred pose were used in each case. The face is 120 above the level
table. Frame and spindle compliances add. The PSC 40 calculation includes the
shaft and bearings at rest with nominal seats and no tool. These results
are estimates, with uncertain guide and joint stiffness. They do not establish
performance at every extension or under cutting conditions.

| Design | Frame X | Frame Y | With PSC 40 X | With PSC 40 Y | With PSC 40 Z |
|---|---:|---:|---:|---:|---:|
| Original, SPS20LR 690 | 16.87 | 17.69 | 14.11 | 14.69 | 35.85 |
| SPS25LR trial, insufficient nut space | 19.24 | 18.46 | 15.73 | 15.21 | 34.87 |
| SPS20LR 760, wide window | 17.41 | 16.47 | 14.49 | 13.83 | 34.32 |
| **SPS20LR 820** | **18.91** | **18.61** | **15.51** | **15.31** | **34.84** |

The selected geometry improves lateral stiffness 9.9% and 4.3%. Z loses
2.8%. A 100 N static face load moves X 6.45 µm or Y 6.53 µm versus the
5 µm goal. Further changes need to save 14.47 and 15.32 µm/kN respectively.
Validate on the machine with a calibrated force and displacement measurement
between spindle and table. Check both load directions, hysteresis and at
least the centre, travel ends and maximum extension. Record the actual tool
projection separately.

## Selected geometry

| Feature | Selected dimensions |
|---|---|
| Closed ram | 164 wide × 166 deep × 824 high, Y −104 to +62, Z166 to Z990 |
| Plates | 10 front and sides, 20 back, 30 nose, 15 motor seats |
| Z rail centres | X ±64 at Y62, Z166 to Z986. Each has 27 holes at 30 pitch with 20 each end |
| Z block centres | Z573 and Z861, 288 apart. 137.5 between standard bodies |
| Z rail margins | 5.75 beyond the block ends at each travel extreme, 3 lateral land outside each rail |
| Z block mounting | Six M6 × 10 tapped positions per block. Two rows at ±20 with stations −45, 0, +45 |
| Z spacers | 60 × 131.5 × 34, machined as matched pairs |
| X guides | Two 760 rails at Z459 and Z633, 19 holes per rail, 12.95 minimum end margin |
| Y guides | Two 840 rails at X ±286, 21 holes per rail, end margins 1.95 and 15.95 |

The [THK SPS-LR catalogue](https://tech.thk.com/en/products/pdfs/362e_sprsps.pdf#page=11)
and supplied tables specify 26 kN dynamic and 65.3 kN static per SPS20LR.
The 9.08 kN·m entry applies to two adjacent blocks in close contact. It
cannot be used as a linear load or stiffness. SP and UP describe accuracy.
For 820 rails the quoted running parallelism is 4 and 2.5 µm respectively.
Block preload and the stiffness of the mounted joint need separate confirmation.

For a transverse force F at full extension, the face lies 641 below the block
group centre. Ignoring local block moments, the main lower reaction on each
rail is F × (¼ + 641 / (2 × 288)) = 1.363 F. A 100 mm tool raises this to
1.536 F. X loading also adds an estimated normal component of 0.305 F per
block from the offset to the rail plane. A 9 kN **face** load would therefore
give about 12.3 kN in the primary direction per lower block. Neither example
includes gravity moment, acceleration, shock, cutting torque, unequal load
sharing or duty cycle. Obtain the working load history and verify combined
loads, fasteners, static safety and service life before release.

## Screw and nut clearance

The model sweeps the nominal nut envelopes continuously along each axis and
expands them by 5 mm radially and axially. The two larger nuts include six
Ø13 × 8 cap head envelopes each. An intersection test against the relevant
CAD solids and rectangular guide envelopes checks clearance. Mating bores,
the nuts' own seats, screw journals and end fits are intentional interfaces.
The 5 mm check covers these defined neighbours. It excludes the actual return
tubes, grease fittings, seals, cable services, weld beads and tolerances.

| Axis | Detail | Nominal checks |
|---|---|---|
| X | Ø32 at Y172 Z546. Flange begins X−4. Stepped holder and 48 × 92 through window in carriage, with shallower relief for the nut body. Mill 4 deep between X rail seats over X ±180, Z500–592 | 6 flange to relieved bridge, 7 screw to carriage, 5.95 projected head end to nearest block end plane |
| Both Y | Ø32 at X ±369 Z378. Threads Y−30 to +503. Move each end support 10 outwards. Mill pad 3 deep beyond absolute X324, Y0–494 | 6 to front housing lip, 6 behind projected bolt heads, 7 flange to pad |
| Z | Ø20 at Y101. Nut body Ø36, flange Ø54 at Z602. Groove X ±33 to Y134 through the saddle, Z511–961 | 7 flange to blocks, 6 to groove floor, 6 body to lower support |

Check the Z nut's effective threaded length and supplier runout at full
extension. Only 2 mm separates the end of its nominal body from the start of
the modelled thread. Provide overtravel protection for all rails. The 3 mm
ram side margin at full X and 1.95 mm Y rail margin are separate from the
screw clearance requirement. Check the original spindle flange holes against
the new nose, the Z seat drill depths, all carrier bolts and lubrication
access. At the nearest spindle side screw, only 1 mm separates the nominal
centre from the internal joint plane. Revise the flange pattern or add a
machined boss before releasing the spindle fixing detail.

At full lift the ram reaches Z1316. The old roof inner face was Z1308.
The revised sheet enclosure moves the roof and its chamfer up 40, leaving
32 mm to the flat roof and retaining the door travel. Check the service
loop and any hardware above the ram separately.

## Fabrication

Both ends use a continuous 20 mm web, a 35 mm foot and an outboard 20 mm
nut ear. The handed layouts share stock thicknesses and have no crossed
leg joints. Retain the fixture until the return edges have been located.
The simplified profiles usually locate a plate on its first mating face
with up to two tabs. Each leg web keeps locators on the foot and bridge.
Use external stops and clamps along the free edges. The reduced layout
depends on fixturing. Dry assemble and check diagonals and twist before welding.

| Weldment | Tabs before → after | Closed cuts before → after |
|---|---:|---:|
| Base | 171 → 78 | 104 → 47 |
| Paired walls | 132 → 64 | 88 → 50 |
| Bridge | 36 → 22 | 24 → 14 |
| Carriage | 17 → 15 | 10 → 10 |
| Ram | 23 → 12 | 8 → 4 |
| Cradle | 36 → 32 | 8 → 8 |
| **Total** | **415 → 223** | **242 → 133** |

These compare the same revised plates with the original and reduced tab
rules. Closed cuts include windows. The base rib intersections remain.
The FE model assumes fully joined plates. Tab count cannot establish a
reduction in structural weld length. Keep load-carrying seams continuous
in the model. Weld preparation, return access, weld sizing, fatigue and
distortion require a qualified fabrication review. The nominal DXFs contain
no kerf, stock or distortion allowance. Keep MACHINE_REFERENCE and CBORE
layers out of the laser cut. Finish bores and paired guide datums after welding
and stress relief. Recheck the seats under clamping load.

The full-travel interference check found a clash between the closed shutter
and the front of both cheeks at the back corners. The released review geometry
starts the cheeks at Z441, leaving 9 mm above the folded lip. The stiffness
and modal model used Z423 before this 18 mm trim. The resulting difference
in compliance and modal frequencies has not been isolated. The trim leaves
the main plate, guide seats, nut clearances and full shutter height unchanged.

## Change in moving mass

Relative to the original five-plate feet and 690 mm Z rails, CAD gives
+10.45 kg of ram steel including the new carrier, +3.03 kg in the carriage
and −2.09 kg for the bridge. The longer Z and X rails add 0.884 and
0.328 kg using catalogue mass per metre. The block sizes remain unchanged.
The resulting **+11.33 kg on Z, +14.36 kg on X and +12.61 kg on Y** are
cumulative axis changes. Do not add the three together. This exceeds the
earlier screening allowances. No credit is taken for the small Z carrier
that appeared only in the original graphics. Excludes weld metal, screws,
fastener changes and services. Recheck motor, brake and acceleration margins.

## Chassis modes and the optional damper

The calculation uses 24 modes of the entire mounted frame, the distributed
guide and screw stiffnesses, filling, bearings, cradle, spindle housing and
levelling feet. The lowest modes have mixed motion. The axis below gives
the largest relative displacement at the two faces. The percentage of
strain energy identifies where the mode flexes. Damping is estimated from
the materials and joints. The nominal shaft and cutter dynamics are separate.

| Frequency, Hz | Dominant axis | Estimated damping | Largest strain energy share | Spindle 1× rpm | Four teeth, rpm |
|---:|---|---:|---|---:|---:|
| 73.13 | X | 0.97% | Base 36% | 4,388 | 1,097 |
| 76.59 | Z | 1.27% | Bridge 38% | 4,596 | 1,149 |
| 107.65 | Y | 1.72% | Y guides and screws 29% | 6,459 | 1,615 |
| 141.58 | X | 1.54% | X guides and screw 24% | 8,495 | 2,124 |

Harmonic frequency is rpm × order / 60. Tooth pass uses the tooth count as
order. Its second harmonic reaches the same mode at half the rpm. The table
shows coincidences only. The predicted response also depends on forcing,
pose, fixture, cutter, spindle speed and damping. Confirm the assembled frame
by impact testing against the table before choosing a tune.

With the higher modes represented by residual static flexibility, a 0.05 Hz
sweep to 394.4 Hz puts the largest frame motions at 141.5 Hz in X, 107.55 in Y
and 76.55 in Z. Minimum dynamic stiffness is 1.15 / 1.65 / 2.17 N/µm. Halving
the assumed modal damping changes those figures to 0.58 / 0.83 / 1.09.
Doubling it gives 2.28 / 3.26 / 4.29. No damper is included in those numbers.
The live plot in the simulator uses that model, with a damping selector for
sensitivity only. The HMI speed chart shows orders computed from rpm.

### Moving mass versus solid ballast

A tuned mass moves relative to the ram on compliant, dissipative supports.
Its inertia reacts against the frame while the damping dissipates energy.
The earlier concept mentioned lead on rubber. The model specifies an effective
moving mass, spring rates and viscous damping. It makes no material selection.
A 10 kg steel mass occupies about 1.27 litres. A 4 kg one occupies 0.51 litres.
Packaging also needs positive retention, travel stops, mounts, service access
and room for motion. Neither option is included in the steel list or CAD.
Add the mass and hardware to all three moving-axis budgets if fitted.

| Configuration at Z500–625 on the ram | Minimum dynamic X | Minimum dynamic Y |
|---|---:|---:|
| No added mass | 1.15 | 1.65 |
| Rigid 10 kg ballast | 1.20 | 1.57 |
| Tuned 2 kg | 1.80 | 2.61 |
| Tuned 4 kg | 1.89 | 2.82 |
| Tuned 6 kg | 2.03 | 3.12 |
| Tuned 8 kg | 2.16 | 3.44 |
| Tuned 10 kg | 2.30 | 3.70 |

All figures are N/µm. The 10 kg search compared the upper tower and two ram
locations. The strongest combined result was behind the spindle. The table
retunes each mass and axis independently at that location on the finer grid.
The larger grid step on the parts page uses the original coarse optimisation.
The first prototype to investigate is a single 4 kg mass with directional
supports. The X calculation favours 131 Hz with damping ratio 0.17, the Y
calculation 98 Hz and 0.12. The model ignores cross-axis coupling and mount
flex. A two-axis assembly must demonstrate both responses experimentally.
The 10 kg option remains a comparison. No static stiffness credit is taken.

For a further static improvement, the ram accounts for 23% of the X strain
energy and the X guidance and drive 17%. The carriage and bridge account for
21% and 18% in Y. These are priorities for measurement before adding weight.

## Selected files

The review exports are in `build/head_clearance`. The envelope STEP uses
overlapping bounding solids to show component extents. Use the individual
assembly STEPs for metal geometry. The Z carrier is shown as a separate
machined piece. The simulator also contains the simple spindle model used by
the original project. The PSC 40 comparison is reported separately.

```sh
python scripts/mill_clearance.py
python scripts/mill_head_drawing.py --clear5
python scripts/mill_structure.py --mesh machines/sim_frame.js
python scripts/mill_stiffness.py --serial --size 42
python scripts/mill_response.py --solve
python scripts/mill_damper.py
node scripts/wasm_machine_obj.js
node scripts/wasm_mill_clearance.js
```

## Rejected 760 mm SPS20LR case

The earlier 164 × 172 ram, 16 mm back, 228 mm block spacing, 150 mm X rail
spacing and 77 mm carriage window gave 17.41 / 16.47 N/µm in the frame
and 14.49 / 13.83 with the PSC 40. The loss in Y drove the change to a taller
carriage with extended cheeks, a smaller window, 174 mm X rail pitch and a
longer Z bearing span. What follows documents the earlier trade study.

## Earlier SPS25LR comparison only

This earlier trial retained 370 mm of Z travel. Its performance criterion was 20 N/µm at
the spindle face against the table in each lateral direction, including the
[PSC 40 shaft and bearings](spindle_4a.md). The [original static check](STIFFNESS.md)
defines the force directions. Its 42 mm full model with the original 720 mm X
rails gave 19.24 and 18.46 N/µm frame only, 15.73 and 15.21 with the PSC 40.
Its 1 mm nut margin rules it out. The following screening estimates used a
simpler model and overestimated its Y performance.

## How much must change

Each axis has a total displacement budget of 50 µm per kN. The shaft on ideal
seats takes 11.58 µm/kN at rest, leaving 38.42 µm/kN for the structure. That
requires **26.03 N/µm** in the frame. The reference frame gives 16.87 and 17.69.
With everything else held fixed, the ram and Z guidance would have to lose
81.5% of their combined X compliance and 86.2% of their Y compliance. These
figures use the reference strain energy shares. Changing load paths changes
those shares.

## Selection and mass

I used working limits of +5 kg carried by Z and +10 kg for the head including
blocks and spacers, before savings in the bridge. The table gives preliminary
screening estimates with the existing bridge. Values include the spindle. The
head column already includes Z. Guide masses and lengths use the
[THK SPS-LR table](https://tech.thk.com/en/products/pdfs/362e_sprsps.pdf#page=11).

| Screen | X N/µm | Y N/µm | Δ Z kg | Δ head kg |
|---|---:|---:|---:|---:|
| Reference | 14.11 | 14.69 | 0 | 0 |
| Existing blocks and positions, deeper box | 14.69 | 15.38 | +4.33 | +4.33 |
| SPS20LR, 780 mm rails, 251 mm between blocks, square box | 15.29 | 16.29 | +4.92 | +4.92 |
| SPS25LR, 760 mm rails, 200 mm between blocks, 164 × 148 box | 15.55 | 16.08 | +4.26 | +8.92 |
| **SPS25LR, 760 mm rails, 200 mm between blocks, 164 × 164 box** | **15.49** | **16.52** | **+4.75** | **+9.41** |
| SPS25LR, heavier 164 × 172 box, outside budget | 16.07 | 17.04 | +13.92 | +18.58 |

The square box trades about 0.05 N/µm in X for 0.45 in Y relative to the best
minimum of X and Y inside the mass limits. Its rear plate is 16 mm, placing
the internal joint 5 mm from the nearest spindle side screw centre versus
1 mm with the 20 mm plate. The screw and weld detail is still tight. The
longer size 20 alternative saves 4.49 kg on the head relative to size 25.
The small predicted difference between the two is sensitive to preload.

The optimisation screened 495 combinations of section, upper block position
and rail size. A rectangular closed beam carries shear, bending and torsion.
Reactions distributed along both guide blocks balance force and moment. Changes
in ram and guide energy scale their reference compliance contributions, leaving
the rest fixed. A second check solves a Timoshenko beam and distributed guide
springs together, including twist from the offset of the rails. Substituting
its absolute change gives 15.48 and 16.49 for the selected size 25. Softening
the proposed guide springs to 75% gives 15.04 and 16.13. These are sensitivity
calculations. The two methods share the section and spring assumptions.

## Trial geometry

| Feature | Reference | Trial |
|---|---|---|
| Ram outside X × Y × height, mm | 148 × 128 × 694 | 164 × 164 × 764 |
| Front and sides / rail back, mm | 15 / 20 | 10 / 16 |
| Nose / two motor seats, mm | 40 / 25 | 30 / 15 |
| Z rail centres, mm | ±58 | ±64 |
| Block centres above table at Z0, mm | 569 and 734 | 585 and 785 |
| Z block spacers, width × height × thickness, mm | 60 × 131.5 × 34 | 72 × 158.1 × 31 |
| Cheek inside faces, mm | ±90 | ±102 |

The front moves forward by 36 mm, leaving a plain rectangular front plate.
The back stays at Y62. At the stroke limits the standard blocks leave 2.95
and 6.95 mm to the rail ends. There is 19.9 mm between blocks. The bare ram
has nominal clearances of 52 mm to the flat roof and 3 mm to the wall at full X.
The 27 mm radius nut flange has just **1 mm** to the inner block edge. The
rail leaves 0.5 mm on the outside of the seat. Provide an inboard register,
check the guide manufacturer's shoulder and fixing details, and allow for
seals, lubrication, hoses, weld distortion and tolerance stack before release.
Check the thinner motor seats, thread edges, spindle alignment, cable and
coolant routing, damper support, full tool-change sweep and Z drive/brake margins.

## Guide schedule from the supplied THK tables

Use **SPS25LR** for this trial. The SPR25LR block shares the envelope but
its basic ratings are directional. The SPS25LR ratings are equal in the four
principal directions. Its 42.4 kN dynamic and 110 kN static load ratings do
not give a spring rate. Request load–deflection data at the installed preload.
The 13.1 kN·m double-block entry is for adjacent blocks in close contact and
was not used for the spaced pairs. See the [THK guide catalogue](https://tech.thk.com/en/products/pdfs/362e_sprsps.pdf).

Each axis takes two single-piece rails and two blocks per rail. The proposed
schedule uses the standard lengths from the supplied table. All have 40 mm
hole pitch and 20 mm end distance. Each block has eight M8 tapped holes,
47 mm across, four positions at 40 mm pitch along each row. The rail uses
Ø9 holes with Ø14 × 12 counterbores. The trial foot's Ø15 × 20 recesses are
on a separate component.

| Axis | Length per rail, mm | Holes per rail | End margins, mm | Block gap, mm | Running parallelism SP / UP, µm |
|---|---:|---:|---:|---:|---:|
| X revised | 760 | 19 | 12.95 / 12.95 | 43.9 | 3.5 / 2.0 |
| Y | 840 | 21 | 1.95 / 15.95 | 21.9 | 4.0 / 2.5 |
| Z | 760 | 19 | 2.95 / 6.95 | 19.9 | 3.5 / 2.0 |

These are nominal static envelope margins using L = 180.1 mm. L1 = 158.1 mm
is the steel contact length used in the FE model. Verify actual stopping
distance, end seals, fittings and block retention before setting limits.
The [QZUU option](https://tech.thk.com/en/products/pdfs/362e_sprsps.pdf#page=14)
has L = 202.1 mm. It would overlap by 0.1 mm on Y and 2.1 mm on Z and
exceed the end margins on both axes. Do not order the example code from
the drawing for this layout. Check grease ports facing away from the gap
between blocks. The supplied 12 mm nipple projection on both inner ends
would consume 24 mm. Check outboard fittings and guards too.

UP is the tighter geometric option. The size 25 height and width differences
are 3 µm in UP and 5 µm in SP. Confirm paired rail matching and datum faces
A/B and C/D. Running parallelism is a geometric tolerance, independent of
spring stiffness. Neither grade guarantees tool-point accuracy. The nominal
rail shoulder is 3.5 mm high with a 0.5 mm maximum corner radius. The block
reference shoulder is 5 mm high with a 1 mm maximum radius. The 72 mm foot
matches the block width. It needs a separate setting fixture or revised
register stock to locate the reference side. The STEP does not include it.

**Use bridge_760.step for the clearance revision.** The reference 720 mm rail
ends 7.05 mm inside the block envelope at either X limit. The revised front
plate has integral 20 mm extensions at the rail seats with relief between
them for the servo mount. CAD checks cover full rectangular rail contact and
clearance to the milled drive supports. The face adds 0.926 kg and both X
rails add 0.328 kg, giving **+9.15 kg on Y** after foot savings. The bridge
box, foot and screw datums stay put. The 720 mm bridge is kept as a numerical
comparison only. The extra land area and rail ends have no stiffness credit.
The screened size 20 alternative used a special 780 mm length. The supplied
standard list for that size steps from 760 to 820 mm.

## Bridge to both Y rails

Keep two SPS25LR blocks on each rail, centred at Y142 and Y344. Both rails
stay at X ±286. The screw centres are X ±369, 83 mm outboard. The foot
remains 362.1 × 72 × 35 mm. The left nut plate faces left and the right
one faces right. The 20 mm centre web runs uninterrupted over the rail.
The 20 mm nut plate ends against its outer face and bears on a 26 mm strip
of the foot. It still meets the underside of the bridge at the front.

| Per side | Original | Trial |
|---|---:|---:|
| Plates | 5 | 3 |
| Plate thicknesses, mm | 12, 20, 35 | 20, 35 |
| Crossed half-lap joints | 3 | 0 |
| Nominal plate mass with holes and tabs, kg | 11.04 | 10.28 |
| Block screws | 16 × M8 × 45 | 16 × M8 × 25 |

Two ribs disappear at each end. Both 20 mm profiles can be cut from one
sheet. The bridge loses 1.51 kg in total including the counterbores. The
estimated change on the Y drive before the X seat extensions is **+7.90 kg**.
This counts the changed steel, blocks, rails and spacers. Fasteners, weld
metal, allowance stock and services are excluded.

**Assembly for review.** Pre-machine the foot screw holes and counterbores
from the top while the plate is accessible. Locate the uninterrupted web in
the foot and bridge slots. Fixture the nut plate against the outside of the
web using the screw axis as datum. Check both diagonals and the two nut axes
before tacking. Keep welds clear of the bolt paths, especially the outboard
bolt at Y202 beside the nut plate at Y211. Review the weld sequence, weld
sizes and the load transfer from each screw into this smaller plate.
After welding and stress relief, finish both feet in one setup and finish the
nut bores from the common datums. Recheck rail parallelism after assembly.

**Fastener access.** A straight 45 mm screw plus its head needs more than the
38 mm available below the box. The trial uses a Ø15 × 20 deep counterbore
above a Ø9 hole. With 15 mm finished grip, the shorter screw projects 10 mm
into the nominal 10.5 mm tapped depth. The [M8 socket head envelope](https://www.tme.eu/Document/ac64db93a26611f481ef75a65bec04ba/B8X120_BN8.pdf)
is Ø13 × 8. Each 33 mm assembly can approach upright from its own side.
The plate model checks a 14 mm wide path at all 32 positions and the drop
into the recesses. The 0.5 mm nominal thread depth margin, screw tolerances,
head bearing stress, clamp load, weld toes, tool access with drives installed
and any use of washers need review. The blocks and screw threads are idealised.

**Bridge comparison.** A local solid FE model applies unit forces at the
spindle datum through four rail footprints and elastic Y supports. The same
six force and moment resultants apply in both variants. At 48 mm maximum
element size, removing the ribs and narrowing the nut plate adds 0.014 µm X
and 0.039 µm Y per 100 N. At 32 mm the increases are 0.016 and 0.051 µm.
The latter run gives X/Y movement of 0.521/1.133 µm before and 0.537/1.184 µm
after. This comparison omits holes, counterbores, weld flexibility, mounts
and local screw thrust. It cannot rate the welds or the nut plate.

## Review files and rerun

Run from the repository root with the frame analysis dependencies, Node and
Matplotlib. The STEP files contain the three subassemblies and two individual
feet at machine coordinates. Bought parts are omitted. DXF layers separate
nominal profiles from reference drilling and counterbores. No production
allowances, kerf compensation, tolerances, weld sizes or machining release.
Use parts_760.csv for the longer front plate. X_rail_envelopes.step shows
the two gross rail bounds. rail_mounts.csv lists 118 nominal mounting centres
at the reference pose. Verify tapped hole depths and cross-drilling, especially
near the spindle flange. The trial guide surfaces have no tapped holes modelled.

```sh
python scripts/mill_head_study.py
python scripts/mill_bridge_check.py --size 48
python scripts/mill_bridge_check.py --size 32
python scripts/mill_head_cad.py
python scripts/mill_head_drawing.py
python scripts/mill_stiffness.py --head-trial --size 42 --serial
```
