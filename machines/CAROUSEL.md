# Preferred C4 magazine and box gantry • design review 10

[Open the exchange viewer](carousel.html). Use the selector to choose a tool and play the exchange. Scroll down to the passive ball cartridge. The simulator, controller sequence and HMI now use the upright C4 pocket and a single front screen. The [shorter five- and seven-wheel options](carousel_comparison/README.md) remain packaging studies. The active magazine retains 28 sockets and three sprockets. The 230 mm gauge is a clearance trial only.

## Pocket and tool retention

One duplex chain, 28 upright sockets, four pitches per tool. The attachment uses both pins of one outer link. Two 6 mm plates sit above and below the chain. The spacers, tie screws, Ø44 cartridge and slide pad support the holder. The track carries vertical load. This is a pitch-line study with sprocket blanks. The 15.875 pitch, 16.59 transverse spacing, Ø10.16 rollers and Ø5.08 pins follow the [Renold GY10B2 table](https://www.renold.com/media/228864/renold-synergy-tables.pdf). The 112 pitches give a nominal 1,778 mm loop. Verify the 32-tooth sprocket profiles, custom extended pins and retention, track wear, actual installed length, tensioner and polygonal motion with a supplier. The wheel, sleeve and cap volumes in STEP are simplified.

The [Sandvik coupling overview](https://cdn.sandvik.coromant.com/files/sitecollectiondocuments/pdf/knowledge/toolholding/c-2940-133.pdf) describes the internal clamping groove. The proposed passive magazine catch is our own concept. Six captive Ø4 balls are supported by a spring-biased 30° cone. The viewer illustrates 0.95 mm inward radial travel and 1.65 mm axial cone travel. There must be no cylindrical locking land in the working travel if axial pull is to release the holder. Verify backdriving, capture when empty, insertion, clocking keys, contact stress and damage to the shank groove on real holders. The section is schematic, not a contact simulation. The round sleeve needs a keyed, replaceable C4-compatible liner. Do not use the catch for spindle clamping.

For the trial 4 kg maximum include the holder, extensions, cutter and fasteners. Use the heaviest and most eccentric assemblies in the test. No actual tool masses were available. Total breakaway is the axial force the pocket can resist. An arm pulling down adds to gravity.

| Case at 4 kg | Total resistance | Extra downward arm force | Upward acceleration that consumes the static margin |
|---|---:|---:|---:|
| 6 kgf total | 58.9 N | 19.6 N | 0.5 g |
| 6 kgf additional arm force | 98.1 N | 58.9 N | 1.5 g |

These are ideal thresholds, not safety ratings. A real catch varies with coolant, contamination, wear, acceleration, friction, tool centre of gravity and tolerances. Spring force differs from tool breakaway. Instrument an enclosed single-pocket rig with independent drop protection. Measure minimum retention and maximum insertion and extraction forces across the tool set and over repeated cycles. Include indexing shock, emergency stop and a failed catch. Size the arm for the lightest tool on extraction and the heaviest on insertion with the opposite jaw occupied. Verify both jaws engaged before withdrawal and both tools seated and retained before the arm lets go. Provide independent protection against falling tools. See [HSE work equipment guidance](https://www.hse.gov.uk/work-equipment-machinery/puwer-overview.htm). No release for hardware operation.

## Envelope checks

- The default library contains 26 loaded positions. Leave T25 and T27 empty for T26, the Ø80 face mill. The longest loaded gauge is 152 mm. T21–24 have as little as 3.92 mm between circular bounds and 14.37 mm in the modelled straight-run tangential projection. Check clocking physically. The arbitrary tool selector previews one exchange without recording a new pocket map.
- 3,584 phase samples give 7.50 mm minimum separation of the bracket polygons. The largest mismatch between idealised pin and bore centres is 0.201 mm. This is a reason to resolve actual link geometry and location before specifying fits. Do not rely on loose pins for pickup repeatability. Use a positive locating feature at the exchange station.
- The Ø80 mill drove the runway inside radius 98 and the shutter redesign. The open screen gives about 6.6 mm nominal radial clearance for a Ø80 tool on a 152 mm swing radius. The raised arm reaches Z356 under a Z361 header. The withdrawn C4 shank reaches Z349. The top cover reaches Z384 below the Z390 bridge. The arm study tests selected obstacles and two bounding cutters, not the actual jaw contact or every possible workholding arrangement.
- At 4 kg for all 26 tools, the tool load alone reaches 104 kg. With steel-equivalent pocket volumes and catalogue chain mass, the moving estimate is 130.4 kg before unmodelled internals. At assumed friction 0.12 and 1 m/s², a simple translation calculation gives 23 N·m at the sprocket. It omits wheel inertia, turning losses, sag, shocks and drive losses. Verify drive and support sizing before adoption.

## Rear floor

Keep 35° through Y450. Continue at 10° to Y700. The magazine pan rises rearward at 2%. Both conveyor bends shift rearward 56 mm while keeping the discharge endpoint. The model includes the trough envelope, revised longitudinal rib tops and rear support. Redetail the leg, belt, return, seals, compound joints, guard, tray edges and drainage before manufacture. A shallower surface can collect chips. Test flush flow and retained swarf. The current assembly study includes the revised rear floor.

At the 360 gauge plane and 35 withdrawal, a 230 × Ø50 test envelope leaves 21.51 mm vertically, 21.18 mm normal to the rear floor and 21.61 mm at the rear storage extreme. This is an envelope trial. At maximum gauge height 446, an empty level table has 111 mm margin, whereas the all-tilts height bound fails by 24.41 mm. A verified transfer pose, fixture envelope and safe approach are essential.

## Changer I/O

[Logical schedule](carousel_io.tsv) · [Exchange and I/O preview](carousel.html#io)

The carrier stays upright. Delete the tip cylinder, its two-coil valve (`pot_lift`, `pot_lower`) and its two end sensors (`pot_is_up`, `pot_is_down`) from the new design. Retain the carrier alignment switch, both rotary drives, the 35 mm arm withdrawal and return, upper and lower feedback, jaw lock, drawbar and spindle tool checks. The passive pocket has no powered release.

| Discrete changer I/O | Outputs | Inputs |
|---|---:|---:|
| Legacy tipping pocket | 5 | 11 |
| Previous two-bank screen | 4 | 11 |
| Current upright pocket with front screen | 3 | 9 |

[Cycle the screen in the frame viewer](frame.html?show=shutter&apart=50). One rodless pneumatic cylinder moves the leading edge 196 mm. A mechanical synchroniser is assumed to drive the opposite edge and telescope four leaves per side. The model allows 400 ms for full travel. One valve output drives the screen. Open and shut inputs must agree with the requested endpoint and never be asserted together. This is a functional count, excluding the drive buses, separate pocket seating detection and safety circuits. The simulator stores feedback as writable simulated bits. Its addresses are not physical terminal allocations. Do not remove an I/O terminal on these counts alone.

The screen has 4 mm laps, a centre wiper, two jambs, a sill and a covered header. Run `node scripts/sim_screen_test.js` to check the swept leaves and 75,625 direct lines from the cutting area to the parked arm and sockets. This geometric check excludes mist, ricochet, runoff and wear. Test the seams, header, drain and shutoff delay with actual coolant pressure and residual line flow. The screen is a splash barrier only.

Before implementing this on hardware, size the actuator and synchroniser, check air loss and prove that a disconnected leaf cannot falsely indicate clear, how the chain is stopped and located at exchange, and how seating and retention are proved. Keep the chain stationary during transfer. Require arm park and lift clearance before indexing. Include stale and contradictory feedback, lost alignment, blocked gates, tool loss and recovery in testing. The simulator exercises these transitions with synthetic signals. Verify the physical I/O and safety architecture separately.

## Gantry

Both 760 mm X rails sit on 776 mm wide, 30 mm thick faces, 8 mm in from the ends. The upper seat steps back 70 mm. The eight internal YZ webs and two end webs share a 12 mm profile and a 60 mm aperture. Centres are at ±48, ±144, ±240, ±286 and ±382 mm. Keep the 20 mm bottom chord continuous. Each 20 mm foot spine runs from Y62 to Y440 and aligns with the web above it at |X|286. The lid, rear and step return are 14 mm. The X screw is directly coupled. X, Y and Z strokes are 330, 440 and 370 mm.

Each 24 mm foot now runs from Y46 to Y440. Two SPS25LRs at Y142 and Y344 leave 5.95 mm beyond both ends. The front inside corner steps out to |X|252 through Y104, leaving 5 mm to the ram envelope. That locally misses the inner 2 mm of nominal block width. Check actual top contact, block edge relief and overtravel before detailing the land.

[Foot cutaway](carousel.html?shot=17) · [Side view](carousel.html?shot=10) · [Carrier assembly](frame.html?show=service)

- Install the bridge before the saddle, screw assemblies, screen and services. Approach the inner M8 row from inside and the outer row from outside. The outer cheek has a 152 × 39 mm window with R6 upper corners. Each M8×25 seats at Z380 with 10 mm nominal penetration.
- The tool screen checks 32° of swing with a 17.2 mm head, trial 4 mm toes and 236 mm rear grip reach. For inner rear bolts keep the first 56 mm slim and the hand within Z365–433. The two inner Y404 positions use an arc from 13° toward the rear to 19° toward the front. Check torque capability and hand room on a mock-up. Prove the weld sequence, backing and torch access, particularly at the 24 mm step throat and joints to the foot spine. No locating tabs or weld properties are credited.
- Fit each carrier with four M10×25 screws, nominal engagement 17 mm. The lower two engage the foot, the upper two the cheek. Install the nut with six M8×30 screws last and withdraw it first for service. Y screw centres are at |X|373, Z378. At full rear travel nominal clearance to the fixed mount is 5 mm at the ear and 3.16 mm at the nearest M10 head. Include machining and assembly tolerances before acceptance.

### Isolated bridge

Quadratic tetrahedral model, E 210 GPa, Poisson ratio 0.30, four fixed patches, nominally bonded, undrilled feet, excluding removable housings. The Y force at Z120 is projected to the two X rail heights. The vertical force splits equally. Lower values indicate less movement in µm/kN.

| Geometry and maximum mesh size | kg | Centre Y | Centre vertical | X +165 Y | X +165 vertical |
|---|---:|---:|---:|---:|---:|
| Split support, 20 mm | 141.87 | 3.398 | 0.372 | 3.118 | 0.256 |
| Spine without end supports, 20 mm | 141.70 | 4.016 | 0.467 | 3.613 | 0.312 |
| Supported spine, 20 mm | 144.85 | 3.336 | 0.350 | 2.954 | 0.232 |
| Split support, 16 mm | 141.87 | 3.436 | 0.374 | 3.160 | 0.258 |
| Supported spine, 16 mm | 144.85 | 3.371 | 0.351 | 2.990 | 0.232 |

The local [2 mm web study](gantry_web.svg) fixes the rear edge and loads the lower rail edge. Raising the roof 8 mm and adding a 20 mm chamfer changes 2.918 to 2.867 µm/kN. Deepening the lower web by 12 mm alone gives 1.907, but would cut into the bottom chord. Retain the current closed box pending a redesign of that joint.

### Nut carrier

At 1 kN per nut with the bolt patches held fixed the 2 mm voxel comparison gave 33.13 µm for the original M8 layout, 31.52 for plain M10, 17.59 with the top rib and 8.83 with the extended ear. The latter gave 27.4 MPa peak cell stress, 8.81 MPa at the 99th percentile. Six screws gave 9.22 µm. The whole assembly uses the more compliant 2.5 mm result of 9.45 µm/kN per carrier.

A rigid four-bolt group at 20 × 43 mm spacing and 51 mm thrust offset gives a peak separating demand of 1.275 kN and peak shear of 0.455 kN per 1 kN thrust. These estimates omit contact opening, prying and friction. Neither the fixed-patch model nor this bolt-group calculation verifies preload, slip, threads, fatigue or the welds. Check the [socket head dimensions](https://media.bossard.com/hu-en/-/media/bossard-group/website/documents/technical-resources/en/f-040-en.pdf#page=3) and [preload assumptions](https://media.bossard.com/-/media/bossard-group/website/documents/technical-resources/en/f_047_en.pdf#page=2) with the chosen fasteners.

### One SPS30LR per side

The [THK table](https://tech.thk.com/en/products/pdfs/362e_sprsps.pdf#page=11) lists 4.59 kN·m single-block pitch capacity for SPS30LR and 13.1 kN·m for two touching SPS25LRs. The actual pair has 202 mm centre spacing and a 21.9 mm gap. Do not use the touching-pair rating as the assembled rating. A single size 30 saves 174.3 mm in overall block span and 0.6 kg across the moving blocks but is 7 mm higher and 18 mm wider. At the current midpoint its M10 rows at |X|257 and 315 include Y220.5 and 265.5 under the supports. It also needs different rail fasteners and a new nut interface.

For uniform vertical springs over L1, the ratio of pitch stiffness is 2 × (101² + 158.1²/12) / (182.6²/12) × k25/k30 = 8.84 × k25/k30. Even doubling single-block stiffness leaves the pair ahead by 4.42 in this guide-only estimate. Real preload, contact distribution, rail mounting and measured moment curves are needed for a design change.

### One SPS45LR per side

THK gives 13.2 kN·m for one 45 versus 9.08 for two touching 20s and 13.1 for two touching 25s. These are static MA and MB limits. Y currently uses two 25s per rail, while the 20s are on Z. The same distributed spring estimate gives 4.48 × k25/k45 for the pair relative to one 45. There is no measured stiffness ratio for the actual preload here.

At the same rail centre, the 120 mm block extends to |X|346. This crosses the nut flange envelope starting at |X|330 by 16 mm. At full rear travel the block reaches Y627.25 and also crosses the motor plate envelope starting at Y602 and |X|329. The outer M14 row at |X|325 misses the foot entirely. The assembly height rises 21 mm. Each 7 kg block replaces 3 kg of moving blocks. A 780 mm size 45 rail would leave 25.75 mm nominally at each end of the 440 mm stroke if centred. The 93.6 mm reduction in block span would need redesigned feet, rail pads, screw and motor mounts. Check actual contact geometry before crediting any extra space.

## Running a tool change

In the [eight-change simulator demo](sim.html#demo=tools&view=pot), a T word preselects a pocket behind the closed front screen. T followed by M6 requests the automatic sequence. T0 M6 returns the held tool. A wide holder requires its reserved neighbours and a separate return before pickup. The generic turret example M303 is unrelated to this mill.

M6 stops and orients the spindle, raises Z and moves to X0 Y236. Once the chain is stationary and aligned, the front screen opens. An actual exchange cancels mist and flood before approach. Request M7 or M8 again after the change. Manual opening requires coolant off. Loss of shut feedback cancels commanded coolant and stops a running wet program. Restart checks the screen before restoring coolant. The spindle approaches Z240 (gauge face at 360). The arm grips, the drawbar releases, and the arm withdraws 35 mm. The 180 degree exchange requires a lowered arm and locked jaws. The arm rises, the drawbar closes and the tool state is checked before parking. The screen must prove shut before indexing or restarting coolant.

## Reproduce

Run in the repository root with Node and the mill Python environment. The assembly report also uses the existing historical comparison runs.

~~~
python scripts/mill_rear.py --refresh
node scripts/sim_magazine_test.js
node scripts/sim_rear_tools_test.js build/rev7/tool-check.json
python scripts/mill_rear_check.py
python scripts/mill_spine_check.py 16
python scripts/mill_carrier.py
node scripts/sim_carrier_voxel.js
node scripts/sim_bridge_voxel.js --lower
node scripts/sim_y_access_test.js
python scripts/mill_z_access.py
python scripts/mill_assembly.py mounted free
python scripts/mill_assembly_report.py
node scripts/sim_gantry_report.js
node scripts/wasm_mill_clearance.js
~~~
