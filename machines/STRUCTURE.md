<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->

> The [500 mm fork bed and support record](LEVELLING.md) supersedes earlier base geometry, foot coordinates and static results below. Earlier modal studies remain comparisons.
# The frame and the spindle of the browser machine

> [Current mounting details](interfaces.html) · [Whole-machine results](assembly.html) · The active model uses the ported box ram with 20 mm sides, 24 mm back and 16 mm front, a single 30 mm end plate, twelve flange joints and stepped 26 mm Y nut plates.

> Current design · [R20T dynamics and steel placement](ASSEMBLY.md) · [Lower bed](BED.md) · [Levelling](LEVELLING.md) · [Y bearing seats and magazine](Y_SUPPORT.md) · [A and C fit review](FITS.md) · [Z mounting sequence](Z_ACCESS.md) · [Current static estimates](TRUNNION.md#static-estimates). The historical vibration and mass comparisons below predate the ribbed ram and C cartridge.

A design study in CAD (Open CASCADE), with a finite element model of the whole
machine. Nobody has built it. [Pull it apart on screen](https://agentdavo.github.io/tinyOS/machines/frame.html):
that page has every plate with its flat pattern, the parts list and the weights.

**Current revision.** The [four-block Z design](HEAD_STUDY.md) supersedes the
earlier head, rail spans, five-piece legs, enclosure height and tab counts
described in the historical comparisons below. The selected design uses
820 mm SPS20LR guides on Z and a 174 mm vertical X rail pitch. The nominal
PSC 40 face stiffness at rest is 15.51 / 15.31 / 34.84 N/µm in X / Y / Z.
See [the original stiffness comparison](STIFFNESS.md) for the baseline.

## How it is made

- **Weldments** of laser-cut S355J2+N plate for base, two side walls, bridge, X carriage, Z ram and tilting
  cradle, stress relieved before the seats of guides and bearings are milled.
- **Tabs, slots and notches** on every plate of the six kinds of weldment, so that they hold
  themselves in place before welding: see below.
- **One plate of 12 mm** behind the machine carries the tool chain, bolted to the ends of the side walls
  with eight M12, and a welded box carries the arm that swaps the tools.
- **Folded sheet**, 2 and 3 mm, for slides, covers, hoods, shutter, the electric cabinet and the
  trough of the chip conveyor, which runs under the table and out at the back. It carries no load. Flat lengths take the neutral line at 0.42 of the thickness.
- **Polymer concrete** in the two side walls and in the base below them, poured after stress relief.
- An **optional tuned mass damper** inside the ram. The original 10 kg lead
  and rubber concept is a comparison. The [mass sweep](HEAD_STUDY.md)
  includes 2–10 kg options. No ballast is fitted to the current CAD.

- **Guides**: THK SPS with caged balls. X and Y have SPS25LR: rails 35 mm wide
  and 760 and 840 mm long, blocks 31 mm high and 180.1 mm long. Z has SPS20LR:
  rails 30 mm wide, blocks 28 mm high and 150.5 mm long. They carry the same load in all four
  directions, which the flatter SPR does not. The sizes are from THK's catalogue and pages, not from
  its CAD files, and the shape of the ball grooves is only drawn after its pictures.

## Base and side walls

The base is cut in the plane on which the motors of the tilting table stand. What is above it,
left and right, are two weldments of their own that are bolted on.

- **Each part is small enough to machine after stress relief.** The base (about 0.7 t) is milled on top in
  one clamping: one seat on each side for the wall and the A cartridge. A wall
  (0.13 t of steel) is milled on its joint face first; standing on that and on its two pins, it gets the
  seat of the Y rail with its shoulder and the seats of the Y screw.
- **Twenty M12 x 50, 10.9, for each wall**, four in each of five pockets that open to the outside.
  Hexagon heads, 120 Nm, with a ring spanner through the window: each has 32 degrees or more to turn,
  and a ring with twelve points needs 30. There is no room for a socket. Two pins of 12 mm place the wall.
- **Ten would hold, but not as quietly.** Friction carries far more than any cut with ten too. What
  the number changes is the vibration, because a joint only carries where its bolts press it together:

  | For each wall | X, N/µm | Lowest frequency | Weakest in X, N/µm |
  | --- | --- | --- | --- |
  | 10 bolts | 11.9 | 69 Hz | 1.10 |
  | **20 bolts** | **12.1** | **72 Hz** | **1.25** |
  | Joint solid all over, not possible | 12.2 | 73 Hz | 1.35 |
  | In one piece, as before | 12.4 | 77 Hz | 1.3 |

  Y and Z do not notice. The joint face takes a plate of 25 mm on one of 30 mm. The four rows were
  worked out with the smaller table that the machine had before.

## The tilting table and the bed it swings in

- **The table is 340 mm across** (it was 200). The machine did not get wider: the motors of the A
  axis moved out under the overhang of the side walls, and the bed in front of the walls opened from
  368 to 488 mm. A part 350 mm across and 400 mm high swings free between A-110 and A30, and Y
  reaches its edge all round as C turns (X stops 10 mm short of it). How high it can be in practice
  depends on the tool: Z has 370 mm for both.
- **Twin 6:1 belts** replace the two direct A motors. See [the current cartridge, clamp and drive study](TRUNNION.md)
  for the revised envelope and stiffness. Other results on this page describe the earlier frame.
- **Ring encoders**: RESA30 of 115 mm on A and 255 mm on C. Renishaw's data sheet gives +/-6.8 and +/-3.6
  arc seconds as typical once installed, and speeds far above ours. At the edge of the table that is
  5.6 and 3 um. A ring of 150 mm on A would give +/-5.5, if its hood grew with it.
- **Beside a bought table**: Detron's DTFS-170P, also with torque motors, has a face of 170 mm, turns at
  250 rpm, indexes within 20 and 30 arc seconds, takes 30 kg and clamps with air: 230 Nm on the
  table and 400 Nm on the tilt, if its list is read in that order. The new design has two indexing clamps on A. C still has no clamp.
- **Table bearing**: ZKLDF120, 120 x 210 x 40 mm, for up to 3,000 rpm in turning. Schaeffler's catalogue
  (TPI 120) allows 4,300 rpm without load, against 900 for the YRTC120-XL that was here and fits the
  same seat and bolts. It is softer: 1,500 N/µm axially, 400 radially and 5.5 kNm/mrad, against 5,800,
  3,640 and 18.2. For the whole machine that was 3 % in X, 4 % in Y and 2 % in Z. The model takes the bearing alone.
- **3,000 rpm asks for more than a bearing**: the rim then runs at 53 m/s, and the table alone holds
  15 kJ. The nearest motors in the Hiwin table reach 1,600 rpm with full cooled torque, so ours needs
  a faster winding. Fixture and part have to be balanced and held for it; none of that is worked out.
  Programs that turn should set the limit of their chuck with G50.
- **The tilt** goes up to 100 rpm, at 1,500 degrees/s², which takes 96 of the motors' 119 Nm. Within its
  140 degrees it gets to 76 rpm before it has to brake, so 250 rpm would never be reached.
- **The cradle is one closed box**: its floor is 66 mm deep, the arms 46 mm, the corners slanted to
  clear the slides. What was compared, the last column with the damper in the ram:

  | Width x floor x depth, mm | X, N/µm | Y | Z | To hold, Nm | Weakest in X |
  | --- | --- | --- | --- | --- | --- |
  | before, table of 200 mm | 12.1 | 14.0 | 38.5 | 30 | 2.2 |
  | 140 x 52 x 196 | 12.3 | 14.1 | 38.8 | 61 | 1.6 |
  | 180 x 52 x 196 | 12.3 | 14.4 | 38.9 | 68 | 1.4 |
  | 180 x 66 x 208 | 12.6 | 14.5 | 39.3 | 72 | 2.1 |
  | **160 x 66 x 200** | **12.8** | **14.6** | **39.4** | **64** | **2.2** |

  With a floor of 52 mm the cradle has a swing of its own at 213 Hz, out of reach of a damper in the
  ram. The deeper floor moves it to 221 Hz. Side plates of 15 mm instead of 12 add 1 % and 5 Nm.
- **Everything runs to the conveyor.** The floor falls at 35 degrees to the front, slides in its corners
  close it in to the width of the trough, and slides over the ledges fall to the front and to the middle.
  Each sheet ends over the next one. A rim goes all round, with a collar where the hoods of the A
  motors pass through it, and drip edges keep water from creeping back under floor and front.
- **Tested for leaks** in a grid of 2.5 mm: water dropped on everything inside the rim runs down and
  over every edge it meets, and none gets out or into the base. Welds count as tight, and so does the
  bead of sealant under the strip along the joint of floor and side wall: without it water would creep
  along that gap to the back. In the
  simulator 98 to 100 % of the coolant ends in the trough when milling.
- **The electric cabinet** hangs on the back of the base, over the level part of the conveyor and
  under the tool chain, on rubber. The conveyor climbs right behind its middle, so it has a door on
  each side and a panel that is screwed on between them. Its weight is not in the model.
### Archived vertical magazine and arm sizing

The [current horizontal C4 magazine](CAROUSEL.md) replaces the tipping mechanism below. Use the current I/O schedule and tool limits for the nine-bay machine.

- **The tool chain** is a wide loop of 656 x 402 mm over the pots: 28 pockets for PSC 40, 63.5 mm apart, which is
  four links of 10B chain. The change place is the middle of its top row. There a lever swings the pot
  down through the loop and through a gap in the plate, and the tool hangs over the end of the arm. That
  is what the height of the loop comes from: a tool of 185 mm has to pass over the ones in the lowest
  row. A flatter loop needs shorter tools. A tool of more than 54 mm needs the pockets on both sides
  empty; the thickest is 80 mm, a face mill, which the arm of 205 mm swings past the walls with 5 mm of air.
  The plate and the 28 tools are not in the stress model.
  - *Made for heavy tools*: 5 kg with the centre of gravity 80 mm from its face, at most 60 kg in the
    whole chain and 25 kg more on one side than on the other. `python scripts/mill_pots.py` prints
    every load, doubled for shocks, against its limit. These are hand formulas; an engineer has to
    check them. miniOS does not know the weight of a tool yet, so the limit is up to the operator.
  - *Drive*: a NEMA 23 ClearPath inside the loop, a gearbox of 8:1 and a toothed belt of 3:1, so three
    motor turns for a pocket. Sprockets of 32 teeth, each on two 6005 bearings inside its hub, on an axle
    of 25 mm that stands still: chain and belt pull between the bearings, so nothing overhangs. (Bought
    ballscrew units were looked at. In an FK15 the front bearing would take 3.8 kN, 7.6 with shocks, and
    an FK20 has no room in front of the plate.) The two left ones sit on a slide that a screw pushes
    out to take up wear. At 15 pockets a second the motor runs at 2,700 rpm; with 60 kg of tools and one
    side heavier it needs about 1.7 Nm of its 3 to speed up.
  - *Level tools*: each carrier has two track rollers of 13 mm in a steel groove outside the loop and two
    tabs in a plastic groove inside it, 30 mm apart. A tool therefore cannot droop, in the rows, at the
    ends or on the wheels, and the chain only has to pull.
  - *Pot and carrier*: a curved steel key on each side of the pot sits in a slot of the carrier. Both are arcs
    about the hinge of the lever, so the pot can move along its swing and in no other way. (The round
    pins in straight slots that were here before would have hit the wall of the slot by 4 mm.)
  - *Kept shut*: in the top row the weight of a tool wants to swing its pot open. A steel rail runs round the
    inside of the loop, half a millimetre from the pots, and does not let it. It is open only over the
    lever, and there a T-head, one piece with the lever, stands in the T-slot of the pot. So a pot is
    always held by the rail or by the lever.
  - *Grip on the tool*: the bore of the pot has the shape of the shank, which sets the angle of the tool. A
    cage stands in the hollow of the shank with six balls of 4 mm; a spring of 100 N pushes them out over a
    cone, into the groove that the spindle clamps at. They pull at its edge, not at the flank the
    spindle uses. It takes 180 to 230 N to draw a tool off; 5 kg swinging down pull with 77 N. The
    cylinder of the arm has 990 N for two tools. The balls and their edge have to be tried on real holders.
  - *Rod end*: the rod of 12 mm carries a fork of DIN 71752 (10 x 20, M10 x 1.25) with a nut that locks
    it, and the horn of the lever stands in the fork as a tongue with a bush of bronze. The cylinder
    hangs on two trunnions of 12 mm screwed into its front head, in bushes with a collar. The rod
    uses 49.4 mm of the stroke. Two M8 screws end the swing, not the cylinder: one sets the pot
    level, the other upright.
  - *Air*: a compact cylinder of 40 mm bore and 50 mm stroke pushes the pot up with about 750 N at 6 bar; a
    tool of 5 kg takes 58 % of that, before friction. The cutter of 80 mm passes 3 mm below it when
    the chain turns. No maker's part is chosen yet; it has to be short, or it meets the roof. Its valve has two coils and stays where it is without power, and
    a check valve shuts the air in. Cushions brake it over the last quarter of its way, both ways.
- **The swing arm** is made for a tool of 5 kg in each jaw. `python scripts/mill_arm.py` works out its loads and fails
  if one is too high; with `--solve` it also checks the arm by finite elements (a few minutes).
  - *Jaws*: each takes a holder by three straight cuts of its gripper groove and is open on the side to which
    the arm turns. Braking pulls the tool towards that opening: 54 N in a normal swing, 128 N when the motor
    brakes as hard as it may.
  - *Bolts*: so a steel bolt of 9 x 7 mm slides 12 mm out along the arm, across the opening, and its nose
    lies on the flange of the holder. Both bolts hang on one bronze slide in the hub, in an inclined groove
    that ends in an upright land: the tool cannot push the bolt back, however hard it pulls.
  - *Open only at the top*: a rod stands still in the hollow shaft, and its head holds the slide down while the
    arm is up. On the way down the slide stays behind, pushed by its spring; after 14.5 of the 35 mm both bolts are
    out, while the tools are still 9 mm deep in the spindle and the pot. Without air nothing opens.
  - *Switch*: a tube on the slide runs down through shaft and cylinder. Its end stands in front of the switch only
    with the arm down and both bolts out (`arm_locked`). miniOS does not swing without it, and stops if it goes.
  - *Strength*: 7075-T651, 1.4 kg, 24 mm thick from the hub to 150 mm out and 17 at the jaws. Drawing out both
    tools strains it with 27 MPa, and with the whole cylinder on one stuck tool with 98 MPa (160 are allowed);
    a jaw then goes down by 0.58 mm, in normal use by 0.15. With tools, its shaft held, it rings at 59 Hz.
  - *Drive*: the servo of Z (CPM-ECHP-2346F), a planetary gearbox of 10:1 and a toothed belt of 2:1 turn the nut of a
    ball spline. 600 degrees/s and 3000 degrees/s² need 1.3 of its 4.4 Nm; the drive has to be set to at most 2.5. Belt,
    gearbox and shaft together are the soft part: about 24 Hz with two tools, an estimate.
  - *Motion*: miniOS moves it like a cam (`motion::Kernel::move_smooth`): speed, acceleration and jerk are all zero
    at both ends. Half a turn takes 0.67 s, its last degree 81 ms. The tools then swing by 0.005 mm; with the ramps
    it had before, 0.4 mm.
  - *Room*: the hub used to run 16 mm into the housing of its bearing when the arm was down, and an exception in the
    clearance check hid that. The bearing now sits lower, on a plate over the belt, with 3 mm of air.
  - Not chosen yet: the ball spline, the gearbox and the cylinder. A qualified engineer has to check all of it.
  - *Switches*: two look at a cam on the lever itself, for up and down, and a third sees the
    carrier that stands in line. miniOS turns the chain only while the pot is up.

## The enclosure

`enclosure()` in `scripts/mill_plates.py`, sizes in `CABIN`. Sheet of 2 mm, 108 kg with the apron. It
stands on rubber on the base, touches nothing that moves, and its stiffness and weight are not in
the model.

- **In front it is no wider than the base** and reaches 137 mm beyond it, so that a part of 350 x 400 mm
  swings from A -110 to 30 degrees behind the closed door. Behind the bridge's front it is wider, for
  the motor of X on the right and the caps of the walls on the left.
- **The door lifts** by 590 mm behind the front panel, so it needs no room beside the machine. The
  opening is 660 x 558 mm. A constant-force spring at the top of each guide carries half its weight.
- **The door is sealed by double folds**, and every one of them empties to the inside, on the apron.
  Below, a lip stands in front of a sloping tray, and a hook on the door comes down over it; the tray's slots
  open behind the lip's lower half. On top the door has a channel, with slots under a hood, and a rubber
  flap on the panel hangs into it: that catches what runs down behind the panel. At the sides the door runs
  in U-shaped guides with a rubber wiper on each face.
- **How tight that is**: `node scripts/sim_door_test.js` aims jets of 5, 20 and 60 m/s at the edges and
  lets each drop bounce between the sheets as they are drawn. At most 0.1 % gets out; without the folds it
  was 2 to 16 %. How a drop bounces is a guess, so this compares designs and proves nothing about a real door.
  With the rubber gone (`--worn`) 2 % passes at the sides and 30 % of what runs down behind the panel,
  so flap and wipers have to be replaced when they harden. The slots are 5 and 8 mm wide and need rinsing.
  Mist gets through any of this; the round opening in the roof is for an extractor.
- **Windows** are 12 mm polycarbonate, held by 28 mm all round, with glass on the wet side of the
  door's. The German accident insurers' [sheet on vision panels](https://www.dguv.de/medien/fb-holzundmetall/publikationen-dokumente/infoblaetter/infobl_englisch/040_protectivevisonpanels.pdf)
  gives 25 mm of overlap at that thickness, for lathes. Nobody has calculated or tested what these panes stop.
  They age in coolant and have to be replaced.
- **What runs down the inside** of door and front lands on the apron. That falls to the base and meets the
  slides over the ledges in one valley, which leads to the trough. A gutter outside each wall takes
  what runs off its top and lets it out over the slide in front.
- **Nothing gets out with the door shut**: `node scripts/sim_flow_test.js` follows every drop and chip.
  With the table at 300 and 600 rpm 98 to 99 % of the coolant ends in the trough and the rest is still
  on its way when the test ends. Without the enclosure 40 to 60 % flew over the rim.
- **To get at things**: the rear sides come off with six knobs each (rail, screw and motor of Y). The bolts of
  the walls, both ends of A, the electric cabinet and the magazine's windows are outside.
- **The lock** is held shut by springs and opens when every encoder has stood still for 0.3 s and no
  program, tool change or measuring is running. In the simulator that is `Door` in `hal/wasm/sim.cpp`. A
  real machine needs a safety relay and a lock rated for it: this one is a picture of how they behave.

## Where the bridge stands on the Y guides

The following describes the reference design. See the [ram and bridge study](HEAD_STUDY.md)
for the three-plate alternative, revised screw access and X rail end-clearance check.

- **A leg at each end**: a foot of 35 mm on the two blocks, a web of 20 mm over the middle of the
  rail, and across it two ribs and the nut plate, right under the front and the back of the bridge.
  The pockets between them are open to both sides, 38 mm high. They were 62 until bridge, carriage and
  Z ram came down by 24 mm; 30 mm over the heads of the M8 is what a short hex key needs. This does not
  lengthen the travel of Z, which its rails set, but moves it down: from -20..350 to -44..326.
- **Every bolt can be reached.** Each block has eight M8 x 45, put in from above through the foot.
  In the CAD model the screw goes in upright and a 6 mm key turns by a quarter or more at each.
- **The rails are as far in as they can be.** The blocks are flush with the inside of the walls; the
  arm that swaps the tools turns just beside them.
- **The screw has the outer half of the wall** to itself, 70 mm from the rail, beside the blocks
  and not above them. Its nut is bolted to the back of the nut plate, which passes the push straight to
  the front plate of the bridge. The walls are 31 mm thicker for this, so the base is 776 mm wide.
- **Bearing and motor stand on one milled mount**, so that they are in line, bolted down from
  above. The motor ends 22 mm before the back of the wall.
- The nut stays on its thread over the whole travel, from Y-200 to Y240.

## Putting it together

`scripts/mill_joints.py` cuts the joints. Each tab fits its slot in one place, the long and
the cross ribs of the base are notched into each other, and inner corners are relieved so
that edges seat fully. Every plate goes on in one straight push, in the order the page shows
for each weldment; the order was tried in the CAD model and nothing blocks another plate.

- A slot is 0.3 mm plus 2 % of the plate's thickness wider than the plate, and 0.4 mm longer
  than the tab. Hot-rolled plate varies by more than that: **measure the plate you get** and
  change `play()` before cutting.
- Tabs end 0.5 mm below the outer face, for a weld in the slot. None lies under a rail, a
  guide block, a bearing of the Y screws, the motor's bolts or the Z nut.
- The part's number is on the layer `MARK` of its DXF, to be engraved.
- It still takes clamps, a check of the diagonals and tack welds all round before the seams.
  Welding pulls the frame out of true; the seats are milled afterwards.
- The 35 and 40 mm plates are beyond most laser cutters: flame or water jet.

## The screws and their ends

X and the two of Y are 32 x 5 mm, Z is 20 x 5. Each is held at its motor and floats at the other end.

| | X and Y | Z |
| --- | --- | --- |
| Root of the thread | 28.8 mm | 16.8 mm |
| Fixed bearing, two rows at 60 degrees | INA ZKLN2052-2Z-XL, 20 x 52 x 28 | INA ZKLF1560-2RS-PE, 15 x 60 x 25 |
| Along the screw, against tilting | [650 N/µm, 140 Nm/mrad](https://medias.schaeffler.com/medias/en!hp.ec.br.pr/ZKLN..-2Z*ZKLN2052-2Z-XL) | [400 N/µm, 65 Nm/mrad](https://medias.schaeffler.cn/en/product/rotary/rolling-and-plain-bearings/super-precision-bearings/axial-super-precision-bearings/axial-angular-contact-ball-bearings-for-screw-drives/zklf1560-2rs-pe/p/395452) |
| How it is held | in a bore, clamped by a cover with four M5 | screwed to a face on a circle of 46 mm |
| Locknut | ZM20 | ZM15, 10 Nm |

- **To check in Schaeffler's TPI 123 before ordering**: the screws of the ZKLF1560 (we drew three M6), the torque
  of the ZM20 and both limiting speeds. The screws turn at up to 3000 rpm.
- **Motors of X and Y**: Teknic's [CPM-ECHP-3436J-ELNB](https://teknic.com/model-info/CPM-ECHP-3436J-ELNB/?model_voltage=75VDC),
  NEMA 34, at 75 V. It keeps its 4.27 Nm to beyond 3,200 rpm; for good it gives 1.7 Nm at standstill and
  1.15 at 3,000 rpm. The slower 3446F would have more, but ends at 1,800 rpm: 9 m/min, and the rapids here are
  15. Its face is tight against water only with the shaft seal, which that number does not include.
- After the locknut come a coupling without play (30 x 30) and the motor, which carries no push. The shaft of the
  3436J is 31.75 mm long, so its coupling begins 47 mm before the motor's face.
- **Motor of Z**: Teknic's [CPM-ECHP-2346F-ELNB](https://teknic.com/model-info/CPM-ECHP-2346F-ELNB/?model_voltage=75VDC),
  NEMA 23: 4.38 Nm at its peak, 2.86 of it still at 3,000 rpm, 0.99 for good. The head with a tool weighs 75 kg,
  which is 0.59 Nm on the screw at rest, and 1.1 Nm to lift it at 2 m/s². A 3436J would be stronger, but the ram and
  its rails rise past the motor up to 1186 mm, 9 mm in front of this one; an 87 mm motor would have to stand
  above that, and the whole machine would be 140 mm higher.
- **Brake of Z**: mayr [ROBA-stop-M](https://cl.urany.net/assets/img/k_891_v17_en_26_03_2018.pdf) 2/891.011.0, 76 mm across and 39 long, 24 V, 19 W.
  Its springs hold 2 Nm (1.6 at the least), 2.7 times what the head needs; Teknic's own NEMA 23 brake holds only 0.5. It sits on the
  screw, between locknut and coupling, so it also holds if the coupling lets go. It rubs on an inner wall of the
  lantern, which has to be ground. **Switch it on the DC side**: then it closes in 10 ms and the head drops 0.14 mm in the
  simulator when the power goes; on the AC side it takes 100 ms. It needs 0.8 A, so check whether the drive's output
  can switch it or needs a relay.
- **At the other end** a 6002 is held on the screw by a circlip and slides in a bore of 32 H7. A
  screw that gets 10 °C warmer grows by about 0.06 mm; it does so away from the motor.
- **Nut of X and Y**: 32 x 5 to DIN 69051, body 50 mm, flange 80 mm with [flats of 62](https://nookindustries.com/ProductDetail/ProductConfig/?id=110557).
  Between bridge and carriage there is room for it only in the gap between the two guide blocks, so
  it sits in the middle of the carriage, on a holder of 16 mm. That also made the X screw 47 mm shorter.
- **Y**: one milled piece is the housing of the bearing and the plate for the motor. Nothing may stand
  beside it, as guide block and cable chain pass there, so its front bolts go through the bottom of the bore.
  The motor is 87 mm square, and the blocks and feet run past it. So the screws stand 83 mm beside the
  rails, 13 more than for a NEMA 23; the outer 13 mm of the mount hang over the edge of the wall. The motors reach
  into a recess in each lower corner of the magazine cover. The roller guide limits withdrawal to 11.8 mm with both service inserts out.
- **X**: one milled block, 72 mm wide, bolted to the face of the bridge between the guide blocks. The
  carriage passes over it with a groove of 10 mm in its main plate. The plate for the motor is 88 mm wide and
  stands behind the end of the bridge, 2 mm beyond where the blocks get to. For this motor the enclosure is
  50 mm wider on the right and 16 on the left.
- **Z**: a head of 30 mm across the top of the tower holds the bearing. A lantern with windows
  on both sides carries the brake on an inner wall and the motor on top. Tighten the locknut before the lantern goes on.
  The back of the ram has a groove, 32 mm wide and 2 deep, where it passes the brake. The motor ends at 1286 mm, so
  the roof of the enclosure went up from 1262 to 1310.
- **The motors**: a screw of 32 mm has seven times the inertia of one of 20 mm. At 2 m/s² X now needs about 1.8 Nm
  and Y the same on each side, 0.5 of it for the rotor; that is 43 % of the motor's peak. The motor of the tool chain
  is not chosen yet; the model gives it 3.0 Nm.

| Along the screw, N/µm | X | Y | Z |
| --- | --- | --- | --- |
| Shaft, nut in the middle | 485 | 480 | 202 |
| Nut (estimated) | 448 | 448 | 280 |
| Bearing | 650 | 650 | 400 |
| Mount, solved as a part of its own | 4,250 | 710 | 470 |
| All of it | 165 | 138 | 76 |

With screws of 20 mm on X and Y it was 70 for each.

## What the model says

Stiffness is between spindle and table: how many newtons bend it by a thousandth of a
millimetre. 20 in X and Y and 30 to 40 in Z was the aim.

| | X | Y | Z |
| --- | --- | --- | --- |
| Stiffness, N/µm | 16.9 | 17.7 | 39.9 |
| With the simulator's spindle springs at rest | 14.1 | 14.6 | 34.5 |
| Weakest against a swinging force, N/µm | 1.0 | 1.3 | 2.9 |
| The same with the 10 kg damper | 2.0 | 4.3 | not worked out |

See the [static stiffness check](STIFFNESS.md) for the PSC 40 shaft, the effect of tool reach and
the deflection at the cutting point. The table above uses the simulator's earlier spindle model.

- Natural frequencies: 76, 85, 111 and 143 Hz.
- **Screws of 32 mm on X and Y and SPS25LR on X did most for it**: before, it was 13.9 in X, 15.5 in Y and
  39.0 in Z. One at a time, on the frame before and with a simpler guess for the bearings:

  | | X | Y | Z |
  | --- | --- | --- | --- |
  | SPS25LR on X | 14.3 | 16.4 | 40.1 |
  | Screws of 25 mm on X and Y | 14.9 | 16.0 | 39.0 |
  | Screws of 32 mm on X and Y | 15.8 | 16.4 | 39.0 |
  | Screws of 32 mm and SPS25LR on X | 16.3 | 17.4 | 40.1 |

- **The finished spindle is 8 kg heavier** than the one assumed before, 22 kg with a tool, at the end of the ram. That costs no
  stiffness, but against a swinging force X went from 1.2 to 1.0 without the damper and from 2.5 to 2.0 with it, although the damper grew from
  7.5 to 10 kg. Y gained, from 3.4 to 4.3. The worst swing in X is at 143 Hz.
- **Shorter legs under the bridge helped** too: with 24 mm more it was 12.8 in X where it was 13.9 then.
- **X and Y stay below the aim.** What gives way in X is now the ram (23 %), the Z guides and screw (20 %),
  the X guides and screw (15 %) and the carriage (10 %); in Y the ram (19 %), the Z guides and screw (18 %),
  the bridge (16 %) and the carriage (15 %). The next steps would be a stiffer ram and larger guides on Z. Thicker
  plate alone does little: 5 mm more on the front of the bridge, the feet and the cheeks was worth 1 % in X.
- **The larger guides on Y are not there for stiffness.** With the base still in one
  piece, size 20 gave 12.3, 13.9 and 37.6 N/µm and size 25 gave 12.4, 14.0 and 38.4: the Y guides and screws are only 4 % of what gives way in X
  and 11 % in Y. They are there for M8 instead of M6, 1.6 times the load rating and a wider seat.
- **Filling the base does little for stiffness.** On the frame before this one, side walls hollow,
  side walls filled (186 kg) and the whole base filled (625 kg) gave 13.4, 13.7 and 13.8 N/µm in X.
  Now walls and base hold 233 kg. The filling is there
  for damping, which the model only estimates.
- Stress is small: 12 MPa at most from the weight, in one corner, 10 MPa from 1,000 N at the tool.
- What its own weight does as the axes move (`python scripts/mill_sag.py`, elements of 80 mm, worked out
  before X and Y got their 32 mm screws; the table does not hang on those):
  the tool hangs 21 µm lower than without weight, which changes by up to 1 µm when Y moves 100 mm
  either way and by 0.2 µm when X moves 78 mm. When Z goes up by 140 mm it shifts 5 µm in Y. The cradle twists by
  1.5 µrad times the sine of the tilt, the way it is tilted, and droops by up to 0.6 µm. A workpiece of 20 kg with its middle
  60 mm over the table twists it by another 9 µrad: 0.9 µm at 100 mm, on its side. The ball
  calibration finds all of this but the workpiece, which is not on the table then.
- Heat: if bridge, carriage, ram and spindle get 1 °C warmer than the base, the tool moves
  2.7 µm in Y and 2.5 µm in Z.

## The spindle

[`spindle.html`](https://agentdavo.github.io/tinyOS/machines/spindle.html) shows it cut open, with every part named and what
moves in it. `python scripts/mill_spindle.py` prints the calculation.

- **Bearings**: four SKF 71912 ACE/HCP4A in front, two 71908 ACE/HCP4A behind. With grease such a set of
  four reaches 14,720 rpm, so 15,000 rpm need **oil-air lubrication** (23,040 rpm).
- **Motor**: Siemens 1FE1042-6WN, 95 mm across with its water jacket: 11 Nm for good, 14 Nm for 40 % of the
  time, 14.4 kW from 12,500 rpm on. Its rotor is shrunk on the shaft without a sleeve. Everything goes on the
  shaft from behind, the front bearings first.
- **Stiffness**: 85 N/µm sideways at the face and 255 along the axis, at rest. First bending at 827 Hz; it turns at 250 Hz. The
  shaft is 332 mm long, because the springs of the clamp are inside it, under the rotor.
- **Housing**: 106 mm across. Its flange closes the ram and is held by 12 screws in all four walls. The bore cuts 11 mm into the
  ram's back, and the front has a pocket of 2.5 mm; that costs the machine less than 1 % of its stiffness.
- **Tool clamp**, still calculated for Capto C3 while the simulated machine already takes C4. A gripper for C4 is being
  designed and has not passed its strength check. What follows is the C3 one: 28 groups of three disc springs pull with 5.2 kN on a cone of 10 degrees. It spreads six segments
  into the groove inside the holder, which makes about 15 kN of it. **Friction decides how much**: 12 to 19 kN with a
  coefficient from 0.14 to 0.06. Below 12 kN the springs should be changed. A tool stays in when power or pressure
  goes; 10.2 kN of oil let it go. The release cylinder hooks into claws on the shaft, so the bearings do not feel it.
- **Held for turning** by a ring with 48 face teeth that grips the shaft and the housing at once. Cutting forces then pass by the
  bearings and the motor. 120 bar of oil give 34.4 kN, 2.9 times what 2,000 N at the edge needs. 48 teeth fit the
  control's steps of 22.5°. M19 presses it down by 2.2 mm and M18 lifts it; two inputs say where it is (`machine/spindlelock.cpp`).
- **Encoder**: Renishaw RESOLUTE on a RESA30 ring of 75 mm with its taper mount, BiSS-C with 26 bits. A ring of 115 mm would
  not fit, and is made for 15,000 rpm at most; this one for 25,000. It is good to +/-9.5 arc seconds.
- **Sensors**: where the drawbar is (released, on a tool, on nothing), the two of the lock, Pt1000 at both sets of bearings and in
  the winding, vibration at the front bearings, and the pressure of the release oil. miniOS watches all of them
  (`machine/spindlehealth.cpp`, page SPINDLE under SERVICE): first a warning, then the axes and the spindle stop.

  | | Warning | Stop | Where from |
  |---|---|---|---|
  | Bearings, outer ring | 60 °C | 70 °C | usual figures, not from the maker of the bearings |
  | Motor winding | 150 °C | 160 °C | Siemens, 1FE1 manual |
  | Vibration, effective value | 2.8 mm/s | 4.5 mm/s | the stop is Siemens' limit for the motor, the warning a usual figure |
  | Drawbar on a tool | 6.2 ± 0.3 mm | | the design; a chip or a worn gripper |
  | Springs of the clamp | 80 % | | 12 kN on the tool, the least the design allows |

  The place of the drawbar does not show weak springs: the tool stops it at the same place. Their force shows in the oil
  pressure at which the drawbar begins to move, so every tool change measures it.

Data: [Siemens 1FE1 manual](https://cache.industry.siemens.com/dl/files/294/109771294/att_1001473/v1/1FE1_config_man_0919_en-US.pdf),
[Siemens NC 61](https://files.kempstoncontrols.com/files/fd00f3defce8060190beab7d02c4b5a4/1FT6082-8AF71-1AA1.pdf) (dimensions),
[Renishaw RESA30](https://www.renishaw.com/media/pdf/en/f0e212988e9b4d139cbe812ac9f98029.pdf).

## What it does not know

- The guides, bearings, screws and feet are springs with values from handbooks and catalogues.
  Damping is the least certain of all: treat the dynamic figures as a comparison.
- Welds count as perfect. The joint of the side walls carries only 54 mm around each bolt, and there
  as if it were solid; how much two milled faces give is not in it. Other bolted joints are missing.
- One pose: all axes in the middle, table level. Neither the servo drives nor the magazine's
  rack are in it. The stiffness of the A bearings is estimated, as is the torque of the table's motor.
- The 15 kN of the tool clamp come from a guide value for C3 that is quoted from Coromant, 13 to 20 kN, not from ISO 26623
  itself. The force of a real gripper has to be measured, new and worn. The segments, the disc springs' life, the
  shaft's fatigue, the heat of the motor and the bearings at full speed have not been analysed. The stator's inner diameter is worked out
  from the rotor's inertia.
- The slots count as welded shut.
- No drawing has tolerances, weld sizes or bolt holes. An engineer has to check the design
  before anyone cuts steel.

## Changing it

```bash
pip install netgen-mesher ngsolve scipy numpy
python scripts/mill_structure.py                          # solve it, two to five minutes
python scripts/mill_structure.py --set ram=20 --set fill=none   # the same with other sizes
python scripts/mill_response.py --solve                    # solve and write parts and response data
python scripts/mill_structure.py --mesh machines/sim_frame.js   # the frame for the simulator
python scripts/mill_structure.py --step machines/cad            # the weldments as STEP
node scripts/wasm_machine_obj.js && make wasm             # the machine on miniOS's own screen
node scripts/wasm_mill_clearance.js                       # does anything touch?
```

The sizes are in `DESIGN` in `scripts/mill_structure.py`, the plates in
`scripts/mill_plates.py`, the joints in `scripts/mill_joints.py`.
