<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Gantry foot and Y block assembly

See the [current two-sided access check](CAROUSEL.md#gantry). The remaining notes and drawing describe the earlier welded design.

## Previous arrangement

> [Mounting history](interfaces.html) · [Whole-machine results](assembly.html) · The former ear is 26 mm. From Y205 mill 14 mm total to |X|322, 6 mm between 322 and 342 and leave the rest. Keep Y231 flat. The 8 mm difference between steps preserves guide access. The previous single-step comparison follows below.

![Plan of the two bolt clearances](y_access.svg)

Dimensions are in mm. This is a fit study for two hands of the gantry end.
The right outer bolt at X309.5 Y202 and its mirror at X−309.5 were the problem.
The drawing compares a 20 mm test cylinder with the plate. The access check
below uses a specific, smaller ring tool.

## Machine before welding

* Keep both blanks 20 thick. On the **front** of each nut plate remove 8
  over the inboard tongue only, from absolute X296 to 322, Z400 to 438.
  The stepped face moves from Y211 to 219. Preserve the Y231 rear datum,
  the Ø50.4 bore and the six fastener locations. Hand the parts on the fixture.
  The remaining 12 by 26 by 38 tongue is 11,856 mm³ per side.
* The two steps remove 0.124 kg together. The flat outlines are unchanged.
  The crossed lines on MILL_FRONT_8_DEEP identify the patch. Keep that
  layer, MACHINE_REFERENCE and CBORE_20_DEEP out of the laser cut.
* Pre-machine the Ø9 through holes and Ø15 recesses before closing the box.
  After welding and stress relief, finish both bearing faces together.
  Retain 15 grip below each 20-deep recess. Verify all locations on a gauge.
* A 4 mm square around the web and nut plate seams bounds the trial fillet
  in the access calculation. The web leaves 6 to the recess and 2 after the
  trial toe. At Y202 the new face leaves 9.5 to the recess, or 5.5 after
  the toe. Do not bridge the open step with a weld. Check starts, stops,
  corner returns, spatter and upper seams against the keep-out volumes.
  The weld procedure, throat, strength, fatigue and distortion need review
  for the actual steel and loads. This envelope cannot size a weld.

## Installation and torque access

1. Secure and support the bridge in its assembly position over the four
   [SPS25LR blocks](https://tech.thk.com/en/products/pdfs/en_sps.pdf).
   Keep the Y drives and their end housings, X saddle, shutter and side
   panels off. The wall weldments stop at Z334, blocks at Z365.
2. Trial M8 × 25 socket heads without washers. Check the actual lot and
   each usable hole depth before tightening. The projection is nominally
   10 into the catalogue 10.5 tapped length. The 0.5 nominal difference
   does not prove bottom clearance. The [socket head dimensions](https://practicalmaintenance.net/wp-content/uploads/Product-Dimensions-and-Tolerances-Standards-for-Threaded-Fasteners.pdf#page=66)
   used are Ø13.27 maximum envelope, 8 tall, 6 AF, 4 socket engagement.
   Enter upright from the nearest side and hand-start and snug each screw.
3. For the torque pass use the loose [4056 6 mm bit](https://stahlwille.com/en_us/products/detail/848172)
   (35 long, 3/8 inch external hex), [732a/10 ring insert 58621024](https://media-pim.rubix.com/medias/technical_datasheet/23/11/1300000191123/STAHLWILLE_KATALOG_20_EN_2262.pdf?attachment=true&v=240524235749+0200)
   (17.2 wide, 9 high, S 17.5) and [730 Quick size 4 wrench](https://stahlwille.com/en_de/products/detail/852174)
   (223 × 27.5 × 23.6, SF 17.5) as candidate tooling. Use the torque
   approved for the block joint, thread condition and screw grade. The
   rail screw table is a different joint. Confirm tool ratings, bit flats,
   effective lever length and calibration with the insert fitted.
4. Insert the bit upright, seat it in the screw, then bring the ring over
   it. The bit reaches Z419 when seated. The nominal ring centre lifts to
   Z424.5 and drops to Z414.5. The wrench envelope reaches Z436.3 against
   Z438 below the box. Aim towards the front for Y82–202, towards the back
   for Y284–404. Approach the inner row from the centre and the outer row
   from outside. The tested sector is 38–70° from that transverse direction.
   It permits 30° re-indexing with a twelve-point ring. Lift the ring to
   reset. Remove the bit before moving to another screw.

Run `node scripts/sim_y_access_test.js build/Y_access.csv`. It checks
both mirrored meshes, the hardware layout and axis-aligned boxes that
bound the continuous approach and swing, including a hand envelope.
Hand clearance assumes 30 half-width and Z374–465 at the grip.
The check assumes a centred insert and wrench, full flats, parallel seats
and nominal dimensions. No physical torque was applied. Before release,
prove all 32 positions with the actual weldments, assembly fixture, bit,
ring, torque wrench and required preload. Verify the installation sequence
of the drives separately. The assembled machine has less service access.

## Local stiffness

Run `python scripts/mill_bridge_check.py --relief --size 30` and repeat
at 42. The same resultant load acts at the four X rail footprints at
each size. The elastic Y drive reaction enters through a bonded equivalent
pad on each nut flange. Guide blocks restrain X and Z. This is a change
from the historical study which put the Y reaction at the feet. Both
variants use the 820 mm layout and continuous steel joints, omitting
drive housings and small fastener details.

| Max element | X before → after, µm/100 N | Y before → after, µm/100 N |
|---|---:|---:|
| 42 mm | 0.5663 → 0.5796 | 1.3711 → 1.3845 |
| 30 mm | 0.5687 → 0.5814 | 1.3776 → 1.3903 |

The 30 mm comparison predicts about 2.2% less local X stiffness and
0.9% less local Y stiffness. Both displacements rise about 0.013 µm per
100 N. The two meshes give a similar difference. The result does not
resolve individual weld stresses or constitute a new full-machine solve.
The [whole-frame study](HEAD_STUDY.md) predates this machining operation
and the shutter clearance trim.
