# Z saddle mounting and access

**Bench assembly only.** The four SPS20LR blocks share 24 screws through the two backers and the saddle. The X spacers cover four Z heads at Z618. The installed Z rails cover six X spacer ties. In-place access to all screws is impossible. The sequence below depends on an approved THK transfer fixture. Hold release until THK confirms that method for these matched assemblies and a complete dry build demonstrates the transfer.

## Finish machining

Dimensions in mm at the model origin. The Z blocks sit at X ±64, Z573 and Z861, with their mounting faces at Y90. Backers run from Y90 to Y124 and the saddle to Y154. The [THK SPS-LR drawing](https://tech.thk.com/en/products/pdfs/362e_sprsps.pdf#page=11) gives six M6×10 tapped positions per block. Screw envelopes use [ISO 4762 nominal dimensions](https://www.fasteners.eu/standards/iso/4762/) without washers. Engagement below is nominal penetration before lead, chamfer and tolerance deductions.

| Joint | Positions | Screw | Head seat | Penetration |
|---|---|---|---|---|
| Two lower Z blocks | X ±44, ±84 at Z528, 573, 618 | 12 × M6×50 | Y132 | 8 of 10 |
| Two upper Z blocks | X ±44, ±84 at Z816, 861, 906 | 12 × M6×60 | Y142 | 8 of 10 |
| Four X blocks to spacers | X ±52, ±92, ±132, ±172 at Z459 and 633 ±23.5 | 32 × M8×20 | Y163 lower, Y233 upper | 9 of 10.5 |
| Saddle to spacers | Pattern below | 30 × M8×35 | Y133 | 14 |

- Drill Z clearance Ø6.6 through both parts. Counterbore Ø12 from +Y to the specified **absolute** seat. Use the machined datum even inside the X-drive relief. The lower seats retain 8 mm of saddle material before the backer. Nominal Ø10 × 6 heads finish at Y138 or Y148.
- The outer tower ribs now centre on X ±64. Each upper counterbore has 6.5 mm to a rib face. A 4 mm weld toe would leave 2.5 mm. At the cheeks, skim each backer by 0.5 mm and relieve the rear outer corner 6 × 6. Check actual weld profiles and flatness after stress relief. Use a 5 mm hex extension with the wrench body behind Y270. Check the chosen tool and screw grade, joint preload, bearing-face stress, shear restraint and torque with the supplier.
- X screws enter from −Y through Ø9 holes with Ø15 counterbores, 9 deep below and 79 deep above. Spacer-to-block screws leave 1 mm under the saddle. For the saddle ties use X ±128 and ±178 at each centre Z459 and Z633 ±10, plus X ±152 at both centres ±17. Add X ±68 at Z443, 475 and 658. The spacer has Ø6.8 tap drills 19 deep. Validate usable M8 thread depth. Minimum nominal web from tap major diameter to adjacent block counterbore is 2.58 mm. Verify local stress and the asymmetric attachment under reversing loads.

## Assembly constraints

1. On the bench, finish the seats together and inspect the weld toes, bores and slots. Preassemble X blocks and spacers on their rails using a 6 mm hex tool before the saddle covers the heads.
2. With the X spacers and drive absent, fixture the four Z blocks on separate supported retainers and align the ground backers. Insert and torque all Z screws from the rear in the approved sequence. Verify seating, alignment and preload before closing access. Fit the X nut after tightening all 24 Z screws and before mounting the saddle. Its 46 mm welded boss occupies X−140 to −94, outside the rear driver columns. The Ø12 driver at X−84 has 4 mm nominal side clearance. The upper gusset leaves only 1 mm to the Ø12 path at Z573. Keep welds out of this path and gauge it after machining.
3. Present the saddle to the X spacers. Tighten the 30 ties from the front before fitting the ram and long Z rails. At Z658 the Ø15 tool envelope passes through a Ø24 bore in each continuous backer, with 4.5 mm nominal radial clearance. A retainer projecting more than 2.25 mm above the lower block would obstruct this path. Keep fittings clear.
4. [THK warns that SPS blocks lose balls off the rail](https://www.thk.com/jp/en/products/faq/lm_guide/-/0124/modal.html). Never slide a block off unsupported. The [handling guidance](https://www.thk.com/us/en/products/lm_guide/precautions/) requires a special jig when transfer is unavoidable. Confirm the actual retainers, ram insertion, nut and support installation, lubrication and removal route in a supported trial assembly. If transfer is unavailable, change the six inner ties before manufacture.

Run `python scripts/mill_z_access.py` with Netgen and NGSolve. The test intersects straight screw and tool envelopes with the joined and drilled CAD in assembly order and checks support under each head. The two 820 mm rails retain 5.75 mm nominal end margins at −44 and +326. Allow separately for stops, seals, fittings and overtravel. The test cannot prove bolt preload, tolerance stacks, a safe transfer, or joint stiffness. The full-frame static estimate includes the rib shift and omits local drilling and weld relief.
