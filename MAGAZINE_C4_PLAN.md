# Plan: tool chain with 28 pockets for PSC 40 (C4)

Status, 28 December 2026: built into the simulated machine, its parts page and miniOS. Not proven: the
gripper for PSC 40 (phase 4a.2 says HOLD), the receiver in the spindle's nose (drawn without ISO 26623-2),
the cylinder (no maker's part chosen) and what goes where in the shallower cabinet. The table below shows
the C3 machine as "Now".

Figures marked *calculated* come from the present geometry in `scripts/mill_plates.py` and
`machines/sim_tools.js`. Figures marked *estimate* have to be confirmed when the parts are drawn.

## 1. The loop

| | Now (C3) | Plan (C4) |
|---|---:|---:|
| Pockets | 30 | 28 |
| Chain | 12B-1, 3 links a pocket, 90 links | 10B-1, 4 links a pocket, 112 links |
| Pocket spacing `PITCH` | 57.15 mm | 63.5 mm |
| Straight stretches `ACROSS` / `UP` | 8 / 3 pockets | 7 / 3 pockets |
| Wheels | 24 teeth, radius 72.8 | 32 teeth, radius 80.85 |
| Wheel centres x / z | ±228.6 / 247.8 and 419.2 | ±222.25 / 220.65 and 411.15 |
| Top row / lowest row, z | 492 / 175.0 | 492 / 139.8 |
| Chain length | 1714.5 mm | 1778 mm |
| Width of a carrier | 53 mm | 59 mm (*estimate*) |
| Gap between carriers on a wheel | 2.7 mm | 2.5 mm |

- The top row, the hinge, the arm and the change position stay where they are.
- ACROSS becomes odd. The change place is still a pocket: the middle of a stretch of 7.
- Drive: 8:1 gearbox and 3:1 belt stay, so three motor turns a pocket. The motor moves with the wheel, to
  about x 183.7, z 325, which keeps the belt of 400 mm.
- A 185 mm tool swings about 45 mm clear of the lowest row, 14 mm now (*calculated*, for tools up to 50 mm
  thick below). `longest` stays 185: other parts of the machine limit it too.

## 2. Pot, carrier and guide

- Bore for d7 = 31.6 instead of 25.2. Pot about 50 mm outside, carrier 59 wide.
- The C4 shank is 24 long, 5 more than C3. The present pot is solid from 13 to 39 mm behind the chain,
  where its rail and pins are, and the C3 shank ends at 41. **Open:** either the pot gets 5 mm longer, or
  the rail and pins move 5 mm. The first moves the tool's face at the change (`pot`, `ARM_FACE`) by 5 mm.
- Guide of the carriers about 3 mm further out. It then ends at about x 340, inside the housing's 348.
- Largest cutter: 50 mm stays the rule. Two of about 63 mm cannot hang side by side.

## 3. Weight, motor and cylinder (estimates)

| | C3 | C4 |
|---|---:|---:|
| Mean / heaviest tool | 0.57 / 0.89 kg | 0.89 / 1.42 kg |
| Chain with all tools | 32 kg | about 41 kg |
| Motor torque to speed up as fast as now | 1.0 Nm | about 1.5 Nm of its 3 |
| Moment of pot and tool about the hinge | 100 % | about 155 % |

- The motor stays. Chain speed: 193°/s instead of 180 keeps 15 pockets a second at 2,700 rpm.
- The pot's cylinder goes from bore 25 / rod 10 to **bore 32 / rod 12** (about 415 N instead of 247), or its
  reserve falls from 2.6 to about 1.7. The fork, tongue, trunnions and cheeks grow with it. (Since then bore 40, for the 80 mm face mill: last section.)
- Check the chain's long pins: 10B pins are thinner than 12B and the tools are heavier.

## 4. Housing and electric cabinet

- Magazine housing: bottom from z 126 to 91. Top, width and depth stay.
- Plate of the chain: bottom from 140 to about 105, or the lower guide posts (now at z 117) miss it. The holes
  for the wheels, the tensioner's slide and the motor's console move too.
- Cabinet: top from z 96 to 61, so 476 mm high instead of 511. Its bottom, brackets and the conveyor stay.
- Drives: upper row from z −95 to −130, lower row from −345 to −370. That leaves 50 mm between the rows
  (60 now) for the 28 mm duct, and 45 mm below the lower row for the other duct and the glands.
- The windows in the doors move down with the drives. The cooler still fits.
- **To settle first:** the page draws nine equal drives, but X, Y, Y2, Z, chain and arm are ClearPath
  motors with the drive inside. A real cabinet needs their DC supply, and drives for A, C and the
  spindle. The spindle's drive may be larger than any of the nine boxes. Lay the cabinet out with real
  devices, their heat and their clearances before the sheet is changed.

## 5. The two tools that go

The numbers used by the demo programs stay as they are: 1, 4, 6, 7, 9, 13, 16, 19, 20, 21, 24, 28.

Proposal: take out the 6.8 and 8.5 mm drills (T14, T15). The boring bar (T29) moves to T14 and the calibration
pin (T30) to T15. Both drills stay in the library and can be loaded on the panel.

## 6. miniOS and the simulator

**The chain axis cannot be a whole number of units.** One round is 360° or 3,600,000 units. With 28 pockets
and three turns each, a motor turn is 42,857.14 units. `units_per_rev` takes whole numbers only; with 42,857
the chain creeps 0.006 mm a round, 0.6 mm by the end of the axis's travel of 100 rounds, and it never comes
back by itself. For this the `role=servo` line now takes `per_turns=`: `units_per_rev=300000 per_turns=7` is
exact. The chain's line gets it together with the 28 pockets.

| File | Change |
|---|---|
| `scripts/mill_plates.py` | `PITCH` to `HINGE`, `LEVER`, `GUIDE`, `GUIDE_POSTS`, `rack()`, `MAG_Z`, `CABINET`, bought parts |
| `machines/sim_tools.js` | `CHANGER`, `pockets`, the C4 library and `PSC` |
| `machines/sim_mill.js` | 4 links a pocket, 32 teeth, chain and pot shapes, cylinder |
| `machines/sim_shop.js` | what stands in the cabinet |
| `scripts/wasm_tools.js` | round `position`: 360° / 28 is not a whole number of units |
| `hal/wasm/sim.cpp` | `POCKETS`, `chain / 12.0`, scale and speed of the chain, `LOADS`, the 30 bytes of `sim` pockets |
| `hal/wasm/topology.tsv`, `kinematic.tsv` | scale and speed of the chain, centre of its wheel |
| `scripts/wasm_tools_test.js`, `wasm_mill_clearance.js` | 30 pockets, T29 and T30 are written into them |
| `README.md`, `hal/wasm/README.md`, `machines/STRUCTURE.md`, `CLAUDE.md` | text |

`toolpods.tsv`, the tool library, `sim_frame.js`, `sim_parts.js` and `machines/cad/` are generated, never edited.
miniOS holds up to 32 pockets and 32 tool rows, so nothing has to grow. A saved `magazine.cfg` with 30 pockets
is refused and the pockets start as in the tool file.

## 7. Order of work

1. `per_turns` in miniOS with its test: written on 28 December 2026.
2. Fixed by phase 4a: flange, shank, and whether the pot gets 5 mm longer.
3. Real devices for the cabinet.
4. C4 library, extensions, probe adaptor and calibration pin.
5. Pot, carrier, guide, lever, cylinder and arm jaws.
6. Loop, plate, housing and cabinet; solve the frame again.
7. Simulator, tests, pages and text in one commit with 4 to 6, so the machine is never half C3, half C4.

## 8. Accepted when

- `node scripts/wasm_mill_clearance.js` is clean for all 28 pockets with the longest tool, a 50 mm cutter and a
  C4 turning head in each neighbour's place, chain turning and pot swinging.
- The tool tests change every tool with every other, and preload during a cut.
- After 100 rounds in one direction the chain stands within 0.05 mm of the pocket.
- Pot faults (no air, leak, dead switch, jumped belt) still stop everything.
- The flow test shows no coolant reaching the cabinet, and the frame is as stiff as before.
- The RV64 suite reports 0 failed.

## Oversized tools, such as an 80 mm face mill (built)

Built on 28 December 2026. A tool of up to 80 mm now goes through the magazine, the arm and the setter.

- **Pots** are 63.5 mm apart. A tool of more than 54 mm (`wide`) needs both neighbours empty, so an 80 mm
  face mill costs three pockets. `widest` is 80 mm: more is refused.
- **Arm**: 205 mm reach instead of 215, and the hinge of the pot 10 mm forward and up to match. An 80 mm
  cutter passes the side walls with 5 mm of air. The walls and the frame stay as they were solved.
- **Cylinder of the pot**: bore 40 instead of 32, and 11 mm higher, or the cutter would brush it as the
  chain turns. The sheet roof of the magazine is 22 mm higher for that. The 2.6 kg face mill (*estimate*)
  needs about 6.3 Nm to lift; the cylinder gives about 2.8 times that at 6 bar, before friction.
- **miniOS**: pockets may be empty. A tool is refused next to a wide one, in the table, the library, on the
  panel and in `magazine.cfg`. A wide tool always goes back into its own pocket, so the arm makes such a
  change in two passes: the old tool to its pocket, then the new one.
- **Setter**: Y ends before an 80 mm cutter is past the beam, so its diameter is taken from the front only.
  That is good to about 5 um, and only after `M37 P3` has found the place of the beam.
- **In the magazine**: T26 is the face mill, 25 and 27 are empty. Three turning tools left the chain for
  that and are still in the library.
- **Open**: miniOS knows no largest speed for a tool. 80 mm at 15,000 rpm would be 63 m/s at the edge; the
  maker's limit has to be kept in the program. The splash and a real maker's face mill are not checked.
