# Rear carousel comparison

[Same-scale plans](plan.svg) · [Positive bends](study.json) · [Reverse bends](reverse.json)

The existing C4 carrier places the tool axis 63.1493 mm outboard of the nominal chain path. All six cases preserve this distance, the four-pitch tool spacing, the centered exchange station at X0 Y540 and the 152 mm swing radius about X0 Y388. The front tangents rise at 50° to X. Each side of the seven-wheel option has an additional 120 mm tangent at 70°. Every proposed sprocket has 20 teeth. The nominal pitch-line radius is 50.532 mm. The straight length on each side closes the idealized loop with 96, 104 or 112 pitches. The results list the right-hand centers, with left-hand centers mirrored about X0.

| Sprockets | Sockets | Loaded with isolated Ø80 | Pitch count | Rear limit of tool sweep | Proposed guard end | Reduction from Y1280 |
|---:|---:|---:|---:|---:|---:|---:|
| 7 | 28 | 26 | 112 | 1253.46 | 1265 | 15 |
| 5 | 28 | 26 | 112 | 1244.40 | 1255 | 25 |
| 7 | 26 | 24 | 104 | 1219.97 | 1230 | 50 |
| 5 | 26 | 24 | 104 | 1184.99 | 1195 | 85 |
| 7 | 24 | 22 | 96 | 1190.57 | 1200 | 80 |
| 5 | 24 | 22 | 96 | 1152.86 | 1165 | 115 |

Guard ends are rounded up to the next 5 mm after adding 6 mm of air and 2 mm of sheet. Savings require shortening the tray, its supports and the guard. The proposals fit inside the current pan. All dimensions are in mm. No machine geometry was changed. Reduced-capacity cases assume the Ø80 pocket retains its two empty neighbours and the tool assignment is revised.

## Geometry checks

Samples at 128 increments per pocket give a bracket polygon gap of 7.50, minimum adjacent axis distance of 63.50 and minimum non-adjacent distance of 127.00. The existing loaded inventory retains its 3.92 mm minimum adjacent circular gap. An isolated face mill can sweep the path with radius 40.04. With the pad ending at (250,700), the moving foot bounded by (234,680) at maximum Y, and motors conservatively bounded by (329,740), the smallest sampled clearances to the three corners are 8.02, 8.62 and 42.82 respectively. The minimum rib gap is 6.36. The runway is 5.96 clear when regenerated to follow the new path.

In the indexed position the closest stored tool is at (±99.56,595.47), 230.12 from the swing axis. Subtracting arm reach 152, face mill radius 40.04 and largest other tool radius 29.79 gives 8.29 mm. Two simultaneous Ø80 envelopes would overlap by 1.96 mm there. Keep the two adjacent pockets vacant around the single Ø80 cutter. This is a radial screen for tool envelopes, excluding actual jaws, insertion and lock motions.

A reverse 6° bend on a 32-tooth idler already overlaps adjacent bracket polygons at one indexing phase. At 20° their centers are only 40.89 apart and the Ø52 shoulders overlap by 11.11. A reverse idler also occupies the carrier side of the duplex chain. A serpentine return requires a different carrier and guidance arrangement.

The five-wheel concept gives 100° at the nose, 40° per shoulder and 90° per rear corner. The seven-wheel concept splits each shoulder over two 20° bends, giving just 1.11 pitches per bend. The five-wheel version gives 2.22 at each shoulder. Rear wrap is five pitches. Supplier verification of tooth engagement, drive and take-up, wear, polygonal motion and load is essential. The existing bracket pin pattern has a nominal mismatch up to 0.423 mm with only 0.087 mm remaining radial allowance. Update the hole positions and check actual pin and roller geometry. Rebuild the wheel blanks, frame, runway and nose post. This is an exploratory packaging study only.

## Reproduction

Run in the project root.

```
node scripts/sim_rear_tools_test.js machines/carousel_comparison/tools.json
python machines/carousel_comparison/study.py
python machines/carousel_comparison/render.py
rsvg-convert machines/carousel_comparison/plan.svg -o machines/carousel_comparison/plan.png
```
