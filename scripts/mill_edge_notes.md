# 811 · Split edge coupon

This is a one-time cold-fit trial for 12.7 mm steel. All four DXFs use millimetres. The CUT layer defines outlines and the ENGRAVE layer identifies parts. The three STEP pairs are separated to show the original geometry. Use a fresh 811 tab for each slot.

| Coupon | Slot, mm | Nominal total interference | Purpose |
| --- | --- | --- | --- |
| 812 | 14.5 × 22.9 | 0.10 mm | First comparison |
| 813 | 14.5 × 22.7 | 0.30 mm | Higher interference |
| 814 | 14.5 × 22.0 | 1.00 mm | Original idea, comparison geometry only |

The tab is 16 mm long. Its 6 mm split ends in R3, 8 mm behind the shoulder. Each edge has three 1 mm high teeth with 0.4 mm crest flats on 4.3 mm pitch. Contact is on the top and bottom cut edges of the wall slot. The 14.5 mm width allows the 12.7 mm plate through. Flat shoulders set the depth. There is no hook. The nominal nose extends 3.3 mm beyond the wall.

## Limits of the calculation

The two-dimensional quadratic plane stress calculation in screen.csv fixes the back of the coupon. It applies opposed distributed loads across the tip flats against rigid slot edges, solving for compressive reactions only. In the seated state most of the load falls on the tooth nearest the rib. The 0.3 mm mesh gives 0.089 mm of total closure at a sampled slit-root stress of 345 MPa. That value is an assumed screening reference. The smaller nominal pressure threshold in the table concerns only average stress over the assumed contact patch and cannot predict indentation.

The independent local 3D solid calculation in slit.csv uses eight-node bricks, symmetry through the thickness and about the slit, a fixed back 24 mm from the shoulder and a single loaded rear tooth. Voxel rounding affects the small fillet and tip. Both models use E = 210 GPa and Poisson ratio 0.30. The results are linear slopes only. Extrapolating past yield does not give actual force or stress. Neither model predicts cutting tolerances, impact, friction, local crushing, residual grip or pull-out strength.

## Trial decision

Get the cutting shop to check whether the tooth edges can be reproduced in this thickness. Measure both faces of each cut before selecting a pair. The 0.10 mm nominal difference can disappear or increase with taper and edge rounding. Begin with a supported, instrumented press fit on scrap. Record actual interference, insertion load, shoulder gap after unloading, permanent set, cracking and pull-out load. Stop if a coupon jams or cracks. Do not force the 1 mm comparison home.

Keep the plates supported and clamped for squaring and welding. Give these tabs no structural or lifting credit. No release for fabrication of the full base is implied. The separate 39-plate clearance STEP uses a 23.02 mm opening to exclude tooth contact from the collision check. Its slot is deliberately larger than every coupon slot.

Rebuild from the repository root with Python scripts/mill_edge_tab.py, scripts/mill_edge_voxel.py and scripts/mill_barb_fit.py --short.
