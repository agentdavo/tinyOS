# A axis with two 6:1 belts

Design study for the 340 mm table. Use [the assembly](frame.html?show=trunnion) to inspect the parts and [the simulator](sim.html#view=a) to vary cut force, speed and friction. [STEP](cad/trunnion.step) is a packaging model. The assembly is **not released for manufacture or powered motion**.

## Choice of drive

Use a motor at each end, especially if the table must move under gravity. One motor on the proposed belt gives 75.3 N·m at rest and 68.2 at 100 rpm. The unloaded cradle allowance alone is 64 N·m. A 20 kg fixture and part with a centre of gravity 100 mm off axis can add 19.62 N·m in the adverse direction. Balancing the cradle and shortening the load arm are worth more than a larger motor for continuous cutting.

The [Teknic D1003A fan curve](https://teknic.com/model-info/CPM-IPHP-D1003A-RLNB_Fan/?model_voltage=230VAC1ph) is the reference for sizing at 230 V single phase with forced cooling. Each motor needs its own drive. [ClearPath IP](https://teknic.com/products/clearpath-brushless-dc-servo-motors/ethernet-ip-servo/) speaks EtherNet/IP. Do not order this model for direct connection to the machine's EtherCAT line. Specify two EtherCAT servos meeting the curve, rotor inertia and duty below, with verified drive support for coupled axes, suitable power supplies, regeneration and independent holding provision. Recheck the final motor drawing, speed range and thermal derating.

| Table rpm | Motor rpm | Continuous per motor | Two belts at 94% | Usable at 55/45 sharing |
|---:|---:|---:|---:|---:|
| 0 | 0 | 13.35 N·m | 150.6 N·m | 136.9 N·m |
| 100 | 600 | 12.09 N·m | 136.4 N·m | 124.0 N·m |

- Output torque is motor torque × 6 × 0.94 for each side. The 55% side sets the limit. The quoted 32.85 N·m peak per motor gives about 371 N·m combined before transmission limits. No belt, hub or drive duty approval is implied. The simulator uses 240 N·m as a provisional short-duration **display scale**, with one virtual output and a separate holding brake. It does not simulate a second EtherCAT slave, torque sharing faults or mechanical slip.
- Approximate unloaded inertia is 1.40 kg·m². Retain 1.13 for cradle and table, add 2 × 0.00192 × 36 for the rotors, 2 × 0.036 for aluminium wheels, about 0.012 for belts and the remainder for pinions, shafts and couplings. A thin 20 kg disc of radius 170 mm with 100 mm offset adds about 0.345 kg·m². At 1,500°/s², 3 N·m drag and worst gravity the total is **132.3 N·m before cutting**. At 100 rpm use 1,000°/s² or less as a starting assumption for the unloaded cut approach with this payload (117.1 N·m). These are sizing cases, not control parameters.
- At steady 100 rpm, 300 N at a 95 mm arm requires 115.1 N·m including gravity and drag. Only 8.9 N·m of continuous allowance remains at 55/45. At 500 N the demand reaches 134.1 N·m. For heavy cuts index and clamp. Check duty, acceleration and actual workholding separately.

## Transmission and mounting

Two open belts. Each wheel has 108 teeth and each pinion 18 at 8 mm pitch. The pitch diameters are 275.02 and 45.84 mm. The [Gates catalogue](https://www.gates.com/content/dam/documents-library/catalogs/industrial-belts-catalog-pt-br.pdf#page=83) lists the 150-tooth 1200-8MGT-50. From the exact two tangent lengths and unequal wrap angles, the centres are 327.756 mm apart. Small pulley wrap is 139.07° or 6.95 pitches. Validate minimum pulley, teeth in mesh, reverse fatigue, tension, flange spacing, permissible speed, thermal growth and peak/service factors with the belt maker. The smooth models reserve pitch and rim space. They omit grooves, flanges and the hub locking details.

At 240 N·m total and a 55% share the larger wheel needs 132 N·m or 960 N of tension difference. An illustrative 600 N per strand gives approximately 1,080 N tight and 120 N slack, before transients. This can impose nearly 1.2 kN radial load, above the reference motor's 756 N limit. Straddle each pinion with two 25 × 52 × 15 bearings and drive its shaft via a disc coupling rated for at least 40 N·m and 40 kN·m/rad. Allow adjustment on both cheeks and realign the motor after tensioning. Verify preload with the supplier. At the driven end check about 158 N·m overhang per journal (1.2 kN × 132 mm) plus weight and cutting reactions. A simple 606 mm support span puts about 1.46 kN on the near support for that single force alone. Size the bearings, abutments, hubs, mounting rails and welds for the simultaneous loads. Check belt tracking when the floating end moves.

Each motor reserves 182 × 182 × 343 mm, from |X| 580 to 923 mm. The pair spans 1,846 mm, plus fan air, wiring, brake, withdrawal and guarding space. The laser-cut backplates and gusseted shelves bolt to the bed. Fit and shim them after welding. Finish the supports together. The outer carrier and guard must be removable. Fit backing plates and cross ties. Validate mounting holes, cable bends, shelf stiffness and full enclosure before manufacture.

## Support and dry indexing clamp

Each C45 block is 95 mm axially by 160 mm wide and 195 mm tall including its 35 mm foot. The common axis is 25 mm above the table. The cradle mounts to Ø80 pilots and eight M10 screws per side on a Ø112 circle. Install screws before cartridges. Four M12 socket screws per foot have side access. Check the actual low-profile driver within 21 mm above each head. Tram both feet before drilling for pins. Finish the sole and bore together. Match fits, shoulder dimensions, seal lands and clamp stack to supplier drawings and measured operating temperature.

- Right locates with a matched back-to-back [SKF 7016 ACD/P4A](https://www.skf.com/caribbean/products/super-precision-bearings/angular-contact-ball-bearings/productid-7016%20ACD%2FP4ALDGA) pair, 80 × 125 × 44 mm combined. Left uses a [NU 1016](https://www.skf.com/uk/products/rolling-bearings/roller-bearings/cylindrical-roller-bearings/single-row-cylindrical-roller-bearings/productid-NU%201016) for internal axial float and a Ø40 service passage. Check the stepped abutments and M70×2 locknuts against the selected [SKF components](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=386). The drawing does not set preload or specify final grinding tolerances.
- Right rotor Ø164 × 10, two replaceable Ø162/134 × 2.8 linings. The Ø156/128 piston has 6,245 mm² active area. At 35 bar and 90% net force the floating, torque-keyed yoke applies 19.7 kN to each face, about 3.0 MPa average. At 74 mm mean radius, two faces give **466 N·m** at assumed dry friction 0.16. At 0.08 that falls to **233 N·m**, below 254 N·m for worst gravity and 1 kN at 170 mm. Even dry the ratio is only 1.84 for this case. Establish a design factor and test breakaway and micro-slip under reversing load. Keep oil and coolant out. Detail piston seals, fluid cavity, return springs, anti-rotation keys, yoke fasteners, drains and pressure and travel sensing before release.
- The yoke travels 0.20 mm toward the outboard side and the piston 0.20 mm toward the cradle. Provide at least 0.40 mm relative take-up plus wear allowance. Nominal released clearances are 1 mm at the cradle face, 1 mm radial at the hub and 2 mm radial at the rotor. Budget the 0.20 mm per face against runout, hot growth, shaft movement and release repeatability. Check both bleeds and full release. Pressure loss releases this clamp. It cannot serve as a safety brake.
- Require independent, validated gravity restraint under power, pressure, drive or belt loss. Prove zero speed and holding torque before applying the indexing clamp. Verify grip before enabling an indexed cut and prove release before any move. On the physical machine provide output feedback, align mirrored signs and zeros unloaded, coordinate torque sharing with cross monitoring and stop both drives on differential or feedback faults. The present single A binding and two occupied C/spindle encoder channels do not implement that architecture. The A ring needs a separate suitable receiver. Keep machine motion inhibited until the integration and safety functions are qualified.

## Static estimates

A at zero, head centred. Quadratic NGSolve solids at nominal 42 mm maximum mesh size. Equal and opposite unit loads at the spindle and table faces. A table couple transfers the reaction to the listed height. The head stays at 120 mm. Add the previous PSC 40 springs in series (86.36 N/µm lateral and 357.13 axial). No cutter, fixture or workpiece flexibility. This is a single-mesh comparison with ideal bonded feet and equivalent support springs. It omits slip, free play, heat and dynamics. The older vibration curves have not been recalculated.

| Reaction height | Released X / Y | Indexed X / Y | Units |
|---:|---:|---:|---|
| 0 mm | 12.03 / 13.84 | 12.03 / 14.44 | N/µm |
| 70 mm | 11.15 / 11.95 | 11.15 / 13.31 | N/µm |
| 120 mm | 10.32 / 8.26 | 10.33 / 11.83 | N/µm |

The 20 N/µm lateral target remains open. The clamp helps primarily in Y. At 120 mm the bare frame itself is only 11.73 in X and 13.71 in Y indexed. Shortening the lever and improving the ram, bridge and support path are more promising than increasing motor torque for indexed cuts.

Assume 223 N/µm axial on the right and negligible axial restraint on the left. Screen at 500 and 480 N/µm radial respectively. The torsional input is 120 kN·m/rad per drive. Order-of-magnitude check per belt with assumed EA 3 MN, 307 mm span and 137.5 mm radius gives 2 EA R²/L ≈ 370 kN·m/rad. Put motor control stiffness (assumed 10 kN·m/rad × 36), coupling (40 × 36), journals and supports in series. The resulting 120 is an allowance to measure on the build. The right indexed boundary replaces its drive spring with 5 MN·m/rad, equivalent to about 913 N/µm tangential at 74 mm. That stick stiffness is an assumption independent of slip torque. It adds lateral restraint in the equivalent annular interface. At 95 mm lever the isolated drive compliance contributes 37.6 µm per kN released and 1.76 µm indexed. Measure force versus displacement in both directions with external support, then identify actual stiffness and hysteresis before setting limits.

## Reproduction

Run from the repository root with Netgen, NGSolve, SciPy and NumPy. The FE script prints raw frame X/Y/Z arrays by height. Preserve the PSC 40 inputs when updating [the saved results](trunnion_results.json). The STEP assembly contains nominal envelopes. The OCC checks exclude intended tapped engagement. The browser travel test excludes the coincident Ø80 fitted land only for the journal/bearing pair.

```sh
python scripts/mill_tilt_check.py
python scripts/mill_tilt_fea.py 42
python scripts/mill_structure.py --mesh machines/sim_frame.js
python scripts/mill_structure.py --page machines/sim_parts.js --result machines/trunnion_results.json
python scripts/mill_structure.py --step build/twinStep
node scripts/wasm_machine_obj.js build/tiltObj
node scripts/sim_tilt_test.js
node scripts/wasm_mill_clearance.js
node scripts/sim_flow_test.js
node scripts/sim_door_test.js
```
