# A axis with two 6:1 belts

Design study for the 340 mm table. Use [the assembly](frame.html?show=trunnion) to inspect the parts and [the simulator](sim.html#view=a) to vary cut force, speed and friction. [STEP](cad/trunnion.step) is a packaging model. The assembly is **not released for manufacture or powered motion**.

## Choice of drive

Use a motor at each end, especially if the table must move under gravity. One motor on the proposed belt gives 75.3 N·m at rest and 68.2 at 100 rpm. The unloaded gravity allowance is now 65.5 N·m. This includes 1.5 N·m extra for the haunches, rounded up from the 1.21 N·m change in the CAD gravity moment. A 20 kg fixture and part with a centre of gravity 100 mm off axis can add 19.62 N·m in the adverse direction. Balancing the cradle and shortening the load arm are worth more than a larger motor for continuous cutting.

The [Teknic D1003A fan curve](https://teknic.com/model-info/CPM-IPHP-D1003A-RLNB_Fan/?model_voltage=230VAC1ph) is the reference for sizing at 230 V single phase with forced cooling. Each motor needs its own drive. [ClearPath IP](https://teknic.com/products/clearpath-brushless-dc-servo-motors/ethernet-ip-servo/) speaks EtherNet/IP. Do not order this model for direct connection to the machine's EtherCAT line. Specify two EtherCAT servos meeting the curve, rotor inertia and duty below, with verified drive support for coupled axes, suitable power supplies, regeneration and independent holding provision. Recheck the final motor drawing, speed range and thermal derating.

| Table rpm | Motor rpm | Continuous per motor | Two belts at 94% | Usable at 55/45 sharing |
|---:|---:|---:|---:|---:|
| 0 | 0 | 13.35 N·m | 150.6 N·m | 136.9 N·m |
| 100 | 600 | 12.09 N·m | 136.4 N·m | 124.0 N·m |

- Output torque is motor torque × 6 × 0.94 for each side. The 55% side sets the limit. The quoted 32.85 N·m peak per motor gives about 371 N·m combined before transmission limits. No belt, hub or drive duty approval is implied. The simulator uses 240 N·m as a provisional short-duration **display scale**, with one virtual output and a separate holding brake. It does not simulate a second EtherCAT slave, torque sharing faults or mechanical slip.
- Approximate unloaded inertia is 1.44 kg·m². Allow 0.04 extra for the second rotor and haunches. Retain 1.13 for cradle and table, add 2 × 0.00192 × 36 for the rotors, 2 × 0.036 for aluminium wheels, about 0.012 for belts and the remainder for pinions, shafts and couplings. A thin 20 kg disc of radius 170 mm with 100 mm offset adds about 0.345 kg·m². At 1,500°/s², 3 N·m drag and worst gravity the total is **134.9 N·m before cutting**. At 100 rpm use 1,000°/s² or less as a starting assumption for the unloaded cut approach with this payload (119.3 N·m). These are sizing cases, not control parameters.
- At steady 100 rpm, 300 N at a 95 mm arm requires 116.6 N·m including gravity and drag. Only 7.4 N·m of continuous allowance remains at 55/45. At 500 N the demand reaches 135.6 N·m. For heavy cuts index and clamp. Check duty, acceleration and actual workholding separately.

## Transmission and mounting

Two open belts. Each wheel has 108 teeth and each pinion 18 at 8 mm pitch. The pitch diameters are 275.02 and 45.84 mm. The [Gates catalogue](https://www.gates.com/content/dam/documents-library/catalogs/industrial-belts-catalog-pt-br.pdf#page=83) lists the 150-tooth 1200-8MGT-50. From the exact two tangent lengths and unequal wrap angles, the centres are 327.756 mm apart. Small pulley wrap is 139.07° or 6.95 pitches. Validate minimum pulley, teeth in mesh, reverse fatigue, tension, flange spacing, permissible speed, thermal growth and peak/service factors with the belt maker. The smooth models reserve pitch and rim space. They omit grooves, flanges and the hub locking details.

At 240 N·m total and a 55% share the larger wheel needs 132 N·m or 960 N of tension difference. An illustrative 600 N per strand gives approximately 1,080 N tight and 120 N slack, before transients. This can impose nearly 1.2 kN radial load, above the reference motor's 756 N limit. Straddle each pinion with two 25 × 52 × 15 bearings and drive its shaft via a disc coupling rated for at least 40 N·m and 40 kN·m/rad. Allow adjustment on both cheeks and realign the motor after tensioning. Verify preload with the supplier. At the driven end check about 158 N·m overhang per journal (1.2 kN × 132 mm) plus weight and cutting reactions. A simple 606 mm support span puts about 1.46 kN on the near support for that single force alone. Size the bearings, abutments, hubs, mounting rails and welds for the simultaneous loads. Check belt tracking when the floating end moves.

Each motor reserves 182 × 182 × 343 mm, from |X| 580 to 923 mm. The pair spans 1,846 mm, plus fan air, wiring, brake, withdrawal and guarding space. The laser-cut backplates and gusseted shelves bolt to the bed. Fit and shim them after welding. Finish the supports together. The outer carrier and guard must be removable. Fit backing plates and cross ties. Validate mounting holes, cable bends, shelf stiffness and full enclosure before manufacture.

## Materials and vibration

Use weldable plate for the structure. Reserve alloy and medium-carbon stock for separate machined parts. The viewer and CSV identify grades where selected. Parts marked **grade pending** still need load, fatigue, wear or seal checks.

| Part | Design choice | Shop checks |
|---|---|---|
| Base, walls, bridge, saddle, ram and cradle | EN 10025-2 S355J2+N plate | Get 3.1 certificates, confirm thickness-specific properties and carbon equivalent. Qualify cut edges, restraint, heat input and welding procedure. Leave machining stock. |
| Z backing rails | Machined S355J2 from plate, bolted and ground as a pair | Trial the finish after roughing and stress relief. Confirm flatness after bolt-up. |
| Cartridge housings | C45+N, bolted | Rough symmetrically. Verify stability after roughing, bore and grind to the bearing supplier's fit. No weld repairs on the bearing blocks. |
| Flanged journals | 42CrMo4+QT, machined | Specify certified properties for the actual ruling section. Verify fatigue, fillets, runout, balance, seat hardness and rotor wear. No welding. |

[SSAB's plate example](https://www.ssab.com/en/brands-and-products/ssab-zero/product-offer/s355j2-plus-n-zero) covers 6–60 mm and specifies delivery condition and welding properties. Qualify the chosen stock with the shop, including [hydrogen cracking controls](https://www.twi-global.com/technical-knowledge/job-knowledge/defects-hydrogen-cracks-in-steels-prevention-and-best-practice-046). Rough, stabilise and finish critical seats using an agreed thermal cycle compatible with the certified condition. Test mill and tap a representative coupon before nesting the batch. Keep clamp sleeves, pressure parts and contact grades open until the flexure and wear tests.

Ovako lists 210 GPa for both [C45](https://www.ovako.com/en/services/steel-navigator/material-data-sheets/c45) and [42CrMo4](https://www.ovako.com/en/services/steel-navigator/material-data-sheets/42crmo4). Its through-hardening caveat matters for the large flanged journal. The FE model uses 210 GPa and ν = 0.30 for steel. A stronger grade alone gives no bending gain in this calculation.

**Low vibration means low relative response at the cutter over the working speed range.** Compare force-to-displacement response in X and Y with the clamps both open and closed, at short and full extension. Repeat after fitting the stationary polymer concrete fill. Measure an impact response with a calibrated hammer and accelerometers on the spindle and table, including their relative phase. Overlay the spindle, tooth-pass and belt frequencies and their harmonics. Check the model against measured peaks and damping before tuning the optional damper. The original modal curves cannot certify the new frame. See the [steel and polymer concrete frame study](https://www.mdpi.com/1996-1944/13/14/3151) for an example of modal validation.

### Interactive design tools

1. [Group compliance](frame.html?flex=X) uses the energy from solved unit loads. Colour highlights whole load paths. A high contribution tells us where to try geometry or bearing changes. It does not identify a local stress maximum.
2. For local stress, save unit-load **stress tensors** on the FE mesh and combine them for a user-selected force in a [WebGPU compute shader](https://developer.mozilla.org/en-US/docs/Web/API/WebGPU_API). Calculate von Mises after combining components. Reuse solutions only within one linear geometry, pose and clamp state. Keep a CPU fallback. Add signed deformation, sections and uncertainty labels near contacts.
3. For edits, prototype a matrix-free elastic voxel solve on the isolated saddle. Use shared corner nodes with three translations, support springs and boundary loads condensed from the rest of the machine. Compare against the existing FE displacement and reaction balance, then halve cell size and check convergence. A 5 mm cell gives only two elements through a 10 mm skin and cannot resolve a 0.05 mm sleeve clearance. Model joints separately. The six main steel groups total about 1.25 million solid-volume equivalents at 5 mm. A 2 m bounding cube alone has 64 million cells. Store occupied tiles and check [device limits](https://developer.mozilla.org/en-US/docs/Web/API/GPUSupportedLimits).
4. Sweep rib location and depth, weld length, moving kg and travel. Rank designs by the weaker of X and Y stiffness and the worst vibration peak. Validate finalists in the full model and against a push test before revising drawings.

## Full-stroke saddle and reinforced cradle

- Cut the main plate and tower as one 25 mm T. Retain three rear ribs and the two 16 mm cheeks. Stress relieve before finishing both lands in one setup. Replace the four individual spacers with two 64 × 34 × 419.5 mm ground backers. Each has a nominal 40 × 136.5 mm through-window between pads and 12 mm webs. Detail tool radii, fasteners, tool access and shoulder locations before release. The FE joints assume bonded contact. The carriage gains 4.84 kg of steel before tab and fastener details. Z moving mass is unchanged.
- Keep the two moving 820 mm rails at X ±64 and the four fixed THK SPS20LR blocks at Z 573 and 861. Each block is 150.5 mm overall. The 288 mm row pitch leaves 820 − 288 − 150.5 − 370 = 11.5 mm for both ends. At travel −44 and +326 each limiting end has 5.75 mm nominal. Verify extra wipers, grease fittings, stops and braking distance separately. No stroke was traded for stiffness.
- Cut four haunches into the **existing two 15 mm U profiles**. Each inner edge runs from |X| 182 at Z −42.6 via (165, −42.6) and (110, −93) to (110, −109). Keep the angled skins and external profile. The added steel is 1.17 kg without extra gusset welds. The Ø210 C housing has 5 mm nominal side clearance. Shifting the guide point of the three left hoses to Y −56 leaves 5.4 mm minimum sampled clearance to the new steel. Check weld toes, bundle retention and bending on the build.

## Support and dry indexing clamps

Each C45 block is 95 mm axially by 160 mm wide and 195 mm tall including its 35 mm foot. The common axis is 25 mm above the table. The cradle mounts to Ø80 pilots and eight M10 screws per side on a Ø112 circle. Install screws before cartridges. Four M12 socket screws per foot have side access. Check the actual low-profile driver within 21 mm above each head. Tram both feet before drilling for pins. Finish the sole and bore together. Match fits, shoulder dimensions, seal lands and clamp stack to supplier drawings and measured operating temperature.

- Right locates with a matched back-to-back [SKF 7016 ACD/P4A](https://www.skf.com/caribbean/products/super-precision-bearings/angular-contact-ball-bearings/productid-7016%20ACD%2FP4ALDGA) pair, 80 × 125 × 44 mm combined. Left uses a [NU 1016](https://www.skf.com/uk/products/rolling-bearings/roller-bearings/cylindrical-roller-bearings/single-row-cylindrical-roller-bearings/productid-NU%201016) for internal axial float and a Ø40 service passage. Check the stepped abutments and M70×2 locknuts against the selected [SKF components](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=386). The drawing does not set preload or specify final grinding tolerances.
- Each end has a rotor Ø164 × 10, two replaceable Ø162/134 × 2.8 linings. The Ø156/128 piston has 6,245 mm² active area. At 35 bar and 90% net force the floating, torque-keyed yoke applies 19.7 kN to each face, about 3.0 MPa average. At 74 mm mean radius each clamp gives **466 N·m** at assumed dry friction 0.16. Equal sharing gives 932 N·m total, falling to 466 N·m at 0.08. These are ideal friction limits. Establish a design factor and test breakaway and micro-slip under reversing load. Keep oil and coolant out. Detail piston seals, fluid cavity, return springs, anti-rotation keys, yoke fasteners, drains and pressure and travel sensing before release.
- The yoke travels 0.20 mm toward the outboard side and the piston 0.20 mm toward the cradle. Provide at least 0.40 mm relative take-up plus wear allowance. Nominal released clearances are 1 mm at the cradle face, 1 mm radial at the hub and 2 mm radial at the rotor. Budget the 0.20 mm per face against runout, hot growth, shaft movement and release repeatability. Check both bleeds and full release. Pressure loss releases this clamp. It cannot serve as a safety brake.
- After both yokes seat, a separate cartridge-mounted split sleeve grips each bridge over Ø168 × 14 mm. The 180 mm OD collar leaves 2 mm to the front wall. Released sleeve radial clearance is 0.05 mm. The left NU remains free in translation until indexing. Release both sleeves before venting the pads. The simulation colours the sleeves when engaged. The CAD check contracts their bores and moves both sets of pads. The collar is an envelope. Detail its anchorage, pressure generation, flexure and return, and verify bidirectional thrust through the piston, fluid and mount. Friction torque alone cannot establish axial stiffness.
- The fixed and floating ends become axially constrained together while locked. A 20 K differential across 580 mm at 11.5 µm/m/K implies 0.133 mm free expansion. That could consume much of a released pad gap or build substantial locked-in load. Set a thermal operating window from hot and cold tests. Instrument both sleeves and both clamps independently.
- Require independent, validated gravity restraint under power, pressure, drive or belt loss. Prove zero speed and holding torque before applying the indexing clamp. Verify grip before enabling an indexed cut and prove release before any move. On the physical machine provide output feedback, align mirrored signs and zeros unloaded, coordinate torque sharing with cross monitoring and stop both drives on differential or feedback faults. The present single A binding and two occupied C/spindle encoder channels do not implement that architecture. The A ring needs a separate suitable receiver. Keep machine motion inhibited until the integration and safety functions are qualified.

## Static estimates

A at zero, head centred. Quadratic NGSolve solids at nominal 42 mm maximum mesh size. Equal and opposite unit loads at the spindle and table faces. A table couple transfers the reaction to the listed height. The head stays at 120 mm. Add the previous PSC 40 springs in series (86.36 N/µm lateral and 357.13 axial). No cutter, fixture or workpiece flexibility. This is a single-mesh comparison with ideal bonded feet and equivalent support springs. It omits slip, free play, heat and dynamics. The older vibration curves have not been recalculated.

| Reaction height | Released X / Y | Indexed X / Y | Units |
|---:|---:|---:|---|
| 0 mm | 13.33 / 14.54 | 15.37 / 15.81 | N/µm |
| 70 mm | 12.45 / 12.54 | 14.24 / 14.63 | N/µm |
| 120 mm | 11.56 / 8.56 | 13.13 / 13.25 | N/µm |

At 120 mm the previous single-clamp model gave 10.33 / 11.83 N/µm. The revised indexed model improves X by about 27% and Y by 12%. The bare frame gives 15.491 / 15.654 N/µm. To reach 20 with this spindle requires 26.03 N/µm before adding its spring. A 1 kN test predicts 76.1 / 75.5 µm instead of the target 50 µm. See the [load path comparison](clamp_study.html) for the effect of each trial. The lowered-block trial loses 150 mm of travel and is excluded from this design.

At 1 kN, the [X view](frame.html?flex=X) attributes 13.13 µm to the ram and spindle housing, 11.58 to the PSC shaft, 9.16 to X guides and drive and 9.05 to the cradle. In the [Y view](frame.html?flex=Y), the shaft, carriage, ram and bridge contribute 11.58, 9.80, 9.80 and 9.64 µm. Both A interfaces together account for only 1.39 / 1.17 µm. These are strain energy contributions at one pose. They guide design trials but cannot be added as guaranteed savings.

The axial locks are **assumed** to add 500 N/µm at each end only after indexing. This is a sensitivity input. The equivalent journal model condenses the clamp, shaft and bearing path into the support interface. No collar contact stiffness, pressure or seal performance is derived from the packaging geometry.

When released, assume 223 N/µm axial on the right and negligible axial restraint on the left. Screen at 500 and 480 N/µm radial respectively. The torsional input is 120 kN·m/rad per drive. Order-of-magnitude check per belt with assumed EA 3 MN, 307 mm span and 137.5 mm radius gives 2 EA R²/L ≈ 370 kN·m/rad. Put motor control stiffness (assumed 10 kN·m/rad × 36), coupling (40 × 36), journals and supports in series. The resulting 120 is an allowance to measure on the build. Each indexed boundary replaces its drive spring with 5 MN·m/rad, equivalent to about 913 N/µm tangential at 74 mm. That stick stiffness is an assumption independent of slip torque. It adds lateral restraint in the equivalent annular interface. At 95 mm lever the isolated drive compliance contributes 37.6 µm per kN released and 0.90 µm indexed. Measure force versus displacement in both directions with external support, then identify actual stiffness and hysteresis before setting limits.

## Reproduction

Run from the repository root with Netgen, NGSolve, SciPy and NumPy. The FE script prints raw frame X/Y/Z arrays by height. Preserve the PSC 40 inputs when updating [the saved results](trunnion_results.json). The STEP assembly contains nominal envelopes. The OCC checks exclude intended tapped engagement. The browser travel test excludes the coincident Ø80 fitted land only for the journal/bearing pair.

```sh
python scripts/mill_tilt_check.py
python scripts/mill_tilt_fea.py 42
python scripts/mill_clamp_study.py combined
# Update trunnion_results.json with the raw released and clamped rates first
python scripts/mill_clamp_report.py --combined --publish
python scripts/mill_structure.py --mesh machines/sim_frame.js
python scripts/mill_structure.py --page machines/sim_parts.js --result machines/trunnion_results.json
python scripts/mill_structure.py --step build/twinStep
node scripts/wasm_machine_obj.js build/tiltObj
node scripts/sim_tilt_test.js
node scripts/wasm_mill_clearance.js
node scripts/sim_flow_test.js
node scripts/sim_door_test.js
```
