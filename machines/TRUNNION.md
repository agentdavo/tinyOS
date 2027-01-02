# A axis with two 6:1 belts

The [60 mm cradle revision](SPAN.md) puts the cradle and C assembly at 82.38 kg and peak gravity torque at 70.18 N·m. Check the finished centre of mass before relying on the 71 N·m allowance.

> [Current mounting details](interfaces.html) · [Whole-machine results](assembly.html) · Current stiffness includes spindle mount pads and Y ear compliance. Earlier numerical tables below use the older bonded housing.

The [260 mm face](FITS.md#fixture-and-scale) tilts on twin inboard motor drives. [Explode the A drive](frame.html?show=trunnion&apart=68#tilt) to see both bearing sets. Read the [bearing, fit and assembly review](FITS.md) and [Z screw access sequence](Z_ACCESS.md) first. Open the [section through both bearing carriers](a_section.svg) to identify the disc, yoke, pulley and bearing envelopes. Use [the assembly](frame.html?show=trunnion) to inspect the parts and [the simulator](sim.html#view=a) to vary cut force, speed and friction. [STEP](cad/trunnion.step) is a packaging model. The assembly is **not released for manufacture or powered motion**.

## Inboard A drive

Both [Tecnotion QTR-A-160-34Z motors](https://www.tecnotion.com/wp-content/uploads/2025/11/QTR160_Specsheet_EN_2.4.pdf#page=1) sit between the bed and the 18T pinions. The Ø180 liquid jackets run from |X| 393 to 437 mm, 5 mm outside the side skins. Each Ø25 spindle carries the rotor cup and pinion between a rear motor lid and an outboard brake and feedback allowance. The two 6205-size bearings straddle each pinion. The overall drive width drops from 1,846 to **1,140 mm** including two Ø122 × 54 reserves. Add service space for guards, fittings, plugs, hoses and axial withdrawal. The machine enclosure has its own envelope.

| 100 rpm at A, 600 rpm at each motor | N·m at A |
|---|---:|
| Rated continuous, 15.3 per motor, 55/45 split | 156.89 |
| Continuous allowing 20% derating | 125.52 |
| 300 N cut at 95 mm, gravity and drag | 122.72 |
| Same case accelerating at 1,500°/s² | 181.27 |
| Short peak at 90% of 21.4 per motor | 197.50 |

Use 6 × 0.94 / 0.55 to convert the more heavily loaded motor's torque to total output. At 300 N that motor supplies 11.97 N·m or about 12.9 A RMS at 0.93 N·m/A. The model budgets 71 N·m for the tilting assembly (revised CAD 70.13 N·m, 81.18 kg), 19.62 for 20 kg at 100 mm and 3.6 drag including 0.6 for extra bearings. Just **2.80 N·m remains** at 80% rating. A 75% rating, 60/40 split or 500 N cut fails that conservative moving case. Index and clamp for heavy milling. Acceleration uses 1.55 kg·m² assembly, 0.345 payload allowance and 0.341 reflected drive inertia including both rotors, cups, shafts and wheels. Add actual brake inertia, friction, belt inertia and speed losses when available. Peak torque is transient with a 6 K/s catalogue heating condition. Repeating it requires a measured duty cycle.

Use the 230 V winding on a compatible 325 V DC bus. The catalogue continuous speed at rated voltage is 2,734 rpm. At 600 rpm the 36 poles require 180 Hz electrical. Specify two current-controlled drives sized for 16.4 A RMS continuous and 26.5 A RMS peak each. Prove commutation feedback, torque sharing, cross-monitoring, regeneration and fault response. The simulator has one logical A output and a provisional 240 N·m plot scale. The physical second drive, brakes and safety circuits still need qualification and mapping. Never credit one drive or either belt alone for gravity restraint.

### Cooling

The [thermal data](https://www.tecnotion.com/wp-content/uploads/2022/05/Torque-QTR-160-series_2024-high-stacks-added.pdf#page=1) give 441 W at continuous torque, 0.17 K/W and 0.0014 kg·m² rotor inertia. Estimate winding loss by scaling with torque squared inside continuous rating. At 11.97 N·m this gives 270 W, a 1.94 K water rise at 2 L/min and about 86 °C winding at a **measured** 40 °C mount. Full rated loss at that mount gives 115 °C, above the 100 °C catalogue condition. Actual losses and temperature need validation at speed.

Use two separately monitored parallel water branches, each 2 L/min minimum at design load. The model shows Ø6 ports on opposite sides of a dam in the 4 × 28 annular channel. At a 470 W allowance per motor the bulk rise is 3.37 K. Retain the [C circuit](C_MOTOR.md) budget of 1.5 kW and allow at least 2.44 kW combined before pump, ambient and fouling margins. Confirm pressure drop, local hot spots, liner seals, corrosion protection and dew point. Route ports outboard of the bed with a custom manifold. Prove leakage isolation from bearings and brakes. Monitor each flow, winding and mount. Interlock loss of cooling with a controlled stop and secured gravity load.

## Transmission and mounting

Two open belts. Each wheel has 108 teeth and each pinion 18 at 8 mm pitch. The pitch diameters are 275.02 and 45.84 mm. The [Gates catalogue](https://www.gates.com/content/dam/documents-library/catalogs/industrial-belts-catalog-pt-br.pdf#page=83) lists the 150-tooth 1200-8MGT-50. From the exact two tangent lengths and unequal wrap angles, the centres are 327.756 mm apart. Small pulley wrap is 139.07° or 6.95 pitches. Validate minimum pulley, teeth in mesh, reverse fatigue, tension, flange spacing, permissible speed, thermal growth and peak/service factors with the belt maker. The smooth models reserve pitch and rim space. They omit grooves, flanges and the hub locking details.

At 197.5 N·m and a 55% share, belt tension difference is 790 N. A provisional 600 N mean per strand gives 995 N tight and 205 N slack. Check at **1.2 kN radial pull** on each wheel and pinion. The simply supported 77 mm pinion span bends about 2.83 µm under that central force, with about 1.49 µm bending contribution at the rotor centre. Bearing compliance, tolerances and rotor runout are additional. The rotor split, bond, bearing seats, mounting holes, lead exits and seals need supplier drawings. The model shows 0.5 mm radial magnetic clearance for packaging only.

### Driven journals

Keep the 7016 DB pair as the axial datum and NU 1016 as the floating main bearing. Both shafts now run at Ø65 from the locknut to |X| 418, then Ø55 to 498. Keep the left Ø40 service passage. Each [SKF 6011-2RS1](https://www.skf.com/uk/products/rolling-bearings/ball-bearings/deep-groove-ball-bearings/productid-6011-2RS1) occupies 418–436 mm. Ratings are 29.6 kN dynamic and 21.2 kN static. Verify combined load, fits, internal clearance, service life, reversal and minimum load with SKF. The supported wheel centre is 41 mm beyond the extra bearing. Nominal CAD gaps are 1 mm between lid and wheel, 4 mm from wheel to carrier, 4 mm between pinion and bearing cover, 2 mm between rotor cup and cover, and at least 3 mm belt to guard. Prove hot clearance, runout, belt tracking and service routing with the production stack. The local bending moment there is 49.2 N·m. Main bearing moment depends on the actual reaction.

- Fit each inner ring against its Ø65 shoulder with ≤1 mm fillet and a 5 mm ground spacer under the wheel hub. Prove hub retention under reversals. Use a sliding Ø90 outer seat from 416 to 438 with 2 mm nominal float each way to avoid a second axial datum. Verify thermal movement and creep under reversing loads.
- The 12 mm backplate spans two lower pads and an upper wall pad beside the access window. Extend the splash hood to the backplate. Bed the supports, align to the loaded shafts and verify shaft torque and deflection through a full cycle before pinning. Finish the fasteners, backing plates and cross ties separately. Fit the left encoder before the cup and check readhead access.
- Set the pinion and both cheeks together using an alignment arbor. Set the belt tension with matched carrier offsets before finish-boring and dowelling. Fixed nominal bores in the CAD provide no sliding adjustment. Finish the replaceable take-up details and belt installation path before manufacture.

| Wheel displacement at 1.2 kN | Left µm | Right µm |
|---|---:|---:|
| Former Ø55 shafts, wheel at 448 | 11.26 | 5.39 |
| Ø65 shoulders, wheel at 468, no new bearing reaction | 11.21 | 6.80 |
| Effective radial support 150 N/µm, no lost motion | 7.76 | 5.42 |
| Same with 5 µm lost motion | 10.37 | 6.80 |
| Effective radial support 300 N/µm, no lost motion | 6.16 | 4.58 |

The [stepped beam](../scripts/mill_a_drive.py) fixes slope and displacement at each main bearing centre. It includes shear flexibility and the hollow left side. At 150 N/µm and zero gap the extra bearings take 626 / 434 N, leaving 119 / 134 N·m at the roots. A 10 µm error toward the belt reaction can raise reactions above 1.5 kN. A gap of 10 µm can unload both. Verify the radial take-up under installed belt tension on both sides. No guaranteed improvement on the right.

The [quadratic solid model](../scripts/mill_a_cup.py) bonds the cup, backplate and three supports, fixes the pads and applies cosine pressure toward the motor. At 16 and 10 mm maximum element sizes, with 5 mm local refinement, the directional rates are 944 and 899 N/µm. The 5% change warrants refinement before stress use. With an assumed bearing stiffness of 150–300 N/µm in series, the finer model predicts **8.08–6.84 µm left** and **5.58–4.96 µm right**. Both cases omit play, preload, joint slip and bed movement. The assumed bearing stiffness is independent of the catalogue load rating. Measure radial force versus displacement at operating temperature before taking credit.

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
2. [Local stress study](voxel.html?part=backer&pitch=2.5) rasterises a selected part at 5 or 2.5 mm. Eight-node bricks share three translations per node. The worker solves a linear elastic model using preconditioned conjugate gradients. WebGPU evaluates the stencil in parallel. A double-precision residual check rejects unconverged results. A CPU implementation is available. The display shows cell-centre von Mises stress. Compare pitches, inspect supports and loads, then move the cut plane to inspect the interior.
3. The 20 × 20 × 60 mm bar gives 1,400 N/µm in tension. On the development browser both WebGPU grids reproduced its analytical compliance within 0.001%. The 2.5 mm ram solve used 511,192 cells. At 300 N in Y the local fixture gave 1.80 µm motion with the rail lands fixed. That value excludes the rail, guide and spindle springs. Do not substitute it for relative tool-to-work deflection. Stair steps, bonded welds and ideal constraints make cell peaks unsuitable for release. There is no local adaptive transition or full-machine voxel solve.
4. Reproduce the CPU bar and fixture tests with `node scripts/sim_voxel_test.js`. For the GPU open the bar fixture on localhost or HTTPS and select WebGPU. Check force scaling, residual and both pitches against the CPU results on the same geometry.

## Full-stroke saddle and reinforced cradle

- Cut the main plate and tower as one 25 mm T. Retain three rear ribs and the two 16 mm cheeks. Stress relieve before finishing both lands in one setup. Replace the four individual spacers with two 64 × 34 × 419.5 mm ground backers. Each has a nominal 24 × 136.5 mm through-window between pads and 20 mm webs before the outer skim. The tower ribs now align with the guide centres. Finish drill the saddle and backers together. The FE model bonds these joints and omits local screw features. The 12 mm shell and two windowed diaphragms add about 6.6 kg of ram steel versus the previous twin-clamp trial.
- The extra 6.6 kg on Z adds 65 N of gravity load. At a 5 mm screw lead and assumed 90% lift efficiency this costs about 0.057 N·m of continuous motor torque. Rounded part weights already give 61.86 kg of ram, 12.78 kg of weighed spindle parts and 5.58 kg of moving Z rails. That is 80.22 kg before the spindle motor kit, bearings, tool, services and other unweighed items. At 95 kg the lift requires 0.824 N·m against a nominal 0.99 continuous rating before friction and acceleration. A nominal 2 N·m holding brake still needs a safety and stopping-distance assessment using measured mass, losses and actual closing time. No acceleration or brake settings were changed.
- Keep the two moving 820 mm rails at X ±64 and the four fixed THK SPS20LR blocks at Z 573 and 861. Each block is 150.5 mm overall. The 288 mm row pitch leaves 820 − 288 − 150.5 − 370 = 11.5 mm for both ends. At travel −44 and +326 each limiting end has 5.75 mm nominal. Verify extra wipers, grease fittings, stops and braking distance separately. No stroke was traded for stiffness.
- Cut four haunches into the **existing two 15 mm U profiles**. Each inner edge runs from |X| 182 at Z −42.6 via (165, −42.6) and (110, −93) to (110, −109). Keep the angled skins and external profile. The added steel is 1.17 kg without extra gusset welds. The Ø216 C register lip leaves 2 mm nominal to the straight haunch edge at X110 where the profiles overlap in height. The former motor and hose route has been withdrawn pending motor selection. Four through-drilled bars now support the cartridge and the detailed cradle gains about 3.2 kg.

## Support and dry indexing clamps

Each C45 block is 95 mm axially by 160 mm wide and 195 mm tall including its 35 mm foot. The common axis is 25 mm above the table. The cradle mounts to Ø80 pilots and eight M10 screws per side on a Ø112 circle. Install screws before cartridges. Each foot lowers over four M12 studs. Introduce washers and nuts through the side openings. Tram both feet before drilling for pins. Finish the sole and bore together. Match fits, shoulder dimensions, seal lands and clamp stack to supplier drawings and measured operating temperature.

- Right locates with a matched back-to-back [SKF 7016 ACD/P4A](https://www.skf.com/caribbean/products/super-precision-bearings/angular-contact-ball-bearings/productid-7016%20ACD%2FP4ALDGA) pair, 80 × 125 × 44 mm combined. Left uses a [NU 1016](https://www.skf.com/uk/products/rolling-bearings/roller-bearings/cylindrical-roller-bearings/single-row-cylindrical-roller-bearings/productid-NU%201016) for internal axial float and a Ø40 service passage. Check the stepped abutments and M70×2 locknuts against the selected [SKF components](https://cdn.skfmediahub.skf.com/api/public/0901d19680495562/pdf_preview_medium/0901d19680495562_pdf_preview_medium.pdf#page=386). The drawing does not set preload or specify final grinding tolerances.
- Each end has a rotor Ø164 × 10, two replaceable Ø162/134 × 2.8 linings. The Ø156/128 piston has 6,245 mm² active area. At 35 bar and 90% net force the floating, torque-keyed yoke applies 19.7 kN to each face, about 3.0 MPa average. At 74 mm mean radius each clamp gives **466 N·m** at assumed dry friction 0.16. Equal sharing gives 932 N·m total, falling to 466 N·m at 0.08. These are ideal friction limits. Establish a design factor and test breakaway and micro-slip under reversing load. Keep oil and coolant out. Detail piston seals, fluid cavity, return springs, anti-rotation keys, yoke fasteners, drains and pressure and travel sensing before release.
- The yoke travels 0.20 mm toward the outboard side and the piston 0.20 mm toward the cradle. Provide at least 0.40 mm relative take-up plus wear allowance. Nominal released clearances are 1 mm at the cradle face, 1 mm radial at the hub and 2 mm radial at the rotor. Budget the 0.20 mm per face against runout, hot growth, shaft movement and release repeatability. Check both bleeds and full release. Pressure loss releases this clamp. It cannot serve as a safety brake.
- After both yokes seat, a separate cartridge-mounted split sleeve grips each bridge over Ø168 × 14 mm. The 180 mm OD collar leaves 2 mm to the front wall. Released sleeve radial clearance is 0.05 mm. The left NU remains free in translation until indexing. Release both sleeves before venting the pads. The simulation colours the sleeves when engaged. The CAD check contracts their bores and moves both sets of pads. The collar is an envelope. Detail its anchorage, pressure generation, flexure and return, and verify bidirectional thrust through the piston, fluid and mount. Friction torque alone cannot establish axial stiffness.
- The fixed and floating ends become axially constrained together while locked. A 20 K differential across 580 mm at 11.5 µm/m/K implies 0.133 mm free expansion. That could consume much of a released pad gap or build substantial locked-in load. Set a thermal operating window from hot and cold tests. Instrument both sleeves and both clamps independently.
- Require independent, validated gravity restraint under power, pressure, drive or belt loss. Prove zero speed and holding torque before applying the indexing clamp. Verify grip before enabling an indexed cut and prove release before any move. On the physical machine provide output feedback, align mirrored signs and zeros unloaded, coordinate torque sharing with cross monitoring and stop both drives on differential or feedback faults. The present single A binding and two occupied C/spindle encoder channels do not implement that architecture. The A ring needs a separate suitable receiver. Keep machine motion inhibited until the integration and safety functions are qualified.

## Static estimates

See the [current C support and shaft results](PRECISION.md) and [full-machine study](clamp_study.html). The earlier baseline includes the 260 mm face, mounting interfaces and PSC 40. At 120 mm the reference X/Y values are 11.98/9.19 N/µm released and 13.67/14.86 indexed. The 42 mm nominal mesh recheck gave raw X/Y/Z rates of 13.896/10.284/31.33 released and 16.236/17.944/38.15 indexed. Adding the 86.36 N/µm lateral spindle spring gives 11.97/9.19 and 13.67/14.86. The browser retains the seven-load compliance transfer, which differs by 0.01 N/µm in released X from the direct force test. The local cup and journal study screens belt loading separately. The whole-machine solve retains the same A interface springs and credits no extra tool-point stiffness for those bearings. Both directions still fall short of 20 N/µm.

### Earlier frame comparisons

A at zero, head centred. Quadratic NGSolve solids at nominal 42 mm maximum mesh size. Equal and opposite unit loads at the spindle and table faces. A table couple transfers the reaction to the listed height. The head stays at 120 mm. Add the previous PSC 40 springs in series (86.36 N/µm lateral and 357.13 axial). No cutter, fixture or workpiece flexibility. This is a single-mesh comparison with ideal bonded feet and equivalent support springs. It omits slip, free play, heat and dynamics. The older vibration curves have not been recalculated.

| Reaction height | Released X / Y | Indexed X / Y | Units |
|---:|---:|---:|---|
| 0 mm | 13.65 / 14.94 | 15.75 / 16.28 | N/µm |
| 70 mm | 12.84 / 12.97 | 14.72 / 15.22 | N/µm |
| 120 mm | 12.03 / 8.84 | 13.72 / 13.93 | N/µm |

The former twin-clamp study gave 13.13 / 13.25 N/µm indexed at 120 mm. Re-running that steel with a corrected annular C bearing layer gives 13.36 / 13.50 N/µm. With the same bearing model, revising the ram, saddle and C seat improves X / Y by 2.5 / 2.8 percent. The corrected support distributes the 1,500 N/µm axial spring over radii 60–105 mm. Its tilt stiffness is 5.48 MN·m/rad compared with 4.13 for the previous solid layer. See [fit review](FITS.md) for the source and limitations.

With the [revised lower bed](BED.md), the bare frame gives 16.306 / 16.609 N/µm at 120 mm. Achieving 20 including the PSC 40 spring requires 26.03 before adding the spindle. A 1 kN load still gives 72.9 / 71.8 µm against a 50 µm target. The [comparison](clamp_study.html) separates the assumptions from the steel changes. The 150 mm stroke reduction trial is excluded.

See the [X](frame.html?flex=X) and [Y](frame.html?flex=Y) unit-load energy contributions. The model includes the shifted tower ribs but excludes individual fastening holes, local reliefs, welds, joint opening, actual ring and motor internals and clamp hardware. The measured compliance of these interfaces could change the ranking.

The axial locks are **assumed** to add 500 N/µm at each end only after indexing. This is a sensitivity input. The equivalent journal model condenses the clamp, shaft and bearing path into the support interface. No collar contact stiffness, pressure or seal performance is derived from the packaging geometry.

When released, assume 223 N/µm axial on the right and negligible axial restraint on the left. Screen at 500 and 480 N/µm radial respectively. The torsional input is 120 kN·m/rad per drive. Order-of-magnitude check per belt with assumed EA 3 MN, 307 mm span and 137.5 mm radius gives 2 EA R²/L ≈ 370 kN·m/rad. Put motor control stiffness (assumed 10 kN·m/rad × 36), integral pinion shafts, journals and supports in series. At a Ø25 torque path over 63.5 mm the reflected pinion stiffness is 1,756 kN·m/rad. Stepped journals contribute 533 left and 712 right. The series totals are 126 and 134 kN·m/rad before hub, tooth and mounting losses. Retain 120 per end as a sensitivity assumption until measured. Each indexed boundary replaces its drive spring with 5 MN·m/rad, equivalent to about 913 N/µm tangential at 74 mm. That stick stiffness is an assumption independent of slip torque. It adds lateral restraint in the equivalent annular interface. At 95 mm lever the isolated drive compliance contributes 37.6 µm per kN released and 0.90 µm indexed. Measure force versus displacement in both directions with external support, then identify actual stiffness and hysteresis before setting limits.

## Reproduction

Run from the repository root with Netgen, NGSolve, SciPy and NumPy. The FE script prints raw frame X/Y/Z arrays by height. Preserve the PSC 40 inputs when updating [the saved results](trunnion_results.json). The STEP assembly contains nominal envelopes. The OCC checks exclude intended tapped engagement. The browser travel test excludes the coincident Ø80 and Ø55 fitted lands only for the journal/bearing pair.

```sh
python scripts/mill_balance.py
python scripts/mill_a_drive.py
python scripts/mill_a_cup.py
python scripts/mill_a_section.py
python scripts/mill_tilt_check.py
python scripts/mill_fit_check.py
python scripts/mill_z_access.py
python scripts/mill_tilt_fea.py 42
python scripts/mill_clamp_study.py reference  # previous steel, corrected bearing model
# clamped mill_tilt_fea already writes build/clamp_combined.json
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
