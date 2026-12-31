# Integrated fork bed and levelling feet

**Design review only. No rated lift capacity.** This revision replaces the earlier 630 × 940 foot pattern, separate skid and through-bored bed. Dimensions are in mm from the table centre at the platter face. Positive Y is towards the cabinet. The front steel edge is at Y −330. The underside stays at Z −600.

[Bed section and parts](https://agentdavo.github.io/tinyOS/machines/frame.html?show=supports#bed) · [Front view](https://agentdavo.github.io/tinyOS/machines/sim.html#view=forks&split=0) · [Bed STEP](cad/base.step) · [Supports STEP](cad/levelling.step) · [Conveyor and guides STEP](cad/conveyor.step)

## Mass and balance

| Dry state | Gantry Y | kg | X | Y | Z |
|---|---:|---:|---:|---:|---:|
| Installed, 60 kg magazine load | 0 | 2,456.33 | 1.98 | 289.63 | 17.53 |
| Same, parked forward | −190 | 2,456.33 | 1.98 | 259.80 | 17.53 |
| Transport, no feet, conveyor or tools | −190 | 2,290.80 | 1.65 | 227.63 | 29.81 |
| Transport, neutral | 0 | 2,290.80 | 1.65 | 259.62 | 29.81 |
| Transport, rear | 240 | 2,290.80 | 1.65 | 300.02 | 29.81 |

These are calculation results, not weighing tolerances. X and Z are at model zero and A is flat. The [mass ledger](mass_budget.csv) includes the 700 kg bed, nominal 98 litres of mineral fill across the upper and lower side boxes at 2,350 kg/m³, spindle, rotary assembly, covers, tool changer, electrics and auxiliaries. It uses solid volumes, estimated purchased masses and 166 kg of allowances. Replace allowances with individual checked items as the BOM matures. Excludes workholding, stock, liquid inventory, external tank, restraints and shipping pallet. STEP models use nominal thread envelopes. Do not infer gross weight from part volumes alone.

Moving Y from zero to −190 moves the transport CG forward 32.0 mm. With the assumed vertical fork face at Y −570, the horizontal load centre is **797.6 mm**. At 500 mm spacing, a rigid static estimate gives left/right shares of 49.67/50.33%. Extra stand-off between truck and machine increases that distance. Measure it at the actual fork face, including any stand-off. The Z coordinate is 520 mm above the loaded contact plane.

## Front entry and load path

Two fabricated channels occupy only the bottom 130 mm. Centre lines are X ±250. Mirrored dimensions below use absolute X. Each passage spans X 160–340. The stepped floor rises from Z −587.30 to −568.25 at X 265. Minimum throat height is 78.25 at the two full-thickness lands on each 20 roof. Finish their undersides coplanar at Z −490 over Y −220…−100 and 370…490. Elsewhere relieve the underside by 5 between webs, leaving 15. Blend the transitions outside the bearing rectangles. Keep both roofs supported by the 15 inner webs and 35.3 outer bearers.

The [Toyota 8FD50N reference](https://toyota-material-handling.co.th/pdf/20240703_095332_Spec_8FDG35-80.pdf#page=5) supplies the **nominal** 150 × 60 × 1,220 fork envelope. At 500 centres the outside spread is 650. A rectangular blade has 15 lateral space each side, 18.25 total vertical allowance at the tightest section and a theoretical tip at Y 650. The CAD test sweeps ±10 lateral variation including approach. It does not establish a working tolerance. The heel radius, tip taper, rake, carriage and mast clearance require actual truck measurements. A tapered tip can prevent rear-land contact even when nominal length is adequate.

The rear conveyor rolls between the pockets on twelve load tyres with eight side rollers. Guides stay in the base. Keepers come off before withdrawal. The revised apron, splash dam, liner, raised slides and rear cabinet brackets leave the installation route open. The geometric screen includes ±1.5 lateral drift and 1 sag. Trial with hoses, fasteners, covers and seals fitted.

## Six adjustable feet

| Detail | Requirement for prototype |
|---|---|
| Stations | X ±340 at Y −260, 185, 630. Span 680 × 890. Three per side. |
| Foot rails | 123 wide × 31.75 finished, full length. Face six Ø90 contact annuli together. Bore Ø26 × 12 deep flat-bottom from below, leaving 19.75 steel. Minimum outer edge beyond contact is 3. |
| Upper shoe | Normalised C45, Ø90 × 46 with Ø25 × 10 integral pilot. M36 × 2–6H blind socket, 42 deep from below. Pilot has 2 axial clearance. Break edges without losing seat contact. |
| Screw and pad | One piece normalised C45. Ø120 × 20 flat foot, AF46 × 14 wrench land, M36 × 2–6g stem projecting 54 above hex. Overall height 88. |
| Lock | Normalised C45 AF55 × 12 thin counter-nut, M36 × 2–6H. Use opposing thin spanners. Verify flats, runout, lock retention and access under real guards. |
| Range | Nominal 100 stack from floor to bed. At 96–104 the insertion ranges from 38 to 30. Require verified usable thread through the adjustment range with end and thread relief clearance. Reject bottoming or partial seats. |

These are loose compression supports. The pilot locates the shoe. It provides no positive attachment against uplift. The flat discs require level bearing surfaces. Provide independent restraint or anchoring designed for the site. Handle loose feet separately in the transport configuration under an engineered support and restraint plan. No person should work beneath an unsupported machine.

The [18 equilibrium checks](foot_loads.csv) include Y −200, 0 and +240, full or empty magazine, six equal-height springs, corners only and both middle feet 10 µm low. The assumed rate is 917 N/µm per annulus. Peak reaction is 5.97 kN level and **7.99 kN** with the middle pair unloaded. At that extreme the gross floor pressure is 0.71 MPa, mean shoe bearing stress 1.37 MPa and direct compression on an assumed Ø32 thread core 9.93 MPa. These averages exclude uneven slab contact, bending, thread stripping, cutting dynamics and seismic loads. Verify all six contact loads and machine twist after locking and again after settlement. Establish torques from the selected thread finish, friction and tests.

## Weld map and sequence for fabrication review

Use traceable weldable plate, provisionally S355J2+N or a separately qualified equivalent in the thickness supplied. Dimensions are finished sizes. Agree machining stock, distortion allowance, corner preparations, material certificates, heat input, preheat, consumables and inspection with the fabricator before nesting. Keep C45 adjusters out of the weldment. The STEP and DXF show nominal solids and cut profiles. They omit weld beads, preparation, runout, finish stock and countersinks. Keep MACHINE_REFERENCE geometry off the laser cut layer.

| Joint | Location and extent | Proposed detail |
|---|---|---|
| W1 | Both longitudinal sole edges at X ±265, Y −330…700. Join the 12.7 sole into the stepped 31.75 foot rails. | Continuous complete penetration through the thinner member. Fixture inverted, prepare the thinner edge, provide reverse access before closure, back-gouge as required. Dress underside and fork contact side flush. |
| W2 | Each roof to the inboard web for 985 and outboard bearer for 1,030. | Fabricate as inverted open channels. Continuous outside prepared corner grooves with minimum 8 effective throat. Keep outside faces flush for the diaphragms and skin. Qualify root access and fusion on a representative coupon. Finish lands before closing channels. |
| W3 | Web to sole for 985 and bearer to foot rail for 1,030 on each side. | Continuous external prepared grooves, minimum 6 effective throat. Dress outer seam flush at X 375.3, inboard seam flush at X 145 through guide and transverse member stations. No proud internal bead. Inspect before skin installation. |
| W4 | Transverse ties, end closures, skins, seat ribs, spine and seats. | Continuous 5 effective throat fillets along accessible structural edges, both sides where open. Use prepared flush grooves of equal effective throat where faces meet flush or fillets would collide. Complete hidden seams bay by bay. Use exterior groove closure on the last face. Leave controlled vents open. |

The throat sizes are proposed for procedure development. A direct shear screen assigning the entire 28.55 kN sensitivity reaction to one 120 × 6 throat gives 39.7 MPa. This does **not** establish joint capacity under eccentric load, local peeling, fatigue or defects. Check weld groups and parent plate with a competent engineer. Prove torch access, root fusion and finishing allowance on a trial channel before releasing drawings. See [TWI on welding procedure qualification](https://www.twi-global.com/technical-knowledge/job-knowledge/welding-procedure-039).

1. Fixture on common datums, tack symmetrically, check diagonals and alternate sides in short balanced runs to complete W1–W4. Tabs locate parts during assembly only. Keep a vent path to every closed volume during welding and heat treatment.
2. Visually inspect and record each seam before it becomes hidden. Agree surface and volumetric examination, acceptance criteria and repair procedure before welding. Confirm channel gauge and land coplanarity after every closure. Stabilise the bare weldment under an approved thermal procedure before finishing. Recheck datums after roughing.
3. Face both 23 seats from 25.4 stock and machine all pad faces and blind pilots from shared datums. Finish seat M12 taps with 18 usable thread and Ø12 dowel locations. Drill guide and keeper M6 patterns from the top. On the rear 25.4 walls use four M12 per side at absolute X 282 and 354, Z −444 and −356, 18 usable and maximum hole depth 22. Countersink the 10 bracket plates for flush heads before cabinet installation. Check screw length, head seating and tool access against the selected fastener.
4. Drill lower outer skin fill and vent openings Ø32 at Z −375 and Ø10 at Z −285 at Y −180, 0, 100, 220, 370, 550 and 653. Before pouring, prove interconnections, high-point venting and leak tightness for every cavity in the chosen fixture orientation. Plug flush after cure. Keep fork lanes, guides, locating bores and cable routes clear. Reinspect rail and foot datums after cure.

## Simulation limits and release gates

The lift stress comparison below predates the inboard A motors. The current mass, centre of gravity and foot reactions above include them. Requalify the lifting arrangement with the finished hardware.

| Gravity case, Y −190 | Front / rear per tine, kN | 5 mm bed peak, MPa | 2 mm isolated rear land peak, MPa |
|---|---:|---:|---:|
| Nominal 150 × 120 contact | 4.06 / 7.61 | 2.42 | 13.98 |
| 60 × 40 patch, 30 outboard and 30 forward | 3.47 / 8.20 | 8.40 | 38.12 |
| Same partial contact plus hypothetical 750 kg at Y 800 | 0.97 / 14.38 | 14.64 | 66.81 |

[Bed results](fork_stress.csv) use a symmetric steel half-bed with linear H8 elements, imposed pressure patches and gravity matched to the transport ledger and its longitudinal moment. The mesh approximates thin members. The [local model](fork_land.csv) clamps both long sides of a 180 × 120 × 20 strip. Its separate 40 × 40 centred contact sensitivity with 70% fork share, extra rear mass and a 1.5 multiplier gives 28.55 kN and 67.61 MPa. The hypothetical payload brings the CG within 38 mm of the rear partial-contact centre. **It is not a permitted payload.** Neither model bounds stress or proves stability. No nonlinear contact, fork bending, slip, impact, weld toes or mesh convergence study.

A separate full structural solve at A zero gives indexed frame stiffness X/Y/Z of 19.04/21.80/37.94 N/µm at the table face and 16.14/17.82/37.94 at 120 mm. Including PSC 40 compliance gives 13.59/14.77 laterally at 120 mm, below the 20 target. The [updated harmonic model](assembly.html#fork-study) uses the integrated bed in both clamp states. Structural FE mass excludes auxiliary equipment. Use the full ledger for weight.

Before any lift, obtain as-built corner weights and balance, a qualified review of welds and support details, actual fork geometry and truck data-plate capacity at the measured load centre and lift height, restraint and floor checks and an approved lifting plan. A nominal 5 t truck class alone cannot establish capacity. See [OSHA load handling](https://www.osha.gov/etools/powered-industrial-trucks/operating-forklift/load-handling) and applicable local requirements.

## Reproduction

Run from the repository root with the project Netgen, NGSolve, NumPy and SciPy environment. The voxel solver uses the Intel MKL LP64 runtime via MKL_RT or the local build/lift-solvers Windows installation.

```text
python scripts/mill_balance.py
python scripts/mill_fork_stress.py 5
python scripts/mill_levelling.py
python scripts/mill_clamp_study.py combined
python scripts/mill_clamp_study.py unlocked
python scripts/mill_structure.py --mesh machines/sim_frame.js
python scripts/mill_structure.py --page machines/sim_parts.js --result machines/trunnion_results.json
python scripts/mill_clamp_report.py --combined --publish
node scripts/wasm_machine_obj.js
node scripts/sim_chassis_test.js
```
