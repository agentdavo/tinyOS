# Ø260 C table drive

**Selected for the prototype model — Tecnotion QTR-A-160-25Z frameless direct drive.** The mounting registers fit the ZKLDF120 cartridge after recessing its floor. The old 19 mm cavity would only take the short winding. The Ø260 platter, Ø255 RESA30, bearing seat and cradle datum stay in place.

[Exploded assembly](https://agentdavo.github.io/tinyOS/machines/frame.html?show=cstage&apart=62#motor) · [Cartridge STEP](cad/cstage.step) · [Fits](FITS.md) · [Turning](https://agentdavo.github.io/tinyOS/machines/sim.html#demo=millturn) · [Hobbing](HOBBING.md)

The [drive and index lock](C_DRIVE.md) add a second independent readhead, an integral platter skirt and a single-acting annular piston.

## Why this winding

[Tecnotion QTR 160 data sheet, revision 2.4](https://www.tecnotion.com/wp-content/uploads/2025/11/QTR160_Specsheet_EN_2.4.pdf) gives these nominal values. All rows use 325 V DC, magnets at 25 °C, a 20 °C mounting surface for continuous operation and the speed at continuous torque. Published tolerances are ±10%. Confirm the order code, approvals and actual torque-speed curve with Tecnotion.

| Winding | Axial space, mm max | Continuous / peak N·m | rpm |
|---|---:|---:|---:|
| 17Z | 17.5 | 4.2 / 7.0 | 4,000 |
| 25Y | 25.5 | 9.6 / 14.1 | 2,287 |
| **25Z** | **25.5** | **9.6 / 14.2** | **4,000** |
| 34Z | 34.5 | 15.3 / 21.4 | 2,734 |

The 17Z misses the turning load. The 34Z would also sacrifice floor and thread stock. A 48 V bus gives the 25Z just 450 rpm at continuous torque. The C drive needs 230 V AC class power, voltage and transient protection to the motor limits, sinusoidal commutation of 18 pole pairs, 15.5 A RMS continuous and 26.5 A RMS transient capability. Catalogue peak corresponds to 6 K/s heating. Do not hold it or use the 22.6 N·m ultimate rating as an operating limit.

At 3,000 rpm the electrical frequency is 900 Hz, line back EMF about 114 V RMS and shaft power at the 7 N·m planning limit 2.20 kW. Confirm drive fundamental frequency, control bandwidth, PWM ripple with 0.8 mH per phase, actual DC bus and regenerative headroom. A 4 kHz EtherCAT position loop cannot substitute for drive-local commutation. Provide drive-compatible rotor feedback and validate the electrical angle against the installed ring. The EL5042 measurement path alone does not qualify the inverter. At J = 0.18 kg·m², a stop from 3,000 rpm releases up to 8.88 kJ before losses. Size braking hardware for the measured stop time and repetition rate.

## Radial section and assembly

Dimensions are mm relative to the face at Z0. Use the [installation manual, §§3.3–3.4, Fig. 10, Table 4 and Appendix A](https://www.tecnotion.com/wp-content/uploads/2022/05/tecnotion-torque-manual-2.2.pdf). Confirm a current supplier drawing and installation limits before machining.

1. Leave the underside at −109. Relieve to −94 inside R62.5 and −97.5 from R62.5 to R80.03. Leave the outer eight-hole seat pattern intact. The M10 blind holes end at −96, giving 11 engagement, 2 bottom reserve and at least 2 roof under the inner relief. Require flat bottoms, verify usable threads, stripping and distortion. The underside lead slot interrupts local seat contact. Repeat the joint analysis with these cuts before releasing the body.
2. Machine the sleeve channel on the outside, leaving a 6 wide dam between ports. Seal the two lands and the dam to the body using a qualified leak-tight joining process. Finish the Ø160 H9 seat coaxial with the bearing after joining. Pressure, flow and leak test before bringing in electrics. Protect the winding and encoder from any leak.
3. Bond the 875 g stator over its full 16 mm lamination stack. Its maximum envelope spans −97 to −71.5, giving 1.5 to the bearing and 0.5 below the winding. Route the Ø6.7 power and Ø4.5 sensor leads down the −Y slot before fitting to the floor. Provide edge protection and strain relief. Confirm the supplier lead exit and bend radius or revise the pocket.
4. Torque the inner bearing screws on the bench first. Bond the 269 g rotor on the Ø111 h7 hub against a Ø117 shoulder (Ø118 maximum). Align the 16.6 mm rotor to the stack with nominal 0.3 projection each end. The rotor runs from −92.55 to −75.95, with 1.45 to the floor. The radial split shown between magnets and stator is symbolic. The bonded journals in CAD show example diameters 110.98 and 160.06. Match actual parts, measure concentricity, check hot runout, bond thickness and end relief. Use the vendor cure limits, no radial clamping of the magnets.
5. Use guided insertion against magnetic pull, fit the stationary ring screws, seat ties, annular lock and both readers, then fit the platter. Check drag after each step. At peak the mean cylindrical bond shear T/(2πr²L) is 0.044 MPa on the rotor and 0.022 MPa on the stator. This calculation excludes peel, temperature cycling, centrifugal forces and impact. Qualify retention and containment independently.

The sweep includes static lead and hose space to Y −138 and X −160. Ports are on −X at Y ±12 and Z −82. The 6 mm bore tails sit in Ø10 spotfaces. Final fittings, pressure seals, the bend out of the potting, flex through A travel, drain path and splash cover require a physical mock-up. See [TPI 120 pp. 60–61](https://www.schaeffler.fr/remotemedien/media/_shared_media/08_media_library/01_publications/schaeffler_2/tpi/downloads_8/tpi_120_de_en.pdf#page=61) for the 4,300 rpm bearing limit. It gives no friction torque for this ring. A bearing limit alone cannot establish the speed of the assembled chuck, fixture, encoder or workpiece.

## Load cases

The estimated rotating inertia is 0.143 kg·m² from the steel envelopes plus the actual rotor inertia 0.00092 kg·m². Within the same 0.180 kg·m² model, reserve up to 0.036 for the chuck and work. Recalculate for each fixture. Both topology files use a 250 rpm/s turning ramp. Rotary CSV integrates fractional rpm at 4 kHz. The full-speed regression measures the encoder over 200 ms at speed and checks the acceleration torque. These are commanded running ramps. Validate emergency stopping, orientation, indexing and brake energy separately. The simulated load uses 2 N·m running drag, reducing linearly below 2 rad/s. The real drag, especially breakaway torque, needs measurement.

| Case | rpm | Motor torque estimate |
|---|---:|---:|
| Unloaded run-up, Jα + drag | 0 to 600 in 2.4 s or 3,000 in 12 s | 6.71 N·m |
| Previous 900 rpm/s at same J | ramp | 18.96 N·m, exceeds peak |
| 6082 at R48, 1 mm radial × 0.06 mm/rev | ≤600 | 6.07 N·m |
| C45 at R48, 0.4 mm radial × 0.06 mm/rev | ≤600 | 5.96 N·m |
| Previous 6082 roughing, R48, 4 × 0.4 | 600 | 69.60 N·m, exceeds peak |

The steady turning screen uses F = kc1.1 × depth × feed^0.75, T = F × radius in metres plus drag. Coefficients are 700 and 1,700 N/mm² as in the simulator. The demo is sized for aluminium, including stepped shoulder preparation. Switching it to steel can overload C. Entry, nose geometry, small chip effects, chatter and simultaneous speed changes need separate measurement. Reach speed before engaging. The unloaded acceleration and full cut cannot be budgeted independently when they overlap.

The simulator finished the complete mill-turn program in 1,099 s, including drilling and milling. It removed 79.7 cm³ and passed the checked part dimensions. Two 0.5 mm facing passes replace a single pass that clipped the torque display. At 4 ms samples over turning mode, C reached 8.847 N·m peak and 4.151 N·m RMS with the aluminium model. The no-cut ramp regression reached 3,000 rpm in 11.996 s with 6.72 N·m maximum. The stock grid and 40 ms removal filter can distort short peaks. Verify on the real drive.

[Loaded C45 hob and skive results](HOBBING.md) include 4 kHz disturbance response during feed. The hob runs on **S**, with **C** following at approximately 14.3 rpm for a 20-tooth blank and 286 rpm single-start hob. Check individual operations against peak and cycle RMS against the thermal limit. Saturated torque displays and the ideal unloaded path do not enforce a physical trip. A tangential 300 N at the platter edge would need 39 N·m. Provide separate indexed restraint for such cuts.

## Cooling estimate

Use a dedicated conditioned water circuit. At 3 L/min, nominal velocity is 1.77 m/s through a Ø6 port and 0.48 m/s in the 7.5 × 14 annulus. The divider forces nearly a full turn. Establish the pump operating point from measured pressure drop with fittings and the A service loop.

For a first screen, hot winding loss is 323 × (T/9.6)² W up to continuous torque. Bearing heat is drag × 2π rpm/60. If the loop collects both, bulk rise is total watts / 209 W/K. This is a heat budget, not proof that the bearing conducts to the jacket.

| Condition at 3,000 rpm | Winding W | Bearing W | Total W | Rise K |
|---|---:|---:|---:|---:|
| 7 N·m, 1 N·m drag | 172 | 314 | 486 | 2.33 |
| 7 N·m, 2 N·m drag | 172 | 628 | 800 | 3.83 |
| 7 N·m, 3 N·m drag | 172 | 942 | 1,114 | 5.33 |
| 9.6 N·m, 2 N·m drag | 323 | 628 | 951 | 4.55 |

At 600 rpm, 6.07 N·m with 2 N·m drag gives about 129 W winding and 126 W bearing loss. Start with at least 1.5 kW available heat rejection at operating conditions. Add measured speed losses and ambient margin. With a measured 40 °C stator mount and 0.23 K/W coil-to-mount resistance, 172 W predicts about 80 °C winding temperature. At 323 W this rises to 114 °C, above the 100 °C rating condition. Treat 7 N·m as a commissioning target only. Measure the thermal path from both rings and stator to coolant. Keep inlet above dew point, monitor flow, mount, bearing and winding temperature, use the specified PTC/KTY protection, validate shutdown independently and log hot runout during progressively loaded tests.

## Repeat the checks

Run `python scripts/mill_fit_check.py`, `python scripts/mill_tilt_check.py`, `node scripts/sim_tilt_test.js`, `node scripts/sim_physics_test.js` and `node scripts/wasm_mill_clearance.js`. After `make wasm`, run `node scripts/wasm_tools_test.js turning`, `node scripts/wasm_cut.js demo_millturn` and `node scripts/wasm_gear_load_test.js`. These are nominal geometry and simulation checks. No machine has been powered or spin-tested.
