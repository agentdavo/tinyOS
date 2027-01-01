# C drive and stationary milling clamp

[Exploded C stack and load calculator](https://agentdavo.github.io/tinyOS/machines/frame.html?show=cstage&apart=62#c-lock) · [Simulator](https://agentdavo.github.io/tinyOS/machines/sim.html#demo=millturn) · [Motor, heat and cutting loads](C_MOTOR.md) · [C cartridge STEP](cad/cstage.step)

**Prototype selection. Hold purchasing, machining and powered use for the checks below.** The HTML controls compare load cases only. No clamp output, position switch, independent drive head or pressure signal is emulated as verified hardware.

## Drive selection

Request **Beckhoff AX8540-0120-0080**, integrated supply and one EtherCAT CoE CiA 402 axis with STO/SS1, X11 multi-feedback and factory high-frequency option. This is a configuration derived from the [AX85xx type key](https://infosys.beckhoff.com/content/1033/ax8000_ba/12190503819.html). Obtain a written quotation, validated ESI, firmware and applicability of [export controls](https://infosys.beckhoff.com/content/1033/ax8000_ba/7918298507.html). The [catalogue AX8540-0120-0000](https://www.beckhoff.com/en-gb/products/motion/servo-drives/ax8000-multi-axis-servo-system/ax8540-0120-0000.html) has the desired interface but a 599 Hz ceiling. Do not substitute it for the 3,000 rpm application.

| Check | Requirement | Result or open item |
|---|---|---|
| Fundamental frequency | QTR 36 poles × 3,000 / 120 | 900 Hz. Standard version reaches 1,996 whole rpm. Factory high-frequency range extends to 1,600 Hz. |
| Carrier | Request 16 kHz | 17.78 carrier periods per electrical cycle. Confirm 900 Hz closed-loop PMSM operation with 18 pole pairs, 0.8 mH phase inductance, current ripple and commutation delay. |
| Current | 15.5 A RMS continuous and 26.5 A RMS transient at catalogue limits | At 400 V AC and 16 kHz AX8540 gives 23.5 / 37.5 A RMS, peak up to 5 s. AX8525 gives only 14 / 23 A. Require the vendor's 230 V figures and motor-specific limits. |
| Power | Dedicated three-phase 230 V AC nominal, separate 24 V DC | Approximately 325 V DC unloaded. Confirm loaded link, line reactor, mains protection, earth leakage, cable, insulation and regenerative voltage with both vendors. Single-phase service cannot directly supply this unit. |
| Motor and load | 7 N·m planning duty, 14.2 N·m cold peak | Set motor protection independently of the larger drive. Peak duration limited by motor heating. Commission winding and flow shutdowns. 3,000 rpm is a proposed ceiling for qualified tooling only. |
| Braking | J = 0.18 kg·m² and 3,000 rpm | 8.88 kJ before losses. At 12 s constant deceleration, initial mechanical power 1.48 kW. One full-speed stop per 30 s averages 296 W. The internal 200 W rating alone cannot cover that conservative duty. |

[Beckhoff electrical data](https://infosys.beckhoff.com/content/1033/ax8000_ba/7920393611.html) lists a 10 Ω minimum external resistor and a 6 kW continuous limit on external braking power. Select an approved resistor and thermal switch from actual chopper threshold, pulse energy, duty and emergency stop study. Check clamping voltage at the selected low bus voltage against the motor limits before energising. The 400 V current table is a sizing comparison only. Keep the motor on its verified voltage class. Confirm installation space, ventilation, supply and procurement before cabinet release. Cabinet mass remains an allowance.

## Feedback and timing

Use two standard-temperature Renishaw RESOLUTE rotary **26-bit BiSS-C** heads matched to the same Ø255 RESA30 A scale. The [ring speed table](https://www.renishaw.com/resourcecentre/download/%28e35769e7ec5140a99f46be0f9595183f%29?userLanguage=en#page=9) gives 7,400 rpm for BiSS. The [encoder protocol](https://www.renishaw.com/resourcecentre/download/data-sheet-biss-c-mode-unidirectional-for-resolute-and-fortis-encoders--131419?userLanguage=en) permits up to 32,000 acquisitions per second. Check the exact ordered head and cable. At 3,000 rpm one 31.25 µs interval spans 0.5625° mechanically and 10.125° electrically. Measure latency and confirm drive compensation. The 4 kHz network period alone spans 81 electrical degrees.

* **−X, motor feedback** goes only to [AX85xx X11](https://infosys.beckhoff.com/content/1033/ax8000_ba/16881315979.html). The interface supports primary BiSS-C feedback. Its 5 V supply is limited to 250 mA. The [readhead power budget](https://www.renishaw.com/resourcecentre/download/%28e35769e7ec5140a99f46be0f9595183f%29?userLanguage=en#page=10) is up to 1.25 W, already 250 mA at 5 V. Require vendor confirmation of start-up and worst cable drop, remote sense and permitted power arrangement. Budget a separate regulated feed only through a vendor-approved interface with no backfeed.
* **+X, synchronisation** stays on EL5042 channel 1 alongside the spindle on channel 2. One master per head. Both positions share the ring and its mechanical failure modes. These measurements do not constitute independent safety channels.
* Set both gaps individually at 0.8 ±0.15 mm. Bolt the second stand to X−131, Y±28. Two Ø13 windows pass the Ø12 hose envelopes with only 0.5 radial clearance. Use straight tails through the stand at Z−82. The model reserves an OD10 rigid offset at X−147.5 up to Z−60 before the service loop. Verify the mitres, sealing, flow, chafe protection and full A travel with physical plumbing. The 180° offset is nominal. Calibrate polarity, commutation phase and machine zero separately. Check status and warning bits, CRC, sample staleness, multi-turn unwrapping and agreement across wrap, both directions and hot/cold cycles.
* Preserve intended C slot 10 and EL5042 slot 5 pending discovery. BiSS into X11 adds no terminal. Verify device identity, slave count, PDO mapping, 250 µs distributed clocks, CSP and CSV support and transitions, 3,600,000 command units per revolution, velocity units and torque base against actual ESI and traces. At 3,000 rpm a 26-bit count stream advances 3.36 billion counts/s. Keep single-turn feedback separate from scaled command counts. Validate wrap and following-error faults. The topology annotations leave hardware enable and commissioning unchanged.

## Face lock

The stationary body carries a hydraulic annular piston. Its dry lining rises against the extended integral steel skirt, keeping the RESA30 out of the clamp load path. Torque passes through the fitted shoulders into the housing and cradle. Z is relative to the table face, in mm.

| Feature | Design |
|---|---|
| Cylinder | Ø216 / Ø240 effective seal diameters, 8,595 mm² projected area, Ø256 housing. Radial pressure inlet on +Y at Z−68. |
| Sliding ring | Ø216.10 / Ø239.90 nominal guides. Provide matched dynamic seals, vents, drain and shield. Verify seal lands, thermal expansion, extrusion and bore finish before detail release. |
| Friction | Dry lining R111.5–116.5 against the skirt at Z−51. Released lining at Z−51.4. 0.40 running gap and 0.65 mechanical travel limit with two collars. |
| Guidance | Eight M4 custom shoulder studs on Ø248. Two opposing fitted shoulders transmit torque. Six relieved positions carry return spring stacks. Envelope height changes from 4 to 3.6 on application. |
| Operation | 12 bar analysis case, hydraulic apply and spring release. No holding credit after pressure loss. No dynamic braking. |

At 12 bar the gross force is 10.31 kN. Reserving 1 kN total for seals and six return stacks leaves **9.31 kN** contact force. Specify and test the spring curve for positive return at zero pressure over the complete tolerance range. Confirm the assumed maximum resistance. The contact area is 3,581 mm² and average pressure 2.60 MPa. Swept fluid volume to contact is 3.44 mL. The conservative holding estimate uses the inner lining radius.

| Assumed friction | Static capacity | Margin at 300 N × 130 mm |
|---|---:|---:|
| 0.10 dry | 103.9 N·m | 2.66× |
| 0.06 reduced | 62.3 N·m | 1.60× |
| 0.03 contaminated | 31.2 N·m | 0.80× |

Use 2× as a screening target. The 39 N·m load then requires at least 78 N·m. With μ = 0.10 the theoretical pressure threshold is 9.31 bar under the assumed resistance. Set actual limits only after tests. Do not depend on a pressure switch to detect slip. Prove dry friction, reversal, lining adhesion, wear, coolant exclusion and oil drainage.

At 104 N·m one Ø4 shoulder carrying all torque at R124 sees 839 N and approximately 67 MPa mean shear on the smooth shank. With a 2.25 mm effective cantilever the nominal bending stress is about 300 MPa. Verify fatigue, stud retention, bearing pressure, tapped wall and backlash. A 10 µm diametral fit can consume roughly 10.5 µm at the rim on reversal. Measure lost motion and use preloaded guidance if the machining tolerance requires it.

The single face reacts through the hub and bearing. At the [catalogue axial stiffness](NOSE.md) of 1,500 N/µm, the bearing alone could move **6.2 µm** under net load. The face, seats and joints add compliance. Qualify the combined axial cutting load, preload, plate distortion, optical tracking and Z datum after locking. No clamped stiffness increase is assumed in the machine model.

## Required machine sequence

1. Finish indexing under servo control. Verify standstill independently, inhibit concurrent C commands and ensure no turning or synchronisation is active.
2. Apply pressure while holding the requested angle. Require applied travel, valid pressure and angle agreement. Validate torque handover before enabling indexed cutting.
3. Monitor pressure, travel and angular slip while cutting. On disagreement or lost pressure, stop the cut through the validated machine safety response. Provide independent restraint where the risk assessment requires it.
4. Restore servo holding torque, vent and confirm low pressure and full retraction before allowing C motion. Turning, hobbing, skiving and simultaneous C interpolation require confirmed release. A timeout or contradictory feedback inhibits motion.

Reserve an apply valve, pressure measurement and separate applied and released sensing. Validate the independent safe stop and guarding before connecting the valve. Sensor mounting, seals, spring selection, pressure proof, final plumbing and safety integration are open. The CAD and browser study show packaging only.

Run `python scripts/mill_fit_check.py`, `python scripts/mill_tilt_check.py`, `node scripts/sim_tilt_test.js` and `node scripts/wasm_mill_clearance.js`. Driver paths and swept bodies are nominal. The browser study is independent of the simulated program and commands no hardware.
