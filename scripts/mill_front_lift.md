# Front-entry transport skid study

**Engineering concept only. Do not lift from this drawing.** The skid belongs to the 39-plate padT study, with the machine off its levelling feet. The simulator's current welded base uses different foot positions. Neither has a rated fork interface.

Run `python scripts/mill_front_lift.py` to generate the STEP envelope, structural mass list and static reaction sensitivities in build/front-lift. The CAD places two steel runners under the six existing reinforced foot locations. Transverse hollow members with 16 mm underside plates provide contact zones. Separate ground runners leave a 110 mm nominal fork opening. The existing foot holes are location references only. The attachment design, bearing areas, fabrication details and installation method are unresolved.

## Truck used for comparison

The [Toyota 8FD50N data sheet, page 5](https://toyota-material-handling.co.th/pdf/20240703_095332_Spec_8FDG35-80.pdf#page=5) lists 60 × 150 × 1220 mm forks. For the illustrated single-tyre V mast at 3000 mm maximum height, the table gives 5000 kg at 600 mm load centre, 4260 at 800 and 3970 at 900. The actual truck plate, mast, forks, tyres, attachments and rated operating conditions govern. No interpolation or clearance result here rates a lift.

The model assumes fork centres 500 mm apart and a face at Y −570. These are study inputs, not confirmed carriage settings. With 150 mm blades the nominal outside spread of 650 mm lies within the published 300 to 1160 mm range. Confirm achievable spacing on the actual carriage. The front of the base is Y −330. The enclosure reaches about −470 and the simulator panel assembly about −517. No carriage, mast or backrest sweep was checked. The rectangular fork envelope ends at Y 650, short of the tank starting at 715. The rear bearer ends at Y 490, so the final 160 mm of nominal length does not bear on the skid. Verify usable flat length, toe taper, heel radius, positioning, tilt, floor clearance and truck access. The envelope clears the nominal skid with ±20 mm lateral variation. That is not an operating tolerance.

## Gantry position and front access

For a front approach, negative machine Y brings the moving structure towards the fork face. The bridge, carriage, ram, spindle and Z motor account for 362.8 kg in this model. At X and Z zero, the following comparison uses fixed, level contacts and the same mass in every row.

| Gantry Y (mm) | Load centre (mm) | Front / rear static reaction (kN) | Front block body to rail end (mm) |
| ---: | ---: | ---: | ---: |
| +240 | 845.7 | 5.61 / 15.46 | 441.95 |
| 0 | 805.2 | 7.08 / 13.99 | 201.95 |
| -190 | 773.1 | 8.24 / 12.83 | 11.95 |
| -200 | 771.4 | 8.31 / 12.76 | 1.95 |

Carry Y -190 forward for transport fixture design. It retains 95% of the shift from zero while adding 10 mm at the front guide end. At full forward the nearest modelled moving steel reaches Y -304, behind the front of the base. Fixed panel and enclosure projections still govern the nominal front approach. This is a bounding coordinate comparison, not a collision test of the complete machine or truck. The guide gaps exclude accessories and overtravel. Verify positive transport restraint for both Y sides and the other axes without relying on rail ends or servo holding torque. No automatic parking move is specified.

## Outstanding design checks

At Y zero the structural model with full nominal fill plus the skid is about 2148 kg, at Y +235 or roughly 805 mm from the assumed fork face. This omits significant equipment and is not a transport weight. The nominal static calculation puts about 14.0 kN on the rear crossmember and 7.1 kN on the front. It assumes both contacts and no dynamics. Changing mass and position can change the balance substantially. The calculation does not establish lateral stability or acceptable steel stresses.

Obtain the actual shipping configuration, verified weight and three-dimensional centre of gravity with axes secured. Confirm the transport status of the conveyor, tank, cabinet, magazine, fluids, enclosure, operator stand and other accessories. The CAD omits these from the skid fit. A competent lifting engineer must verify the members, local wall bearing, attachments, welds, restraints, stability, handling method and test requirements before use. Review the [HSE lift truck guidance](https://www.hse.gov.uk/pubns/priced/l117.pdf) and [load handling guidance](https://www.osha.gov/etools/powered-industrial-trucks/operating-forklift/load-handling) with the operator.
