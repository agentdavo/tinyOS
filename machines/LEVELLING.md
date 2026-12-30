# Lower bed supports and levelling

Keep **three adjustable supports on each side**. Both designs have six Ø26 holes through the 20 mm bottom plate. No adjuster, locking arrangement, anchor, slab or foundation is specified by those holes. Do not use these coordinates as a floor drilling template.

## Access before closing the bed

Coordinates in mm from the table origin. The lower face is Z −600. The two longitudinal rows are 630 apart. Front to rear centres span 940.

| Station | X | Y | Nearest steel from axis, previous | Nearest steel from axis, revised |
|---|---:|---:|---:|---:|
| Front | ±315 | −285 | 30 | 30 |
| Middle | ±315 | 185 | 41 | 43 |
| Rear | ±315 | 655 | 30 | 30 |

These are nominal radial clearances inside the first 40 mm above the bottom plate, before welds or fill. A trial Ø40 insert would leave 10, 23 and 10 mm to bare steel respectively. Its strength, installation tools and weld access still need checking. The revised 12 mm lower wall ribs at Y 136, 397 and 608 leave 43 mm to the middle axis and 41 mm to the rear axis. The back wall limits rear access to 30 mm. Moving those end ribs to 160 and 632 would leave just 19 and 17 mm to the ribs.

The six Ø90 spring footprints clear the laser slots. The front and rear circles are tangent to the plate edges, leaving zero margin for centring or an edge break. Check the actual upper contact diameter of the selected foot. The middle and rear holes open into mineral-filled cavities. Reserve sealed insert pockets before filling or specify external bottom-mounted adjusters. Allow access to adjustment and locking from outside the closed bed.

## Load sharing

The revised static structural model weighs 1,624.5 kg with its horizontal centre of gravity at X 0.4, Y 237.6. The figures below are **vertical reactions in kN** for a rigid body with compression-only springs, at the nominal central pose. They exclude workholding, stock, covers, loaded magazine and other equipment omitted from the structural solve. They are unsuitable for selecting foot or anchor ratings.

| Case | Left front | Middle | Rear | Right front | Middle | Rear |
|---|---:|---:|---:|---:|---:|---:|
| All six level | 2.21 | 2.65 | 3.10 | 2.21 | 2.66 | 3.11 |
| Middle springs at 10% stiffness | 3.34 | 0.38 | 4.24 | 3.35 | 0.38 | 4.25 |
| Both middle feet 5 µm low | 3.53 | 0 | 4.43 | 3.54 | 0 | 4.44 |
| Corners alone | 3.53 | 0 | 4.43 | 3.54 | 0 | 4.44 |

The 5 µm offset illustrates sensitivity. The real contact threshold depends on the compliance of the bed, feet and floor. The frame solver distributes 1,000 N/µm over a Ø90 disk. The Ø26 bore removes 8.35% of its area, giving a nominal 916.54 N/µm per foot before mesh quadrature. The frame model allows tension and shear. The separate reaction screen uses the vertical component only, removing contacts that would pull down on the bed.

Tool and workpiece cutting forces form an internal pair. Applying one of those forces alone to the whole machine would misrepresent overturning. As a separate sensitivity, accelerating the Y assembly at 1 m/s² gives a 327 N·m inertial moment about the plate underside. With all feet level this transfers roughly 174 N per side between the front and rear. This calculation excludes dynamic amplification, actual mount height, sliding and flexible-bed redistribution under cutting.

## Before commissioning

1. Select the foot assembly and verify its contact area, access and load range against a complete mass and motion envelope. Have the restraint and slab checked for the specific site and loads.
2. Establish the plane with the corner supports. Bring the middle pair into load while checking twist along both Y rail seats. Measure or otherwise verify the reaction at each support. Equal screw turns do not establish equal loads.
3. Check alignment again after locking and after any anchoring. Repeat with the gantry at both travel extremes and the intended payload. Record twist, contact and any change in spindle-to-table geometry.

For examples of separate levelling and anchoring procedures see [Haas horizontal mill installation, pp. 14–16](https://service.haascnc.com/sites/default/files/horizontal_mill_installation_-_96-0284d.pdf#page=14) and [Haas anchor hardware](https://haascnc.com/service/troubleshooting-and-how-to/how-to/anchoring-instructions---ad0212.html). Their hardware, torques and limits are machine-specific.

## Reproduction

Run `python scripts/mill_levelling.py` for `DESIGN` with `bed_three=True`, `bed_web=15` and `bed_window=36`. Run `python scripts/mill_levelling.py --previous` for `PRE_BED` with four lower wall ribs per side. The script integrates the masses and first moments of the solids in `mill_structure.build`, checks contact geometry, and balances vertical force and both overturning moments. The previous structural mass was 1,626.9 kg.
