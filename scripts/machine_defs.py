# SPDX-License-Identifier: MIT OR Apache-2.0
"""Machine template definitions: kinematic chains + per-link meshes.

Read by scripts/gen_machines.py. Millimetres and degrees, Z up. Each mesh is
modelled in its own link's joint frame, so rotaries turn about their real
pivot and no mesh_off is needed.

Work-side axes (moving the part) have their dir negated per ISO 841 so the
tool pose in the work frame reads back the programmed position.

Link tuple: (name, type, parent, dir, off, (min, max), channel, motion_axis,
             mesh builder, note)
"""
from __future__ import annotations

from machine_mesh import Mesh, rot_x


def vmc_head(y_back: float) -> Mesh:
    """Z head; frame origin = spindle nose on the spindle axis."""
    m = Mesh()
    m.box(-230, 230, -190, y_back, 170, 770)   # head casting, rides on the column ways
    m.cyl("z", 0, 0, 115, 30, 170, 32)          # spindle cartridge
    m.cyl("z", 0, 0, 110, 770, 900, 32)         # spindle motor
    return m


def spindle_nose() -> Mesh:
    """Tool link; origin = gauge line on the nose, +Z into the spindle."""
    m = Mesh()
    m.cyl("z", 0, 0, 75, 0, 30, 32)     # nose ring
    m.cyl("z", 0, 0, 32, -45, 0, 24)    # tool holder
    m.cyl("z", 0, 0, 20, -65, -45, 24)  # collet nut
    return m


def mill3():
    def bed():
        m = Mesh()
        m.box(-600, 600, -650, 1150, -950, -340)
        for x in (-400, 340):
            m.box(x, x + 60, -600, 700, -340, -320)      # Y ways
        return m

    def saddle():
        m = Mesh()
        m.box(-460, 460, -60, 560, -320, -120)
        for y in (80, 360):
            m.box(-460, 460, y, y + 60, -120, -100)      # X ways
        return m

    def table():
        m = Mesh()
        m.box(-120, 920, -10, 510, -100, 0)             # 1040 x 520 table, top at z=0
        for y in (70, 250, 430):
            m.box(-120, 920, y - 9, y + 9, 0, 1)        # T-slot markings
        return m

    def column():
        m = Mesh()
        m.box(-360, 360, 650, 1150, -340, 1650)
        for x in (-260, 200):
            m.box(x, x + 60, 630, 650, -100, 1600)      # Z ways
        return m

    return {
        "file": "kinematic_mill3.tsv", "prefix": "mill3", "type": "Mill3Axis",
        "label": "Mill3Axis - vertical machining centre",
        "doc": [
            "3-axis vertical machining centre (C-frame, fixed column).",
            "Work side: bed -> Y saddle -> X table (work link). Tool side: bed ->",
            "column -> Z head -> spindle (tool link, gauge line). The table axes",
            "carry the part, so their dirs are negated (ISO 841): the tool pose in",
            "the table frame is (X, Y, 100 + Z), i.e. machine coordinates, with",
            "the table origin under the spindle at X = Y = 0 and the table top at z = 0.",
        ],
        "links": [
            ("base", "Fixed", "-1", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, bed, "bed casting with Y ways"),
            ("Y", "Linear", "base", (0, -1, 0), (0, 0, 0), (0, 500), 0, 1, saddle, "Y saddle with X ways"),
            ("X", "Linear", "Y", (-1, 0, 0), (0, 0, 0), (0, 800), 0, 0, table, "X table (work link)"),
            ("column", "Fixed", "base", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, column, "fixed column with Z ways"),
            ("Z", "Linear", "column", (0, 0, 1), (0, 0, 100), (0, 500), 0, 2, lambda: vmc_head(630),
             "Z head; origin = spindle nose, 100 mm above the table at Z=0"),
            ("spindle", "Fixed", "Z", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, spindle_nose, "tool link (gauge line)"),
        ],
    }


def mill5():
    pivot = (300, 250, -80)   # B axis in the X-carrier frame; the C face is 80 above it

    def bed():
        m = Mesh()
        m.box(-650, 650, -700, 1250, -1250, -640)
        for x in (-420, 360):
            m.box(x, x + 60, -650, 750, -640, -620)
        return m

    def saddle():
        m = Mesh()
        m.box(-500, 500, -140, 640, -620, -420)
        for y in (-20, 460):
            m.box(-500, 500, y, y + 60, -420, -400)
        return m

    def carrier():
        m = Mesh()
        m.box(-160, 760, -130, 630, -400, -330)            # carrier plate
        for y0, y1 in ((-110, -30), (530, 610)):           # front/rear B trunnion supports
            m.box(200, 400, y0, y1, -330, -20)
            m.cyl("y", pivot[0], pivot[2], 95, y0, y1, 32) # bearing housings on the B axis
        return m

    def cradle():
        m = Mesh()
        m.box(-200, 200, -230, 230, -70, 10)               # cradle floor (C sits on it)
        for y0, y1 in ((-290, -230), (230, 290)):
            m.box(-200, 200, y0, y1, -70, 60)              # front/rear cheeks
        for y0, y1 in ((-340, -290), (290, 340)):
            m.cyl("y", 0, 0, 70, y0, y1, 32)               # B trunnion shafts
        return m

    def rotary():
        m = Mesh()
        m.cyl("z", 0, 0, 180, -40, 0, 48)                  # table disc, face at z=0
        m.cyl("z", 0, 0, 140, -70, -40, 32)                # bearing / motor housing
        m.box(-170, 170, -8, 8, 0, 1)                      # T-slot cross
        m.box(-8, 8, -170, 170, 0, 1)
        m.box(150, 175, -15, 15, 0, 6)                     # index mark on +X (shows C)
        return m

    def column():
        m = Mesh()
        m.box(-380, 380, 700, 1200, -640, 1700)
        for x in (-270, 210):
            m.box(x, x + 60, 680, 700, -200, 1650)
        return m

    return {
        "file": "kinematic_mill5.tsv", "prefix": "mill5", "type": "Mill5Axis",
        "label": "Mill5Axis - trunnion table (B/C)",
        "doc": [
            "5-axis trunnion machine (X Y Z B C): B tilts the trunnion cradle about Y,",
            "C rotates the table about Z.",
            "Work side: bed -> Y saddle -> X carrier -> B cradle -> C table (work",
            "link, origin = centre of the table face). Tool side: bed -> column ->",
            "Z head -> spindle. Every work-side axis is negated (ISO 841), so the",
            "tool pose in the C frame is the programmed position and tool axis.",
            "The B pivot sits 80 mm below the C face; at B = C = 0 with X and Y at",
            "mid travel the table centre is under the spindle at z = 0.",
        ],
        "links": [
            ("base", "Fixed", "-1", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, bed, "bed casting with Y ways"),
            ("Y", "Linear", "base", (0, -1, 0), (0, 0, 0), (0, 500), 0, 1, saddle, "Y saddle with X ways"),
            ("X", "Linear", "Y", (-1, 0, 0), (0, 0, 0), (0, 600), 0, 0, carrier, "X carrier with B trunnion supports"),
            ("B", "Rotary", "X", (0, -1, 0), pivot, (-110, 110), 0, 3, cradle, "B tilting trunnion cradle; origin on tilt axis"),
            ("C", "Rotary", "B", (0, 0, -1), (0, 0, 80), (0, 360), 0, 4, rotary, "C rotary table (work link)"),
            ("column", "Fixed", "base", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, column, "fixed column with Z ways"),
            ("Z", "Linear", "column", (0, 0, 1), (0, 0, 200), (0, 500), 0, 2, lambda: vmc_head(680),
             "Z head; origin = spindle nose, 200 mm above the C face at Z=0"),
            ("spindle", "Fixed", "Z", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, spindle_nose, "tool link (gauge line)"),
        ],
    }


def millturn():
    def bed():
        m = Mesh()
        m.box(-900, 1250, -450, 900, -950, -420)
        for y in (520, 780):
            m.box(-900, 1250, y, y + 60, -420, -400)      # carriage ways (behind the spindle)
        return m

    def headstock():
        m = Mesh()
        m.box(-760, -130, -330, 330, -420, 330)
        m.cyl("x", 0, 0, 175, -130, -60, 48)               # spindle nose
        return m

    def chuck():
        m = Mesh()
        m.cyl("x", 0, 0, 160, -60, 0, 48)                  # chuck body, face at x=0
        for k in range(3):                                 # three jaws
            m.box(0, 45, -20, 20, 55, 135, xf=rot_x(90 + 120 * k))
        return m

    def tailstock():
        m = Mesh()
        m.box(1000, 1250, -230, 230, -420, 160)
        m.cyl("x", 0, 0, 50, 860, 1000, 32)                # quill
        m.cyl("x", 0, 0, 20, 830, 860, 16)                 # live centre
        return m

    def carriage():
        m = Mesh()
        m.box(-260, 260, 500, 860, -400, -250)             # saddle on the bed ways
        m.box(-220, 220, 560, 860, -250, 950)              # column
        for x in (-190, 140):
            m.box(x, x + 50, 540, 560, -150, 900)          # X ways
        return m

    def xslide():
        m = Mesh()
        m.box(-230, 230, 480, 540, 100, 560)               # X slide
        m.box(-170, 170, 380, 480, 250, 470)               # Y ram guide
        return m

    def ram():
        m = Mesh()
        m.box(-150, 150, 100, 560, 260, 460)               # Y ram carrying the B head
        return m

    def bhead():
        m = Mesh()
        m.cyl("y", 0, 0, 125, -130, 130, 32)               # B pivot housing
        m.box(-100, 100, -100, 100, -230, 0)               # milling head down to the nose
        return m

    def mt_spindle():
        m = Mesh()
        m.cyl("z", 0, 0, 70, 0, 20, 32)
        m.cyl("z", 0, 0, 30, -50, 0, 24)
        m.cyl("z", 0, 0, 18, -70, -50, 24)
        return m

    return {
        "file": "kinematic_millturn.tsv", "prefix": "millturn", "type": "MillTurn2Channel",
        "label": "MillTurn2Channel - lathe with B-axis milling head",
        "doc": [
            "Mill-turn: horizontal lathe (spindle axis = world X, chuck face at x = 0)",
            "with a B-axis milling head. Lathe axes: Z along the spindle (world +X),",
            "X radial (world +Z; X = tool-tip radius at B = 0), Y = Z x X (world -Y).",
            "Work side: bed -> headstock -> C chuck (work link, motion axis 16 =",
            "main spindle, negated per ISO 841). Tool side: bed -> Z carriage -> X",
            "slide -> Y ram -> B head (motion axis 17, tilts about lathe Y) ->",
            "spindle. The tailstock is fixed dressing. Channel 1 carries C and B,",
            "matching the servo bindings in devices/embedded_topology.tsv.",
        ],
        "links": [
            ("base", "Fixed", "-1", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, bed, "bed with carriage ways"),
            ("headstock", "Fixed", "base", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, headstock, "headstock"),
            ("C", "Rotary", "headstock", (-1, 0, 0), (0, 0, 0), (0, 360), 1, 16, chuck,
             "C main spindle / chuck (work link); origin = chuck face centre"),
            ("tailstock", "Fixed", "base", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, tailstock, "tailstock (fixed)"),
            ("Z", "Linear", "base", (1, 0, 0), (0, 0, 0), (0, 800), 0, 2, carriage, "Z carriage and column"),
            ("X", "Linear", "Z", (0, 0, 1), (0, 0, 0), (-50, 350), 0, 0, xslide, "X slide (radial)"),
            ("Y", "Linear", "X", (0, -1, 0), (0, 0, 0), (-150, 150), 0, 1, ram, "Y ram"),
            ("B", "Rotary", "Y", (0, -1, 0), (0, 0, 250), (-120, 120), 1, 17, bhead,
             "B milling head; origin on the tilt axis, 250 mm above the nose"),
            ("spindle", "Fixed", "B", (0, 0, 0), (0, 0, -250), (0, 0), 1, -1, mt_spindle,
             "tool link (gauge line), at the tool-tip radius X when B=0"),
        ],
    }


def default_5axis():
    """Original portal-gantry 5-axis B/C trunnion machining centre (STL mesh set).

    World origin = centre of the C rotary platter top face at home (all axes 0).
    Axes: X Y Z B C — B tilts the trunnion cradle about Y, C rotates the platter about Z.
    Work side: base -> Y saddle -> B tilting cradle -> C rotary platter (work link).
    Tool side: base -> portal gantry -> X cross-slide -> Z ram -> spindle (tool link).
    All work-side axes are negated per ISO 841 so the tool pose in the C frame
    reads back the programmed workpiece coordinates and tool-axis vector.
    """
    b_pivot_z = -90.0  # B-axis tilt centreline sits 90 mm below the C platter face

    def bed():
        m = Mesh()
        m.box(-920, 920, -760, 740, -820, -460)               # heavy cast-iron bed
        m.box(-880, 880, -800, -760, -780, -520)              # front chip-guard apron
        for x0, x1 in ((-880, -700), (700, 880)):
            for y0, y1 in ((-720, -560), (540, 700)):
                m.box(x0, x1, y0, y1, -870, -820)             # 4 levelling feet pads
        for x in (-450, 390):
            m.box(x, x + 60, -680, 620, -460, -430)           # twin Y linear guideways
        return m

    def gantry():
        m = Mesh()
        for x0, x1 in ((-920, -640), (640, 920)):
            m.box(x0, x1, 140, 700, -460, 1220)               # twin portal columns
            m.box(x0 + 30, x1 - 30, 560, 740, -460, 860)      # rear stiffener buttresses
        m.box(-920, 920, 200, 680, 860, 1220)                 # upper portal bridge beam
        m.box(-640, 640, 220, 640, 1220, 1280)                # top cable-tray crown
        for z0, z1 in ((890, 930), (1120, 1160)):
            m.box(-840, 840, 170, 200, z0, z1)                # twin front X linear rails
        return m

    def y_saddle():
        m = Mesh()
        m.box(-480, 480, -440, 440, -430, -340)               # Y carriage saddle plate
        for x in (-460, 380):
            for y in (-370, 270):
                m.box(x, x + 80, y, y + 100, -440, -410)      # 4 Y-rail runner blocks
        for y0, y1 in ((-420, -330), (330, 420)):
            m.box(-170, 170, y0, y1, -340, 15)                # front/rear B trunnion pedestals
            m.cyl("y", 0, b_pivot_z, 104, y0 - 5, y1 + 5, 32) # B-axis bearing journals
        m.cyl("y", 0, b_pivot_z, 120, 420, 505, 32)           # rear direct-drive B motor
        m.cyl("y", 0, b_pivot_z, 84, -465, -420, 24)          # front rotary brake/encoder cap
        return m

    def b_cradle():
        m = Mesh()
        m.box(-225, 225, -260, 260, -110, -20)                # reinforced U-cradle bridge
        for y0, y1 in ((-325, -260), (260, 325)):
            m.box(-205, 205, y0, y1, -110, 75)                # front/rear trunnion cheeks
            m.cyl("y", 0, 0, 68, y0 - 25 if y0 < 0 else y1,
                  y0 if y0 < 0 else y1 + 25, 28)              # B-axis trunnion drive shafts
        m.cyl("z", 0, 0, 205, -20, 15, 36)                    # rotary bearing housing seat
        return m

    def c_table():
        m = Mesh()
        m.cyl("z", 0, 0, 220, -45, 0, 48)                     # Ø440 mm precision platter
        m.cyl("z", 0, 0, 175, -75, -45, 32)                   # C-axis drive collar
        m.box(-205, 205, -9, 9, 0, 2)                         # primary X T-slot rib
        m.box(-9, 9, -205, 205, 0, 2)                         # primary Y T-slot rib
        m.cyl("z", 0, 0, 40, 0, 3, 24)                        # centre locating bore ring
        m.box(172, 214, -18, 18, 0, 8)                        # +X angular index key
        return m

    def x_slide():
        m = Mesh()
        m.box(-230, 230, 90, 170, 820, 1240)                  # cross-slide saddle
        for x in (-210, 130):
            for z in (875, 1105):
                m.box(x, x + 80, 155, 195, z, z + 70)         # 4 X-rail runner blocks
        m.box(-190, 190, 90, 150, 580, 820)                   # lower Z-way shroud
        for x in (-155, 125):
            m.box(x, x + 30, 65, 90, 600, 1210)               # twin vertical Z rails
        return m

    def z_ram():
        m = Mesh()
        m.box(-155, 155, -135, 65, 140, 840)                  # Z-ram headstock casting
        for x in (-165, 115):
            for z in (280, 680):
                m.box(x, x + 50, 50, 80, z, z + 90)           # 4 Z-rail runner blocks
        m.cyl("z", 0, 0, 108, 840, 1020, 32)                  # top direct-drive spindle motor
        m.cyl("z", 0, 0, 104, 48, 140, 32)                    # main spindle cartridge
        m.cyl("z", 0, 0, 82, 0, 48, 32)                       # stepped nose flange
        return m

    def spindle():
        m = Mesh()
        m.cyl("z", 0, 0, 64, 0, 22, 32)                       # spindle nose collar
        m.cyl("z", 0, 0, 34, -22, 0, 24)                      # HSK-A63 holder flange
        m.cyl("z", 0, 0, 22, -68, -22, 24)                    # tool-holder shank
        m.cyl("z", 0, 0, 15, -88, -68, 20)                    # collet nut
        m.cyl("z", 0, 0, 8, -125, -88, 16)                    # solid carbide endmill
        return m

    return {
        "file": "kinematic_default_5axis.tsv", "prefix": "default-5axis", "type": "Default5Axis",
        "format": "stl",
        "label": "Default5Axis - portal B/C trunnion 5-axis (STL meshes)",
        "doc": [
            "Default 5-axis portal-gantry machining centre (X Y Z B C trunnion table).",
            "B tilts the trunnion cradle about Y; C rotates the platter about Z.",
            "Work side: base -> Y saddle -> B tilting cradle -> C rotary platter (work link,",
            "origin = centre of the C table top face). Tool side: base -> portal gantry ->",
            "X cross-slide -> Z ram -> spindle (tool link, gauge line). All work-side axes",
            "are negated per ISO 841 so the tool pose in the C frame matches programmed",
            "workpiece coordinates. The B pivot sits 90 mm below the C table face; at",
            "home (all axes 0) the spindle gauge line is 220 mm above the table centre.",
        ],
        "links": [
            ("base", "Fixed", "-1", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, bed, "portal cast-iron bed with Y ways"),
            ("gantry", "Fixed", "base", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, gantry, "twin-column portal bridge with X ways"),
            ("Y", "Linear", "base", (0, -1, 0), (0, 0, 0), (-260, 260), 0, 1, y_saddle, "Y trunnion saddle carriage"),
            ("B", "Rotary", "Y", (0, -1, 0), (0, 0, b_pivot_z), (-110, 110), 0, 3, b_cradle, "B tilting trunnion cradle (origin on tilt axis)"),
            ("C", "Rotary", "B", (0, 0, -1), (0, 0, -b_pivot_z), (0, 360), 0, 4, c_table, "C rotary platter (work link, face at z=0)"),
            ("X", "Linear", "gantry", (1, 0, 0), (0, 0, 0), (-350, 350), 0, 0, x_slide, "X cross-slide saddle with Z ways"),
            ("Z", "Linear", "X", (0, 0, 1), (0, 0, 220), (0, 450), 0, 2, z_ram, "Z ram headstock; origin = spindle gauge line"),
            ("spindle", "Fixed", "Z", (0, 0, 0), (0, 0, 0), (0, 0), 0, -1, spindle, "tool link (HSK-A63 nose + cutter)"),
        ],
    }


MACHINES = [mill3, mill5, millturn]
STL_MACHINES = [default_5axis]
