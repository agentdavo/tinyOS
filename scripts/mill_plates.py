# SPDX-License-Identifier: MIT OR Apache-2.0
"""The frame of the browser machine as laser-cut plates, folded sheet and sections.

Every piece is an OCCT solid with a flat pattern. scripts/mill_structure.py welds them
together for the stress model, the simulator and the parts page. Millimetres; X right,
Y away from the operator, Z up; zero is the middle of the table face.
"""
import math

import mill_arm as swing
import mill_pots as pots
from netgen.occ import Axes, Box, Cone, Cylinder, Pnt, Vec, WorkPlane, X, Y, Z, gp_Ax2

WALL, HALF, PIVOT = 250.0, 388.0, 25.0
TOP = 334.0                                            # top of the side walls, where the Y rails lie
# The side walls are weldments of their own, bolted to the base in the plane on which the
# tilting table's housings stand: the base is milled there in one go, the walls on both ends.
JOINT, CENTRE = -90.0, 231.0                           # that plane; inside of the plates at the sides of the floor
PITS, BOLT_X = (160.0, 287.0, 397.0, 507.0, 632.0), (291.0, 351.0)      # middles of the five pockets of a wall
BOLT_Y = tuple(y + k for y in PITS for k in (-24.0, 24.0))             # four M12 in each: twenty for a wall
WALL_RIBS = (226.0, 336.0, 446.0, 556.0)               # above and below the joint
PIN_X, PIN_Y, POCKET = 321.0, (160.0, 632.0), 45.0     # pins of 12 mm; roof of the pockets

# Linear guide of Z: THK SPS20LR, a caged ball guide with eight rows, as stiff to the side as
# downwards. Sizes from THK's tables (catalogue 362E): height, width, length over the end
# plates and of the steel block; rail; pitch of its bolts.
LM = {"M": 28.0, "W": 60.0, "L": 150.5, "L1": 131.5, "H3": 4.0, "W1": 30.0, "M1": 16.0, "F": 30.0, "G": 15.0, "B": 40.0, "C": 90.0, "C1": 30.0, "D2": 11.0, "H": 9.0}
# Half of the rail's cross section from its middle, (across, up): the eight ball grooves.
# Drawn after the catalogue's picture; THK gives no sizes for it.
LM_RAIL = [(15, 0), (15, 4.4), (13.4, 6.2), (13.2, 7.4), (14.0, 8.2), (13.3, 9.1), (14.4, 10.0), (13.8, 10.9), (14.8, 11.9), (14.7, 13.0),
           (13.5, 13.7), (12.5, 13.4), (12.0, 14.4), (10.9, 14.1), (10.1, 15.3), (8.6, 16)]
# X and Y: SPS25LR, sizes from the table of catalogue 362-3E.
LY = {"M": 31.0, "W": 72.0, "L": 180.1, "L1": 158.1, "H3": 4.5, "W1": 35.0, "M1": 18.2, "F": 40.0, "G": 20.0, "B": 47.0, "C": 120.0, "C1": 40.0, "D2": 14.0, "H": 12.0}
LY_RAIL = [(round(x * LY["W1"] / LM["W1"], 2), round(z * LY["M1"] / LM["M1"], 2)) for x, z in LM_RAIL]
# Where they are: the middle of a rail across, its ends, and the middles of its blocks. The
# blocks stay on the rails over the whole travel, or they would lose their balls.
# On Y the blocks are flush with the inside of the walls, as far in as the arm that swaps the
# tools lets them. The rest of the wall's top belongs to the screw, its bearings and its motor.
Y_RAIL, Y_ENDS, Y_BLOCKS = 286.0, (-150.0, 690.0), (142.0, 344.0)
Y_BOLTS = [(x, y + v) for x in (-LY["B"] / 2, LY["B"] / 2) for y in Y_BLOCKS for v in (-60.0, -20.0, 20.0, 60.0)]      # M8, from the middle of the rail
Y_SCREW, Y_HIGH, Y_THREAD = 373.0, 378.0, (-20.0, 507.0)    # middle of the Y screws, their height, their thread
FLANGE_BOLTS = [(s*x,y) for s in (-1,1) for x,y in
                [(68,-46),(68,-16),(68,16),(68,44),(42,52),(32,-68)]]
Y_NUT = (211.0, 231.0)                                 # the plate that holds the nut, under the front of the bridge
# Servo ends of the three screws, from the end of the thread: the fixed bearing at SEAT, its
# locknut, a coupling (Z has a brake before it) and the motor's face at MOTOR. The other end
# floats: a 6002 (15 x 32 x 9), tight on the screw and free to slide in its housing.
# X and Y: screws of 32 mm, 28.8 at the root of the thread. ZKLN2052, 20 x 52 x 28, 650 N/um
# along the screw and 140 Nm/mrad, in a bore and clamped by a cover. Z: 20 mm, 16.8 at the
# root. ZKLF1560, 15 x 60 x 25, 400 N/um and 65 Nm/mrad, screwed to a face. Both are double
# rows at 60 degrees that take push and pull alone. FIXED: radius and width of the bearing,
# of its locknut, and of the end of the screw in them.
# The motors of X and Y are Teknic's CPM-ECHP-3436J: NEMA 34, 86.9 square, 122.2 long, a pilot
# of 73.03, four holes on 69.84 and a shaft of 12.7 that is 31.75 long. The coupling sits
# on the front half of that shaft: it begins COUPLING before the motor's face. So the Y screws
# stand far enough out for the motor to clear the blocks and the feet that run past it, and the
# motor of X stands beyond the end of the way of its blocks.
SEAT, MOTOR = {"x": 4.0, "y": 4.0, "z": 40.0}, {"x": 106.0, "y": 100.0, "z": 162.0}
COUPLING = {"x": 47.0, "y": 47.0, "z": 37.0}
SERVO = {"half": 43.43, "long": 122.2, "pilot": 36.55, "holes": 34.92, "plug": 65.2, "shaft": (6.35, 31.7)}      # `plug`: the connectors, from the middle
# Z has the CPM-ECHP-2346F, NEMA 23: the ram and its rails pass 9 mm in front of it, where one of
# NEMA 34 would be in their way. Its brake, a mayr ROBA-stop-M of size 2, sits on the screw itself,
# so the head stays up if the coupling lets go. It is measured from the end of the thread.
SERVO_Z = {"half": 29.55, "long": 148.2, "pilot": 19.1, "holes": 23.57, "plug": 54.9, "shaft": (4.76, 20.6)}
BRAKE = {"from": 84.0, "long": 39.0, "r": 38.0}
SCREW = {"x": 32.0, "y": 32.0, "z": 20.0}
FIXED = {"x": (26.0, 28.0, 19.0, 20.0, 10.0), "y": (26.0, 28.0, 19.0, 20.0, 10.0), "z": (30.0, 25.0, 15.0, 18.0, 7.5)}
# Nut of a 32 x 5 screw to DIN 69051: body 50, flange 80 with flats of 62, six M8 on 65.
# On X it sits in the gap between the two blocks of a rail; X_NUT is the front of its flange.
X_NUT = -6.0
X_SCREW, X_THREAD = (172.0, 546.0), (-250.0, 278.0)    # y and z of the X screw, its thread
Z_SCREW, Z_THREAD = 101.0, (516.0, 976.0)              # y of the Z screw, its thread
Z_ENDS, Z_LOW, RAM_TOP = (166.0, 856.0), 569.0, 860.0
Z_IN = 16.0                                            # the middle of a Z rail from the side of the ram
STEEL = 7.85e-6                                        # kg/mm3
SLOPE = math.radians(35)
CARTRIDGE = 53.0                                       # radius of the spindle
# The chip conveyor lies in a tunnel through the base: half its width and its ceiling.
# LIP: where the floor ends and lets the chips fall on it, behind the front plate.
TUNNEL, CEILING, LIP = 134.0, -424.0, -190.0
# The tilting table. BED: half the channel it swings in, in front of the side walls. ARM_OUT:
# half the cradle, the widest that turns between them. The bearing blocks stand outside of that,
# under the overhang of the walls, one on each side.
BED, ARM_OUT, TABLE = 244.0, 228.0, 130.0
# Replaceable trunnion cartridges. All axial dimensions measured from X=0.
A_LEFT, A_RIGHT = (-385., -290.), (290., 385.)
A_NECK, A_FLANGE = (80., 228., 240.), (68., 248.)
A_FEET = [(x,y) for x in (309,366) for y in (-49,49)]
C_R = 105.0                                            # housing of the motor of C
# Slides of the bed: half the width they leave, how far back they begin, how steeply they
# rise to the side; and how steeply those over the ledges fall to the middle.
SLIDE, SLIDE_IN = (117.0, 60.0, 0.9), 0.10
KNEE = -86.0                                           # below the A axis, under the flange: from here the arms get narrower, clear of the bed


def fall(y):
    """The floor between the walls: swarf runs to the front and falls on the conveyor; the table clears it."""
    return PIVOT - 235 / math.cos(SLOPE) + y * math.tan(SLOPE)


def neck(side, top):
    """The chamfer between an arm of the cradle and its flange; `top`: where the arm ends."""
    r, x0, x1 = A_NECK
    cone = Cone(gp_Ax2(Pnt(side * x0, 0, PIVOT), side * X), r, A_FLANGE[0], x1 - x0, 2 * math.pi)
    # On top it rises from the edge of the arm.
    return cone - poly([(side * x, z) for x, z in ((x0 - 1, top), (x0, top), (x1, PIVOT + A_FLANGE[0]), (x1, 200), (x0 - 1, 200))], "y", -100, 200)


def box(x0, y0, z0, x1, y1, z1):
    return Box(Pnt(x0, y0, z0), Pnt(x1, y1, z1))


def poly(points, axis, start, depth):
    """A prism along X from (y, z) points, along Y from (x, z), along Z from (x, y)."""
    turn = sum(p[0] * q[1] - q[0] * p[1] for p, q in zip(points, points[1:] + points[:1]))
    if turn < 0:                                       # clockwise would give a solid inside out
        points = points[::-1]
    if axis == "x":
        wp = WorkPlane(Axes((start, 0, 0), n=X, h=Y))
    elif axis == "y":
        wp = WorkPlane(Axes((0, start + depth, 0), n=-Y, h=X))
    else:
        wp = WorkPlane(Axes((0, 0, start), n=Z, h=X))
    wp.MoveTo(*points[0])
    for p in points[1:]:
        wp.LineTo(*p)
    return wp.Close().Face().Extrude(depth)


def rod(axis, at, r, a, b):
    """A cylinder along X, Y or Z from a to b; `at`: its other two coordinates."""
    start = {"x": (a, at[0], at[1]), "y": (at[0], a, at[1]), "z": (at[0], at[1], a)}[axis]
    return Cylinder(Pnt(*start), {"x": X, "y": Y, "z": Z}[axis], r=r, h=b - a)


class Piece:
    """kind: plate, sheet, section, milled or turned. `flat`: outline and round holes to cut."""

    def __init__(self, part, name, kind, t, solid, flat, holes=(), folds=(), note="", stock="", frame=None, at0=0.0, windows=()):
        self.part, self.name, self.kind, self.t, self.solid = part, name, kind, t, solid
        self.flat, self.holes, self.folds, self.note, self.stock = flat, list(holes), list(folds), note, stock
        self.frame, self.at0 = frame, at0              # origin and directions of the flat pattern in the machine
        self.slots, self.bores = [], []                # outlines cut inside it; holes bored after welding
        self.density = STEEL
        self.unit_mass = None
        self.windows = [list(w) for w in windows]      # large openings, as outlines

    def size(self):
        u, v = [p[0] for p in self.flat], [p[1] for p in self.flat]
        return tuple(sorted((max(u) - min(u), max(v) - min(v)), reverse=True))

    def kg(self):
        return self.solid.mass * self.density if self.unit_mass is None else self.unit_mass


class Shop:
    def __init__(self, holes=True, joints=False):
        self.pieces, self.cut = [], holes
        self.gap = 1 if joints else 0                  # bevelled corners: 1 leaves the groove for the weld, 0 is welded

    def plate(self, part, name, t, axis, at, outline, holes=(), note="", windows=()):
        """A flat plate square to an axis, from `at` to at + t."""
        solid = poly(list(outline), axis, at, t)
        for u, v, r in holes if self.cut else ():
            solid -= rod(axis, (u, v), r, at - 1, at + t + 1)
        for w in windows:
            solid -= poly(list(w), axis, at - 1, t + 2)
        at3 = {"x": ((at, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0)), "y": ((0, at, 0), (1, 0, 0), (0, 0, 1), (0, 1, 0)), "z": ((0, 0, at), (1, 0, 0), (0, 1, 0), (0, 0, 1))}
        self.pieces.append(Piece(part, name, "plate", t, solid, list(outline), holes, note=note, frame=at3[axis], at0=at, windows=windows))

    def rect(self, part, name, t, axis, at, u0, v0, u1, v1, holes=(), note=""):
        self.plate(part, name, t, axis, at, [(u0, v0), (u1, v0), (u1, v1), (u0, v1)], holes, note)

    def slant(self, part, name, t, axis, p, q, a, b, note=""):
        """A flat plate that runs along `axis` from a to b and stands at an angle: its
        outer face goes from p to q, and it is thick to the right of that direction."""
        l = math.hypot(q[0] - p[0], q[1] - p[1])
        n = ((q[1] - p[1]) / l * t, -(q[0] - p[0]) / l * t)
        solid = poly([p, q, (q[0] + n[0], q[1] + n[1]), (p[0] + n[0], p[1] + n[1])], axis, a, b - a)
        lift = (lambda along, g: (along, *g)) if axis == "x" else (lambda along, g: (g[0], along, g[1]))
        frame = lift(a, p), lift(1, (0, 0)), lift(0, ((q[0] - p[0]) / l, (q[1] - p[1]) / l)), lift(0, (n[0] / t, n[1] / t))
        self.pieces.append(Piece(part, name, "plate", t, solid, [(0, 0), (b - a, 0), (b - a, l), (0, l)], note=note, frame=frame))

    def facet(self, part, name, t, points, note=""):
        """A flat sheet with its upper side through these points of the machine, in one plane."""
        p = [tuple(map(float, q)) for q in points]
        sub, cross = lambda a, b: tuple(x - y for x, y in zip(a, b)), lambda a, b: (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
        unit = lambda a: tuple(x / math.sqrt(sum(y * y for y in a)) for x in a)
        u, n = unit(sub(p[1], p[0])), unit(cross(sub(p[1], p[0]), sub(p[2], p[0])))
        if n[2] < 0:
            n = tuple(-x for x in n)
        v = cross(n, u)
        flat = [tuple(sum(a * b for a, b in zip(sub(q, p[0]), w)) for w in (u, v)) for q in p]
        if max(abs(sum(a * b for a, b in zip(sub(q, p[0]), n))) for q in p) > 0.01:
            raise ValueError(f"{name} is not flat")
        if sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(flat, flat[1:] + flat[:1])) < 0:
            flat, p = flat[::-1], p[::-1]
        o = tuple(points[0][i] - n[i] * t for i in range(3))
        wp = WorkPlane(Axes(Pnt(*o), n=Vec(*n), h=Vec(*u))).MoveTo(*flat[0])
        for q in flat[1:]:
            wp.LineTo(*q)
        self.pieces.append(Piece(part, name, "plate", t, wp.Close().Face().Extrude(t), flat, note=note, frame=(o, u, v, n)))

    def fold(self, part, name, t, axis, line, a, b, radius=None, note=""):
        """Sheet folded along `axis`: `line` is the middle of its thickness. The flat
        length takes the neutral line at 0.42 of the thickness, as is usual for r = t."""
        r = radius or t
        mid, flat, folds = [line[0]], 0.0, []
        for i in range(1, len(line)):
            p, q = line[i - 1], line[i]
            l = math.hypot(q[0] - p[0], q[1] - p[1])
            u = ((q[0] - p[0]) / l, (q[1] - p[1]) / l)
            if i + 1 == len(line):
                mid.append(q)
                flat += math.dist(mid[-2], q)
                break
            s = line[i + 1]
            m = math.hypot(s[0] - q[0], s[1] - q[1])
            w = ((s[0] - q[0]) / m, (s[1] - q[1]) / m)
            turn = math.atan2(u[0] * w[1] - u[1] * w[0], u[0] * w[0] + u[1] * w[1])
            R = r + t / 2
            back = R * math.tan(abs(turn) / 2)
            p0 = (q[0] - u[0] * back, q[1] - u[1] * back)
            flat += math.dist(mid[-1], p0)
            side = 1 if turn > 0 else -1
            c = (p0[0] - u[1] * R * side, p0[1] + u[0] * R * side)
            a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
            mid += [(c[0] + R * math.cos(a0 + turn * k / 6), c[1] + R * math.sin(a0 + turn * k / 6)) for k in range(7)]
            allowance = abs(turn) * (r + 0.42 * t)
            folds.append((flat + allowance / 2, round(math.degrees(turn))))
            flat += allowance
        edge = []
        for sign in (1, -1):
            row = []
            for i, p in enumerate(mid):
                d = [(q[0] - o[0], q[1] - o[1]) for o, q in ((mid[max(0, i - 1)], p), (p, mid[min(len(mid) - 1, i + 1)])) if math.dist(o, q) > 1e-9]
                d = [(x / math.hypot(x, y), y / math.hypot(x, y)) for x, y in d]
                x, y = sum(q[0] for q in d) / len(d), sum(q[1] for q in d) / len(d)
                k = t / 2 * sign / (x * x + y * y)     # mitred, so that the thickness stays
                row.append((p[0] - y * k, p[1] + x * k))
            edge += row if sign > 0 else row[::-1]
        solid = poly(edge, axis, a, b - a)
        self.pieces.append(Piece(part, name, "sheet", t, solid, [(0, 0), (b - a, 0), (b - a, flat), (0, flat)], folds=folds, note=note or f"inner radius {r:g}"))

    def rubber(self, name, axis, points, a, b, stock, note=""):
        """A seal of the enclosure, bought by the metre; its cross section along an axis."""
        self.pieces.append(Piece("cabin seals", name, "bought", 0, poly(points, axis, a, b - a), [(0, 0), (1, 0), (1, 1), (0, 1)], stock=f"EPDM, {stock}, {b - a:g} long", note=note))

    def section(self, part, name, axis, a, b, u0, v0, u1, v1, wall):
        """A square or rectangular hollow section along an axis."""
        rect = lambda e: [(u0 + e, v0 + e), (u1 - e, v0 + e), (u1 - e, v1 - e), (u0 + e, v1 - e)]
        solid = poly(rect(0), axis, a, b - a) - poly(rect(wall), axis, a - 1, b - a + 2)
        big, small = sorted((u1 - u0, v1 - v0), reverse=True)
        self.pieces.append(Piece(part, name, "section", wall, solid, [(0, 0), (b - a, 0), (b - a, big), (0, big)], stock=f"{big:g} x {small:g} x {wall:g}"))

    def milled(self, part, name, axis, a, b, points, note=""):
        """A bar milled all over; its cross section along an axis."""
        solid = poly(points, axis, a, b - a)
        u, v = [p[0] for p in points], [p[1] for p in points]
        big, small = sorted((max(u) - min(u), max(v) - min(v)), reverse=True)
        self.pieces.append(Piece(part, name, "milled", b - a, solid, [(0, 0), (big, 0), (big, small), (0, small)], stock=f"bar {big:g} x {small:g}", note=note))

    def turned(self, part, name, axis, at, r, a, b, bore=0.0, note=""):
        solid = rod(axis, at, r, a, b)
        if bore:
            solid -= rod(axis, at, bore, a - 1, b + 1)
        self.pieces.append(Piece(part, name, "turned", b - a, solid, [(0, 0), (2 * r, 0), (2 * r, 2 * r), (0, 2 * r)],
                                 stock=f"round {2 * r:g}" + (f", bore {2 * bore:g}" if bore else ""), note=note))


def base(shop, d):
    """The bed: floor, ledges and the lower half of the walls, milled in one plane on top."""
    P, s, q, t = "base", d["skin"], d["rib"], d["seat"]
    O, C, low, lip = HALF - s, CENTRE, JOINT - t, -66.0          # inside of the outer skin; front edge of the seat plates
    ledge = lambda y: JOINT + (y + 62) * math.tan(SLOPE)
    drop = s / math.cos(SLOPE)
    # Where a sloping plate ends: its lower edge touches the level one, and the weld fills the groove above.
    meet = lambda y, side=1: y + side * s * math.tan(SLOPE / 2) - shop.gap * s * math.sin(SLOPE)
    shop.rect(P, "Bottom", 20, "z", -600, -HALF, -330, HALF, 700,
              [(x, y, 13) for x in (-315, 315) for y in (-285, 185, 655)] + [(x, y, 40) for x in (-198, 198) for y in (300, 520)] + [(x, y, 30) for x in (-309, 309) for y in (287, 507)], "holes: feet, filling")
    for x in (-HALF, O):
        shop.plate(P, "Outer side", s, "x", x, [(-330, -580), (700, -580), (700, low), (lip, low), (lip, ledge(lip)), (-330, ledge(-330))])
    level = (JOINT - 2 - fall(0)) / math.tan(SLOPE)              # there the floor comes up to the joint
    for x in (-C - s, C):
        shop.plate(P, "Centre side", s, "x", x, [(101, -580), (700, -580), (700, fall(610)), (610, fall(610)), (level, JOINT - 2), (92, JOINT - 2), (92, fall(92)), (101, fall(92) - 12)], note="4 mm clear of the side wall; the gap is sealed")
    for x in (-BED - s, BED):
        shop.plate(P, "Ledge side", s, "x", x, [(-330 + s, -580), (92, -580), (92, low), (lip, low), (lip, ledge(lip)), (-330 + s, ledge(-330 + s))])
    L = BED + s
    for side in (-1, 1):
        rng = lambda u, v: (u, v) if side > 0 else (-v, -u)
        lo, hi = rng(C + s, O)
        shop.rect(P, "Wall back", s, "y", 700 - s, lo, -580, hi, low)
        # Only open the two lower windows. Leave the upper load path intact.
        lower = d.get("bed_window", 24.)
        # End stations sit below wall bolt rows, clear of the levelling holes.
        stations = [y - q/2 for y in (BOLT_Y[0], PITS[2], BOLT_Y[-2])] if d.get("bed_three") else WALL_RIBS
        for y in stations:
            shop.rect(P, "Wall rib", q, "y", y, lo, -580, hi, low,
                      [((lo + hi) / 2, z, r) for z, r in ((-460, lower), (-320, lower), (-190, 24))],
                      "holes let the filling through")
        a, b = rng(L, O)
        shop.slant(P, "Ledge slope", s, "x", (-330 + s, ledge(-330 + s)), (lip - shop.gap * s * math.sin(SLOPE), ledge(lip - shop.gap * s * math.sin(SLOPE))), a, b, "stands at 35 degrees")
        shop.rect(P, "Ledge back", s, "y", 92 - s, a, -580, b, low)
        web = d.get("bed_web", 0.)
        if web:
            shop.rect(P, "Ledge rib", web, "y", A_FEET[0][1] - web/2, a, -580, b, low,
                      [((a + b) / 2, z, 35) for z in (-490, -360, -230)],
                      "under front A studs, fit and weld to the underside of the seat before closure")
        else:
            shop.rect(P, "Ledge rib", q, "y", -130, a, -580, b, ledge(-130) - drop, [((a + b) / 2, -400, 35)])
        shop.plate(P, "Seat plate", t, "z", low, [(side * x, y) for x, y in ((C + s, lip), (HALF, lip), (HALF, 700), (C + s, 700))],
                   [(side * x, y, 5.1) for x,y in A_FEET] + [(side * x, y, 5.1) for x in BOLT_X for y in BOLT_Y] + [(side * PIN_X, y, 5.9) for y in PIN_Y] if shop.gap else [],
                   "for the side wall and the A housing, both milled in one plane after stress relief; tapped M12, pin holes reamed in the same clamping")
        if d.get("bed_return"):
            edge, _ = rng(309 - q/2, 309 + q/2)
            shop.rect(P, "A seat return", q, "x", edge, -49+web/2, low-90, 92-s, low,
                      note="between ledge rib and ledge back under the inner stud column")
    front = ledge(-330)
    shop.rect(P, "Front", s, "y", -330, -O, -580, O, front, [(x, -505, 50) for x in (-68, 68)], "hand holes at the chain tensioner of the conveyor")
    shop.slant(P, "Floor, front", s, "x", (LIP, fall(LIP)), (92, fall(92)), -BED, BED, "stands at 35 degrees; chips fall off its lower edge")
    shop.slant(P, "Floor, rear", s, "x", (92, fall(92)), (meet(610, -1), fall(meet(610, -1))), -C, C, "stands at 35 degrees")
    shop.rect(P, "Back shelf", s, "z", fall(610) - s, -C, 610 - s * math.tan(SLOPE / 2), C, 700)
    way = [(-TUNNEL, -580), (-TUNNEL, CEILING), (TUNNEL, CEILING), (TUNNEL, -580)]       # of the conveyor
    shop.plate(P, "Back", s, "y", 700 - s, [(-C, -580)] + way + [(C, -580), (C, fall(610) - s), (-C, fall(610) - s)], note="the chip conveyor goes through")
    under = lambda y: fall(y) - drop
    # Trial a deeper header further up the existing coolant slope.
    shifted = d.get("bed_shift")
    first = 53. if shifted else -20.
    window = (138, -425, 52) if shifted else (100, -425, 75)
    for x in (-TUNNEL - q, TUNNEL):                    # the sides of the tunnel
        shop.plate(P, "Floor rib, long", q, "x", x, [(-330 + s, -580), (700 - s, -580), (700 - s, fall(610) - s), (610, under(610)), (LIP, under(LIP)), (LIP, CEILING - 8), (-330 + s, CEILING - 8)],
                   [(-150, -490, 40), window, (316, -400, 75), (555, -330, 110)], "holes save weight")
    for y, wide in ((first, BED), (210, C), (410, C)):
        side, low, over = (TUNNEL + q + wide) / 2, (-580 + under(y)) / 2, (CEILING + under(y)) / 2
        shop.plate(P, "Floor rib, cross", q, "y", y, [(-wide, -580)] + way + [(wide, -580), (wide, under(y)), (-wide, under(y))],
                   [(x, low, 36) for x in (-side, side)] + [(x, over, 50) for x in (-60, 60)] if wide == C else [], "over the conveyor; halved with the long ribs")


def y_thread(d):
    extension = 10 if d.get("clear5") else 0
    return (Y_THREAD[0]-extension, Y_THREAD[1]+extension)


def paired_x(d):
    return d.get("access_boss")=="pair"


def motor_offset(d):
    return MOTOR["x"] + (28 if paired_x(d) else 0)


def nine_thread(d):
    if paired_x(d):
        return -328,116
    return (-286 if d.get("access_boss") else -278,158)


def x_nut(d):
    if paired_x(d):
        from mill_nine import PAIR_FACE
        return PAIR_FACE
    if d.get("access_boss"):
        from mill_nine import ACCESS_FACE
        return ACCESS_FACE
    if d.get("dik"):
        from mill_nine import DIK_FACE
        return DIK_FACE
    if d.get("nine"): return -54
    return X_NUT + (2 if d.get("clear5") else 0)


def z_nut(d):
    return 600 + (2 if d.get("clear5") else 0)


def z_anchors():
    return [(23*math.cos(t),Z_SCREW+23*math.sin(t)) for t in
            (math.radians(a) for a in (90,210,330))]


def y_anchors(d,side=1):
    """Front pair first, then rear. Return absolute coordinates for either hand."""
    end=y_thread(d)[1]
    w=end+SEAT["y"]
    pattern=([(dx,w+dy) for dy in (14,62) for dx in (-38,38)] if d.get("y_outboard") else
             [(-13,w+14),(11,w+14),(-24,end+MOTOR["y"]-25),(10,end+MOTOR["y"]-25)])
    return [(side*(Y_SCREW+dx),y) for dx,y in pattern]


def walls(shop, d):
    """The two side walls that carry the Y rails: closed boxes, bolted to the base from five
    pockets that open to the outside of the machine, four bolts in each."""
    P, s, q, t = "walls", d["skin"], d["rib"], d["joint"]
    O, I, foot, pad = HALF - s, WALL + s, JOINT + t, TOP - d["pad"]
    lean = lambda y: 232 - (y + 150) * 114 / 242       # under the front of a wall
    skin = [(92, foot), (700, foot), (700, pad), (-150, pad), (-150, 232), (92, 118)]
    a, b, c = foot + 7, POCKET - 7, 10                 # the windows, with their corners cut off
    windows = [[(y - 42 + c, a), (y + 42 - c, a), (y + 42, a + c), (y + 42, b - c), (y + 42 - c, b), (y - 42 + c, b), (y - 42, b - c), (y - 42, a + c)] for y in PITS]
    for side in (-1, 1):
        rng = lambda u, v: (u, v) if side > 0 else (-v, -u)
        shop.plate(P, "Outer side", s, "x", O if side > 0 else -HALF, skin, note="a window for each pocket", windows=windows)
        shop.plate(P, "Inner side", s, "x", WALL if side > 0 else -I, skin, [(208, 94, 21.5)], "Ø43 service port behind offset laser setter plate" if d.get("neck") else "round hole: the laser of the tool setter")
        lo, hi = rng(I, O)
        m = (lo + hi) / 2
        shop.slant(P, "Wall underside", s, "x", (92, 118), (-150, 232), lo, hi, "stands at 25 degrees")
        shop.rect(P, "Wall nose", s, "y", -150, lo, lean(-150) + s / math.cos(math.radians(25.2)), hi, pad)
        shop.rect(P, "Wall front", s, "y", 92, lo, foot, hi, 118)
        shop.rect(P, "Wall back", s, "y", 700 - s, lo, foot, hi, pad)
        for y in WALL_RIBS:
            shop.rect(P, "Wall rib", q, "y", y, lo, foot, hi, pad, [(m, z, 24) for z in (120, 220)], "holes let the filling through")
        shop.rect(P, "Wall rib, front", q, "y", 0, lo, lean(0) + s / math.cos(math.radians(25.2)), hi, pad, [(m, 236, 24)])
        ends = [92 + s] + [v for y in WALL_RIBS for v in (y, y + q)] + [700 - s]
        for y0, y1 in zip(ends[::2], ends[1::2]):
            shop.rect(P, "Pocket roof", q, "z", POCKET, lo, y0, hi, y1, [(m, (y0 + y1) / 2, 24)], "keeps the filling out of the pocket; it is poured through the hole with the wall upside down")
        a, b = rng(WALL, HALF)
        shop.rect(P, "Joint plate", t, "z", JOINT, a, 92, b, 700, [(side * x, y, 6.75) for x in BOLT_X for y in BOLT_Y] + [(side * PIN_X, y, 5.9) for y in PIN_Y] if shop.gap else [],
                  "milled after stress relief and filling; twenty hexagon bolts M12 x 50, 10.9, and two pins of 12, their holes reamed in the same clamping")
        edge = HALF + d.get("pad_extension", 0)
        if edge > HALF:
            # Same wall, screw and rail datums. Keep the bearing land to X401
            # and carry the entire 88 mm motor plate on an integral local ear.
            face = y_thread(d)[1] + MOTOR["y"]
            outer = Y_SCREW + 44
            outline = [(WALL,-150),(edge,-150),(edge,face-35),(outer,face-25),
                       (outer,face),(edge,face),(edge,700),(WALL,700)]
            if d.get("y_outboard"):
                # Extra land under the two pairs of side lugs. Keep the
                # existing plate edge ahead of the fixed bearing support.
                outline=[(WALL,-150),(edge,-150),(edge,496),(Y_SCREW+48,510),
                         (Y_SCREW+48,face),(edge,face),(edge,700),(WALL,700)]
            shop.plate(P, "Rail pad", d["pad"], "z", pad, [(side*x,y) for x,y in outline],
                       note="One piece with rear ear. Finish rail shoulder and both bearing lands together. Mill 3 deep outboard of X±324 over Y0 to 494.")
        else:
            shop.rect(P, "Rail pad", d["pad"], "z", pad, a, -150, b, 700, note="milled with its shoulder while the wall stands on its joint face and pins")
        if d.get("clear5"):
            u, v = rng(324, edge+1)
            shop.pieces[-1].solid -= box(u, 0, TOP-3, v, 494, TOP+1)
        if d.get("y_outboard"):
            # Recess only behind the servo face. Keep the flange fully supported.
            u,v=rng(Y_SCREW-46,edge+1)
            shop.pieces[-1].solid-=box(u,face,TOP-5,v,701,TOP+1)
            shop.pieces[-1].note+=" Recess 5 below motor from Y617."
    # Bearings and motor of the Y screws stand on the pad beside the blocks, screwed from above.
    y0, y1 = y_thread(d)
    for side in (-1, 1):
        x, w, m = side * Y_SCREW, y1 + SEAT["y"], y1 + MOTOR["y"]
        r, wide = FIXED["y"][0], FIXED["y"][1]
        e = w + wide + 8                               # the cover of the bearing ends here
        shop.milled(P, "Mount of the Y motor", "x", x - 44, x + 44, [(w - 10, TOP), (m, TOP), (m, Y_HIGH + 44), (m - 15, Y_HIGH + 44), (m - 15, TOP + 11), (w + wide, TOP + 11), (w + wide, Y_HIGH + 32), (w - 10, Y_HIGH + 32)],
                    "one piece: the housing of the fixed bearing and the plate for the motor, bored in one clamping; two M8 through the bottom of the bore, reached through the top, two behind, two pins; a recess of 73 H7 for the motor")
        for v0, v1 in ((-45, -30), (32, 45)):          # only the plate for the motor is as wide as the motor
            a, b = sorted((x + side * v0, x + side * v1))
            shop.pieces[-1].solid -= box(a, w - 11, TOP - 1, b, m - 15, Y_HIGH + 45)
        if shop.cut:
            shop.pieces[-1].solid -= rod("y", (x, Y_HIGH), 19.1, m - 20, m + 5) + rod("y", (x, Y_HIGH), SERVO["pilot"], m - 2.5, m + 1) + rod("y", (x, Y_HIGH), 19 if d.get("y_outboard")=="rib" and not d.get("smooth_mount") else 17, w - 12, w + 1) + rod("y", (x, Y_HIGH), r, w, w + wide + 1)
        if d.get("y_outboard"):
            # Continuous bearing land. Four M8 heads on exposed side lugs,
            # outside the bearing OD. Maintain the cover removal slot.
            mount=shop.pieces[-1]
            mount.solid+=box(x-48,w,TOP,x+48,w+wide,TOP+16)
            mount.solid+=box(x-48,w+wide+10,TOP,x+48,m-15,TOP+16)
            for i in (-1,1):
                a,b=sorted((x+i*30,x+i*48))
                mount.solid+=box(a,w+wide,TOP,b,w+wide+10,TOP+11)
                if d["y_outboard"]=="rib":
                    # Carry the seat load down through deep lugs. Rear ribs
                    # stop short of the cover and leave top coupling access.
                    inner=30 if i*side<0 else 32
                    a,b=sorted((x+i*inner,x+i*48))
                    mount.solid+=box(a,w,TOP+16,b,w+wide,TOP+44)
                    a,b=sorted((x+i*22,x+i*29))
                    mount.solid+=box(a,w+wide+10,TOP+16,b,m-15,TOP+42)
            mount.solid=mount.solid.UnifySameDomain()
            mount.note="Side lugs, four M8 on 76 x 48. Finish shaft, bearing and servo seats together."
        shop.milled(P, "Cover of the Y bearing", "x", *sorted((x - side * 30, x + side * 32)), [(w + wide, TOP + 12), (e, TOP + 12), (e, Y_HIGH + 32), (w + wide, Y_HIGH + 32)], "clamps the outer ring; four M5, a gap of 0.02 to 0.04 before they are tight")
        if shop.cut:
            shop.pieces[-1].solid -= rod("y", (x, Y_HIGH), 20.5, w + wide - 1, e + 1)
        shop.milled(P, "Housing of the front Y bearing", "x", x - 30, x + 30, [(y0 - 44, TOP), (y0 + 10, TOP), (y0 + 10, TOP + 15), (y0 - 4, TOP + 15), (y0 - 4, Y_HIGH + 26), (y0 - 24, Y_HIGH + 26), (y0 - 24, TOP + 15), (y0 - 44, TOP + 15)],
                    "floating: the bearing slides in its bore of 32 H7 when the screw grows; four M8 from above; ground to height")
        if shop.cut:
            shop.pieces[-1].solid -= rod("y", (x, Y_HIGH), 16, y0 - 25, y0 - 7) + rod("y", (x, Y_HIGH), 11, y0 - 8, y0)
        if shop.gap:                                   # small holes only where a drawing shows them
            if d.get("y_outboard"):
                rail=next(qp for qp in shop.pieces if qp.name=="Rail pad" and qp.solid.center.x*side>0)
                for at in y_anchors(d,side):
                    mount.solid-=rod("z",at,4.5,TOP-1,TOP+17)
                    mount.solid-=rod("z",at,7.5,TOP+10,Y_HIGH+40)
                    # Pilot for M8 x 25 with 15 mm engagement and 5 mm floor.
                    rail.solid-=rod("z",at,3.4,TOP-20,TOP+1)
            else:
                for i,at in enumerate(y_anchors(d,side)):
                    if i<2:
                        shop.pieces[-3].solid -= rod("z", at, 4.5, TOP - 1, Y_HIGH) + rod("z", at, 7.5, TOP + 9, Y_HIGH + 40)
                    else:
                        shop.pieces[-3].solid -= rod("z", at, 4.5, TOP - 1, TOP + 12)
            for u in (-24 * side, 10 * side):
                for y in (y0 - 37, y0 + 3):
                    shop.pieces[-1].solid -= rod("z", (x + u, y), 4.5, TOP - 1, TOP + 16)
            for q in (45, 135, 225, 315):
                q = math.radians(q)
                at = (x + 30 * math.cos(q), Y_HIGH + 30 * math.sin(q))
                shop.pieces[-3].solid -= rod("y", at, 2.1, w + wide - 14, w + wide + 1)
                shop.pieces[-2].solid -= rod("y", at, 2.75, w + wide - 1, e + 1)
            for u in (-SERVO["holes"], SERVO["holes"]):
                for v in (-SERVO["holes"], SERVO["holes"]):
                    shop.pieces[-3].solid -= rod("y", (x + u, Y_HIGH + v), 2.1, m - 16, m + 1)


def bridge(shop, d):
    P, t, n = "bridge", d["bridge"], int(d["cells"])
    L = reach(d)
    if d.get("long_x"):
        # Only the front plate grows. The recess between lands clears the X servo mount.
        shop.plate(P, "Front, for the rails", d["face"], "y", 205,
                   [(-380,438),(380,438),(380,496),(L,496),(L,596),(380,596),
                    (380,656),(-380,656),(-380,596),(-L,596),(-L,496),(-380,496)],
                   note="760 mm rail seats, finish together after stress relief")
    else:
        shop.rect(P, "Front, for the rails", d["face"], "y", 205, -L, 438, L, 656, note="milled after welding")
    if d.get("clear5"):
        shop.pieces[-1].solid -= box(-180,204,500,180,209,592)
    shop.rect(P, "Back", t, "y", 350 - t, -L, 438, L, 656, [(-L + (i + 0.5) * 2 * L / n, 547, 42) for i in range(n)], "holes under the covers")
    y0, y1 = 205 + d["face"], 350 - t
    shop.rect(P, "Top", t, "z", 656 - t, -L, y0, L, y1)
    shop.rect(P, "Bottom", t, "z", 438, -L, y0, L, y1)
    ribs = [-L + i * (2 * L - t) / n for i in range(n + 1)]
    for i, x in enumerate(ribs):
        shop.rect(P, "Rib" if 0 < i < n else "End", t, "x", x, y0, 438 + t, y1, 656 - t, [((y0 + y1) / 2, 547, 30)])
    # Servo end of X, bolted to the face: it passes between the X blocks, in a groove of the
    # carriage, so it is no wider than 72 mm. Only its plate for the motor is, behind the end
    # of the bridge, where neither the blocks nor the carriage get to.
    (y, z), w, m = X_SCREW, X_THREAD[1] + SEAT["x"], X_THREAD[1] + MOTOR["x"]
    r, wide = FIXED["x"][0], FIXED["x"][1]
    if paired_x(d):
        # The legacy motor datum stays fixed here. mill_nine places this
        # longer cartridge on the revised bridge pad.
        w -= 28
        wide += 28
    e = w + wide
    shop.milled(P, "Mount of the X motor", "z", z - 44, z + 44, [(w - 23, 142), (m - 15, 142), (m - 15, 128), (m, 128), (m, 216), (m - 15, 216), (m - 15, 205), (w - 23, 205)],
                "one piece: the housing of the fixed bearing and a plate for the motor, bored in one clamping, open to the front for the locknut and the coupling; two M8 x 70 and four M6 into the face, two pins; a recess of 73 H7 for the motor")
    for a, b in ((z - 45, z - 36), (z + 36, z + 45)):
        shop.pieces[-1].solid -= box(w - 24, 127, a, m - 15, 217, b)
    shop.pieces[-1].solid -= box(e, 141, z - 32, e + 10, 206, z + 32) + box(e + 9, 141, z - 26, m - 15, 206, z + 26)
    if shop.cut:
        shop.pieces[-1].solid -= rod("x", (y, z), 19 if d.get("feed_v2") else 17, w - 24, w + 1) + rod("x", (y, z), r, w, e + 1) + rod("x", (y, z), 19.1, m - 20, m + 1) + rod("x", (y, z), SERVO["pilot"], m - 2.5, m + 1)
    shop.milled(P, "Cover of the X bearing", "x", e, e + 8, [(143, z - 31), (204, z - 31), (204, z + 31), (143, z + 31)], "clamps the outer ring; four M5, a gap of 0.02 to 0.04 before they are tight")
    f = X_THREAD[0]
    shop.milled(P, "Housing of the left X bearing", "x", f - 24, f - 4, [(153, z - 26), (205, z - 26), (205, z + 26), (153, z + 26)], "floating: the bearing slides in its bore of 32 H7 when the screw grows; two M6 into the face")
    if shop.cut:
        shop.pieces[-2].solid -= rod("x", (y, z), 20.5, e - 1, e + 9)
        shop.pieces[-1].solid -= rod("x", (y, z), 16, f - 25, f - 7) + rod("x", (y, z), 11, f - 8, f)
    if shop.gap:
        for q in (-1, 1):
            shop.pieces[-3].solid -= rod("y", (w - 13, z + q * 26), 4.5, 141, 206)
            for x in (e + 18, L - 12):
                shop.pieces[-3].solid -= rod("y", (x, z + q * 31), 3.3, 141, 206)
            shop.pieces[-1].solid -= rod("y", (f - 14, z + q * 21.5), 3.3, 152, 206)
            for v in (-SERVO["holes"], SERVO["holes"]):
                shop.pieces[-3].solid -= rod("x", (y + v, z + q * SERVO["holes"]), 2.1, m - 16, m + 1)
            for v in (-21, 21):
                shop.pieces[-2].solid -= rod("x", (y + v, z + q * 21), 2.75, e - 1, e + 9)
                shop.pieces[-3].solid -= rod("x", (y + v, z + q * 21), 2.1, e - 14, e + 1)
    # The bolt columns are reached from opposite sides of the longitudinal web.
    # Keep the space above the outboard Y202 counterbore clear after welding.
    low = TOP + LY["M"]
    foot = low + d["foot"]
    y0, y1 = Y_BLOCKS[0] - LY["L1"] / 2 - 1, Y_BLOCKS[1] + LY["L1"] / 2 + 1
    for s in (-1, 1):
        m, w, web = s * Y_RAIL, LY["W"] / 2, d["web"]
        simple = d.get("simple_legs", False)
        note = ("pre-machine 16 counterbores diameter 15 x 20 from top, finish mill underside to 15 grip after welding; trial M8 x 25"
                if simple else "milled after welding, with a shoulder for the blocks; M8 x 45 from above")
        shop.rect(P, "Foot", d["foot"], "z", low, m - w, y0, m + w, y1, [(m + x, y, 4.5) for x, y in Y_BOLTS] if shop.gap else [], note)
        if simple and (shop.gap or (not shop.cut and not d.get("panel"))):
            for x,y in Y_BOLTS:
                shop.pieces[-1].solid -= rod("z", (m+x,y), 7.5, foot-20, foot+1)
        shelf = 418 if d.get("stiff") else 430
        shop.plate(P, "Web of the leg", web, "x", m - web / 2, [(y0, foot), (y1, foot), (y1, foot + 25), (350, 556), (350, 438), (205, 438), (205, shelf), (y0, shelf)])
        # Trial saddle: continuous web, no cross laps. The nut ear butts against
        # the outside of the web, bearing on the foot and the front of the box.
        for y in (() if simple else (96, 336)):
            shop.rect(P, "Rib of the leg", 12, "y", y, m - w, foot, m + w, 438 if y > 205 else 430)
        q = lambda x, z: (s * x, z)
        inner = Y_RAIL + web / 2 if simple else Y_RAIL - w
        start = 205 if d.get("joint_mount") else Y_NUT[0]
        shop.plate(P, "Nut plate", Y_NUT[1] - start, "y", start, [q(inner, foot), q(Y_RAIL + w, foot), q(Y_RAIL + w, Y_HIGH - 41), q(Y_SCREW + 32, Y_HIGH - 41), q(Y_SCREW + 32, Y_HIGH + 42), q(Y_SCREW + 14, 438), q(inner, 438)],
                   [(s * Y_SCREW, Y_HIGH, 25.2)] + ([(s * Y_SCREW + 32.5 * math.cos(math.radians(k)), Y_HIGH + 32.5 * math.sin(math.radians(k)), 3.4) for k in (60, 90, 120, 240, 270, 300)] if shop.gap else []),
                   "the push of the screw goes straight into the front plate; bored after welding, six M8 for the nut, whose flats stand upright")
        depth = d.get("nut_relief", 0.)
        if depth:
            assert simple and 0 < depth < Y_NUT[1] - Y_NUT[0]
            # Through the full height of the inboard tongue only. The laser blank,
            # nut bore, screw axis and rear face stay put. Hand the two parts.
            edge = Y_RAIL + w
            a, b = sorted((s * (inner - 1), s * edge))
            ear = shop.pieces[-1]
            if d.get("joint_mount"):
                l,r = sorted((s*(inner-1),s*342))
                ear.solid -= box(l,start-1,Y_HIGH-42,r,Y_NUT[0],439)
                ear.note += "; 26 mm blank, first mill 6 mm off front to |X|342"
            ear.solid -= box(a, start-1, foot-1, b, Y_NUT[0]+depth, 439)
            ear.note += (f"; mirror pair, mill a further {depth:g} deep from front on the {edge-inner:g} mm "
                         f"inboard tongue, full height, before welding. Keep rear datum Y{Y_NUT[1]:g}")


def reach(d):
    """Half the length of the bridge: the X blocks have to stay on the rails."""
    return 165 + d["apart"] + 83


def z_layout(d):
    """Block dimensions, rail offset, blocks, rail ends and ram top for the study.
    Keep the legacy stiffness-only guide switch independent of CAD dimensions.
    """
    if d.get("clear5"):
        if d.get("projecting"):
            # 760 mm guide. Keep the last 5.75 mm at full positive travel.
            return LM, 64., (649., d["upper"]), (242.,1002.),1006.
        top = 990. if d.get("stiff") else 930.
        return LM, 64., (573. - d.get("lower_drop", 0.), d["upper"]), (166., top-4), top
    if d.get("z25"):
        return LY, 64., (585., d["upper"]), (166., 926.), 930.
    if d.get("long_z"):
        return LM, d["ramw"] - Z_IN, (569., d["upper"]), (166., 946.), 950.
    return LM, d["ramw"] - Z_IN, (Z_LOW, d["upper"]), Z_ENDS, RAM_TOP


def carriage(shop, d):
    P, c, W, wide = "carriage", d["carriage"], d["ramw"], d["apart"] + 82
    L = reach(d)
    block, zr, centers, _, _ = z_layout(d)
    clear = d.get("clear5")
    stiff = d.get("stiff")
    left, bottom, tie = (-26,423,674) if stiff else (-55,451,666)
    # Reduced-stroke FE study only. Keep the plate level with the new lower row.
    drop = d.get("lower_drop", 0.)
    if drop:
        bottom = min(bottom, centers[0] - block["L"]/2 - 10)
    window = [[(left,500),(22,500),(22,592),(left,592)]] if clear else []
    edge = max(W + 16, zr + block["W"]/2 + 2)
    tw = edge+d["cheek"] if stiff else 100
    continuous = d.get("box_saddle")
    t = c if continuous else d["tower"]
    outline = [(-wide,bottom),(wide,bottom),(wide,716)]
    if continuous:
        outline.extend([(tw,716),(tw,986),(-tw,986),(-tw,716)])
    shop.plate(P, "Main plate", c, "y", 124, outline + [(-wide,716)],
               note="milled after welding, pockets for the X motor's bolts and the Z nut", windows=window)
    for s in (-1, 1):
        for z in (546 - d["rails"], 546 + d["rails"]):
            m = s * d["apart"]
            shop.milled(P, "Spacer of the X block", "x", m - LY["L1"] / 2, m + LY["L1"] / 2, [(124 + c, z - 36), (205 - LY["M"], z - 36), (205 - LY["M"], z + 36), (124 + c, z + 36)], "both faces ground; bolted")
        m, w, h, y = s * zr, block["W"]/2, block["L1"]/2, 62 + block["M"]
        if continuous:
            # Bridge the pad lands along Z. Two longitudinal webs straddle a lightening slot.
            lo, hi = sorted((s*(zr-w), s*edge))
            shop.milled(P, "Z saddle backing rail", "z", centers[0]-h, centers[1]+h,
                        [(lo,y),(hi,y),(hi,124),(lo,124)], "ground pair, bolted after stress relief. Finish slot before grinding")
            web = 20 if d.get("ribbed_ram") else 12
            if d.get("solid_backer"):
                shop.pieces[-1].solid -= rod("y",(s*(d["apart"]-44),658),12,y-1,125)
                shop.pieces[-1].note="Continuous ground support. Bore Ø24 at upper tie centres, Z658 for the upper X tie driver. Bolt after stress relief."
            else:
                shop.pieces[-1].solid -= box(lo+web, y-1, centers[0]+h+10, hi-web, 125, centers[1]-h-10)
        else:
            for z in centers:
                shop.milled(P, "Spacer of the Z block", "z", z-h, z+h, [(m-w, y), (m+w, y), (m+w, 124), (m-w, 124)], "both faces ground; bolted")
    if not continuous:
        shop.rect(P, "Tower plate", t, "y", 124, -tw, 716, tw, 986, note="milled after welding, groove for the Z nut")
    for x in (-edge - d["cheek"], edge):
        # Keep the flat edge clear of the closed magazine shutter at full Y.
        shop.rect(P, "Cheek", d["cheek"], "x", x, 124 - d["flange"], 441 if stiff and not drop else bottom, 124, 934 if stiff else 716)
    # Above the bridge there is room to go deep.
    shop.rect(P, "Tie", 15, "z", tie, -wide, 124 + c, wide, 230)
    shop.rect(P, "Tie, upper", 15, "z", 971, -100, 124 + t, 100, 170)
    y, z = X_SCREW
    face = x_nut(d)
    profile = ([(149,480),(180,480),(180,495),(199,495),(199,597),(180,597),
                (180,612),(149,612),(149,590),(138,590),(138,502),(149,502)]
               if clear else [(124+c,z-40),(202,z-40),(202,z+40),(124+c,z+40)])
    shop.milled(P, "Holder of the X nut", "x", face-16, face, profile,
                "stepped insert spans the window, detail fasteners before release" if clear else
                "between the X blocks; the push of the screw goes straight into the main plate; four M8 from the front, six M8 for the nut")
    if shop.cut or clear:
        shop.pieces[-1].solid -= rod("x", (y, z), 25.2, face-17, face+1)
    # Servo end of Z: a head across the top of the tower holds the bearing, right over the
    # middle of its plate; in front it passes between the rails of the ram.
    h, m = Z_THREAD[1] + SEAT["z"], Z_THREAD[1] + MOTOR["z"]
    shop.plate(P, "Head for the Z bearing", h - 986, "z", 986, [(-36, 68), (36, 68), (36, 84), (100, 84), (100, 170), (-100, 170), (-100, 84), (-36, 84)], [(0, Z_SCREW, 16 if d.get("feed_v2") and not d.get("smooth_mount") else 11)], "milled on top after welding, square to the Z rails")
    if shop.gap and d.get("feed_v2"):
        for xy in z_anchors():
            shop.pieces[-1].solid-=rod("z",xy,2.5,h-16,h+1)
    shop.milled(P, "Lantern of the Z motor", "z", h, m, [(-50, 84), (-36, 84), (-36, 65), (36, 65), (36, 84), (50, 84), (50, 155), (-50, 155)], "round the bearing, the brake and the coupling, open to the front, with windows on both sides; the brake rubs on the top of its inner wall, ground; it takes only torque; four M8")
    k = Z_THREAD[1] + BRAKE["from"]
    shop.pieces[-1].solid -= box(-40, 60, h - 1, 40, 141, k - 10) + box(-40, 60, k, 40, 141, m - 15)
    shop.pieces[-1].solid -= box(-51, 96, h + 8, 51, 139, k - 12) + box(-51, 96, k + 4, 51, 139, m - 21) + rod("z", (0, Z_SCREW), 17, k - 11, k + 1)      # windows, and room for the locknut
    if shop.cut:
        shop.pieces[-1].solid -= rod("z", (0, Z_SCREW), SERVO_Z["pilot"], m - 20, m + 5)
        for a, b in ((0, 33), (-28.58, -16.5), (28.58, -16.5)):
            shop.pieces[-1].solid -= rod("z", (a, Z_SCREW + b), 1.65, k - 11, k + 1)
        for a in (-SERVO_Z["holes"], SERVO_Z["holes"]):
            for b in (-SERVO_Z["holes"], SERVO_Z["holes"]):
                shop.pieces[-1].solid -= rod("z", (a, Z_SCREW + b), 2.1, m - 16, m + 1)
    shop.milled(P, "Housing of the lower Z bearing", "z", Z_THREAD[0] - 24, Z_THREAD[0] - 4, [(-24, 79), (24, 79), (24, 124), (-24, 124)], "floating: the bearing slides in its bore of 32 H7 when the screw grows; two M6 into the main plate")
    if shop.cut:
        shop.pieces[-1].solid -= rod("z", (0, Z_SCREW), 16, Z_THREAD[0] - 25, Z_THREAD[0] - 7) + rod("z", (0, Z_SCREW), 11, Z_THREAD[0] - 8, Z_THREAD[0])
    rib_offset = 64 if d.get("ribbed_ram") else 78
    for x in (-rib_offset-7.5, -7.5, rib_offset-7.5):
        shop.plate(P, "Tower rib", 15, "x", x, [(124 + c, tie+15), (230, tie+15), (230, 716), (170, 971), (124 + t, 971)] + ([] if t == c else [(124 + t, 716), (124 + c, 716)]))
    for x in (-wide, wide - 15):
        shop.plate(P, "Side gusset", 15, "x", x, [(124 + c, tie+15), (225, tie+15), (165, 716), (124 + c, 716)])
    cut = [box(L - 105 - 165, 114 + c, 506, wide + 1, 125 + c, 586),
           box(-33,123,511,33,134,961) if clear else box(-32,123,511,32,130,961)]
    if not clear:
        cut.append(box(X_NUT - 2, 116 + c, 505, X_NUT + 14, 125 + c, 587))
    if stiff:
        cut.append(box(-55,141,515,-25,150,577))
    for q in shop.pieces:
        if q.name in ("Main plate", "Tower plate"):
            for k in cut:
                q.solid -= k


# Table-local Z, millimetres. Shared by the parts viewer and rotating hob demos.
HOB_MANDREL = dict(base=40, shoulder=64, nose=22, height=114, bore=9.6, flat=13.5, pin=16)


def hob_mandrel():
    d = HOB_MANDREL
    h, z, w = d["height"], d["shoulder"], d["base"]
    body = rod("z", (0, 0), w/2, 0, z) + rod("z", (0, 0), d["nose"]/2, z, h)
    body += rod("z",(0,0),12,-2,0)+rod("z",(0,0),8,h,h+3)
    body -= rod("z", (0, 0), d["bore"]/2, -3, h+4)
    a=d["flat"]/2
    for x in (-a-5,a):
        body -= box(x,-10,h,x+5,10,h+4)
    body -= rod("z",(d["pin"],0),2,-1,8)
    return Piece("mandrel", "Stepped hobbing mandrel", "turned", 0, body, [(0, 0), (w, h+5)],
                 stock="Steel round bar", note="Foot Ø40 × 64, nose Ø22 × 50, through bore Ø9.6. Seat the 4 mm blank at Z114. 24 mm register and 4 mm drive pin. Blank bore 16 mm with opposed flats 13.5 apart. Check preload and drive fit.")


def hob_stack():
    """Nominal stack for a 4 mm blank. Workpiece is separate."""
    axis=(0,0)
    washer=rod("z",axis,11,118,122)-rod("z",axis,4.5,117,123)
    bolt=rod("z",axis,4,-28,122)+rod("z",axis,6.5,122,130)
    pin=rod("z",(HOB_MANDREL["pin"],0),2,-5,7)
    return [hob_mandrel(),
            Piece("mandrel","Drive dowel","bought",12,pin,[(0,0),(4,12)],
                  stock="4 x 12 ground pin",note="Retain 7 in foot. Match plate hole after indicating pilot."),
            Piece("mandrel","Blank washer","turned",0,washer,[(0,0),(22,4)],
                  stock="Ground steel",note="22 OD, 9 bore. Clamp the blank on the annular shoulder."),
            Piece("mandrel","Mandrel draw screw","bought",158,bolt,[(0,0),(13,158)],
                  stock="M8 x 150 socket head",note="16 mm nominal thread engagement in hub. Check residual preload.")]


def ram(shop, d):
    P, t, W = "ram", d["ram"], d["ramw"]
    back, front = d["back"], -d.get("front_extent", 66.)
    top = z_layout(d)[-1]
    skin = d.get("ram_front", t)
    head = d.get("ram_head", t)
    ports = d.get("ram_ports", False)
    mounts = d.get("joint_mount")
    lift = 76 if d.get("projecting") else 0
    joint = lift + d.get('flange_extra',0)
    bottom = 196 + joint if mounts else 166
    at_back = len(shop.pieces)
    shop.rect(P, "Back, for the rails", back, "y", 62 - back, -W, bottom, W, top, note="milled after welding, with a groove for the spindle and a shallow one behind for the brake of Z")
    shop.pieces[-1].solid -= box(-16, 60, 700, 16, 63, top + 1)
    pocket = front + skin > -53.5
    shop.rect(P, "Front", skin, "y", front, -W, bottom, W, top,
              [(0,z,50) for z in (755,900)] if ports else [], note="with a pocket of 30 x 300 inside, 2.5 deep, that the spindle's housing passes without touching" if pocket else "plain front")
    if pocket:
        shop.pieces[-1].solid -= box(-15, -53.5, 165, 15, front+skin+1, 465)
    for x in (-W, W - t):
        shop.rect(P, "Side", t, "x", x, front + skin, bottom, 62 - back, top,
                  [(-24,z,34) for z in (755,900)] if ports else [])
    a, b = -W + t, W - t
    if mounts:
        shop.rect(P,"Nose",30,"z",166+joint,-W,front,W,62,[(0,0,36)],
                  f"Full end plate. Bore 106 on axis with seats. Machine encoder channel and twelve M8 taps from Z{166+joint} after welding. See mounting review.")
    else:
        shop.rect(P, "Nose", d.get("nose_plate",40), "z", 166, a, front + skin, b, 62 - back, [(0, 0, 36)], "bored to 106 for the spindle after welding, together with the walls")
    shop.rect(P, "Head", head, "z", top - head, a, front + skin, b, 62 - back, [(0, 0, 30)])
    for z in (236+lift, 400):
        shop.rect(P, "Motor seat", d.get("motor_seat",25), "z", z, a, front + skin, b, 62 - back, [(0, 0, 36)], "bored to 106 after welding")
    for q in shop.pieces[at_back:]:                    # one bore through nose and seats, and into the back
        if ports and q.name in ("Side", "Front"):
            q.note += " Fit flush removable service covers before coolant use."
            # Keep these openings in the simplified simulator mesh too.
            if not shop.cut:
                for u, v, r in q.holes:
                    q.solid -= rod("x" if q.name == "Side" else "y", (u, v), r, q.at0-1, q.at0+q.t+1)
        if q.name in ("Nose", "Motor seat"):
            q.bores.append((0, 0, CARTRIDGE))
        if q.name not in ("Head", "Front") and shop.cut:
            q.solid -= rod("z", (0, 0), CARTRIDGE, 165, 465)
    if d.get("ribbed_ram"):
        for z in (468, 670):
            shop.plate(P, "Rail diaphragm", 10, "z", z,
                       [(a,front+skin),(b,front+skin),(b,62-back),(a,62-back)],
                       windows=[[(-50,-64),(50,-64),(50,30),(-50,30)]],
                       note="Fit before closing the ram. Keep the centre open for services.")
    if mounts and shop.cut:
        for q in shop.pieces[at_back:]:
            if q.name=="Nose" and not d.get("smooth_mount"):
                for xy in FLANGE_BOLTS:
                    q.solid -= rod("z",xy,4,165+joint,190+joint)  # thread major envelope
            if q.name in ("Nose","Motor seat"):
                q.solid -= box(50,-11,165,56,11,449)
                q.note += " Readhead slot to X56, Y ±11."
            if q.name in ("Rail diaphragm","Back, for the rails"):
                q.solid -= rod("z",(0,0),54,464,496)
                q.note += " Finish lantern clearance Ø108 at Z464–496."
    if d.get("clear5"):
        face = z_nut(d)
        shop.milled(P,"Holder of the Z nut","z",face-32,face,
                    [(-26,62),(26,62),(26,125),(-26,125)],
                    "finish the bore and flange seat together, attachment detail pending")
        shop.pieces[-1].solid -= rod("z",(0,Z_SCREW),18.2,face-33,face+1)


def flange_holes():
    for i in range(8):
        angle = (i+.5)*math.pi/4
        yield 56*math.cos(angle), PIVOT+56*math.sin(angle)


def cradle(shop, d):
    """The yoke is a closed box: two U-shaped sides with skins between them. Its floor is
    deeper than its arms are thick, as it spans the whole width between the motors."""
    P, k, f, s, t, w = "cradle", d["cradle"], d["floor"], d["yside"], d["yskin"], d["yoke"]
    X, top, low = ARM_OUT, 48, -d["depth"]
    m = X - k                                          # the floor goes from corner to corner, -m to m
    up = lambda pts: [(x, z + PIVOT) for x, z in pts]
    dx, dz = X - m, KNEE - low
    l = math.hypot(dx, dz)
    # Preserve the machined C pedestal land when bringing the inner arm inboard.
    knee, foot = KNEE + 0.4 * k, d.get("floor_land", m - 0.6 * k)
    out = [(-X, top), (-X, KNEE), (-m, low), (m, low), (X, KNEE), (X, top)]
    inn = [(X - k, top), (X - k, knee), (foot, low + f), (-foot, low + f), (-X + k, knee), (-X + k, top)]
    if d.get("reinforced"):
        # Integral corner haunches on both U profiles, retaining existing box skins.
        half = [(X-k,top), (X-k,knee), (165,knee), (110,-118), (110,low+f)]
        inn = half + [(-x,z) for x,z in reversed(half)]
    for y in (-w, w - s):
        shop.plate(P, "Side of the yoke", s, "y", y, up(out + inn))
    a, b, Q = -w + s, w - s, PIVOT
    gx, gz = shop.gap * t * dz / l, shop.gap * t * dx / l
    for x in (-X, X - t):
        shop.rect(P, "Arm, outside", t, "x", x, a, KNEE + gz + Q, b, top + Q, [(0,Q,20)])
    for x in (-X + k - t, X - k):
        shop.rect(P, "Arm, inside", t, "x", x, a, knee + Q, b, top + Q, [(0,Q,20)])
    for x0, x1 in ((-X + t, -X + k - t), (X - k + t, X - t)):
        shop.rect(P, "Arm, end", t, "z", top - t + Q, x0, a, x1, b)
    shop.rect(P, "Floor, outside", t, "z", low + Q, -m + gx, a, m - gx, b)
    shop.rect(P, "Floor, inside", t, "z", low + f - t + Q, -foot, a, foot, b)
    shop.slant(P, "Corner, outside", t, "y", (-m, low + Q), (-X, KNEE + Q), a, b)
    shop.slant(P, "Corner, outside", t, "y", (X, KNEE + Q), (m, low + Q), a, b)
    shop.slant(P, "Corner, inside", t, "y", (-X + k, knee + Q), (-foot, low + f + Q), a, b)
    shop.slant(P, "Corner, inside", t, "y", (foot, low + f + Q), (X - k, knee + Q), a, b)
    for side, x0, x1 in (("left", -X + t, -X + k - t), ("right", X - k + t, X - t)):
        shop.turned(P, f"Boss of the A drive, {side}", "x", (0, PIVOT), top - 1, x0, x1, 20, "carries the flange through to the inside of the arm; water and cables pass through")
        q, end = -1 if side == "left" else 1, A_FLANGE[1]
        shop.turned(P, f"Flange of the A drive, {side}", "x", (0, PIVOT), A_FLANGE[0], *sorted((q * X, q * end)), 20, "finish both faces together. Pilot Ø80 × 4, eight M10 on Ø112. Tap before mounting the cartridges")
        r, x0, x1 = A_NECK
        solid = shop.pieces[-1].solid + (neck(q, top + Q) - rod("x", (0, Q), A_FLANGE[0] - 1, *sorted((q * (x0 - 1), q * (x1 + 1)))))
        def cut(at, radius, a, b):
            return rod("x", at, radius, *sorted((q*a, q*b)))
        solid -= cut((0,Q), 40, end-4.5, end+1)
        if shop.cut:
            for y,z in flange_holes():
                solid -= cut((y,z), 4.25, end-19, end+1)
        shop.pieces[-1].solid = solid
        shop.pieces[-1].stock = f"round {2 * r:g}, bore 40"
    for x in (-130, -60, 60 - t, 130 - t):
        shop.rect(P, "Floor rib", t, "x", x, a, low + t + Q, b, low + f - t + Q)
    if d.get("c_seat"):
        # Under the C cartridge. Compression bars between skins, finish drill in assembly.
        for x in (-85, -27, 27, 85):
            width=d.get("outer_bar",22) if abs(x)==85 else 22
            shop.rect(P, "C seat compression bar", width, "x", x-width/2, a, low+t+Q, b, low+f-t+Q,
                      note="Match drill vertical through holes after stress relief. See C cartridge drawing.")



# The tool changer; the same numbers are in CHANGER of machines/sim_tools.js. Its arm
# turns on ARM (y) and takes a tool ARM_REACH to either side, its face at ARM_FACE.
# The side walls set its length: a tool of 80 mm passes them with 5 mm of air.
ARM, ARM_REACH, ARM_FACE = 440.0, 205.0, 400.0
# The chain stands upright behind the side walls, the tools lying to the rear. The pot in the
# middle of its top row swings down through the loop, about HINGE (y, z): there hangs the tool
# that the arm takes. The loop is as low as a tool of 185 mm lets it be.
PITCH, ACROSS, UP, CHAIN_Y, CHAIN_ROW = 63.5, 7, 3, 755.0, 492.0      # four links of 10B chain; straight stretches in pockets; the pots' plane; height of the top row
WHEEL = 8 * PITCH / (2 * math.pi)
CHAIN_X, CHAIN_Z = ACROSS / 2 * PITCH, (CHAIN_ROW - WHEEL - UP * PITCH, CHAIN_ROW - WHEEL)      # wheels of the chain
CHAIN_LOW = CHAIN_ROW - 2 * WHEEL - UP * PITCH         # height of the lowest row
CHAIN_MOTOR = (183.7, 325.0)                           # its motor inside the loop; 94.4 mm from the driven wheel, for a belt of 400 mm
HINGE = (684.0, 531.0)
PUSH = (772.0, 561.0)                                  # the trunnions of its cylinder: a fork M10 needs 46 mm of the rod
# The lever of the pot from the side, about HINGE: down in front of the chain and back under it.
# Nothing of it may come nearer to the hinge than 70 mm behind the chain, or it would hit that.
# Nor may it reach further than 89 mm below the hinge: swung down, it stands behind the bridge.
# Its foot ends in a T-head, one piece with it, that stands in the slot of a pot (mill_pots.py).
_H = pots.HEAD
_T = [(round(y - pots.HINGE[0], 2), round(z - pots.HINGE[1], 2)) for y, z in ((_H["at"] - _H["neck"] / 2, _H["z"]), (_H["at"] - _H["wide"] / 2, _H["z"]), (_H["at"] - _H["wide"] / 2, _H["z"] + _H["high"]),
      (_H["at"] + _H["wide"] / 2, _H["z"] + _H["high"]), (_H["at"] + _H["wide"] / 2, _H["z"]), (_H["at"] + _H["neck"] / 2, _H["z"]))]
LEVER = [(-8, 6), (8, 8), (14, -20), (18, -60), (36, -72.5), (_T[0][0], -72.5), *_T, (_T[-1][0], -72.5), (106, -72.5), (106, -86), (60, -89), (14, -89), (2, -78), (-8, -20)]
# The groove for the track rollers of the carriers, out from the line of the chain: where its walls
# begin, its floor and its outside; the posts that carry it, and those of the rails inside the loop.
GUIDE = 17.5, 29.5, 34.0
GUIDE_POSTS = [(s * x, CHAIN_LOW - 23) for s in (-1, 1) for x in (60, 180)] + [(s * (CHAIN_X + WHEEL + 23), z) for s in (-1, 1) for z in (232,)] + [(s * 92, CHAIN_ROW + 23) for s in (-1, 1)]
INNER_POSTS = [(s * 110, CHAIN_LOW + 14) for s in (-1, 1)] + [(s * (CHAIN_X + WHEEL - 14), 345) for s in (-1, 1)] + [(s * 80, CHAIN_ROW - 14) for s in (-1, 1)]
MAG_X, MAG_Y, MAG_Z = 360.0, 1014.0, (85.0, 604.0)    # the housing of the magazine; its roof clears the pot's cylinder, which stands over the widest tool of the top row


def rack(shop):
    """What carries the tool changer: a plate for the chain, bolted to the ends of the side
    walls, and a stand on the floor between them for the arm."""
    P, mid = "rack", 54
    wheels = [(x, z, 12.6 if x > 0 else 38) for x in (-CHAIN_X, CHAIN_X) for z in CHAIN_Z]      # the left two move to tighten the chain
    bolts = [(s * x, z, 7) for s in (-1, 1) for x in (282, 334) for z in (165, 300)]
    half = [(342, 105), (342, 328), (318, 328), (318, 378), (275, 465), (100, 465), (100, 572), (mid, 572), (mid, 198)]
    shop.plate(P, "Plate of the chain", 12, "y", 700, half + [(-x, z) for x, z in half[::-1]], wheels + bolts + [(PITCH + 12, 504.5, 4)] + [(x, z, 3.4) for x, z in GUIDE_POSTS + INNER_POSTS],
               "eight M12 into the ends of the side walls; milled where the axles of the wheels sit. The tool swings down through the gap in the middle")
    # Its motor is inside the loop, out of the way of the tool that swings down.
    shop.section(P, "Arm of the chain motor", "y", 712, 760, 126, 300, 160, 350, 4)
    mx, mz = CHAIN_MOTOR
    shop.rect(P, "Console of the chain motor", 8, "y", 760, 126, 290, 226, 360, [(mx, mz, 14)], "the motor is moved in slots to tighten the belt")
    shop.rect(P, "Slide of the left wheels", 8, "y", 712, -260, 184, -186, 447, [(-CHAIN_X, z, 12.6) for z in CHAIN_Z],
              "both left wheels sit on it; a screw pushes it out by up to 10 mm, which takes up 20 mm of worn chain")
    shop.rect(P, "Lug of the tensioner", 10, "x", -282, 712, 304, 722, 328, [(717, 316, 3.4)], "M8 for the screw that pushes the slide")
    # The lever that swings the pot down, and its cylinder over the top row.
    for x in (-mid, mid - 8):
        shop.plate(P, "Cheek of the pot's lever", 8, "x", x, [(670, 515), (700, 505), (716, 505), (716, 536), (PUSH[0] + 16, 536), (PUSH[0] + 16, 583), (703, 583), (670, 550)],
                   [(*HINGE, 7), (*PUSH, 8)] + ([(HINGE[0], HINGE[1] + 13, 4), (HINGE[0] + 13, HINGE[1], 4)] if x < 0 else []), "bushes of bronze for the hinge pin of 10 mm and for one trunnion of the cylinder" + ("; two switches look at the lever through it" if x < 0 else ""))
    # Two screws end the swing of the lever, not the cylinder: they set the pot level and upright.
    shop.rect(P, "Stop of the lever, up", 10, "y", HINGE[0] - 17, 30, HINGE[1] + 8, mid - 8, HINGE[1] + 24, [(38, HINGE[1] + 16, 3.4)], "M8 x 25 with a nut: sets the pot level")
    shop.rect(P, "Stop of the lever, down", 8, "z", HINGE[1] - 15, 30, HINGE[0] + 8, mid - 8, HINGE[0] + 24, [(38, HINGE[0] + 16, 3.4)], "M8 x 25 with a nut: sets the pot upright")
    # The stand of the arm.
    y0, y1 = ARM - 65, ARM + 65
    for x in (-74, 62):
        shop.plate(P, "Side of the arm stand", 12, "x", x, [(y0, fall(y0)), (y1, fall(y1)), (y1, 240), (y0, 240)], [(ARM, 150, 28)], "stands on the floor, welded round")
    shop.rect(P, "Front of the arm stand", 12, "y", y0, -62, fall(y0) + 12 * math.tan(SLOPE), 62, 240)
    shop.rect(P, "Top of the arm stand", 20, "z", 240, -80, y0 - 5, 158, y1 + 5, [(0, ARM, 22)], "milled and bored after welding; the gearbox stands in its opening")
    mx, my = swing.DRIVE[0], ARM + swing.DRIVE[1]
    shop.pieces[-1].solid -= box(mx - 30.5, my - 30.5, 239, mx + 30.5, my + 30.5, 261)
    shop.pieces[-1].windows.append([(mx - 30.5, my - 30.5), (mx + 30.5, my - 30.5), (mx + 30.5, my + 30.5), (mx - 30.5, my + 30.5)])
    z0, z1 = (ARM_FACE + q for q in swing.PLATE)
    shop.rect(P, "Bearing plate of the arm", z1 - z0, "z", z0, -80, y0 - 5, 70, y1 + 5, [(0, ARM, 40)] + [(x, ARM + y, 4.2) for x, y in swing.POSTS], "over the belt; bored together with the stand")
    for x, y in swing.POSTS:
        shop.turned(P, "Post of the bearing plate", "z", (x, ARM + y), 7, 260, z0, 4.2, "M8 through it")


def swap_arm(shop):
    """The arm with a jaw at each end, drawn parked, along X. A jaw takes a tool by its
    gripper groove; it opens the way the arm turns to the tools."""
    swing.draw(shop, ARM, ARM_FACE)


def covers(shop, d):
    """Folded sheet: keeps swarf and water where they belong and carries no load."""
    L = reach(d)
    # Everything that falls into the bed ends on the conveyor. Its floor runs out to the lip at
    # 35 degrees; SLIDE closes it in to the width of the trough, the slides over the ledges
    # fall inwards as well as to the front. No sheet lies under the edge of the one before it.
    ledge, tan = (lambda y: JOINT + (y + 62) * math.tan(SLOPE)), math.tan(SLOPE)
    n, back, rise = SLIDE
    lip, side_ = fall(LIP) + 3, BED - 2
    for s in (-1, 1):
        shop.facet("covers", "Corner slide of the bed", 3, [(s * n, LIP, lip), (s * side_, LIP, lip + (side_ - n) * rise), (s * side_, back, fall(back) + 3)], "stainless; brings chips from the sides of the floor to the trough")
        shop.fold("covers", "Chute beside the conveyor", 3, "y", [(s * side_, lip + (side_ - n) * rise + 40), (s * side_, lip + (side_ - n) * rise - 5), (s * (n - 1), lip - 5), (s * (n - 1), -455)], -314, LIP, note="stainless; its lower edge hangs in the trough")
        a, b = (JOINT - fall(0)) / tan, 610
        shop.plate("covers", "Strip over the joint", 2, "x", 248 if s > 0 else -250, [(108, JOINT + 2), (a, JOINT + 2), (b, fall(b) + 2), (684, fall(b) + 2), (684, fall(b) + 45), (b - 14, fall(b) + 45), (a - 14, JOINT + 45), (108, JOINT + 45)],
                   note="stainless, screwed to the side wall over a bead of sealant: keeps swarf and water out of the gap")
        shop.fold("covers", "Slide over the side plate", 2, "y", [(s * 247, JOINT + 16), (s * (CENTRE - 1), JOINT + 1), (s * (CENTRE - 1), JOINT - 10)], 93, (JOINT - 2 - fall(0)) / tan, note="stainless; covers the level edge between the floor and the side wall")
        up = lambda x: (8 if d.get('stock_bed')=='pad500' else 3) + (x - side_) * SLIDE_IN
        o = HALF - 3
        shop.facet("covers", "Slide over the front ledge", 3, [(s * side_, -329, ledge(-329) + up(side_)), (s * o, -329, ledge(-329) + up(o)), (s * o, -64, ledge(-64) + up(o)), (s * side_, -64, ledge(-64) + up(side_))],
                   "stainless; falls to the front and to the middle")
        shop.facet("covers", "Slide behind the A block", 3, [(s * side_, 63, JOINT + up(side_)), (s * o, 63, JOINT + up(o)), (s * o, 91, JOINT + up(o)), (s * side_, 91, JOINT + up(side_))], "stainless; nothing stays between the motor and the wall")
        high = up(o) + 45
        shop.plate("covers", "Drip rim, side", 3, "x", s * (HALF + 1.5) - 1.5, [(-333, ledge(-333) - 25), (-66, ledge(-66) - 25), (-66, ledge(-66) + high), (-333, ledge(-333) + high)], note="stainless, sealed and screwed to the outside")
        shop.rect("covers", "Drip rim, rear", 3, "x", s * (HALF + 1.5) - 1.5, 66, JOINT - 25, 92, JOINT + high, note="stainless, sealed and screwed to the outside")
        x0, x1 = (385,425) if s > 0 else (-425,-385)
        shop.fold("covers", "Hood of the " + ("belt shaft" if s > 0 else "ring encoder") + " of A", 2, "x", [(-64, JOINT), (-64, 66), (-34, 108), (34, 108), (64, 66), (64, JOINT)], x0, x1, note="stainless, stands in a bead of sealant; seal to the belt backplate")
        shop.rect("covers", "Drip rim, middle", 3, "x", s * (HALF + 1.5) - 1.5, -66, JOINT - 25, 66, JOINT + 10, note="stainless, sealed and screwed to the outside; closes the rim below the hood")
        shop.plate("covers", "Drip collar of a hood", 3, "x", s * (HALF + 1.5) - 1.5, [(-85, JOINT + 30), (-85, 75), (-43, 130), (43, 130), (85, 75), (85, JOINT + 30)],
                   windows=[[(-65, JOINT + 29), (-65, 66.5), (-34.5, 109), (34.5, 109), (65, 66.5), (65, JOINT + 29)]], note="stainless, soldered on: water on the hood drops off inside the rim")
    z0, up = ledge(-330), 3 + (HALF - 3 - side_) * SLIDE_IN
    shop.plate("covers", "Rim, front", 3, "y", -333, [(-HALF, z0 - 25), (HALF, z0 - 25), (HALF, z0 + up + 9), (BED, z0 + 12), (-BED, z0 + 12), (-HALF, z0 + up + 9)], note="stainless, sealed and screwed to the front; the apron of the enclosure hangs over it")
    shop.fold("covers", "Drip edge of the front", 2, "x", [(-313.5, -385), (-306, -400), (-306, -455)], 1 - n, n - 1, note="stainless; what runs down the front plate ends in the trough, not before it")
    shop.fold("covers", "Drip edge of the floor", 2, "x", [(LIP - 1.5, fall(LIP) - 2), (LIP - 1.5, -455)], 1 - n, n - 1, note="stainless; nothing runs back under the floor")
    shop.rect("covers", "Lid of the hand holes", 3, "y", -333, -134, -570, 134, -440, note="with a seal, bolted on")
    shop.fold("covers", "Shelf of the Y chain", 3, "y", [(HALF + 1.5, 225), (HALF + 1.5, 279.5), (HALF + 65 + (10 if d.get("y_outboard") else 0), 279.5)], -20, 260)
    if d.get("nine"): return
    x = Y_SCREW + 33.5                                 # on the edge of the nut plate
    shop.fold("bridge covers", "Bracket of the Y chain", 3, "y", [(x, Y_HIGH + 36), (x, 362), (HALF + 63, 362)], Y_NUT[0], 240, note="carries the moving end of the chain")
    shop.rect("bridge covers", "Rear cover", 3, "y", 350, -244, 456, 244, 638, note="flat, on a bead of sealant: at the tool change the lever of the pot stands 7 mm behind it")
    shop.fold("bridge covers", "Hood of the X motor", 2, "x", [(122, 500), (122, 616), (222, 616), (222, 500)], L + 26, L + 150)
    shop.rect("covers", "Wall under the shutter", 2, "y", 362, -247, fall(364) + 1, 247, 150, note="stainless; keeps swarf from the arm")
    # Its two leaves slide down behind each other, or the floor would be in their way.
    shop.fold("shutter", "Upper leaf of the shutter", 2, "x", [(331, 431), (341, 431), (341, 304)], -246, 246, note="stainless")
    shop.fold("shutter lower", "Lower leaf of the shutter", 2, "x", [(346, 310), (346, 160), (356, 160)], -246, 246, note="stainless")
    m, y1, (z0, z1) = MAG_X, MAG_Y, MAG_Z
    P = "magazine cover"
    for s in (-1,1):
        side = m if s > 0 else -m-2
        # Leave a step over the electrical roof. The first removable blade
        # clears the motor laterally. The second slides towards -Y first.
        holes = [(y,z,2.25) for y in (739,753) for z in (320,460)]
        shop.plate(P, "Side of the magazine", 2, "x", side,
                   [(700,91),(770,91),(770,z0),(y1,z0),(y1,z1),(700,z1),
                    (700,452),(770,452),(770,328),(700,328)], holes,
                   "Seal to the trough. Four M4 clearance holes for service straps. Check captive hardware inside.")
        def span(lo, hi):
            return (lo,hi) if s>0 else (-hi,-lo)
        shop.rect(P, "Inner cheek of Y recess", 2, "x", span(318,320)[0], 712,328,731.5,452)
        for z in (326,452):
            shop.rect(P, "End of the recess", 2, "z", z, span(318,m)[0], 712 if z<400 else 700,
                      span(318,m)[1],734)
        shop.rect(P, "Y service blade", 2, "y", 732, span(318,m+2)[0],328.5,span(318,m+2)[1],451.5,
                  note="Join to the front insert and strap. Withdraw outwards before moving the rear insert.")
        for front, y, lo, hi in ((True,739,734,745),(False,753,745.5,769.5)):
            which = "front" if front else "rear"
            shop.rect(P, "Y service insert, "+which, 2, "x", side, lo,328.5,hi,451.5,
                      note="Join to matching strap. Allow for the seal. Slide rear insert 10 mm forward before lifting out sideways.")
            shop.rect(P, "Y service strap, "+which, 2, "x", span(m+2,m+4)[0],
                      732 if front else 745.5,312,745 if front else 761,468,
                      [(y,z,2.25) for z in (320,460)], "Removable. Two M4 into captive hardware. Check head, flange and seal.")
        valve = [[(-101,517),(-59,517),(-59,576),(-101,576)]] if s<0 else []
        sensor = [(PITCH+12,504.5,10)] if s>0 else []
        shop.plate(P, "Front of the magazine", 2, "y", 712,
                   [(s*x,z) for x,z in ((54,463),(262,463),(318,355),(318,454),(m,454),(m,z1-2),(54,z1-2))],
                   sensor, "Valve window on left. Index switch opening on right. Seal both penetrations.", valve)
        front = shop.pieces[-1]
        front.slots = front.windows[:]  # cover sheets have no automatic weld tabs
        if not shop.cut and sensor:
            front.solid -= rod("y",(PITCH+12,504.5),10,711,715)
    shop.rect("magazine cover", "Roof of the magazine", 2, "z", z1 - 2, -m, 712, m, y1)
    shop.fold("magazine cover", "Floor of the magazine", 2, "x", [(713, z0 + 13), (y1 - 6, z0 + 2), (y1 - 6, z0 - 10)], -m, m, note="stainless; falls to the rear: what drips from the tools runs off behind the electric cabinet, into the tank")


# The electric cabinet hangs on the back of the base, over the level part of the conveyor and
# under the magazine. The conveyor climbs right behind the middle of it, so only the two
# outer thirds have doors: they open beside it.
CABINET = {"x": 382.0, "door": 142.0, "y": (716.0, 922.0), "z": (-415.0, 61.0), "plate": 727.0,
           "rows": (-130.0, -370.0), "panes": ((-35.0, 35.0), (-285.0, -215.0))}      # lower edges of the two rows of drives, and the windows before their lamps


def cabinet(shop, inset=False):
    P, (y0, y1), (z0, z1), X, D = "cabinet", CABINET["y"], CABINET["z"], CABINET["x"], CABINET["door"]
    shop.rect(P, "Back of the cabinet", 2, "y", y0, -X, z0, X, z1)
    shop.rect(P, "Mounting plate", 3, "y", CABINET["plate"] - 3, -X + 10, z0 + 12, X - 10, z1 - 12, note="galvanised, on eight bolts")
    shop.rect(P, "Bottom of the cabinet", 2, "z", z0, -X, y0 + 2, X, y1 - 3, [(x, 780, 22) for x in (-250, 250)], "cable glands")
    shop.fold(P, "Roof of the cabinet", 2, "x", [(y0 - 8, z1 + 26), (y0 - 8, z1 + 16), (y1 + 14, z1 + 1), (y1 + 14, z1 - 12)], -X - 10, X + 10, note="falls to the rear and hangs over the doors: what drips from a tool runs off behind them")
    for s in (-1, 1):
        shop.rect(P, "Side of the cabinet", 2, "x", s * (X - 1) - 1, y0 + 2, z0 + 2, y1 - 3, z1)
        shop.fold(P, "Post beside the door", 2, "z", [(s * (D - 12), 880), (s * (D - 12), y1 - 4), (s * (D + 10), y1 - 4)], z0 + 2, z1, note="the seal of the door lies on it")
        if inset:
            # Flush M12 heads, installed before the cabinet. Keep the toes clear.
            a,b=sorted((s*264,s*372))
            shop.rect(P, "Foot of the bracket", 10, "y",700,a,-462,b,-338,
                      [(s*x,z,7) for x in (282,354) for z in (-444,-356)],
                      "Countersink for four flush M12 into 25.4 end wall. Fit before cabinet.")
            shop.plate(P, "Bracket of the cabinet",10,"x",s*300-5,
                       [(710,-462),(740,-462),(905,-435),(905,-425),(710,-425)])
        else:
            shop.rect(P, "Foot of the bracket", 10, "y", 700, *((250, -575, 350, -420) if s > 0 else (-350, -575, -250, -420)), [(s * x, z, 7) for x in (268, 332) for z in (-555, -440)], "four M12 into the back of the base")
            shop.plate(P, "Bracket of the cabinet", 10, "x", s * 300 - 5, [(710, -575), (740, -575), (905, -435), (905, -425), (710, -425)])
        shop.rect(P, "Rail of the bracket", 10, "z", -425, s * 300 - 25, 710, s * 300 + 25, 905, note="rubber mounts between this and the cabinet keep the machine's shaking out of it")
        x0, x1 = sorted((s * D, s * X))
        shop.plate("door right" if s > 0 else "door left", "Door", 2, "y", y1 - 2, [(x0, z0 + 2), (x1, z0 + 2), (x1, z1 - 2), (x0, z1 - 2)], windows=[[(x0 + 28, a), (x1 - 28, a), (x1 - 28, b), (x0 + 28, b)] for a, b in CABINET["panes"]],
                   note="hinges outside, sealed all round; polycarbonate in the windows")
    shop.rect(P, "Middle panel", 2, "y", y1 - 2, -D + 2, z0 + 2, D - 2, z1 - 2, note="screwed on: roll the conveyor out to take it off. Carries the cooler")


# The enclosure. It stands on rubber mounts on the base and touches nothing that moves. In front
# it is as wide as the base and reaches so far out that a part of 350 x 400 mm swings behind the
# door; behind SHOULDER it is wider, for the motor of X and the chain of Y. The door lifts up
# behind the front panel, so nothing sticks out beside or before the machine.
# `front`, `left`..: outer faces. `door`: its middle, half its width, bottom and top when it is shut,
# and how far it lifts. `apron`: height of the sheet in front, where it meets the slides over the
# ledges, so that both run into one valley, and at the panel.
CABIN = {"front": -470.0, "left": -512.0, "right": 526.0, "back": 766.0, "top": 1310.0, "shoulder": -152.0, "side": 388.0, "sill": -88.0, "open": (330.0, 470.0), "chamfer": (1136.0, -312.0),
         "door": (-444.0, 354.0, -106.0, 486.0), "lift": 590.0, "pane": 12.0, "apron_slope": 0.55, "apron": (-316.4, -265.1, -466.5, -180.0), "gutter": (170.0, 0.05),
         "window": (-430.0, -196.0, 60.0, 440.0)}


def cabin(d):
    # Clear the full front/top ram corner at Y-200, Z+326 without
    # raising the roof or changing the opening or the door guides.
    if d.get("neck"):
        return dict(CABIN,top=1350.,chamfer=(1176.,-360.))
    return dict(CABIN,top=1350.,chamfer=(1176.,-312.)) if d.get("stiff") else CABIN


def enclosure(shop,d):
    """Sheet, 2 mm, folded at its edges; panes of polycarbonate, 12 mm, held by 28 mm all round."""
    C = cabin(d)
    t, y0, y1, top, S, sh = 2, C["front"], C["back"], C["top"], C["side"], C["shoulder"]
    n, side_, o = SLIDE[0], BED - 2, HALF - 3
    a, za, b, zb = C["apron"]
    wide, high = C["open"]
    zc, yc = C["chamfer"]
    lean = lambda y: 232 - (y + 150) * 114 / 242       # under the front of a wall
    gutter = lambda y: C["gutter"][0] + (y + 150) * C["gutter"][1]
    # The floor in front of the base: it falls to the base and to the middle.
    shop.fold("cabin floor", "Apron", 3, "x", [(b, -128), (b, zb - 1.7), (-311, za - (-311 - a) * (zb - za) / (a - b) - 1.7), (-311, za - 34)], -side_, side_, note="stainless; in front it stands up on the back of the panel to the tray, at the base it hangs into the trough")
    lift = (o - side_) * C["apron_slope"]
    for s in (-1, 1):
        shop.facet("cabin floor", "Side of the apron", 3, [(s * side_, a, za), (s * o, a, za + lift), (s * o, b, zb + lift), (s * side_, b, zb)], "stainless; welded to the apron, sealed to the side")
        x = C["right"] - t if s > 0 else -C["left"] - t
        shop.facet("cabin floor", "Gutter beside a wall", 2, [(s * (HALF + 0.5), sh + 4, gutter(sh + 4)), (s * x, sh + 4, gutter(sh + 4) + 14), (s * x, 700, gutter(700) + 14), (s * (HALF + 0.5), 700, gutter(700))],
                   "stainless, in a bead of sealant on the outside of the wall; takes what runs off the top of the wall and leads it to the front")
        shop.rect("cabin floor", "End of the gutter", 2, "y", 698, *sorted((s * (HALF + 0.5), s * x))[:1], gutter(700) - 4, sorted((s * (HALF + 0.5), s * x))[1], gutter(700) + 40)
        shop.fold("cabin floor", "Spout of the gutter", 2, "y", [(s * (HALF + 3), 169), (s * (o - 6), 162), (s * (o - 9), 150)], sh + 5, -112, note="stainless; through the opening in the side, over the slide")
        for y in (150, 560):
            shop.fold("cabin right" if s > 0 else "cabin left", "Foot of the enclosure", 5, "y", [(s * (HALF + 2.5), 70), (s * (HALF + 2.5), 140), (s * (x - 4), 140)], y, y + 60, note="two M8 into the wall; a rubber mount under the side panel")
    for x in (-200, 200):
        shop.fold("cabin front", "Foot of the front", 5, "x", [(-335.5, -400), (-335.5, -330), (b + 4, -330)], x - 30, x + 30, note="two M8 into the front plate; a rubber mount under the front panel")
    # In front: one panel with the opening for the door, and the slope to the roof.
    shop.plate("cabin front", "Front panel", t, "y", y0, [(-S, -340), (S, -340), (S, zc), (-S, zc)], note="its edges folded back by 15 mm", windows=[[(-wide, C["sill"]), (wide, C["sill"]), (wide, high), (-wide, high)]])
    shop.slant("cabin front", "Slope of the front", t, "x", (y0, zc), (yc, top), -S, S, "carries the lamp")
    # The door's guides end over the sides of the apron.
    y, half, d0, d1 = C["door"]
    low_ = zb + lift + 3.5
    for s in (-1, 1):
        shop.fold("cabin front", "Guide of the door", 2, "z", [(s * 340, y0 + 2), (s * 340, y - 12), (s * 383, y - 12), (s * 383, y + 12), (s * 340, y + 12)], low_, zc - 4, note="stainless, lined with plastic; a constant-force spring at the top of each carries half the door, the lock sits on the right one")
        for y2, name in ((y - 11, "Wiper of the door, outside"), (y + 8, "Wiper of the door, inside")):
            shop.rubber(name, "z", [(s * 340, y2), (s * 346, y2), (s * 346, y2 + 3), (s * 340, y2 + 3)], low_ + 2, 490, "strip 6 x 3", "in the guide, on the face of the door")
        shop.plate("cabin front", "Rim over the side of the apron", t, "y", y0 + t, [(s * side_, zb), (s * o, zb + lift), (s * o, low_), (s * 336, low_), (s * 336, -128), (s * side_, -128)], note="stainless; on the back of the panel, in a bead of sealant")
        shop.rect("cabin front", "End of the tray", 3, "x", 336 if s > 0 else -339, y0 + 2, -128, y0 + 12, d0 - 3, note="stainless; welded to tray, lip and guide")
    # Below, a double fold: a lip stands in front of a tray, and a hook on the door comes down over
    # it. The tray empties through its floor behind the lip's lower half, which hangs over the apron.
    shop.plate("cabin front", "Lip under the door", t, "y", y0 + 10, [(-250, -166), (250, -166), (336, -124), (336, -99), (-336, -99), (-336, -124)], note="stainless; what is behind it runs out below, on the apron")
    shop.fold("cabin front", "Tray behind the lip", t, "x", [(y0 + 3, -128), (y0 + 3, -112), (y0 + 10.4, -124)], -336, 336, note="stainless; tight on the panel, welded to the lip between its slots, too steep for anything to stay on it")
    tray = shop.pieces[-1]
    flat = max(v for u, v in tray.flat)
    for x in range(-325, 326, 50):
        x0, x1 = max(x - 21, -333), min(x + 21, 333)
        tray.solid -= box(x0, y0 + 5.5, -135, x1, y0 + 12, -105)
        tray.slots.append([(x0 + 336, flat - 8.5), (x1 + 336, flat - 8.5), (x1 + 336, flat), (x0 + 336, flat)])
    # Above: a flap hangs from the panel into the channel on top of the door, over its low front edge.
    shop.rubber("Flap over the door", "x", [(y0 + 2, 530), (y0 + 2, 511), (y0 + 22.5, 492), (y0 + 23.9, 493.5), (y0 + 4, 511.9), (y0 + 4, 530)], -338, 338, "sheet 2 mm, 48 wide", "the door bends it up as it opens; it falls back into the channel when it is shut")
    shop.rect("cabin front", "Strip of the flap", 3, "y", y0 + 4, -338, 513, 338, 529, [(x, 521, 2.5) for x in range(-300, 301, 100)], "stainless; clamps the flap")
    # The sides. In front they stand inside the rim of the base and close round the hoods.
    ledge = lambda y: JOINT + (y + 62) * math.tan(SLOPE) + 3 + (o - side_) * SLIDE_IN
    w0, w1, z0, z1 = C["window"]
    hood = [(-66.5, 67), (-35, 110.5), (35, 110.5), (66.5, 67)]
    side = [(y0 + t, -340), (-336, -340), (-336, ledge(-330) + 8), (-66.5, ledge(-62) + 6), *hood, (66.5, ledge(-62) + 6), (90, ledge(-62) + 6), (90, lean(90) - 1), (sh, lean(-150) - 1), (sh, top - t), (yc, top - t), (y0 + t, zc)]
    hole = [(sh + 5, 158), (-112, 158), (-112, 190), (sh + 5, 190)]
    for s, P, out in ((-1, "cabin left", C["left"]), (1, "cabin right", C["right"])):
        shop.plate(P, "Side, front", t, "x", S - t if s > 0 else -S, side, note="stainless; sealed to the wall and round the A cartridge hood", windows=[[(w0, z0), (w1, z0), (w1, z1), (w0, z1)], hole])
        shop.plate(P, "Side, rear", t, "x", out - t if s > 0 else out, [(sh, 150), (y1 - t, 150), (y1 - t, top - t), (sh, top - t)], [(y, z, 5) for y in (sh + 30, 300, y1 - 40) for z in (240, top - 40)], "six knobs: comes off to reach rail, screw and motor of Y")
        x0, x1 = sorted((s * S, out))
        shop.rect("cabin front", "Shoulder", t, "y", sh - t, x0, 150, x1, top - t)
    shop.plate("cabin top", "Roof", t, "z", top - t, [(-S, yc), (S, yc), (S, sh - t), (C["right"], sh - t), (C["right"], y1), (C["left"], y1), (C["left"], sh - t), (-S, sh - t)], [(120, 560, 62)], "falls 5 mm to the back; round opening for the mist extractor")
    m = MAG_X + 4
    shop.plate("cabin back", "Back panel", t, "y", y1 - t, [(C["left"], 142), (-m, 142), (-m, MAG_Z[1] + 2), (m, MAG_Z[1] + 2), (m, 142), (C["right"], 142), (C["right"], top - t), (C["left"], top - t)], note="closes round the magazine on three sides, open below for the lowest row of the chain; a brush seals it to the housing")
    # The door: a frame round its pane. Its sheets stand up over its top and make a channel there.
    pane = [(-half + 62, d0 + 70), (half - 62, d0 + 70), (half - 62, d1 - 62), (-half + 62, d1 - 62)]
    floor, low, tall = d1 - 8, d1 + 6, d1 + 26
    weeps = [[(x - 42, floor), (x + 42, floor), (x + 42, floor + 8), (x - 42, floor + 8)] for x in range(-300, 301, 100)]
    for at, name, up, open_ in ((y - 8, "Door, outside", low, [pane]), (y + 6, "Door, inside", tall, [pane, *weeps])):
        shop.plate("cabin door", name, t, "y", at, [(-half, d0), (half, d0), (half, up), (-half, up)], windows=open_, note="the pane between the two sheets, glass 5 mm on its wet side" + ("; the slots empty the channel to the inside" if up == tall else ""))
    for s in (-1, 1):
        shop.rect("cabin door", "Edge of the door", t, "x", s * (half - 1) - 1, y - 6, d0, y + 6, low)
    shop.slant("cabin door", "Floor of the channel", t, "x", (y - 6, floor + 8), (y + 7, floor - 0.67), -half + 2, half - 2, "stainless; falls to the slots")
    shop.fold("cabin door", "Hood over the slots", t, "x", [(y + 9, floor + 22), (y + 9, floor + 13), (y + 16, floor + 9), (y + 16, floor - 28)], -336, 336, note="stainless; welded to the door over the slots of the channel, open below")
    shop.fold("cabin door", "Hook over the lip", t, "x", [(y - 9, d0), (y - 9, d0 + 13), (y - 20, d0 + 13), (y - 20, d0 - 1)], -338, 338, note="stainless; welded to the door, it comes down over the lip on the sill")
    shop.fold("cabin door", "Drip edge of the door", t, "x", [(y - 6, d0 + 1), (y + 7, d0 + 1), (y + 7, d0 - 12)], -half + 2, half - 2, note="stainless; lets the water drop on the apron")


# The conveyor's way in (y, z), along the bottom of its trough: level through the base,
# up behind the magazine, and a short head that drops the chips into a bin.
WAY = [(-312.0, -577.0), (1066.0, -577.0), (1389.0, -17.5), (1510.0, -17.5)]
DEEP = 145.0                                           # height of the trough


def beside(way, by):
    """The same way, `by` further up (and to the left where it climbs)."""
    out = []
    for i, p in enumerate(way):
        n = []
        for a, b in ((way[max(i - 1, 0)], p), (p, way[min(i + 1, len(way) - 1)])):
            if a != b:
                l = math.dist(a, b)
                n.append(((a[1] - b[1]) / l, (b[0] - a[0]) / l))
        x, y = sum(q[0] for q in n) / len(n), sum(q[1] for q in n) / len(n)
        out.append((p[0] + x * by / (x * x + y * y), p[1] + y * by / (x * x + y * y)))
    return out


def conveyor(shop, way=WAY, deep=DEEP):
    """A hinged steel belt in a watertight trough. It is pulled out to the back in one piece."""
    P, w, low, top = "conveyor", 128.0, way, beside(way, deep)
    for x in (-w, w - 3):
        shop.plate(P, "Side of the trough", 3, "x", x, low + top[::-1], note="stainless")
    for i, name in enumerate(("level", "climbing", "head")):
        a, b, c, e = low[i], low[i + 1], top[i], top[i + 1]
        if i == 2:
            b = (1435.0, b[1])                         # open below its end: here the chips fall out
        shop.slant(P, f"Bottom, {name}", 3, "x", b, a, -w + 3, w - 3, "stainless" if i else "stainless; perforated from 720 to 990, over the coolant tank")
        if i == 0:
            c = (LIP + 4.0, c[1])                      # open where the chips fall in
        shop.slant(P, f"Cover, {name}", 2, "x", c, e, -w + 3, w - 3, "bolted on")
    shop.rect(P, "Front end", 3, "y", low[0][0], -w + 3, low[0][1] + 3, w - 3, top[0][1], note="stainless")
    shop.rect(P, "Rear end", 3, "y", low[3][0] - 3, -w + 3, low[3][1], w - 3, top[3][1] - 2, note="stainless")
    for s in (-1, 1):
        shop.section(P, "Leg", "z", -700, low[2][1], s * 108 - 15, 1375, s * 108 + 15, 1405, 3)


TEKNIC = "Teknic CPM-ECHP-3436J-ELNB, NEMA 34"


def bought(d):
    xscrew, xthread = ((204,546),nine_thread(d)) if d.get("nine") else (X_SCREW,X_THREAD)
    """Guides, screws and drives, as plain bodies: they give the drawing its scale."""
    shop = Shop()
    zs, xs, end = (546 - d["rails"], 546 + d["rails"]), d["apart"], 380 if d.get("long_x") else 360
    zblock, zr, centers, ends, _ = z_layout(d)

    def add(name, solid, stock, note="", part="bought"):
        shop.pieces.append(Piece(part, name, "bought", 0, solid, [(0, 0), (1, 0), (1, 1), (0, 1)], stock=stock, note=note))

    if d.get("neck"):
        for sign in (-1,1):
            shop.rect("bought","Setter adapter",2,"x",WALL-2 if sign>0 else -WALL,
                      174,44,246,122,[(208,94,6)],
                      "Flush plate over existing Ø43 port. Seal cable entry. Confirm mounting, optics and calibration with supplier.")
            lo,hi=sorted((sign*(WALL-32),sign*(WALL-2)))
            add("Setter optical head",box(lo,201,55,hi,231,85),"30 mm envelope",
                "Beam at Y216 Z70. Allow 3.6 mm extra for the optical nose.")
    def rail(name, axis, at, base, up, a, b, LM=LM, line=LM_RAIL, guide="THK SPS20LR", bolt="M6"):
        """`at`: its middle across; `base`: where it lies; `up`: which way its blocks are."""
        half = line + [(-x, z) for x, z in line[::-1]]
        long = b - a
        solid = poly([(at + x, base + up * z) for x, z in half] if axis != "x" else [(base + up * z, at + x) for x, z in half], axis, a, long)
        add(name, solid, f"{guide}, rail {long:g} long", f"{long / LM['F']:.0f} bolts {bolt}, {LM['F']:g} apart")

    def block(name, axis, at, base, up, mid, LM=LM, line=LM_RAIL, guide="THK SPS20LR", note="26 kN dynamic, 65.3 kN static in each direction; preload C0; six bolts M6"):
        w, h, l, f, k = LM["W"] / 2, LM["M"], LM["L"] / 2, LM["H3"], LM["M1"] / 16
        hole = [(x + 0.8, z) if z < 13.2 * k else (x + 0.3, z + 0.9) for x, z in line if z > 4.2 * k]
        out = [(w, f), (w, h), (-w, h), (-w, f), (-hole[0][0], f)] + [(-x, z) for x, z in hole] + hole[::-1] + [(hole[0][0], f)]
        solid = poly([(at + x, base + up * z) for x, z in out] if axis != "x" else [(base + up * z, at + x) for x, z in out], axis, mid - l, 2 * l)
        add(name, solid, guide, note)
    def screw(axis, at, a, b):
        w, r = b + SEAT[axis], SCREW[axis] / 2
        extra=28 if axis=="x" and paired_x(d) else 0
        return (rod(axis, at, r, a, w) + rod(axis, at, 7.5, a - 22, a)
                + rod(axis, at, FIXED[axis][4], w, w + FIXED[axis][1] + extra + FIXED[axis][3])
                + rod(axis, at, 7, w, b + MOTOR[axis] + extra - COUPLING[axis] + 13))

    def nut(axis, at, face, flat):
        """Nut of a 32 mm screw; its flange lies on `face`. `flat`: half its size across and up."""
        v = [(min(max(40 * math.cos(q), -flat[0]), flat[0]), min(max(40 * math.sin(q), -flat[1]), flat[1])) for q in (2 * math.pi * k / 72 for k in range(72))]
        solid = rod(axis, at, 25, face - 45, face) + poly([(at[0] + p, at[1] + q) for p, q in v], axis, face, 12)
        return solid - rod(axis, at, 16, face - 46, face + 13)

    def anchor(axis,at,start,grip,length):
        # Local coordinate points away from the head along X mount screw,
        # downwards for Y. Threads shown at the pilot diameter.
        sign=1 if axis=="x" else -1
        def cylinder(r,lo,hi):
            return rod("y" if axis=="x" else "z", at, r,*sorted((start+sign*lo,start+sign*hi)))
        shank=cylinder(4,0,grip)+cylinder(3.4,grip,length)
        head=cylinder(6.5,-8,0)-cylinder(3,-9,-4)
        add("Motor anchor, "+axis.upper(),shank+head,f"M8 × {length}, 10.9","Nominal grip "+str(grip)+" mm. Verify installed preload.")

    if d.get("feed_v2"):
        from mill_nine import x_anchors
        if paired_x(d):
            from mill_nine import float_anchors
            for at in float_anchors(d):
                fastener=rod("y",at,2.5,237,250)+rod("y",at,3,185,237)+rod("y",at,5,179,185)
                add("Floating anchor, X",fastener,"M6 × 65","52 mm grip. Verify sliding fit after mounting.")
            for u in (-21,21):
                for v in (-21,21):
                    at=(204+u,546+v)
                    fastener=rod("x",at,2.09,164,176)+rod("x",at,2.5,176,184)+rod("x",at,4.25,184,189)
                    add("Bearing cover screw, X",fastener,"M5 × 20","Install through Ø11 motor plate ports before coupling and servo.")
        for at in x_anchors(d):
            anchor("x",at,174,63,80)
        for side in (-1,1):
            for at in y_anchors(d,side):
                anchor("y",at,TOP+10,10,25)

    def servo_end(axis, at, a, b):
        """The bearings, the nut and the coupling of a screw whose thread goes from a to b."""
        w, m, A = b + SEAT[axis], b + MOTOR[axis], axis.upper()
        r, wide, rn, wn, end = FIXED[axis]
        big = axis != "z"
        pair = axis=="x" and paired_x(d)
        if pair:
            wide += 28
            m += 28
        bearing=rod(axis, at, r, w, w + wide)-rod(axis, at, end, w-1, w+wide+1)
        if not big and d.get("feed_v2"):
            for xy in z_anchors():
                bearing-=rod("z",xy,3.4,w-1,w+wide+1)
        add(f"Fixed bearing of the screw, {A}", bearing, "INA ZKLN2052-2RS-2AP-XL, matched 20 x 52 x 56" if pair else "INA ZKLN2052-2Z-XL, 20 x 52 x 28" if big else "INA ZKLF1560-2Z-XL, 15 x 60 x 25",
            "takes push and pull; clamped by its cover" if big else "takes push and pull; three M6 on 46 PCD. Provide a ground 20 mm shaft abutment and external chip protection")
        add(f"Locknut, {A}", rod(axis, at, rn, w + wide, w + wide + wn) - rod(axis, at, end, w + wide - 1, w + wide + wn + 1), "INA ZMA20/38, M20 x 1" if pair else "INA ZM20, M20 x 1" if big else "INA ZM15, M15 x 1", "torque from TPI 123, then its grub screws" if big else "10 Nm, then its grub screws")
        c = m - COUPLING[axis]
        add(f"Coupling, {A}", rod(axis, at, 15, c, c + 30) - rod(axis, at, 7, c - 1, c + 15) - rod(axis, at, 6.35 if big else 4.7625, c + 15, c + 31), "zero backlash, 30 x 30, bores 14 and " + ("12.7" if big else "9.525"), "clamped, no key; it takes no push")
        add(f"Floating bearing of the screw, {A}", rod(axis, at, 16, a - 17, a - 8) - rod(axis, at, 7.5, a - 18, a - 7), "6002-2RS, 15 x 32 x 9", "held on the screw by a circlip, slides in its housing")
    for s in (-1, 1):
        rail("Rail, Y", "y", s * Y_RAIL, TOP, 1, *Y_ENDS, LY, LY_RAIL, "THK SPS25LR", "M8")
        for y in Y_BLOCKS:
            block("Block, Y", "y", s * Y_RAIL, TOP, 1, y, LY, LY_RAIL, "THK SPS25LR", "42.4 kN dynamic, 110 kN static in each direction; preload C0; eight bolts M8")
        x, (a, b) = s * Y_SCREW, y_thread(d)
        add("Ballscrew, Y", screw("y", (x, Y_HIGH), a, b), f"32 x 5, {b - a:g} threaded", "two of them move the bridge together; ends turned to 15 in front and 20 at the motor")
        servo_end("y", (x, Y_HIGH), a, b)
        body = nut("y", (x, Y_HIGH), Y_NUT[1], (31, 40))
        if d.get("joint_mount"):
            for angle in (60,90,120,240,270,300):
                t = math.radians(angle)
                at = (x+32.5*math.cos(t),Y_HIGH+32.5*math.sin(t))
                body -= rod("y",at,4.5,230,244)
                bolt = rod("y",at,6.5,243,251)+rod("y",at,4,231,243)+rod("y",at,3.4,213,231)
                add("Nut screw, Y",bolt,"M8 × 30","Trial, 18 mm nominal penetration. Thread shown at pilot diameter.")
        add("Nut, Y",body,"32 x 5, DIN 69051, preloaded","Flange at Y231. Confirm pilot and six holes on 65 PCD.")
        h, m = SERVO["half"], b + MOTOR["y"]
        add("Servo motor, Y", box(x - h, m, Y_HIGH - h, x + h, m + SERVO["long"], Y_HIGH + h) + box(x - 35, m + SERVO["long"] - 50, Y_HIGH, x + 35, m + SERVO["long"] - 8, Y_HIGH + SERVO["plug"]), TEKNIC, "4.27 Nm at its peak, 1.7 Nm for good; four M5 into its mount; with the shaft seal where it can get wet")
        if zblock is LY:
            for z in centers:
                block("Block, Z", "z", s * zr, 62, 1, z, LY, LY_RAIL, "THK SPS25LR", "study, eight M8")
            rail("Rail, Z", "z", s * zr, 62, 1, *ends, LY, LY_RAIL, "THK SPS25LR", "M8")
        else:
            for z in centers:
                block("Block, Z", "z", s * zr, 62, 1, z)
            rail("Rail, Z", "z", s * zr, 62, 1, *ends, dict(LM,G=20.) if d.get("clear5") else LM)
        for z in zs:
            block("Block, X", "x", z, 275 if d.get("nine") and z>546 else 205, -1, s * xs, LY, LY_RAIL, "THK SPS25LR", "42.4 kN dynamic, 110 kN static in each direction; preload C0; eight bolts M8")
    for z in zs:
        rail("Rail, X", "x", z, 275 if d.get("nine") and z>546 else 205, -1, -end, end, LY, LY_RAIL, "THK SPS25LR", "M8")
    for axis, at, (a, b), note in (("x", xscrew, xthread, "ends turned to 15 on the left and 20 at the motor"), ("z", (0, Z_SCREW), Z_THREAD, "ends turned to 15, and to 14 with a key for the brake above the bearing")):
        add(f"Ballscrew, {axis.upper()}", screw(axis, at, a, b), f"{SCREW[axis]:g} x 5, {b - a:g} threaded", note)
        servo_end(axis, at, a, b)
    h, m, (y, z) = SERVO["half"], xthread[1] + motor_offset(d), xscrew
    if d.get("clear5"):
        face=x_nut(d)
        nx=nut("x",(y,z),face,(31,40))
        if d.get("dik"):
            from mill_nine import DIK_ANGLES
            flange=rod("x",(y,z),38,face,face+12)*box(face-1,y-29.5,z-40,face+13,y+29.5,z+40)
            nx=(flange+rod("x",(y,z),23,face-61,face))-rod("x",(y,z),16,face-62,face+13)
            for angle in DIK_ANGLES:
                t=math.radians(angle)
                at=(y+31.5*math.cos(t),z+31.5*math.sin(t))
                nx-=rod("x",at,3.3,face-1,face+13)+rod("x",at,5.5,face+5.5,face+13)
                bolt=rod("x",at,5,face+5.5,face+11.5)+rod("x",at,3,face,face+5.5)+rod("x",at,2.5,face-14.5,face)
                add("Nut screw, X",bolt,"M6 × 20","14.5 mm nominal engagement. Bench fit before installing motor.")
        elif d.get("feed_v2"):
            for angle in (60,90,120,240,270,300):
                t=math.radians(angle)
                at=(y+32.5*math.cos(t),z+32.5*math.sin(t))
                nx-=rod("x",at,4.5,face-1,face+13)
                bolt=rod("x",at,6.5,face+12,face+20)+rod("x",at,4,face,face+12)+rod("x",at,3.4,face-18,face)
                add("Nut screw, X",bolt,"M8 × 30","18 mm engagement in the welded boss. Install before fitting saddle.")
        add("Nut, X", nx, "THK DIK3205-8, preloaded" if d.get("dik") else "32 x 5, preloaded", "Flats front and back. Confirm lubricant connection before assembly.")
        f = z_nut(d)
        body = rod("z",(0,Z_SCREW),18,f-40,f)+rod("z",(0,Z_SCREW),27,f,f+11)
        add("Nut, Z", body-rod("z",(0,Z_SCREW),10,f-41,f+12), "20 x 5", "confirm flange, return and grease fittings")
    # The recessed drive clocks the connector toward +Y, under the upper seat.
    start, end = m + SERVO["long"] - 50, m + SERVO["long"] - 8
    plug = (box(start,y,z-35,end,y+SERVO["plug"],z+35) if d.get("nine") else
            box(start,y-35,z,end,y+35,z+SERVO["plug"]))
    add("Servo motor, X", box(m, y - h, z - h, m + SERVO["long"], y + h, z + h) + plug, TEKNIC, "as on Y")
    h, m, k = SERVO_Z["half"], Z_THREAD[1] + MOTOR["z"], Z_THREAD[1] + BRAKE["from"]
    add("Servo motor, Z", box(-h, Z_SCREW - h, m, h, Z_SCREW + h, m + SERVO_Z["long"]) + box(-h, Z_SCREW, m + SERVO_Z["long"] - 51, h, Z_SCREW + SERVO_Z["plug"], m + SERVO_Z["long"]), "Teknic CPM-ECHP-2346F-ELNB, NEMA 23", "4.38 Nm at its peak, 0.99 Nm for good; check holding duty with the actual head mass")
    add("Brake of Z", rod("z", (0, Z_SCREW), BRAKE["r"], k, k + BRAKE["long"]) - rod("z", (0, Z_SCREW), 11, k - 1, k + BRAKE["long"] + 1), "mayr ROBA-stop-M 2/891.011.0, 24 V, bore 14",
        "2 Nm by springs, open with current; three M4 on 66; switch it on the DC side, or it closes ten times slower")
    if d.get("c_seat"):
        from mill_c_table import parts as cartridge
        shop.pieces.extend(cartridge())
    else:
        add("Torque motor, C", rod("z",(0,0),C_R,-d["depth"]+d["floor"]+PIVOT,-32),"Ø210 reserve")
        add("Table with ring encoder, C",rod("z",(0,0),TABLE,-30,0),"Ø260")
    if d.get("stock_bed")=="pad500":
        from mill_conveyor_rails import WAY as conveyor_way
    else:
        conveyor_way = d.get("conveyor_way", WAY)
    lift = conveyor_way[-1][1]-WAY[-1][1]
    belt = beside(conveyor_way, 88), beside(conveyor_way, 18)
    trim = lambda q: [(-262.0, q[0][1]), *q[1:3], (1455.0, q[3][1])]
    for q, name in zip(belt, ("Hinged belt, upper run", "Hinged belt, lower run")):
        q = trim(q)
        add(name, poly(q + trim(beside(conveyor_way, 91 if name.endswith("upper run") else 15))[::-1], "x", -105, 210), "steel, 40 mm pitch, 210 wide", part="conveyor")
    for y, z in ((-262, conveyor_way[0][1] + 53), (1455, conveyor_way[3][1] + 53)):
        add("Sprocket shaft of the conveyor", rod("x", (y, z), 34, -110, 110), "four sprockets on a 30 mm shaft", "the front one slides in slots to tighten the belt", "conveyor")
    add("Gear motor of the conveyor", box(131, 1400, -20+lift, 231, 1500, 90+lift), "0.12 kW, 2.5 m/min", "with a torque limiter", "conveyor")
    if d.get("nine"): return shop.pieces
    chain = "rack"
    for x in (-CHAIN_X, CHAIN_X):
        for z in CHAIN_Z:
            A = pots.AXLE
            r, (h0, h1, hr), (fr, ft), (nr, nt) = A["d"] / 2, A["hub"], A["flange"], A["nut"]
            back = 712 if x > 0 else 720                       # of the plate, or of the slide on the left
            face = back - (12 if x > 0 else 8)
            add("Wheel of the chain", rod("y", (x, z), WHEEL - 5, CHAIN_Y - 29.5, CHAIN_Y - 20.5) + rod("y", (x, z), hr, CHAIN_Y + h0, CHAIN_Y + h1) - rod("y", (x, z), 23.5, CHAIN_Y + h0 - 1, CHAIN_Y + h1 + 1), "32 teeth, 10B-1, on a hub of 60 mm", "four teeth for a pocket", chain)
            for b in A["bearings"]:
                add("Bearing of a wheel", rod("y", (x, z), 23.5, CHAIN_Y + b - 6, CHAIN_Y + b + 6) - rod("y", (x, z), r, CHAIN_Y + b - 7, CHAIN_Y + b + 7), "6005-2RS, 25 x 47 x 12", "two in each hub, 24 mm apart: chain and belt pull between them", chain)
            add("Axle of a wheel", rod("y", (x, z), r, face, CHAIN_Y + h1) + rod("y", (x, z), fr, face - ft, face) + rod("y", (x, z), nr, CHAIN_Y + h1, CHAIN_Y + h1 + nt), "42CrMo4, 25 mm, fixed", "its flange lies on the " + ("plate" if x > 0 else "slide") + ", four M6 from behind; a locknut M20 x 1 holds the bearings", chain)
    row = lambda y, r: box(-CHAIN_X, y[0], CHAIN_ROW - r, CHAIN_X, y[1], CHAIN_ROW + r)
    add("Chain", row((720.2, 739.8), 7.4), "10B-1, 112 links, 1778 mm", "two long pins for each carrier; drawn: its top row", chain)
    side = lambda q: [(CHAIN_Y + y, CHAIN_ROW + z) for y, z in q]
    at = lambda x0, y0, z0, x1, y1, z1: box(x0, CHAIN_Y + y0, CHAIN_ROW + z0, x1, CHAIN_Y + y1, CHAIN_ROW + z1)
    P, form = pots, pots.outlines()
    (c0, c1), (k0, k1), (t0, t1), (z0, z1), (p0, p1), R = P.CHEEK["x"], P.KEY["x"], P.TABS["x"], P.TABS["z"], P.PLATE, P.ROLLER
    carrier = at(-c1, p0, z1, c1, p1, 12) + at(-27, p0, 12, 27, p1, 16)
    for e in (-1, 1):
        carrier += poly(side(form["cheek"]), "x", min(e * c0, e * c1), c1 - c0) + at(min(e * t0, e * t1), p0, z0, max(e * t0, e * t1), p1, z1)
    add("Carrier of a pot", carrier, "28, aluminium 7075-T6, hard anodised", "milled from one piece. On each side a slot, an arc about the hinge of the lever, open to the inside: the pot can leave it only along its swing. Two long pins of the chain go through its plate, with nuts. A steel stud shows the switch where it stands", chain)
    for e in (-1, 1):
        x, y = e * R["x"], CHAIN_Y + R["y"]
        add("Track roller of a carrier", rod("z", (x, y), R["d"] / 2, CHAIN_ROW + R["z"][0], CHAIN_ROW + R["z"][1]) + rod("z", (x, y), 2.5, CHAIN_ROW + 8, CHAIN_ROW + R["z"][0]), "56, 13 mm, sealed, on a stud M5", "two for each carrier, in the groove outside the loop", chain)
    def ring(o, y, t):
        out = []
        for (x, z), a0 in zip(((CHAIN_X, CHAIN_Z[1]), (-CHAIN_X, CHAIN_Z[1]), (-CHAIN_X, CHAIN_Z[0]), (CHAIN_X, CHAIN_Z[0])), (0, 90, 180, 270)):
            out += [(x + (WHEEL + o) * math.cos(math.radians(a0 + 9 * k)), z + (WHEEL + o) * math.sin(math.radians(a0 + 9 * k))) for k in range(11)]
        return poly(out, "y", y, t)
    o0, o1, o2, o3 = (CHAIN_Y + v for v in P.OUTER["y"])
    add("Guide of the rollers", ring(GUIDE[2], o0, o3 - o0) - ring(GUIDE[0], o0 - 1, o1 - o0 + 1) - ring(GUIDE[1], o1, o2 - o1) - ring(GUIDE[0], o2, o3 - o2 + 1), "steel, 21 wide, in six pieces; its two walls hardened",
        "a groove round the whole loop, 13.4 wide, for the track rollers of the carriers. Its left end sits on the slide of the wheels; eight posts of 8 mm", chain)
    i0, i1, i2, i3 = (CHAIN_Y + v for v in P.INNER["y"])
    low, floor, lip = P.INNER["offset"]
    gap = P.INNER["gap"]
    open_ = box(-gap, i1, CHAIN_ROW - 20, gap, i3 + 1, CHAIN_ROW - 5)
    add("Guide of the tabs", ring(lip, i0, i3 - i0) - ring(low, i0 - 1, i3 - i0 + 2) - (ring(lip + 1, i1, i2 - i1) - ring(floor, i1 - 1, i2 - i1 + 2)) - open_, "polymer, 14 wide, in eight pieces",
        "the same inside the loop, for the two tabs of a carrier: with the rollers outside, 30 mm away, it holds the tools level. At the change place only its front wall goes on, as the pot swings through there", chain)
    r0, r1, y0, y1, gap = *P.RAIL["offset"], *P.RAIL["y"], P.RAIL["gap"]
    rail = ring(r1, CHAIN_Y + y0, y1 - y0) - ring(r0, CHAIN_Y + y0 - 1, y1 - y0 + 2) - at(-gap, y0 - 1, r0 - 1, gap, y1 + 1, r1 + 1)
    add("Rail of the pots", rail, "steel 25 x 5, bent, with a sliding strip", "runs half a millimetre inside the pots and keeps them shut in their carriers all round. It is open only over the lever, whose T-head holds the pot there", chain)
    add("Bracket of the rail", at(110, -1, -38, 130, 3, -9) + at(110, 3, -38, 130, 8, -33), "steel, 4 thick", "ten; from the guide of the tabs to the rail; the posts of 8 mm stand beside them", chain)
    x, z = CHAIN_MOTOR
    add("Servo motor, chain", box(x - 29, 810, z - 29, x + 29, 910, z + 29), "ClearPath-EC, NEMA 23", "inside the loop of the chain; three turns for one pocket. 2700 rpm for 15 pockets a second, about 1.5 Nm of its 3 while it speeds up, half of that for the friction in the guide", chain)
    add("Gearbox, chain", box(x - 30, 768, z - 30, x + 30, 810, z + 30), "planetary, 8:1", "", chain)
    add("Small wheel of the chain belt", rod("y", (x, z), 16, 740, 768), "20 teeth, HTD 5M", "", chain)
    add("Large wheel of the chain belt", rod("y", (CHAIN_X, CHAIN_Z[1]), 47.5, 740, 756), "60 teeth, HTD 5M", "3:1, behind the wheel of the chain; belt 400 long, 15 wide, 9 of the small wheel's teeth in it", chain)
    cup = rod("y", (0, CHAIN_ROW), 25, CHAIN_Y + 34, CHAIN_Y + 62.5)
    for e in (-1, 1):
        cup -= at(min(e * 22.6, e * 26), 33, -26, max(e * 22.6, e * 26), 44, 26)
    pot = poly(side(form["block"]), "x", -19, 38) + cup - rod("y", (0, CHAIN_ROW), 14.6, CHAIN_Y + 36, CHAIN_Y + 60) - rod("y", (0, CHAIN_ROW), 20.4, CHAIN_Y + 60, CHAIN_Y + 63)
    add("Pot of the chain", pot, "28, aluminium 7075-T6, hard anodised, C4", f"made for tools of {P.TOOL['kg']:g} kg. Its bore has the shape of the shank and holds the tool at the right angle; its face carries the flange, a collar of 2.5 mm the rim. A T-slot runs across its inner side for the head of the lever", chain)
    for e in (-1, 1):
        add("Key of a pot", poly(side(form["key"]), "x", min(e * k0, e * k1), k1 - k0), "56, steel, nitrided, 10 thick", "an arc of 95 to 105 mm about the hinge of the lever, let into the pot, two screws M5", chain)
    g, (free, rough, ball, _) = P.GRIP, P.pull()
    add("Grip of a pot", rod("y", (0, CHAIN_ROW), g["cage"] / 2, CHAIN_Y + 34, CHAIN_Y + 50) + rod("y", (0, CHAIN_ROW), 6, CHAIN_Y + 14, CHAIN_Y + 34), "28: cage, cone, spring of 100 N, six balls of 4 mm",
        f"stands in the hollow of the shank. A spring pushes a cone, the cone pushes the balls into the groove inside the holder, 17.9 from its face: {free:.0f} to {rough:.0f} N to pull a tool off. Try it on real holders", chain)
    y, z = HINGE
    add("Lever of the pot", poly([(y + a, z + b) for a, b in LEVER], "x", -18, 36), "42CrMo4, milled from one piece, 36 wide, nitrided",
        "its horn is a tongue of 9.6 mm with a bush of bronze, in the fork of the rod. It hangs in front of the chain and reaches back under it. It ends in a T-head of 22 x 6 mm on a neck of 12. The pots of the top row pass over it with 0.2 mm of air; the one that stands there cannot tip or fall off it while it swings", chain)
    add("Cylinder of the pot", box(-27.5, PUSH[0] - 14, PUSH[1] - 27.5, 27.5, PUSH[0] + 80, PUSH[1] + 27.5) + rod("y", (0, PUSH[1]), 6, PUSH[0] - 73, PUSH[0] - 14) + rod("x", PUSH, 6, -56, -27.5) + rod("x", PUSH, 6, 27.5, 56), "compact, bore 40, stroke 50, rod 12, two trunnions of 12 mm on its front head", f"pushes the pot up with 750 N at 6 bar, {pots.TOOL['kg']:g} kg of tool take 58 % of that, before friction; cushioned at both ends, 0.46 s. The trunnions let it follow the horn", chain)
    y, z = HINGE[0] - 35 * math.sqrt(0.5), HINGE[1] + 35 * math.sqrt(0.5)       # the pot is up
    add("Fork of the rod", box(-10, y - 12, z - 10, 10, y + 26, z + 10) - box(-5, y - 13, z - 11, 5, y + 20, z + 11) + rod("y", (0, z), 9, y + 26, y + 40) + rod("x", (y, z), 5, -12, 12), "DIN 71752, 10 x 20, M10 x 1.25",
        "with its pin of 10 mm and a clip, and a nut that locks it on the rod: the thread takes up what the parts are off. The stop screws, not the cylinder, end the swing", chain)
    add("Valve of the pot", box(-98, 712, 520.5, -62, 738, 572.5), "5/2, two coils", "stays where it is without power. A check valve at the cylinder shuts the air in, so the pot stays up without pressure too", chain)
    for q, w in (((HINGE[0], HINGE[1] + 13), "the pot is up"), ((HINGE[0] + 13, HINGE[1]), "the pot is down")):
        add("Switch of the lever", rod("x", q, 4, -76, -43), "inductive, M8", w + ": it sees a cam on the lever itself", chain)
    add("Switch of the chain", rod("y", (PITCH + 12, 504.5), 4, 690, 740), "inductive, M8", "a pocket stands in line: it sees the stud of the next carrier", chain)
    swing.bought(add, ARM, ARM_FACE)
    if d["damper"]:                                    # lead in a sheet steel box, above the spindle
        side = d["ramw"] - d["ram"] - 5
        h = d["damper"] / (1.05e-5 * (2 * side * 82 - math.pi * 20 ** 2))
        add("Tuned damper", box(-side, -46, 500, side, 36, 500 + h) - rod("z", (0, 0), 20, 490, 510 + h), f"{d['damper']:g} kg of lead on rubber",
            "above the spindle, its hoses pass through; tuned by its rubber on the finished machine")
    return shop.pieces


ENCLOSURE = ("cabin floor", "cabin front", "cabin left", "cabin right", "cabin top", "cabin back", "cabin door", "cabin seals")
PARTS = ("base", "walls", "bridge", "carriage", "ram", "cradle", "rack", "arm", "conveyor", "covers", "bridge covers", "shutter", "shutter lower", "magazine cover", "cabinet", "door left", "door right") + ENCLOSURE


def seats(d):
    """Boxes round everything that sits on a milled face: no slot may lie under it."""
    zs, xs = (546 - d["rails"], 546 + d["rails"]), d["apart"]
    block, zr, centers, _, top = z_layout(d)
    rw, bw, half = block["W1"]/2 + 2, block["W"]/2 + 2, math.ceil(block["L1"]/2 + 2)
    out = []
    for s in (-1, 1):
        m, w = s * Y_RAIL, LY["W1"] / 2 + 3
        out.append(((m - w, -160, TOP - 10), (m + w, 710, TOP + 20)))
        out += [((m - 38, y - 80, TOP + 20), (m + 38, y + 80, TOP + LY["M"] + 60)) for y in Y_BLOCKS]
        ys, ye = y_thread(d)
        for a, b in ((ys - 46, ys + 12), (ye - 8, ye + MOTOR["y"] + 2)):
            out.append(((s * Y_SCREW - 32, a, TOP - 10), (s * Y_SCREW + 32, b, TOP + 16)))
        out.append(((s * zr - rw, 50, 160), (s * zr + rw, 62 + block["M1"], top + 2)))
        for z in zs:
            out.append(((s * xs - 82, 140, z - 38), (s * xs + 82, 195, z + 38)))
        for z in centers:
            out.append(((s * zr - bw, 66, z - half), (s * zr + bw, 126, z + half)))
    out.extend([((s*x-15,y-15,JOINT-35),(s*x+15,y+15,JOINT+5)) for s in (-1, 1) for x,y in A_FEET])
    for x in BOLT_X + (PIN_X,):
        for y in BOLT_Y if x != PIN_X else PIN_Y:
            out += [((s * x - 14, y - 14, JOINT - 40), (s * x + 14, y + 14, JOINT + 40)) for s in (-1, 1)]
    end = 382 if d.get("long_x") else 362
    for z in zs:
        y = 275 if d.get("nine") and z > 546 else 205
        out.append(((-end,y-20,z-20),(end,y+2,z+20)))
    if d.get("clear5"):
        out.extend([((-182,204,498),(182,211,594)), ((-57,122,498),(24,151,594)),
                    ((-28,58,568),(28,66,604))])
    out += [((-36, 110, 456), (36, 126, 966)), ((reach(d) - 274, 110, 500), (d["apart"] + 86, 126, 592)), ((-26, 110, 500), (12, 126, 592))]      # nut of Z; bolts of the X motor
    return out


def pieces(d, holes=True, joints=False):
    """`holes` False leaves out the round holes: for pictures, where nothing shows them.
    `joints` cuts tabs, slots and notches; the stress model does without, as they are
    welded shut."""
    shop = Shop(holes, joints)
    tie_layout = d.get('independent_floor')
    stock=d.get('stock_bed')
    if stock=='pad500':
        import mill_fork_bed
        mill_fork_bed.make(shop, detail=joints)
    elif stock:
        import mill_stock_bed
        mill_stock_bed.make(shop,stock)
    if tie_layout:
        if not d.get('nine') or d["skin"] != 15:
            raise ValueError("The removable liner study uses the 15 mm stepped floor geometry")
        d = dict(d, bed_shift=tie_layout == 'boxed')
    if not stock:base(shop, d)
    walls(shop, d)
    if d.get('nine'):
        import mill_nine
        if stock:pass
        elif tie_layout in ('flat','brace'):
            from mill_bed_ties import flat_bed
            flat_bed(shop)
        else:
            mill_nine.floor(shop)
        if tie_layout:
            from mill_bed_ties import ties
            # The liner has no structural connection in this study. The
            # independent cross plates land on the existing web edges.
            shop.pieces[:] = [q for q in shop.pieces if q.part != 'base' or
                              q.name not in ('Floor, front', 'Rear floor bend', 'Floor, rear', 'Back shelf')]
            shop.pieces.extend(ties(tie_layout))
        mill_nine.bridge(shop,d)
        carriage(shop,d)
        mill_nine.saddle(shop,d.get("feed_v2"),d.get("dik"),d.get("access_boss"),d["apart"])
    else:
        bridge(shop, d)
        carriage(shop, d)
    ram(shop, d)
    cradle(shop, d)
    if not d.get("nine"):
        rack(shop)
        swap_arm(shop)
    if stock=='pad500':
        import mill_conveyor_fit
        moving,fixed,_=mill_conveyor_fit.fixtures(d,holes=holes)
        shop.pieces.extend(q for q in moving if q.name not in mill_conveyor_fit.BELT)
        shop.pieces.extend(fixed)
        shop.pieces.extend(mill_fork_bed.feet())
    else:
        conveyor(shop)
        cabinet(shop)
        covers(shop, d)
        enclosure(shop,d)
    if joints and d.get("c_seat"):
        from mill_c_table import floor_bores
        floor_bores(shop.pieces)
        import mill_saddle
        mill_saddle.bores(shop.pieces, d.get("projecting",False),d["apart"])
    if joints:
        import mill_joints
        active = [q for q in shop.pieces if q.part!='base'] if stock=='pad500' else shop.pieces
        mill_joints.join(active, seats(d), locating=d.get("locating",False))
    return shop.pieces


def welded(list_, part):
    """All pieces of a part as one solid."""
    mine = [p.solid for p in list_ if p.part == part]
    whole = mine[0]
    for s in mine[1:]:
        whole += s
    return whole.UnifySameDomain() if hasattr(whole, "UnifySameDomain") else whole


def filling(d, steel):
    """What polymer concrete or dry sand would fill: the walls above and below the joint, or
    all of the base. `steel`: the solids round it."""
    s = d["skin"]
    O, C, low, pad = HALF - s, CENTRE + s, JOINT - d["seat"], TOP - d["pad"]
    room, over = [], POCKET + d["rib"]
    for side in (-1, 1):
        rng = lambda u, v: u if side > 0 else -v
        if d.get('stock_bed'):
            from mill_stock_bed import core
            if d['stock_bed']=='pad500':
                # Leave fork lanes open even with the optional central fill.
                room.append(core('padT',side)-box(-400,-331,-601,400,701,-470))
            else:
                room.append(core(d['stock_bed'],side))
        else:
            room.append(poly([(92, -580), (700 - s, -580), (700 - s, low), (92, low)], "x", rng(C, O), O - C))
        room.append(poly([(92 + s, over), (700 - s, over), (700 - s, pad), (-150 + s, pad), (-150 + s, 250), (92 + s, 136)], "x", rng(WALL + s, O), O - WALL - s))
    if d["fill"] == "all":
        tunnel = box(-TUNNEL, -400, -600, TUNNEL, 800, CEILING)
        room.append(poly([(92, -580), (700 - s, -580), (700 - s, fall(610) - s), (610, fall(610) - 1.3 * s), (92, fall(92) - 1.3 * s)], "x", -CENTRE, 2 * CENTRE) - tunnel)
        room.append(poly([(LIP, -580), (92, -580), (92, fall(92) - 1.3 * s), (LIP, fall(LIP) - 1.3 * s)], "x", -BED, 2 * BED) - tunnel)
    out = []
    for q in room:
        if d.get('stock_bed')=='pad500':
            for a in (-376,145):q-=box(a,-331,-601,a+231,701,-470)
        for k in steel:
            q = q - k
        out += [k for k in q.solids if k.mass > 2e4]
    return out
