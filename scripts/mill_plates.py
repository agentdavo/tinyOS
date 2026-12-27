# SPDX-License-Identifier: MIT OR Apache-2.0
"""The frame of the browser machine as laser-cut plates, folded sheet and sections.

Every piece is an OCCT solid with a flat pattern. scripts/mill_structure.py welds them
together for the stress model, the simulator and the parts page. Millimetres; X right,
Y away from the operator, Z up; zero is the middle of the table face.
"""
import math

from netgen.occ import Axes, Box, Cylinder, Pnt, WorkPlane, X, Y, Z

WALL, HALF, PIVOT = 250.0, 357.0, 25.0
TOP = 334.0                                            # top of the side walls, where the Y rails lie

# Linear guides: THK SPS20LR, a caged ball guide with eight rows, as stiff to the side as
# downwards. Sizes from THK's tables (catalogue 362E): height, width, length over the end
# plates and of the steel block; rail; pitch of its bolts.
LM = {"M": 28.0, "W": 60.0, "L": 150.5, "L1": 131.5, "H3": 4.0, "W1": 30.0, "M1": 16.0, "F": 30.0, "G": 15.0, "B": 40.0, "C": 90.0, "C1": 30.0}
# Half of the rail's cross section from its middle, (across, up): the eight ball grooves.
# Drawn after the catalogue's picture; THK gives no sizes for it.
LM_RAIL = [(15, 0), (15, 4.4), (13.4, 6.2), (13.2, 7.4), (14.0, 8.2), (13.3, 9.1), (14.4, 10.0), (13.8, 10.9), (14.8, 11.9), (14.7, 13.0),
           (13.5, 13.7), (12.5, 13.4), (12.0, 14.4), (10.9, 14.1), (10.1, 15.3), (8.6, 16)]
# Where they are: the middle of a rail across, its ends, and the middles of its blocks. The
# blocks stay on the rails over the whole travel, or they would lose their balls.
Y_RAIL, Y_ENDS, Y_BLOCKS = 282.0, (-110.0, 670.0), (183.0, 345.0)
Z_ENDS, Z_LOW, RAM_TOP = (166.0, 856.0), 593.0, 860.0
Z_IN = 16.0                                            # the middle of a Z rail from the side of the ram
STEEL = 7.85e-6                                        # kg/mm3
SLOPE = math.radians(35)
CARTRIDGE = 46.0                                       # radius of the spindle
# The chip conveyor lies in a tunnel through the base: half its width and its ceiling.
# LIP: where the floor ends and lets the chips fall on it, behind the front plate.
TUNNEL, CEILING, LIP = 134.0, -424.0, -190.0


def fall(y):
    """The floor between the walls: swarf runs to the front and falls on the conveyor; the table clears it."""
    return PIVOT - 235 / math.cos(SLOPE) + y * math.tan(SLOPE)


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

    def __init__(self, part, name, kind, t, solid, flat, holes=(), folds=(), note="", stock="", frame=None, at0=0.0):
        self.part, self.name, self.kind, self.t, self.solid = part, name, kind, t, solid
        self.flat, self.holes, self.folds, self.note, self.stock = flat, list(holes), list(folds), note, stock
        self.frame, self.at0 = frame, at0              # origin and directions of the flat pattern in the machine
        self.slots, self.bores = [], []                # outlines cut inside it; holes bored after welding

    def size(self):
        u, v = [p[0] for p in self.flat], [p[1] for p in self.flat]
        return tuple(sorted((max(u) - min(u), max(v) - min(v)), reverse=True))

    def kg(self):
        return self.solid.mass * STEEL


class Shop:
    def __init__(self, holes=True, joints=False):
        self.pieces, self.cut = [], holes
        self.gap = 1 if joints else 0                  # bevelled corners: 1 leaves the groove for the weld, 0 is welded

    def plate(self, part, name, t, axis, at, outline, holes=(), note=""):
        """A flat plate square to an axis, from `at` to at + t."""
        solid = poly(list(outline), axis, at, t)
        for u, v, r in holes if self.cut else ():
            solid -= rod(axis, (u, v), r, at - 1, at + t + 1)
        at3 = {"x": ((at, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0)), "y": ((0, at, 0), (1, 0, 0), (0, 0, 1), (0, 1, 0)), "z": ((0, 0, at), (1, 0, 0), (0, 1, 0), (0, 0, 1))}
        self.pieces.append(Piece(part, name, "plate", t, solid, list(outline), holes, note=note, frame=at3[axis], at0=at))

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
    """Bed and side walls: double skins with ribs between, open inside for a filling."""
    P, s, q = "base", d["skin"], d["rib"]
    O, I = HALF - s, WALL + s                          # inside of the outer skin, outside of the inner
    lean = lambda y: 232 - (y + 150) * 114 / 242       # under the front of a wall
    ledge = lambda y: -90 + (y + 62) * math.tan(SLOPE)
    drop = s / math.cos(SLOPE)
    pad = TOP - d["pad"]
    # Where a sloping plate ends: its lower edge touches the level one, and the weld fills the groove above.
    meet = lambda y, side=1: y + side * s * math.tan(SLOPE / 2) - shop.gap * s * math.sin(SLOPE)
    shop.rect(P, "Bottom", 20, "z", -600, -HALF, -330, HALF, 700,
              [(x, y, 13) for x in (-315, 315) for y in (-285, 185, 655)] + [(x, y, 40) for x in (-198, 198) for y in (300, 520)], "holes: feet, filling")
    outer = [(-330, -580), (700, -580), (700, pad), (-150, pad), (-150, 232), (92, 118), (92, -90), (-62, -90), (-330, ledge(-330))]
    inner = [(92, -580), (700, -580), (700, pad), (-150, pad), (-150, 232), (92, 118)]
    for x in (-HALF, O):
        shop.plate(P, "Outer side", s, "x", x, outer)
    for x in (-I, WALL):
        shop.plate(P, "Inner side", s, "x", x, inner, [(200, 115, 21.5)], "round hole: the laser of the tool setter")
    for x in (-184 - s, 184):
        shop.plate(P, "Ledge side", s, "x", x, [(-330 + s, -580), (92, -580), (92, -90), (-62, -90), (-330 + s, ledge(-330 + s))])
    for a, b in ((-O, -I), (I, O)):                    # each wall between its skins
        lo, hi = min(a, b), max(a, b)
        shop.slant(P, "Wall underside", s, "x", (92, 118), (-150, 232), lo, hi, "stands at 25 degrees")
        shop.rect(P, "Wall nose", s, "y", -150, lo, lean(-150) + s / math.cos(math.radians(25.2)), hi, pad)
        shop.rect(P, "Wall front", s, "y", 92, lo, -580, hi, 118)
        shop.rect(P, "Wall back", s, "y", 700 - s, lo, -580, hi, pad)
        m = (lo + hi) / 2
        for y in (232, 330, 430, 530, 620):
            shop.rect(P, "Wall rib", q, "y", y, lo, -580, hi, pad, [(m, z, 24) for z in (-460, -300, -140, 20, 180)], "holes let the filling through")
        shop.rect(P, "Wall rib, front", q, "y", 0, lo, lean(0) + s / math.cos(math.radians(25.2)), hi, pad)
    for a, b in ((-HALF, -WALL), (WALL, HALF)):
        shop.rect(P, "Rail pad", d["pad"], "z", pad, a, -150, b, 700, note="milled after welding")
    L = 184 + s
    for a, b in ((-O, -L), (L, O)):
        shop.rect(P, "Ledge top", s, "z", -90 - s, a, -62 + s * math.tan(SLOPE / 2), b, 92)
        shop.slant(P, "Ledge slope", s, "x", (-330 + s, ledge(-330 + s)), (meet(-62), ledge(meet(-62))), a, b, "stands at 35 degrees")
        shop.rect(P, "Ledge back", s, "y", 92 - s, a, -580, b, -90 - s)
        shop.rect(P, "Ledge rib", q, "y", -130, a, -580, b, ledge(-130) - drop, [((a + b) / 2, -400, 35)])
    front = ledge(-330)
    shop.rect(P, "Front", s, "y", -330, -O, -580, O, front, [(x, -505, 50) for x in (-68, 68)], "hand holes at the chain tensioner of the conveyor")
    shop.slant(P, "Floor, front", s, "x", (LIP, fall(LIP)), (92, fall(92)), -184, 184, "stands at 35 degrees; chips fall off its lower edge")
    shop.slant(P, "Floor, rear", s, "x", (92, fall(92)), (meet(610, -1), fall(meet(610, -1))), -WALL, WALL, "stands at 35 degrees")
    shop.rect(P, "Back shelf", s, "z", fall(610) - s, -WALL, 610 - s * math.tan(SLOPE / 2), WALL, 700)
    way = [(-TUNNEL, -580), (-TUNNEL, CEILING), (TUNNEL, CEILING), (TUNNEL, -580)]       # of the conveyor
    shop.plate(P, "Back", s, "y", 700 - s, [(-WALL, -580)] + way + [(WALL, -580), (WALL, fall(610) - s), (-WALL, fall(610) - s)], note="the chip conveyor goes through")
    under = lambda y: fall(y) - drop
    for x in (-TUNNEL - q, TUNNEL):                    # the sides of the tunnel
        shop.plate(P, "Floor rib, long", q, "x", x, [(-330 + s, -580), (700 - s, -580), (700 - s, fall(610) - s), (610, under(610)), (LIP, under(LIP)), (LIP, CEILING - 8), (-330 + s, CEILING - 8)],
                   [(-150, -490, 40), (100, -425, 75), (316, -400, 75), (555, -330, 110)], "holes save weight")
    for y, wide in ((-20, 184), (210, WALL), (410, WALL)):
        side, low, over = (TUNNEL + q + wide) / 2, (-580 + under(y)) / 2, (CEILING + under(y)) / 2
        shop.plate(P, "Floor rib, cross", q, "y", y, [(-wide, -580)] + way + [(wide, -580), (wide, under(y)), (-wide, under(y))],
                   [(x, low, 36) for x in (-side, side)] + [(x, over, 50) for x in (-60, 60)] if wide == WALL else [], "over the conveyor; halved with the long ribs")
    for name, x0, x1, w, R in (("drive", -306, -192, 62, 78), ("bearing", 192, 290, 52, 62)):
        lap = math.asin(w / R)                         # the round housing lies in three plates
        n = 12 if shop.cut else 4
        bow = [(R * math.sin(lap * (1 - k / n)), PIVOT - R * math.cos(lap * (1 - k / n))) for k in range(2 * n + 1)]
        for x in (x0, (x0 + x1 - s) / 2, x1 - s):
            shop.plate(P, f"Saddle of the A {name}", s, "x", x, [(-w, -90), (w, -90)] + bow, note="bored in one setting after welding")
        for y in (-w, w - s):
            top = PIVOT - math.sqrt(R * R - (w - s) ** 2)
            for x in (x0 + s, (x0 + x1 + s) / 2):
                shop.rect(P, f"Side of the A {name} saddle", s, "y", y, x, -90, x + (x1 - x0 - 3 * s) / 2, top)


def bridge(shop, d):
    P, t, n = "bridge", d["bridge"], int(d["cells"])
    L = reach(d)
    for s in (-1, 1):                                  # under the foot, beside the screw and its nut
        for y in Y_BLOCKS:
            u, v = Y_RAIL - 30, Y_RAIL + 30
            shop.milled(P, "Riser of the Y block", "y", y - LM["L1"] / 2, y + LM["L1"] / 2,
                        [(s * p, z) for p, z in ((u, 362), (v, 362), (v, 372), (u + 34, 372), (u + 34, 462 - d["foot"]), (u, 462 - d["foot"]))], "both faces ground to one height; bolted")
    shop.rect(P, "Front, for the rails", d["face"], "y", 205, -L, 462, L, 680, note="milled after welding")
    shop.rect(P, "Back", t, "y", 350 - t, -L, 462, L, 680, [(-L + (i + 0.5) * 2 * L / n, 571, 42) for i in range(n)], "holes under the covers")
    y0, y1 = 205 + d["face"], 350 - t
    shop.rect(P, "Top", t, "z", 680 - t, -L, y0, L, y1)
    shop.rect(P, "Bottom", t, "z", 462, -L, y0, L, y1)
    ribs = [-L + i * (2 * L - t) / n for i in range(n + 1)]
    for i, x in enumerate(ribs):
        shop.rect(P, "Rib" if 0 < i < n else "End", t, "x", x, y0, 462 + t, y1, 680 - t, [((y0 + y1) / 2, 571, 30)])
    # The ear carries the X motor and passes between the X blocks of the carriage.
    shop.rect(P, "Ear for the X motor", 15, "x", L - 15, 156, 526, 205, 614)
    for s in (-1, 1):
        a = -340 if s < 0 else 250
        shop.rect(P, "Foot", d["foot"], "z", 462 - d["foot"], a, 115, a + 90, 400, note="milled after welding")
        for x in (a + 10, a + 37.5, a + 65):
            shop.plate(P, "Gusset", 15, "x", x, [(350, 462), (400, 462), (350, 580)])


def reach(d):
    """Half the length of the bridge: the X blocks have to stay on the rails."""
    return 165 + d["apart"] + 83


def carriage(shop, d):
    P, c, W, wide = "carriage", d["carriage"], d["ramw"], d["apart"] + 70
    L = reach(d)
    shop.rect(P, "Main plate", c, "y", 124, -wide, 475, wide, 740, note="milled after welding; pockets for the X motor's bolts and the Z nut")
    for s in (-1, 1):
        for z in (570 - d["rails"], 570 + d["rails"]):
            m = s * d["apart"]
            shop.milled(P, "Spacer of the X block", "x", m - LM["L1"] / 2, m + LM["L1"] / 2, [(124 + c, z - 30), (177, z - 30), (177, z + 30), (124 + c, z + 30)], "both faces ground; bolted")
        for z in (Z_LOW, d["upper"]):
            m = s * (W - Z_IN)
            shop.milled(P, "Spacer of the Z block", "z", z - LM["L1"] / 2, z + LM["L1"] / 2, [(m - 30, 90), (m + 30, 90), (m + 30, 124), (m - 30, 124)], "both faces ground; bolted")
    t = d["tower"]
    shop.rect(P, "Tower plate", t, "y", 124, -100, 740, 100, 1010, note="milled after welding; groove for the Z nut")
    for x in (-W - 16 - d["cheek"], W + 16):
        shop.rect(P, "Cheek", d["cheek"], "x", x, 124 - d["flange"], 475, 124, 740)
    # Above the bridge there is room to go deep.
    shop.rect(P, "Tie", 15, "z", 690, -wide, 124 + c, wide, 230)
    shop.rect(P, "Tie, upper", 15, "z", 995, -100, 124 + t, 100, 170)
    for x in (-85.5, -7.5, 70.5):
        shop.plate(P, "Tower rib", 15, "x", x, [(124 + c, 705), (230, 705), (230, 740), (170, 995), (124 + t, 995), (124 + t, 740), (124 + c, 740)])
    for x in (-wide, wide - 15):
        shop.plate(P, "Side gusset", 15, "x", x, [(124 + c, 705), (225, 705), (165, 740), (124 + c, 740)])
    cut = [box(L - 57 - 165, 116 + c, 528, wide + 1, 125 + c, 612), box(-32, 123, 535, 32, 130, 985)]
    for q in shop.pieces:
        if q.name in ("Main plate", "Tower plate"):
            for k in cut:
                q.solid -= k


def ram(shop, d):
    P, t, W = "ram", d["ram"], d["ramw"]
    back = d["back"]
    at_back = len(shop.pieces)
    shop.rect(P, "Back, for the rails", back, "y", 62 - back, -W, 166, W, RAM_TOP, note="milled after welding, with a groove for the spindle")
    shop.rect(P, "Front", t, "y", -66, -W, 166, W, RAM_TOP)
    for x in (-W, W - t):
        shop.rect(P, "Side", t, "x", x, -66 + t, 166, 62 - back, RAM_TOP)
    a, b = -W + t, W - t
    shop.rect(P, "Nose", 40, "z", 166, a, -66 + t, b, 62 - back, [(0, 0, 36)], "bored to 92 for the spindle after welding")
    shop.rect(P, "Head", t, "z", RAM_TOP - t, a, -66 + t, b, 62 - back, [(0, 0, 30)])
    for z in (236, 400):
        shop.rect(P, "Motor seat", 25, "z", z, a, -66 + t, b, 62 - back, [(0, 0, 36)], "bored to 92 after welding")
    for q in shop.pieces[at_back:]:                    # one bore through nose and seats, and into the back
        if q.name in ("Nose", "Motor seat"):
            q.bores.append((0, 0, CARTRIDGE))
        if q.name != "Head" and shop.cut:
            q.solid -= rod("z", (0, 0), CARTRIDGE, 165, 465)


def cradle(shop, d):
    """The yoke is a closed box: two U-shaped sides with skins between them."""
    P, k, s, t = "cradle", d["cradle"], d["yside"], d["yskin"]
    up = lambda pts: [(x, z + PIVOT) for x, z in pts]
    out = [(-168, 48), (-168, -130), (-130, -176), (130, -176), (168, -130), (168, 48)]
    inn = [(168 - k, 48), (168 - k, -130 + 0.4 * k), (130 - 0.6 * k, -176 + k), (-130 + 0.6 * k, -176 + k), (-168 + k, -130 + 0.4 * k), (-168 + k, 48)]
    for y in (-62, 62 - s):
        shop.plate(P, "Side of the yoke", s, "y", y, up(out + inn))
    a, b = -62 + s, 62 - s
    Q = PIVOT
    gx, gz = (shop.gap * t * c / math.hypot(38, 46) for c in (46, 38))
    for x in (-168, 168 - t):
        shop.rect(P, "Arm, outside", t, "x", x, a, -130 + gz + Q, b, 48 + Q)
    for x in (-168 + k - t, 168 - k):
        shop.rect(P, "Arm, inside", t, "x", x, a, -130 + 0.4 * k + Q, b, 48 + Q)
    for x0, x1 in ((-168 + t, -168 + k - t), (168 - k + t, 168 - t)):
        shop.rect(P, "Arm, end", t, "z", 48 - t + Q, x0, a, x1, b)
    shop.rect(P, "Floor, outside", t, "z", -176 + Q, -130 + gx, a, 130 - gx, b)
    shop.rect(P, "Floor, inside", t, "z", -176 + k - t + Q, -130 + 0.6 * k, a, 130 - 0.6 * k, b)
    shop.slant(P, "Corner, outside", t, "y", (-130, -176 + Q), (-168, -130 + Q), a, b)
    shop.slant(P, "Corner, outside", t, "y", (168, -130 + Q), (130, -176 + Q), a, b)
    shop.slant(P, "Corner, inside", t, "y", (-168 + k, -130 + 0.4 * k + Q), (-130 + 0.6 * k, -176 + k + Q), a, b)
    shop.slant(P, "Corner, inside", t, "y", (130 - 0.6 * k, -176 + k + Q), (168 - k, -130 + 0.4 * k + Q), a, b)
    shop.turned(P, "Boss of the A drive", "x", (0, PIVOT), 45 - t, -168 + t, -168 + k - t, 14, "turned after welding; water and cables pass through")
    shop.turned(P, "Boss of the A bearing", "x", (0, PIVOT), 45 - t, 168 - k + t, 168 - t, note="turned after welding")
    for x in (-60, 60 - t):
        shop.rect(P, "Floor rib", t, "x", x, a, -176 + t + Q, b, -176 + k - t + Q)


# The tool changer; the same numbers are in CHANGER of machines/sim_tools.js. Its arm
# turns on ARM (y) and takes a tool ARM_REACH to either side, its face at ARM_FACE.
ARM, ARM_REACH, ARM_FACE = 450.0, 215.0, 400.0
CHAIN_X, CHAIN_Z = 138.0, (518.6, 748.6)               # wheels of the chain


def rack(shop):
    """What carries the tool changer: an open box on two posts behind the side walls for
    the chain, and a stand on the floor between them for the arm."""
    P = "rack"
    wheels = [(x, z, 24) for x in (-CHAIN_X, CHAIN_X) for z in CHAIN_Z]
    shop.rect(P, "Plate of the chain", 10, "y", 622, -238, 430, 238, 850, wheels, "milled where the four bearings sit")
    for s in (-1, 1):
        x = lambda u, v: (u, v) if s > 0 else (-v, -u)
        u0, u1 = x(230, 238)
        shop.rect(P, "Side of the chain", 8, "x", u0, 632, 430, 762, 850)
        u0, u1 = x(238, 278)
        shop.section(P, "Post", "z", 150, 850, u0, 712, u1, 762, 5)
        u0, u1 = x(238, 342)
        shop.rect(P, "Flange on the wall", 12, "y", 700, u0, 140, u1, 330, [(s * q, z, 7) for q in (300, 326) for z in (165, 285)])
    shop.section(P, "Tie of the posts", "x", -278, 278, 712, 850, 762, 890, 5)
    # The stand of the arm.
    y0, y1 = ARM - 65, ARM + 65
    for x in (-74, 62):
        shop.plate(P, "Side of the arm stand", 12, "x", x, [(y0, fall(y0)), (y1, fall(y1)), (y1, 240), (y0, 240)], [(ARM, 150, 28)], "stands on the floor, welded round")
    shop.rect(P, "Front of the arm stand", 12, "y", y0, -62, fall(y0) + 12 * math.tan(SLOPE), 62, 240)
    shop.rect(P, "Top of the arm stand", 20, "z", 240, -80, y0 - 5, 158, y1 + 5, [(0, ARM, 40), (113, ARM, 25)], "milled and bored after welding")


def swap_arm(shop):
    """The arm with a jaw at each end, drawn parked, along X. A jaw takes a tool by its
    gripper groove; it opens the way the arm turns to the tools."""
    P, n = "arm", 10 if shop.cut else 6

    def ring(cx, r, a, b):
        return [(cx + r * math.cos(math.radians(a + (b - a) * i / n)), r * math.sin(math.radians(a + (b - a) * i / n))) for i in range(n + 1)]
    R = ARM_REACH
    half = [(40, -27), (R - 27, -20)] + ring(R, 24, 225, 360) + [(R + 24, 7), (R + 16.6, 7)] + ring(R, 16.6, 0, -180) + [(R - 16.6, 7), (R - 25, 16), (40, 27)]
    out = [(x, y + ARM) for x, y in half + [(-x, -y) for x, y in half]]
    shop.plate(P, "Swap arm", 12, "z", ARM_FACE - 14, out, [(0, ARM, 20)], "high-strength aluminium; two spring pins lock each jaw while the arm is down")
    for s in (1, -1):
        lip = [(R + 18, 5)] + [(R + 18, 0)] + ring(R, 18, 0, -180) + [(R - 18, 5), (R - 14.05, 5)] + ring(R, 14.05, -180, 0) + [(R + 14.05, 5)]
        shop.plate(P, "Jaw", 4, "z", ARM_FACE - 8, [(s * x, s * y + ARM) for x, y in lip], note="hardened; its edges fit the V of the groove")
    shop.turned(P, "Hub", "z", (0, ARM), 40, ARM_FACE - 34, ARM_FACE - 14, 20)
    shop.turned(P, "Splined shaft", "z", (0, ARM), 20, ARM_FACE - 160, ARM_FACE + 4, note="bought; turned by the belt wheel, lifted by the cylinder below it")


def covers(shop, d):
    """Folded sheet: keeps swarf and water where they belong and carries no load."""
    L = reach(d)
    for s in (-1, 1):
        shop.fold("covers", "Chute beside the conveyor", 3, "y", [(s * 182, -290), (s * 182, -345), (s * 116, -430), (s * 116, -452)], -314, LIP, note="stainless; hangs in the opening behind the front")
    shop.rect("covers", "Lid of the hand holes", 3, "y", -333, -134, -570, 134, -440, note="with a seal, bolted on")
    shop.fold("covers", "Shelf of the Y chain", 3, "y", [(358.5, 225), (358.5, 279.5), (393, 279.5)], -20, 260)
    shop.fold("bridge covers", "Rear cover", 2, "x", [(351, 480), (364, 480), (364, 662), (351, 662)], -244, 244)
    shop.fold("bridge covers", "Hood of the X motor", 2, "x", [(134, 530), (134, 634), (222, 634), (222, 530)], L + 2, L + 100)
    shop.rect("covers", "Wall under the shutter", 2, "y", 362, -249, fall(364) + 1, 249, 150, note="stainless; keeps swarf from the arm")
    # Its two leaves slide down behind each other, or the floor would be in their way.
    shop.fold("shutter", "Upper leaf of the shutter", 2, "x", [(331, 455), (341, 455), (341, 304)], -224, 224, note="stainless")
    shop.fold("shutter lower", "Lower leaf of the shutter", 2, "x", [(346, 310), (346, 160), (356, 160)], -224, 224, note="stainless")
    for s in (-1, 1):
        shop.rect("magazine cover", "Side of the magazine", 2, "x", 292 if s > 0 else -294, 764, 420, 945, 892)
        shop.rect("magazine cover", "Floor of the magazine", 2, "z", 420, 45 if s > 0 else -292, 764, 292 if s > 0 else -45, 945, note="the pot tips down between the two")
    shop.rect("magazine cover", "Roof of the magazine", 2, "z", 892, -294, 712, 294, 945)


# The conveyor's way in (y, z), along the bottom of its trough: level through the base,
# up behind the magazine, and a short head that drops the chips into a bin.
WAY = [(-312.0, -577.0), (1010.0, -577.0), (1333.0, -17.5), (1510.0, -17.5)]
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


def conveyor(shop):
    """A hinged steel belt in a watertight trough. It is pulled out to the back in one piece."""
    P, w, low, top = "conveyor", 128.0, WAY, beside(WAY, DEEP)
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


def bought(d):
    """Guides, screws and drives, as plain bodies: they give the drawing its scale."""
    shop = Shop()
    zs, xs, zr, end = (570 - d["rails"], 570 + d["rails"]), d["apart"], d["ramw"] - Z_IN, 360

    def add(name, solid, stock, note="", part="bought"):
        shop.pieces.append(Piece(part, name, "bought", 0, solid, [(0, 0), (1, 0), (1, 1), (0, 1)], stock=stock, note=note))
    guide = "THK SPS20LR"

    def rail(name, axis, at, base, up, a, b):
        """`at`: its middle across; `base`: where it lies; `up`: which way its blocks are."""
        half = LM_RAIL + [(-x, z) for x, z in LM_RAIL[::-1]]
        long = b - a
        solid = poly([(at + x, base + up * z) for x, z in half] if axis != "x" else [(base + up * z, at + x) for x, z in half], axis, a, long)
        add(name, solid, f"{guide}, rail {long:g} long", f"{long / LM['F']:.0f} bolts M6, {LM['F']:g} apart")

    def block(name, axis, at, base, up, mid):
        w, h, l = LM["W"] / 2, LM["M"], LM["L"] / 2
        hole = [(x + 0.8, z) if z < 13.2 else (x + 0.3, z + 0.9) for x, z in LM_RAIL if z > 4]
        out = [(w, 4), (w, h), (-w, h), (-w, 4), (-hole[0][0], 4)] + [(-x, z) for x, z in hole] + hole[::-1] + [(hole[0][0], 4)]
        solid = poly([(at + x, base + up * z) for x, z in out] if axis != "x" else [(base + up * z, at + x) for x, z in out], axis, mid - l, 2 * l)
        add(name, solid, guide, "26 kN dynamic, 65 kN static in each direction; preload C0")
    for s in (-1, 1):
        rail("Rail, Y", "y", s * Y_RAIL, TOP, 1, *Y_ENDS)
        for y in Y_BLOCKS:
            block("Block, Y", "y", s * Y_RAIL, TOP, 1, y)
        add("Ballscrew, Y", rod("y", (s * 316, 400), 10, 53, 630), "20 x 5, 490 threaded", "two of them move the bridge together")
        add("Servo motor, Y", box(s * 316 - 29, 643, 371, s * 316 + 29, 743, 429), "ClearPath-EC, NEMA 23")
        for z in (Z_LOW, d["upper"]):
            block("Block, Z", "z", s * zr, 62, 1, z)
        rail("Rail, Z", "z", s * zr, 62, 1, *Z_ENDS)
        for z in zs:
            block("Block, X", "x", z, 205, -1, s * xs)
    for z in zs:
        rail("Rail, X", "x", z, 205, -1, -end, end)
    add("Ballscrew, X", rod("x", (177, 570), 10, -314, 345), "20 x 5, 575 threaded")
    add("Servo motor, X", box(361, 148, 541, 461, 206, 599), "ClearPath-EC, NEMA 23")
    add("Ballscrew, Z", rod("z", (0, 101), 10, 518, 1060), "20 x 5, 460 threaded", "with a spring-applied brake")
    add("Servo motor, Z", box(-36, 65, 1080, 36, 137, 1180), "ClearPath-EC, NEMA 23")
    add("Torque motor, A", rod("x", (0, PIVOT), 78, -306, -188), "direct drive, 156 diameter", "same motor as C; brake disc on its end")
    add("Bearing with ring encoder, A", rod("x", (0, PIVOT), 62, 188, 290), "crossed roller, RESA30 ring of 115 mm")
    add("Torque motor, C", rod("z", (0, 0), 78, -176 + d["cradle"] + PIVOT, -32), "direct drive, 156 diameter")
    add("Table with ring encoder, C", rod("z", (0, 0), 100, -30, 0), "200 diameter, RESA30 ring of 200 mm")
    belt = beside(WAY, 88), beside(WAY, 18)
    trim = lambda q: [(-262.0, q[0][1]), *q[1:3], (1455.0, q[3][1])]
    for q, name in zip(belt, ("Hinged belt, upper run", "Hinged belt, lower run")):
        q = trim(q)
        add(name, poly(q + trim(beside(WAY, 91 if name.endswith("upper run") else 15))[::-1], "x", -105, 210), "steel, 40 mm pitch, 210 wide", part="conveyor")
    for y, z in ((-262, WAY[0][1] + 53), (1455, WAY[3][1] + 53)):
        add("Sprocket shaft of the conveyor", rod("x", (y, z), 34, -110, 110), "four sprockets on a 30 mm shaft", "the front one slides in slots to tighten the belt", "conveyor")
    add("Gear motor of the conveyor", box(131, 1400, -20, 231, 1500, 90), "0.12 kW, 2.5 m/min", "with a torque limiter", "conveyor")
    chain = "rack"
    for x in (-CHAIN_X, CHAIN_X):
        for z in CHAIN_Z:
            add("Wheel of the chain", rod("y", (x, z), 52, 642, 654), "8 teeth, 46 mm pitch", "on two ball bearings in the plate", chain)
    add("Servo motor, chain", box(CHAIN_X - 29, 480, CHAIN_Z[1] - 29, CHAIN_X + 29, 580, CHAIN_Z[1] + 29), "ClearPath-EC, NEMA 23", "one turn for one pocket", chain)
    add("Gearbox, chain", box(CHAIN_X - 30, 580, CHAIN_Z[1] - 30, CHAIN_X + 30, 622, CHAIN_Z[1] + 30), "planetary, 8:1", "", chain)
    add("Pot of the chain", box(-21, 677, 439, 21, 725, 481), "30 pots, C3", "holds the tool by three balls behind the shank; tips down by 90 degrees at the change place", chain)
    add("Cylinder of the pot", rod("z", (0, 655), 16, 520, 640), "bore 25, stroke 60", "with a switch at each end", chain)
    add("Servo motor, arm", box(84, ARM - 29, 125, 142, ARM + 29, 225), "ClearPath-EC, NEMA 23", "its three angles are taught on the panel", chain)
    add("Gearbox, arm", box(83, ARM - 30, 225, 143, ARM + 30, 240), "planetary, 10:1", "", chain)
    add("Belt drive of the arm", box(-44, ARM - 40, 262, 140, ARM + 40, 290), "toothed belt, 2:1", "", chain)
    add("Bearing of the arm", rod("z", (0, ARM), 45, 292, 350), "splined nut in two angular contact bearings", "", chain)
    add("Cylinder of the arm", rod("z", (0, ARM), 34, 100, 238), "bore 50, stroke 35", "with a switch at each end; a valve that stays where it is without power", chain)
    if d["damper"]:                                    # lead in a sheet steel box, around the tail of the spindle
        side = d["ramw"] - d["ram"] - 5
        h = d["damper"] / (1.05e-5 * (2 * side * 82 - math.pi * 32 ** 2))
        add("Tuned damper", box(-side, -46, 437, side, 36, 437 + h) - rod("z", (0, 0), 32, 430, 460 + h), f"{d['damper']:g} kg of lead on rubber",
            "around the tail of the spindle; tuned by its rubber on the finished machine")
    return shop.pieces


PARTS = ("base", "bridge", "carriage", "ram", "cradle", "rack", "arm", "conveyor", "covers", "bridge covers", "shutter", "shutter lower", "magazine cover")


def seats(d):
    """Boxes round everything that sits on a milled face: no slot may lie under it."""
    zs, xs, zr = (570 - d["rails"], 570 + d["rails"]), d["apart"], d["ramw"] - Z_IN
    out = []
    for s in (-1, 1):
        out.append(((s * Y_RAIL - 18, -125, TOP - 10), (s * Y_RAIL + 18, 710, TOP + 20)))
        out += [((s * Y_RAIL - 32, y - 68, 400), (s * Y_RAIL + 32, y + 68, 464)) for y in Y_BLOCKS]
        out.append(((s * zr - 17, 50, 160), (s * zr + 17, 78, RAM_TOP + 2)))
        for z in zs:
            out.append(((s * xs - 68, 140, z - 32), (s * xs + 68, 195, z + 32)))
        for z in (Z_LOW, d["upper"]):
            out.append(((s * zr - 32, 66, z - 68), (s * zr + 32, 126, z + 68)))
    out += [((-362, 187, z - 17), (362, 207, z + 17)) for z in zs]
    out += [((-36, 110, 480), (36, 126, 990)), ((reach(d) - 226, 110, 524), (d["apart"] + 74, 126, 616))]      # nut of Z; bolts of the X motor
    return out


def pieces(d, holes=True, joints=False):
    """`holes` False leaves out the round holes: for pictures, where nothing shows them.
    `joints` cuts tabs, slots and notches; the stress model does without, as they are
    welded shut."""
    shop = Shop(holes, joints)
    base(shop, d)
    bridge(shop, d)
    carriage(shop, d)
    ram(shop, d)
    cradle(shop, d)
    rack(shop)
    swap_arm(shop)
    conveyor(shop)
    covers(shop, d)
    if joints:
        import mill_joints
        mill_joints.join(shop.pieces, seats(d))
    return shop.pieces


def welded(list_, part):
    """All pieces of a part as one solid."""
    mine = [p.solid for p in list_ if p.part == part]
    whole = mine[0]
    for s in mine[1:]:
        whole += s
    return whole.UnifySameDomain() if hasattr(whole, "UnifySameDomain") else whole


def filling(d, whole):
    """What polymer concrete or dry sand would fill: the side walls, or all of the base."""
    s = d["skin"]
    pad = TOP - d["pad"]
    room = []
    for x in (-HALF + s, WALL + s):
        room.append(poly([(92 + s, -580), (700 - s, -580), (700 - s, pad), (-150 + s, pad), (-150 + s, 250), (92 + s, 136)], "x", x, HALF - WALL - 2 * s))
    if d["fill"] == "all":
        tunnel = box(-TUNNEL, -400, -600, TUNNEL, 800, CEILING)
        room.append(poly([(92, -580), (700 - s, -580), (700 - s, fall(610) - s), (610, fall(610) - 1.3 * s), (92, fall(92) - 1.3 * s)], "x", -WALL, 2 * WALL) - tunnel)
        room.append(poly([(LIP, -580), (92, -580), (92, fall(92) - 1.3 * s), (LIP, fall(LIP) - 1.3 * s)], "x", -184, 368) - tunnel)
    out = []
    for q in room:
        out += [k for k in (q - whole).solids if k.mass > 2e4]
    return out
