# SPDX-License-Identifier: MIT OR Apache-2.0
"""The frame of the browser machine as laser-cut plates, folded sheet and sections.

Every piece is an OCCT solid with a flat pattern. scripts/mill_structure.py welds them
together for the stress model, the simulator and the parts page. Millimetres; X right,
Y away from the operator, Z up; zero is the middle of the table face.
"""
import math

from netgen.occ import Axes, Box, Cylinder, Pnt, WorkPlane, X, Y, Z

WALL, HALF, PIVOT = 250.0, 357.0, 25.0
TOP = 360.0                                            # top of the side walls
STEEL = 7.85e-6                                        # kg/mm3
SLOPE = math.radians(35)
CARTRIDGE = 46.0                                       # radius of the spindle


def fall(y):
    """The floor between the walls: swarf runs to the front, the table clears it."""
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
    """kind: plate, sheet, section or turned. `flat`: outline and round holes to cut."""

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
              [(x, y, 13) for x in (-315, 315) for y in (-285, 185, 655)] + [(x, y, 60) for x in (-170, 0, 170) for y in (300, 520)], "holes: feet, filling")
    outer = [(-330, -580), (700, -580), (700, pad), (-150, pad), (-150, 232), (92, 118), (92, -90), (-62, -90), (-330, ledge(-330))]
    inner = [(92, -580), (700, -580), (700, pad), (-150, pad), (-150, 232), (92, 118)]
    for x in (-HALF, O):
        shop.plate(P, "Outer side", s, "x", x, outer)
    for x in (-I, WALL):
        shop.plate(P, "Inner side", s, "x", x, inner)
    for x in (-184 - s, 184):
        shop.plate(P, "Ledge side", s, "x", x, [(-330 + s, -580), (92, -580), (92, -90), (-62, -90), (-330 + s, ledge(-330 + s))])
    for a, b in ((-O, -I), (I, O)):                    # each wall between its skins
        lo, hi = min(a, b), max(a, b)
        shop.slant(P, "Wall underside", s, "x", (92, 118), (-150, 232), lo, hi, "stands at 25 degrees")
        shop.rect(P, "Wall nose", s, "y", -150, lo, lean(-150) + s / math.cos(math.radians(25.2)), hi, pad)
        shop.rect(P, "Wall front", s, "y", 92, lo, -580, hi, 118)
        shop.rect(P, "Wall back", s, "y", 700 - s, lo, -580, hi, pad)
        m = (lo + hi) / 2
        for y in (200, 310, 420, 530, 620):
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
    shop.plate(P, "Front", s, "y", -330, [(-O, -580), (O, -580), (O, front), (184, front), (184, fall(-330)), (-184, fall(-330)), (-184, front), (-O, front)])
    shop.slant(P, "Floor, front", s, "x", (-330 + s, fall(-330 + s)), (92, fall(92)), -184, 184, "stands at 35 degrees")
    shop.slant(P, "Floor, rear", s, "x", (92, fall(92)), (meet(610, -1), fall(meet(610, -1))), -WALL, WALL, "stands at 35 degrees")
    shop.rect(P, "Back shelf", s, "z", fall(610) - s, -WALL, 610 - s * math.tan(SLOPE / 2), WALL, 700)
    shop.rect(P, "Back", s, "y", 700 - s, -WALL, -580, WALL, fall(610) - s)
    under = lambda y: fall(y) - drop
    for x in (-92 - q / 2, 92 - q / 2):
        shop.plate(P, "Floor rib, long", q, "x", x, [(-330 + s, -580), (700 - s, -580), (700 - s, fall(610) - s), (610, under(610)), (-330 + s, under(-330 + s))],
                   [(-150, -490, 40), (100, -425, 75), (316, -400, 75), (555, -330, 110)], "holes save weight")
    for y, wide in ((-20, 184), (210, WALL), (410, WALL)):
        side, low = (92 + wide) / 2, (-580 + under(y)) / 2
        shop.rect(P, "Floor rib, cross", q, "y", y, -wide, -580, wide, under(y), [(x, low, 36) for x in (-side, 0, side)], "halved with the long ribs")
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
        shop.rect(P, "Foot", d["foot"], "z", 462 - d["foot"], a, 130, a + 90, 400, note="milled after welding")
        for x in (a + 10, a + 37.5, a + 65):
            shop.plate(P, "Gusset", 15, "x", x, [(350, 462), (400, 462), (350, 580)])


def reach(d):
    """Half the length of the bridge: the X blocks have to stay on the rails."""
    return 165 + d["apart"] + 47


def carriage(shop, d):
    P, c, W, wide = "carriage", d["carriage"], d["ramw"], d["apart"] + 42
    L = reach(d)
    shop.rect(P, "Main plate", c, "y", 124, -wide, 475, wide, 740, note="milled after welding; pockets for the X motor's bolts and the Z nut")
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
    shop.rect(P, "Back, for the rails", back, "y", 62 - back, -W, 166, W, 810, note="milled after welding, with a groove for the spindle")
    shop.rect(P, "Front", t, "y", -66, -W, 166, W, 810)
    for x in (-W, W - t):
        shop.rect(P, "Side", t, "x", x, -66 + t, 166, 62 - back, 810)
    a, b = -W + t, W - t
    shop.rect(P, "Nose", 40, "z", 166, a, -66 + t, b, 62 - back, [(0, 0, 36)], "bored to 92 for the spindle after welding")
    shop.rect(P, "Head", t, "z", 810 - t, a, -66 + t, b, 62 - back, [(0, 0, 30)])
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


def rack(shop):
    """What carries the carousel: hollow sections on posts behind the machine."""
    P = "rack"
    shop.section(P, "Beam over the magazine", "y", 620, 1405, -70, 478, 70, 528, 5)
    for s in (-1, 1):
        shop.section(P, "Rear post", "z", -685, 528, s * 265 - 25, 1355, s * 265 + 25, 1405, 5)
        shop.section(P, "Front post", "z", 370, 528, s * 265 - 20, 630, s * 265 + 20, 670, 5)
        shop.rect(P, "Foot of a post", 15, "z", -700, s * 265 - 60, 1320, s * 265 + 60, 1440, [(s * 265 + a, 1380 + b, 7) for a in (-45, 45) for b in (-45, 45)])
        shop.rect(P, "Flange on the wall", 10, "z", 360, 252 if s > 0 else -304, 612, 304 if s > 0 else -252, 688, [(s * 290, y, 6) for y in (622, 678)])
        a, b = (70, 240) if s > 0 else (-240, -70)
        shop.section(P, "Cross tube, rear", "x", a, b, 1355, 478, 1405, 528, 5)
        a, b = (70, 245) if s > 0 else (-245, -70)
        shop.section(P, "Cross tube, front", "x", a, b, 630, 478, 670, 518, 5)


def covers(shop, d):
    """Folded sheet: keeps swarf and water where they belong and carries no load."""
    L = reach(d)
    shop.fold("covers", "Chip tray", 3, "y", [(-200, -590), (-200, -670.5), (200, -670.5), (200, -590)], -510, -335, note="stainless; its two ends are welded in")
    for y in (-513, -335):
        shop.rect("covers", "End of the chip tray", 3, "y", y, -201.5, -672, 201.5, -590 if y < -400 else -650, note="stainless")
    shop.fold("covers", "Drip pan under the magazine", 2, "y", [(-235, -650), (-235, -689), (235, -689), (235, -650)], 715, 1300, note="stainless")
    shop.fold("covers", "Shelf of the Y chain", 3, "y", [(358.5, 225), (358.5, 279.5), (393, 279.5)], -20, 260)
    shop.fold("bridge covers", "Rear cover", 2, "x", [(351, 480), (364, 480), (364, 662), (351, 662)], -244, 244)
    shop.fold("bridge covers", "Hood of the X motor", 2, "x", [(134, 530), (134, 634), (222, 634), (222, 530)], L + 2, L + 100)
    shop.fold("shutter", "Shutter", 2, "x", [(716, 112), (704, 112), (704, 440), (716, 440)], -248, 248, note="stainless")


def bought(d):
    """Guides, screws and drives, as plain bodies: they give the drawing its scale."""
    shop = Shop()
    zs, xs, zr, end = (570 - d["rails"], 570 + d["rails"]), d["apart"], d["ramw"] - 12, 165 + d["apart"] + 43

    def add(name, solid, stock, note=""):
        shop.pieces.append(Piece("bought", name, "bought", 0, solid, [(0, 0), (1, 0), (1, 1), (0, 1)], stock=stock, note=note))
    roller = "roller guide, size 25"
    for s in (-1, 1):
        add("Rail, Y", box(s * 275 - 11, -85, 360, s * 275 + 11, 600, 381), roller + ", 685 long")
        for y in (165, 365):
            add("Block, Y", box(s * 275 - 23, y - 42, 366, s * 275 + 23, y + 42, 462 - d["foot"]), roller, "with a spacer to the foot")
        add("Ballscrew, Y", rod("y", (s * 316, 400), 10, 53, 590), "20 x 5, 450 threaded", "two of them move the bridge together")
        add("Servo motor, Y", box(s * 316 - 29, 600, 371, s * 316 + 29, 700, 429), "ClearPath-EC, NEMA 23")
        for z in (512, d["upper"]):
            add("Block, Z", box(s * zr - 23, 66, z - 42, s * zr + 23, 124, z + 42), roller)
        add("Rail, Z", box(s * zr - 11, 62, 166, s * zr + 11, 78, 805), roller + ", 639 long")
        for z in zs:
            add("Block, X", box(s * xs - 42, 124 + d["carriage"], z - 24, s * xs + 42, 195, z + 24), roller)
    for z in zs:
        add("Rail, X", box(-end, 190, z - 11, end, 205, z + 11), f"{roller}, {2 * end:g} long")
    add("Ballscrew, X", rod("x", (177, 570), 10, -322, 337), "20 x 5, 575 threaded")
    add("Servo motor, X", box(353, 148, 541, 453, 206, 599), "ClearPath-EC, NEMA 23")
    add("Ballscrew, Z", rod("z", (0, 101), 10, 518, 1060), "20 x 5, 460 threaded", "with a spring-applied brake")
    add("Servo motor, Z", box(-36, 65, 1080, 36, 137, 1180), "ClearPath-EC, NEMA 23")
    add("Torque motor, A", rod("x", (0, PIVOT), 78, -306, -188), "direct drive, 156 diameter", "same motor as C; brake disc on its end")
    add("Bearing with ring encoder, A", rod("x", (0, PIVOT), 62, 188, 290), "crossed roller, RESA30 ring of 115 mm")
    add("Torque motor, C", rod("z", (0, 0), 78, -176 + d["cradle"] + PIVOT, -32), "direct drive, 156 diameter")
    add("Table with ring encoder, C", rod("z", (0, 0), 100, -30, 0), "200 diameter, RESA30 ring of 200 mm")
    if d["damper"]:                                    # lead in a sheet steel box, around the tail of the spindle
        side = d["ramw"] - d["ram"] - 5
        h = d["damper"] / (1.05e-5 * (2 * side * 82 - math.pi * 32 ** 2))
        add("Tuned damper", box(-side, -46, 437, side, 36, 437 + h) - rod("z", (0, 0), 32, 430, 460 + h), f"{d['damper']:g} kg of lead on rubber",
            "around the tail of the spindle; tuned by its rubber on the finished machine")
    return shop.pieces


PARTS = ("base", "bridge", "carriage", "ram", "cradle", "rack", "covers", "bridge covers", "shutter")


def seats(d):
    """Boxes round everything that sits on a milled face: no slot may lie under it."""
    zs, xs, zr = (570 - d["rails"], 570 + d["rails"]), d["apart"], d["ramw"] - 12
    out = []
    for s in (-1, 1):
        out.append(((s * 275 - 16, -100, 350), (s * 275 + 16, 710, 381)))
        out += [((s * 275 - 25, y - 44, 400), (s * 275 + 25, y + 44, 464)) for y in (165, 365)]
        out.append(((s * zr - 14, 50, 160), (s * zr + 14, 78, 812)))
        for z in zs:
            out.append(((s * xs - 44, 140, z - 26), (s * xs + 44, 195, z + 26)))
        for z in (512, d["upper"]):
            out.append(((s * zr - 25, 66, z - 44), (s * zr + 25, 126, z + 44)))
    out += [((-360, 190, z - 14), (360, 207, z + 14)) for z in zs]
    out += [((-36, 110, 480), (36, 126, 990)), ((165 + d["apart"] + 47 - 226, 110, 524), (d["apart"] + 46, 126, 616))]      # nut of Z; bolts of the X motor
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
        room.append(poly([(92, -580), (700 - s, -580), (700 - s, fall(610) - s), (610, fall(610) - 1.3 * s), (92, fall(92) - 1.3 * s)], "x", -WALL, 2 * WALL))
        room.append(poly([(-330 + s, -580), (92, -580), (92, fall(92) - 1.3 * s), (-330 + s, fall(-330 + s) - 1.3 * s)], "x", -184, 368))
    out = []
    for q in room:
        out += [k for k in (q - whole).solids if k.mass > 2e4]
    return out
