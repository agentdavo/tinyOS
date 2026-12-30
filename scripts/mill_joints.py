# SPDX-License-Identifier: MIT OR Apache-2.0
"""Tabs, slots and notches, so that the weldments of the browser machine hold
themselves in place before they are welded.

A plate that stands on another gets tabs, the other one slots, or notches where it
ends flush. MATE says which plate goes into which: every plate can be pushed on in one
straight line, in the order of ORDER. Millimetres.
"""
import math
import re

from netgen.occ import Axes, Compound, Pnt, Vec, WorkPlane

SLACK = 0.4                                            # play of a tab in its slot along its length
SHORT = 0.5                                            # a tab ends this much below the face, for the weld
RELIEF = 1.5                                           # radius cut into inner corners, so that edges seat

# part: [(plates with tabs, plates with slots, True: only notches that are open to the
# side; "spare": only for plates that found no other place for a tab)]
MATE = {
    "base": [("Floor rib, long", "Bottom|Front|Back", False), ("Floor rib, cross", "Bottom|Ledge side|Centre side", False),
             ("Floor, front", "Ledge side", False), ("Floor, rear|Back shelf|Back", "Centre side", False),
             ("Ledge (slope|back|rib)|Wall .*", "Ledge side|Centre side|Outer side", False),
             ("Ledge side", "Front", False), ("Front", "Outer side", False), ("Front|Outer side", "Bottom", True),
             ("Ledge side|Ledge back|Wall .*|Outer side", "Seat plate", False),
             ("Saddle of the A .*", "Seat plate", False), ("Side of the A .*", "Saddle of the A .*", False)],
    "walls": [("Wall .*|Pocket roof", "Inner side|Outer side", False), ("Wall (front|back|rib)|Inner side|Outer side", "Joint plate", False),
              ("Wall rib.*|Inner side|Outer side", "Rail pad", False)],
    "bridge": [("Rib|End|Top|Bottom", "Front.*|Back", False), ("Web of the leg", "Bottom|Foot", False)],
    "carriage": [("Side gusset", "Main plate", False), ("Cheek|Tie.*|Tower rib", "Main plate|Tower plate", False), ("Tower rib", "Tie", "spare")],
    "ram": [("Nose|Motor seat|Head", "Front|Back.*|Side", False), ("Side", "Front", True)],
    "cradle": [("Arm.*|Floor.*|Corner.*", "Side of the yoke", False)],
}
ORDER = {
    "base": ["Stand the long floor ribs in the bottom plate and drop the cross ribs over them.",
             "Push the back plate on from behind; lay the two floors and the back shelf on the ribs.",
             "Push the centre sides and the ledge sides on from left and right.",
             "Fit the front panel, wall ribs and ledge backs. Keep the ledge slopes and outer skins off for weld access.",
             "Fixture the seat and ledge rib at the front stud row. Weld the rib and the short return while both faces are open. Check the 7 mm front margin before closure.",
             "Fit the slopes and close the outer skins over the rib tabs. Leave the six levelling bores clear and isolate them from the fill.",
             "Weld, stress relieve and fill. Then mill both seat plates in one plane, drill them, tap the A mounting holes, then align the removable cartridges before pinning."],
    "trunnion": ["Support the cradle. Bolt the journals to the flanges before fitting the cartridges.",
                 "Fit the matched pair on the right and centre the floating bearing on the left. Align and pin the feet.",
                 "Fit the split clamp and check release. Prove the output encoder and independent holding brakes.",
                 "Align both supported pinions, tension the belts and verify torque sharing before loading."],
    "walls": ["Lay the inner side down and stand the ribs, the front, the back, the nose, the underside and the pocket roofs in it.",
              "Lay the outer side on top. Push the joint plate on from below and the rail pad from above.",
              "Weld, stress relieve, and fill through the pocket roofs with the wall upside down.",
              "Mill the joint face and ream its pin holes. Then stand the wall on both and mill the rail pad with its shoulder and the seats of the Y screw.",
              "Set it on the two pins of the base, tighten the twenty bolts from the middle outwards to 120 Nm with a ring spanner through the windows, inner row first, and check that the two rails are parallel."],
    "bridge": ["Lay the front plate on its face and stand ribs, ends, top and bottom in it.",
               "Lay the back plate on them. The mount of the X motor is bolted on after milling.",
               "Fit the web and foot. Orient the stepped ear with its flat datum at Y231. Keep the bolt relief open and finish the nut pilot and bolt circle after welding."],
    "carriage": ["Lay the one-piece saddle flat. Stand the middle rib on the lower tie and fit ties, ribs and cheeks. Stress relieve and finish both rail seats together before bolting on the two ground backers."],
    "ram": ["Stand the front and sides on the full 30 mm nose plate. Fit the motor seats, both diaphragms and head before closing.",
            "Close with the rail plate. Stress relieve before machining common seats, lantern relief, readhead slot and flange threads."],
    "cradle": ["Fit the skins, ribs and four C compression bars between the U plates. Finish the seat after welding and stress relief. Drill the bars and open the underside for head access."],
}


def play(t):
    """Play across a plate of thickness t: a thick one is rolled less exactly and its cut
    leans more. Measure the plate that is delivered and change this if it needs to be."""
    return 0.3 + 0.02 * t


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def inside(p, outline):
    odd = False
    for (x0, y0), (x1, y1) in zip(outline, outline[1:] + outline[:1]):
        if (y0 > p[1]) != (y1 > p[1]) and p[0] < x0 + (p[1] - y0) / (y1 - y0) * (x1 - x0):
            odd = not odd
    return odd


def apart(a, b):
    """True when two convex outlines do not overlap."""
    for q in (a, b):
        for (x0, y0), (x1, y1) in zip(q, q[1:] + q[:1]):
            n = (y1 - y0, x0 - x1)
            l = math.hypot(*n) or 1
            s, t = [(n[0] * x + n[1] * y) / l for x, y in a], [(n[0] * x + n[1] * y) / l for x, y in b]
            if max(s) <= min(t) + 1e-3 or max(t) <= min(s) + 1e-3:
                return True
    return False


def nipped(quad, by=0.01):
    """The quad a hair smaller, so that touching does not count."""
    out = []
    for i, p in enumerate(quad):
        x, y = p
        for q in (quad[i - 1], quad[(i + 1) % len(quad)]):
            l = math.dist(p, q)
            x, y = x + by * (q[0] - p[0]) / l, y + by * (q[1] - p[1]) / l
        out.append((x, y))
    return out


class Flat:
    """A plate in its own plane: what is cut out of it and what sticks out."""

    def __init__(self, piece):
        self.piece, self.outline = piece, [tuple(p) for p in piece.flat]
        self.O, self.U, self.V, self.N = piece.frame
        self.cuts, self.tabs, self.keep = [list(w) for w in piece.windows], [], []

    def to(self, p):
        q = [a - b for a, b in zip(p, self.O)]
        return dot(q, self.U), dot(q, self.V), dot(q, self.N)

    def at(self, u, v, w=0.0):
        return tuple(o + u * a + v * b + w * c for o, a, b, c in zip(self.O, self.U, self.V, self.N))

    def full(self, quad):
        """Is there nothing but plate under it?"""
        q = nipped(quad)
        if not all(inside(p, self.outline) for p in q):
            return False
        for a, b in zip(self.outline, self.outline[1:] + self.outline[:1]):
            if not apart(q, [a, b]):
                return False
        if any(not apart(q, c) for c in self.cuts):
            return False
        for u, v, r in self.piece.holes + self.piece.bores:
            ring = [(u + (r + 4) * math.cos(k * math.pi / 8), v + (r + 4) * math.sin(k * math.pi / 8)) for k in range(16)]
            if not apart(q, ring):
                return False
        return True

    def empty(self, quad):
        q = nipped(quad)
        mid = tuple(sum(p[k] for p in q) / 4 for k in (0, 1))
        return not inside(mid, self.outline) and all(apart(q, [a, b]) for a, b in zip(self.outline, self.outline[1:] + self.outline[:1])) and all(apart(q, t) for t in self.tabs)

    def prism(self, points, w0, w1):
        """A solid over an outline in this plate's plane."""
        turn = sum(p[0] * q[1] - q[0] * p[1] for p, q in zip(points, points[1:] + points[:1]))
        right = dot(cross(self.N, self.U), self.V) > 0
        if turn < 0:
            points = points[::-1]
        n = self.N if right else tuple(-c for c in self.N)
        wp = WorkPlane(Axes(Pnt(*self.at(0, 0, w0 if right else w1)), n=Vec(*n), h=Vec(*self.U)))
        wp.MoveTo(*points[0])
        for p in points[1:]:
            wp.LineTo(*p)
        return wp.Close().Face().Extrude(w1 - w0)


def rect(c, e, n, a0, a1, b0, b1):
    """Corners from c: a along e, b along n."""
    return [(c[0] + a * e[0] + b * n[0], c[1] + a * e[1] + b * n[1]) for a, b in ((a0, b0), (a1, b0), (a1, b1), (a0, b1))]


def keep_clear(flat, boxes):
    """Where rails, blocks and other bought parts sit on a plate there are no slots."""
    for lo, hi in boxes:
        q = [flat.to((x, y, z)) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
        w = [p[2] for p in q]
        if min(w) < flat.piece.t + 0.5 and max(w) > -0.5:
            u, v = [p[0] for p in q], [p[1] for p in q]
            flat.keep.append([(min(u), min(v)), (max(u), min(v)), (max(u), max(v)), (min(u), max(v))])


def mate(a, b, only_open, locating=False):
    """Tabs on the edges of a that stand on a face of b."""
    n_out = 0
    ccw = sum(p[0] * q[1] - q[0] * p[1] for p, q in zip(a.outline, a.outline[1:] + a.outline[:1])) > 0
    for p0, p1 in zip(a.outline, a.outline[1:] + a.outline[:1]):
        long = math.dist(p0, p1)
        if long < 22 - 1e-6:
            continue
        e = ((p1[0] - p0[0]) / long, (p1[1] - p0[1]) / long)
        out = (e[1], -e[0]) if ccw else (-e[1], e[0])
        M = tuple(out[0] * u + out[1] * v for u, v in zip(a.U, a.V))
        d = dot(M, b.N)
        if abs(abs(d) - 1) > 1e-6:
            continue
        ta, tb = a.piece.t, b.piece.t
        q0, q1 = b.to(a.at(*p0, ta / 2)), b.to(a.at(*p1, ta / 2))
        if abs(q0[2] - (0 if d > 0 else tb)) > 0.3:
            continue
        eb = ((q1[0] - q0[0]) / long, (q1[1] - q0[1]) / long)
        nb = (-eb[1], eb[0])
        h = ta / 2 + play(ta) / 2

        def fits(s, half, rim):
            """The slot for a tab at s, or None. `rim` is the steel that has to stay round it."""
            c = (p0[0] + s * e[0], p0[1] + s * e[1])
            if not a.full(rect(c, e, out, -half - 5, half + 5, -8, 0)):
                return None
            k = (q0[0] + s * eb[0], q0[1] + s * eb[1])
            slot = rect(k, eb, nb, -half - SLACK / 2, half + SLACK / 2, -h, h)
            if any(not apart(nipped(slot), z) for z in b.keep):
                return None
            if not only_open and b.full(rect(k, eb, nb, -half - rim, half + rim, -h - rim, h + rim)):
                return slot, True
            for sign in (1, -1):                       # flush with an edge of b: a notch
                m = (nb[0] * sign, nb[1] * sign)
                if b.full(rect(k, eb, m, -half - rim, half + rim, -h - rim, ta / 2)) and b.empty(rect(k, eb, m, -half - rim, half + rim, ta / 2 + 0.2, ta / 2 + 4)):
                    return rect(k, eb, m, -half - SLACK / 2, half + SLACK / 2, -h, ta / 2 + 3), False
            return None

        steps = [long / 2 + k * 5.0 for k in range(-int(long / 10), int(long / 10) + 1)]
        def where(s):
            """The same order on both sides of the machine."""
            x, y, z = a.at(p0[0] + s * e[0], p0[1] + s * e[1])
            return round(y, 3), round(z, 3), round(abs(x), 3), x

        good = []
        for half, rim in ((20.0, 8), (10.0, 8), (5.0, 5)):     # the widest tab that finds room
            if long >= 4.4 * half and not good:
                size, good = (half, rim), [s for s in steps if fits(s, half, rim)]
        if not good:
            continue
        half = size[0]
        span = good[-1] - good[0]
        goals = [(good[0] + good[-1]) / 2] if span < 90 else [good[0], good[-1]] if span < 420 else [good[0], (good[0] + good[-1]) / 2, good[-1]]
        if locating and len(goals)>2:
            goals = [goals[0],goals[-1]]
        for goal in goals:
            # A fixture holds the free edge. Keep two locators on each of
            # the leg web's two interfaces so the foot still keys to the box.
            if locating and (n_out if a.piece.name=="Web of the leg" else len(a.tabs))>=2:
                return n_out
            got = next(((s, f) for s in sorted(good, key=lambda s: (round(abs(s - goal), 3), where(s))) if (f := fits(s, *size))), None)
            if not got or abs(got[0] - goal) > 60:
                continue
            s, (slot, closed) = got
            c = (p0[0] + s * e[0], p0[1] + s * e[1])
            a.tabs.append(rect(c, e, out, -half, half, 0, tb - SHORT))
            b.cuts.append(slot)
            a.reliefs += [(c[0] + k * e[0], c[1] + k * e[1]) for k in (-half, half)]
            b.reliefs += slot if closed else slot[:2]
            a.moves.append(("+", rect(c, e, out, -half, half, -0.5, tb - SHORT)))
            b.moves.append(("-", slot))
            n_out += 1
    return n_out


def halve(a, b):
    """Two upright ribs that cross: a is notched from above, b from below."""
    u, x = b.piece.at0, a.piece.at0                    # b stands across a: a's outline is (y, z), b's (x, z)
    top = min(max(v for _, v in f.outline) for f in (a, b))
    foot = max(min(v for _, v in f.outline) for f in (a, b))
    mid = (top + foot) / 2
    for f, lo, t, z0, z1 in ((a, u, b.piece.t, mid - 0.5, top + 60), (b, x, a.piece.t, foot - 5, mid + 0.5)):
        s = play(t) / 2
        q = [(lo - s, z0), (lo + t + s, z0), (lo + t + s, z1), (lo - s, z1)]
        f.cuts.append(q)
        f.reliefs += [p for p in q if abs(p[1] - mid) < 1]
        f.moves.append(("-", q))


def shaped(flat, solid, moves, t):
    """The tabs put on and the slots taken out, each in one go."""
    on, off = ([q for s, q in moves if s == sign] for sign in "+-")
    if on:
        solid = solid + Compound([flat.prism(q, 0, t) for q in on])
    return solid - Compound([flat.prism(q, -1, t + 1) for q in off]) if off else solid


def contour(flat):
    """The plate as it is cut: its outline, then the slots inside it."""
    f = Flat.__new__(Flat)
    f.O, f.U, f.V, f.N = (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)
    s = f.prism(flat.outline, 0, 1)
    s = shaped(f, s, flat.moves, 1)
    s -= Compound([f.prism([(u + RELIEF * math.cos((k + 0.5) * math.pi / 4), v + RELIEF * math.sin((k + 0.5) * math.pi / 4)) for k in range(8)], -1, 2)
                   for u, v in flat.reliefs])
    edges = []
    for face in s.faces:
        if abs(face.center.z) < 1e-6:
            for g in face.edges:
                edges.append(tuple((round(p.x, 3), round(p.y, 3)) for p in (g.start, g.end)))
    loops, left = [], [q for q in edges if math.dist(*q) > 0.008]      # shorter ones, where a relief grazes a slot, would lead astray
    while left:
        a, b = left.pop()
        loop = [a, b]
        while loop[-1] != loop[0]:
            i = next((i for i, q in enumerate(left) if min(math.dist(q[0], loop[-1]), math.dist(q[1], loop[-1])) < 0.01), None)
            if i is None:
                raise ValueError(f"{flat.piece.name}: its outline does not close")
            a, b = left.pop(i)
            loop.append(b if math.dist(a, loop[-1]) < 0.01 else a)
            if math.dist(loop[-1], loop[0]) < 0.01:
                loop[-1] = loop[0]
        loop.pop()
        keep = []                                      # without the points along a straight line
        for i, p in enumerate(loop):
            o, n = loop[i - 1], loop[(i + 1) % len(loop)]
            if abs((p[0] - o[0]) * (n[1] - p[1]) - (p[1] - o[1]) * (n[0] - p[0])) > 1e-3 * math.dist(o, n) + 1e-6:
                keep.append(p)
        loops.append(keep)
    size = lambda l: (max(p[0] for p in l) - min(p[0] for p in l)) * (max(p[1] for p in l) - min(p[1] for p in l))
    loops.sort(key=size, reverse=True)
    return loops[0], loops[1:]


def mark(piece, id_):
    """Where the part's number is engraved: the roomiest place, as (u, v, height)."""
    f = Flat(piece)
    us, vs = [p[0] for p in f.outline], [p[1] for p in f.outline]
    f.cuts = [q for q in piece.slots]
    for h in (12, 8, 5):
        w = 0.8 * h * len(id_)
        for v in sorted((min(vs) + (k + 0.5) / 12 * (max(vs) - min(vs)) for k in range(12)), key=lambda v: abs(v - (min(vs) + max(vs)) / 2)):
            for k in range(12):
                u = min(us) + (k + 0.5) / 12 * (max(us) - min(us))
                if f.full([(u - w / 2 - 3, v - h / 2 - 3), (u + w / 2 + 3, v - h / 2 - 3), (u + w / 2 + 3, v + h / 2 + 3), (u - w / 2 - 3, v + h / 2 + 3)]):
                    return [round(u - w / 2, 1), round(v - h / 2, 1), h]
    return None


def same(a, b):
    """Are two flat patterns the same piece of steel, perhaps turned or turned over?"""
    if len(a.flat) != len(b.flat) or len(a.slots) != len(b.slots) or len(a.holes) != len(b.holes):
        return False

    def points(p, turn):
        x = lambda q: (q[1] if turn & 4 else q[0]) * (-1 if turn & 1 else 1)
        y = lambda q: (q[0] if turn & 4 else q[1]) * (-1 if turn & 2 else 1)
        u0, v0 = min(x(q) for q in p.flat), min(y(q) for q in p.flat)
        return [(x(q) - u0, y(q) - v0, k) for k, l in enumerate((p.flat, [q for s in p.slots for q in s], p.holes)) for q in l]

    mine = points(a, 0)
    for turn in range(8):
        left = points(b, turn)
        for q in mine:
            i = next((i for i, r in enumerate(left) if r[2] == q[2] and abs(r[0] - q[0]) < 0.06 and abs(r[1] - q[1]) < 0.06), None)
            if i is None:
                break
            left.pop(i)
        else:
            return True
    return False


def join(pieces, boxes, locating=False):
    """Cuts the joints into a list of pieces. Returns how many tabs there are per part."""
    done = {}
    for part, rules in MATE.items():
        flats = [Flat(p) for p in pieces if p.part == part and p.kind == "plate"]
        for f in flats:
            f.moves, f.reliefs = [("-", w) for w in f.piece.windows], []
            keep_clear(f, boxes)
        if part == "base":
            for a in flats:
                for b in flats:
                    if a.piece.name == "Floor rib, long" and b.piece.name == "Floor rib, cross" and min(p[0] for p in b.outline) < a.piece.at0 < max(p[0] for p in b.outline):
                        halve(a, b)
        if part == "bridge":
            for a in flats:
                for b in flats:
                    if a.piece.name == "Web of the leg" and b.piece.name in ("Rib of the leg", "Nut plate") and min(p[0] for p in b.outline) < a.piece.at0 < max(p[0] for p in b.outline):
                        halve(a, b)
        n = 0
        for mine, others, only_open in rules:
            for a in flats:
                if re.fullmatch(mine, a.piece.name) and not (only_open == "spare" and a.tabs):
                    for b in flats:
                        if b is not a and re.fullmatch(others, b.piece.name):
                            n += mate(a, b, only_open is True, locating)
        for f in flats:
            if not f.moves:
                continue
            p = f.piece
            p.solid = shaped(f, p.solid, f.moves, p.t)
            p.flat, p.slots = contour(f)
        done[part] = n
    return done
