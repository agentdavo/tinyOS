#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""The swing arm that swaps the tools: its sizes, and what it carries with heavy tools.

A jaw takes a holder by three of the four straight cuts of its gripper groove and is open on
the side to which the arm turns. When the arm brakes, a tool wants to leave through that
opening. So a bolt slides across it, out along the arm, and stands there on a flat land: the
tool cannot push it back however hard it pulls. Both bolts hang on one slide in the hub.

  Arm up:    the head of a rod that stands still in the hollow shaft holds the slide down, and
             the slide pulls both bolts in. The jaws are open: the arm can turn to the tools.
  Arm down:  after LOCK["stroke"] mm the slide has followed its spring up and both bolts are out.
             The tools are still deep in the spindle and the pot then.
  A switch   below the cylinder sees the end of the tube on the slide, and only where it stands
             with the arm down and both bolts out. A bolt that cannot get past a tool that sits
             badly keeps the slide down: no signal, and miniOS does not swing.

mill_plates.py takes the parts from here, mill_structure.py hands the outlines to the page
(Frame.swing), and sim_mill.js moves the slide and the bolts.

  python scripts/mill_arm.py            loads by hand formulas; fails if one is too high
  python scripts/mill_arm.py --solve    and the arm with two tools by finite elements, a few minutes

Coordinates: x along the arm from its axis, y the way it turns, z up from the face of the tools
with the arm up. An estimate, not a proof: a qualified engineer has to check it.
"""
import math
import sys

G, STEEL, ALU = 9.81, 7.85e-6, 2.8e-6
REACH, LIFT = 205.0, 35.0
TOOL = {"kg": 5.0, "cg": 80.0, "r": 25.0}          # the heaviest tool, its centre of gravity from its face; r: of a bar as heavy
PULL = 231.0                                       # N to draw a holder out of a pot, with friction (mill_pots.py)

# The arm: z of its underside at the ends and in the middle, of its top; the hub on it.
Z = {"end": -21.0, "deep": -28.0, "top": -4.0}
DEEP = 150.0                                       # so far out it is deep: a face mill of 80 mm hangs beside it
HUB = {"r": 42.0, "bore": 24.0, "floor": -22.0, "roof": 20.0, "top": 23.0, "hole": 9.0}
FLANGE = {"r": 30.0, "z": (-40.0, -28.0), "screws": 24.0}
SHAFT = {"r": 16.0, "bore": 6.0, "end": -160.0}
RING, FLANK = 20.6, 28.6                           # the arm round a holder, inside and outside
FREE = REACH - RING                                # nothing of the open side stands further out than this from the axis
JAW = {"edge": 17.55, "free": 20.7, "out": 22.6, "z": (-10.0, -6.0)}
# The bolt: a bar in a channel of the arm; its nose lies at 45 degrees on the flange of 40, below the groove.
BOLT = {"y": (9.0, 18.0), "z": (-19.0, -12.0), "stroke": 12.0, "play": 0.15, "lug": (3.0, 3.0), "pin": (2.0, 3.0, 0.0)}      # pin: x when in, radius, z
COVER = -21.0, -19.0
# The slide: a block with an inclined groove in each side, then a short upright one, the land.
SLIDE = {"x": 19.0, "y": 8.6, "land": 2.5, "deep": 2.4, "low": -19.5, "over": 5.0, "tube": 4.0, "rod": 3.0, "head": 8.0}
LOCK = {"stroke": BOLT["stroke"] + SLIDE["land"], "spring": (60.0, 90.0)}      # mm; N out and in
BEARING = {"r": 48.0, "z": (-114.0, -78.0), "span": 54.0}                     # rotary ball spline, and the bush in the top of the stand
WHEEL = {"r": 44.6, "z": (-138.0, -116.0)}                                     # 56 teeth, HTD 5M; the small one 28, belt of 450
DRIVE = (113.0, -35.0)                             # the motor beside the shaft, where the floor falls away
POSTS = ((-62.0, -52.0), (-62.0, 52.0), (56.0, 52.0), (40.0, -61.0))
PLATE = -114.0, -102.0                             # carries the bearing over the belt
CYL = {"z": (-272.0, -195.0), "half": 32.0, "bore": 50.0, "rod": 10.0}
SWITCH = -317.5                                    # height of the ring on the tube with the arm down and locked
ANCHOR = -349.0, -339.0

# The motor, Teknic's CPM-ECHP-2346F as on Z: Nm for good, at its peak, kg m2. The drive limits it to `limit`.
MOTOR = {"good": 0.99, "peak": 4.38, "limit": 2.5, "rotor": 3.5e-5, "ratio": 20.0, "eff": 0.9}
VMAX, ACCEL = 600.0, 3000.0                        # degrees/s and /s2, AXES in hal/wasm/sim.cpp


def ring(cx, r, a, b, n=10):
    return [(cx + r * math.cos(math.radians(a + (b - a) * i / n)), r * math.sin(math.radians(a + (b - a) * i / n))) for i in range(n + 1)]


def outlines(n=10):
    """Of one half, that at +x; the other is the same turned by half a turn."""
    R = REACH
    wall = [(math.sqrt(FREE ** 2 - y * y), y) for y in (25.0, 19.0, 13.0, 7.0)]
    half = [(34, -30), (R - 31, -22)] + ring(R, FLANK, 225, 360, n) + [(R + FLANK, 7), (R + RING, 7)] + ring(R, RING, 0, -180, n) + wall[::-1] + [(R - 34, 25), (34, 30)]
    deep = [(34, -30), (DEEP, -23.4), (DEEP, 26), (34, 30)]
    e, free, out = JAW["edge"], JAW["free"], JAW["out"]
    c = math.degrees(math.asin(e / free))
    lip = [(R + out, 5), (R + out, 0)] + ring(R, out, 0, -180, n) + [(R - out, 5), (R - e, 5)] + ring(R, free, 270 - c, 180 + c, n) + ring(R, free, -c, c - 90, n) + [(R + e, 5)]
    # The nose of the bolt when it is out: 45 degrees, against the flange.
    y0, y1 = BOLT["y"]
    s, p = math.sqrt(0.5), 20.0 + BOLT["play"]
    at = lambda y: R - p * s + (y - p * s)
    bolt = [(4, y0), (at(y0), y0), (at(y1), y1), (4, y1)]
    k = lambda q: [[round(x, 2), round(y, 2)] for x, y in q]
    return {"half": k(half), "deep": k(deep), "lip": k(lip), "bolt": k(bolt)}


def groove():
    """The groove in the slide from the side, x and z: its lower edge, then the upper one back. The
    pin of a bolt stands at BOLT["pin"][2]; the slide is drawn where it is when the arm is up."""
    x, r, z = BOLT["pin"][0], BOLT["pin"][1] + 0.1, BOLT["pin"][2]
    s, t = BOLT["stroke"], r * math.tan(math.radians(22.5))
    # The slide goes up by the stroke: seen from it, the pin goes down and out, then down on the land.
    return [(x - r, z + r + 1), (x - r, z - t), (x + s - r, z - s - t), (x + s - r, z - s - SLIDE["land"] - r), (x + s + r, z - s - SLIDE["land"] - r), (x + s + r, z - s + t), (x + r, z + t), (x + r, z + r + 1)]


def slide():
    """z of its underside and top with the arm up."""
    low = BOLT["pin"][2] - LOCK["stroke"] - BOLT["pin"][1] - 2.0
    return low, BOLT["pin"][2] + SLIDE["over"]


def page():
    low, top = slide()
    return {**outlines(), "boltZ": BOLT["z"], "stroke": BOLT["stroke"], "lock": LOCK["stroke"], "pin": BOLT["pin"], "lug": BOLT["lug"], "groove": [[round(a, 2), round(b, 2)] for a, b in groove()],
            "slide": [SLIDE["x"], SLIDE["y"], SLIDE["deep"], round(low, 2), top], "tube": [SLIDE["tube"], SWITCH + LIFT - LOCK["stroke"]], "rod": [SLIDE["rod"], SLIDE["head"], ANCHOR[0]],
            "bearing": [BEARING["r"], *BEARING["z"]], "wheel": [WHEEL["r"], *WHEEL["z"]], "cylinder": [CYL["half"], *CYL["z"], CYL["rod"]], "anchor": ANCHOR, "drive": DRIVE, "end": SHAFT["end"], "floor": HUB["floor"], "ring": SWITCH}


def body():
    """The arm in one piece, aluminium, along X about the origin."""
    from mill_plates import poly, rod
    o = outlines()
    turn = lambda q: [(-x, -y) for x, y in q]
    whole = poly(o["half"] + turn(o["half"]), "z", Z["end"], Z["top"] - Z["end"]) + poly(o["deep"] + turn(o["deep"]), "z", Z["deep"], Z["top"] - Z["deep"])
    whole += rod("z", (0, 0), HUB["r"], Z["deep"], HUB["top"])
    whole -= rod("z", (0, 0), HUB["bore"], HUB["floor"], HUB["top"] + 1) + rod("z", (0, 0), 9.0, Z["deep"] - 1, HUB["floor"] + 1)
    y0, y1 = BOLT["y"][0] - 0.1, BOLT["y"][1] + 0.1
    for f in (lambda q: q, turn):
        whole -= poly(f([(16, y0), (REACH, y0), (REACH, y1), (16, y1)]), "z", COVER[1], BOLT["z"][1] + 0.1 - COVER[1])      # the channel
        whole -= poly(f([(30, y0 - 4), (REACH, y0 - 4), (REACH, y1 + 4), (30, y1 + 4)]), "z", Z["deep"] - 1, COVER[1] - Z["deep"] + 1)      # open below, for the bolt and its cover
    return whole


def draw(shop, at, face):
    """What turns with the arm and does not move in it, for mill_plates.py. `at`: y of its axis."""
    from mill_plates import Piece, poly, rod
    P, o, move = "arm", outlines(10 if shop.cut else 6), lambda s: s.Move((0, at, face))
    long, wide = 2 * (REACH + FLANK), 60.0
    shop.pieces.append(Piece(P, "Swap arm", "milled", HUB["top"] - Z["deep"], move(body()), [(0, 0), (long, 0), (long, wide), (0, wide)], stock=f"plate {long:.0f} x 84 x {HUB['top'] - Z['deep']:.0f}, 7075-T651",
                             note="milled from one piece, hard anodised; in each half a channel, open below, for the bolt that locks the jaw"))
    for s in (1, -1):
        shop.plate(P, "Jaw", JAW["z"][1] - JAW["z"][0], "z", face + JAW["z"][0], [(s * x, s * y + at) for x, y in o["lip"]], note="42CrMo4, hardened; its three straight edges fit the grooves of the holder")
        y0, y1 = BOLT["y"]
        a, b = sorted((s * 45, s * 180)), sorted((s * (y0 - 4) + at, s * (y1 + 4) + at))
        shop.rect(P, "Cover of a bolt", 2, "z", face + COVER[0], a[0], b[0], a[1], b[1], [], "keeps coolant out and the bolt in; six screws M3")
    shop.turned(P, "Cap of the hub", "z", (0, at), HUB["bore"], face + HUB["roof"], face + HUB["top"], HUB["hole"], "in a snap ring; the head of the still rod goes through it")
    shop.turned(P, "Flange of the shaft", "z", (0, at), FLANGE["r"], face + FLANGE["z"][0], face + FLANGE["z"][1], SHAFT["bore"], "six M6 into the arm, 12.9, and two pins that carry the torque")
    shop.turned(P, "Spline shaft", "z", (0, at), SHAFT["r"], face + SHAFT["end"], face + FLANGE["z"][0], SHAFT["bore"], "bought: a rotary ball spline of 32, hollow, hardened; the belt turns its nut, the cylinder lifts it")


def bought(add, at, face):
    """What moves in the arm, and what drives it."""
    from mill_plates import box, poly, rod
    import mill_plates as plates
    P, o = "arm", outlines()
    low, top = slide()
    z = face + LOCK["stroke"]                          # drawn locked
    for s in (1, -1):
        turn = lambda q: [(s * x, s * y + at) for x, y in q]
        x0, r, zp = BOLT["pin"]
        x0 += BOLT["stroke"]
        lug = turn([(x0 - 4, 9), (x0 + 4, 9), (x0 + 4, 12), (x0 - 4, 12)])
        add("Bolt of a jaw", poly(turn(o["bolt"]), "z", face + BOLT["z"][0], BOLT["z"][1] - BOLT["z"][0]) + poly(lug, "z", face + BOLT["z"][1] - 1, 5 - BOLT["z"][1]), "X153CrMoV12, 58 HRC, 9 x 7, 12 mm of stroke",
            "stands across the open side of the jaw while the arm is down, its nose on the flange of the holder. Its pin is on an upright land of the slide then, so the tool cannot push it back", P)
    side = lambda s: poly([(s * a, z + b) for a, b in groove()], "y", at - SLIDE["y"] - 1 if s > 0 else at + SLIDE["y"] - SLIDE["deep"], SLIDE["deep"] + 1)
    add("Slide of the bolts", box(-SLIDE["x"], at - SLIDE["y"], z + low, SLIDE["x"], at + SLIDE["y"], z + top) - side(-1) - side(1) - rod("z", (0, at), 3.1, z + low - 1, z + top + 1), "bronze CuSn12, 38 x 17 x 25",
        f"an inclined groove in each side draws both bolts in and out by force. The still rod holds it down while the arm is up: the jaws are open only there. It is locked {LOCK['stroke']:g} mm further down", P)
    add("Spring of the slide", rod("z", (0, at), 8, face + HUB["floor"], z + low) - rod("z", (0, at), 6.5, face + HUB["floor"] - 1, z + low + 1), f"{LOCK['spring'][0]:g} N locked, {LOCK['spring'][1]:g} N open", "pushes the slide up: without air the jaws stay locked", P)
    add("Tube of the slide", rod("z", (0, at), SLIDE["tube"], face + SWITCH + LIFT, z + low) - rod("z", (0, at), 3.1, face + SWITCH + LIFT - 1, z + low + 1), "steel 8 x 0.9, a ring at its end", "through the shaft and the cylinder: the switch below sees where the slide stands", P)
    R = "rack"
    add("Rod of the slide", rod("z", (0, at), SLIDE["rod"], face + ANCHOR[0], face + top) + rod("z", (0, at), SLIDE["head"], face + top, face + top + 4), "6 mm, ground, hardened", "stands still; screwed into its bar, which sets the height at which the jaws open", R)
    add("Bar of the rod", box(-62, at - 5, face + ANCHOR[0], 62, at + 5, face + ANCHOR[1]), "steel 10 x 10", "between the sides of the stand", R)
    add("Switch of the jaws", rod("y", (0, face + SWITCH + 2), 4, at + 6, at + 50), "inductive, M8", "arm_locked: the arm is down and both bolts are out", R)
    a, b = PLATE
    add("Bearing of the arm", rod("z", (0, at), 40, face + a - 1, face + BEARING["z"][1]) - rod("z", (0, at), SHAFT["r"], face + a - 2, face + BEARING["z"][1] + 1), "rotary ball spline of 32, such as THK's LTR type", "its outer ring in the bearing plate, its nut carries the large wheel; to be chosen with its maker", R)
    add("Bush of the shaft", rod("z", (0, at), 22, 240, 260) - rod("z", (0, at), SHAFT["r"], 239, 261), "bronze, 32 x 44 x 20", "guides the lower end of the shaft in the stand", R)
    w0, w1 = (face + q for q in WHEEL["z"])
    mx, my = DRIVE[0], at + DRIVE[1]
    add("Large wheel of the arm's belt", rod("z", (0, at), WHEEL["r"], w0, w1) - rod("z", (0, at), SHAFT["r"], w0 - 1, w1 + 1), "56 teeth, HTD 5M", "on the nut of the shaft; belt 450 long, 20 wide", R)
    add("Small wheel of the arm's belt", rod("z", (mx, my), WHEEL["r"] / 2, w0, w1), "28 teeth, HTD 5M", "", R)
    add("Gearbox, arm", box(mx - 30, my - 30, 220, mx + 30, my + 30, 260), "planetary, 10:1, 5 minutes of play or less", "in slots, to tighten the belt", R)
    S = plates.SERVO_Z
    add("Servo motor, arm", box(mx - S["half"], my - S["half"], 220 - S["long"], mx + S["half"], my + S["half"], 220), "Teknic CPM-ECHP-2346F, as on Z", f"held to {MOTOR['limit']:g} of its {MOTOR['peak']:g} Nm; three angles are taught on the panel", R)
    c0, c1 = (face + q for q in CYL["z"])
    add("Cylinder of the arm", box(-CYL["half"], at - CYL["half"], c0, CYL["half"], at + CYL["half"], c1) + rod("z", (0, at), CYL["rod"], face - 277, face + SHAFT["end"]) - rod("z", (0, at), 4.5, face - 278, face + SHAFT["end"] + 1), "compact, bore 50, stroke 35, hollow rod of 20 through both ends",
        "with a cushion and a switch at each end; a valve that stays where it is without power", R)


def inertia():
    """kg m2 about the shaft: of the arm with jaws, bolts and slide; of two tools; and as the motor feels it."""
    b = body()
    arm = b.mass * ALU
    j = 0.0
    n = 400                                        # along the arm; its width adds little
    o, d = outlines()["half"], outlines()["deep"]
    for i in range(n):
        x = (i + 0.5) / n * (REACH + FLANK)
        for q, h in ((o, Z["top"] - Z["end"]), (d, Z["end"] - Z["deep"])):
            ys = sorted(a[1] + (x - a[0]) / (c[0] - a[0]) * (c[1] - a[1]) for a, c in zip(q, q[1:] + q[:1]) if (a[0] <= x) != (c[0] <= x))
            wide = sum(v - u for u, v in zip(ys[::2], ys[1::2]))
            j += 2 * wide * h * (REACH + FLANK) / n * ALU * (x * x + wide ** 2 / 12) * 1e-6
    j += 2 * (9 * 7 * 180 * STEEL * 0.1 ** 2 + 0.07 * 0.205 ** 2)
    tools = 2 * TOOL["kg"] * ((REACH / 1000) ** 2 + (TOOL["r"] / 1000) ** 2 / 2)
    return arm, j, tools, (j + tools) / MOTOR["ratio"] ** 2


def spring():
    """Nm for each radian between motor and arm: the belt (an estimate, 20 kN for each mm of its
    width), the gearbox (5 Nm for a minute of arc) and the shaft."""
    belt = 2 * 20e3 * 20 / 0.108 * (WHEEL["r"] / 1000) ** 2
    box = 5.0 * 60 * 180 / math.pi * 2 ** 2
    shaft = 80e9 * math.pi / 2 * ((SHAFT["r"] / 1000) ** 4 - (SHAFT["bore"] / 1000) ** 4) / 0.11
    return 1 / (1 / belt + 1 / box + 1 / shaft)


def cam(d, v=VMAX, a=ACCEL):
    """Seconds for d degrees as miniOS moves the arm (motion::Kernel::move_smooth): 35 u4 - 84 u5 +
    70 u6 - 20 u7. Speed, acceleration and jerk are all zero at both ends."""
    return max(2.1875 * d / v, math.sqrt(84 / math.sqrt(125) * d / a))


def left(q, d=180.0):
    """The last q degrees of such a move: seconds they take, and degrees/s where they begin."""
    T, a, b = cam(d), 0.5, 1.0
    for _ in range(60):
        u = (a + b) / 2
        a, b = (u, b) if d * (1 - (35 * u ** 4 - 84 * u ** 5 + 70 * u ** 6 - 20 * u ** 7)) > q else (a, u)
    return T * (1 - a), 140 * a ** 3 * (1 - a) ** 3 * d / T


def sway(smooth, d=180.0, damping=0.03, v=VMAX, a=ACCEL):
    """How far the end of the arm with two heavy tools still swings after the motor has stopped, mm;
    and how long the move takes. Not smooth: a ramp of 30 ms up to ACCEL, then braked with ACCEL to the end."""
    _, j, t, _ = inertia()
    w2, dt = spring() / (j + t), 1e-4
    top, most, stop = v, a, None
    T, x, v, a, time, off, dv, tail = cam(d, top, most), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    while time < 3.0:
        if smooth:
            u = min(1.0, time / T)
            acc = d / T ** 2 * 420 * (u * (1 - u)) ** 2 * (1 - 2 * u)
            done, end = u >= 1.0, T
        else:
            a = min(most, a + 1e5 * dt)
            brake = v * v / (2 * a) >= d - x
            acc = 0.0 if x >= d or (brake and v <= 0) else -a if brake else a if v < top else 0.0
            v = max(0.0, v + acc * dt)
            x += v * dt
            done = x >= d or (brake and v <= 0)
            end = time
        dv += (-math.radians(acc) - w2 * off - 2 * damping * math.sqrt(w2) * dv) * dt
        off += dv * dt
        time += dt
        if done:
            tail = max(tail, abs(off))
            stop = end if stop is None else stop
            if time > stop + 0.1:
                return tail * REACH, stop
    raise RuntimeError("the arm does not arrive")


def report():
    rows = []
    say = lambda what, value, limit, unit, more="": rows.append((what, value, limit, unit, more))
    arm, j, tools, felt = inertia()
    M, w, r = MOTOR, TOOL["kg"] * G, REACH / 1000
    J, shake = j + tools, 2.0
    # The motor: turning as fast as it is told to, and what it can do to the tools when it brakes at its limit.
    a = math.radians(ACCEL)
    say("motor: speeding up two tools", J * a / M["ratio"] / M["eff"] + M["rotor"] * a * M["ratio"], M["limit"], "Nm", f"{J:.3f} kg m2 at the arm, {(felt + M['rotor']) / M['rotor']:.0f} times its rotor")
    hard = M["limit"] * M["ratio"] / M["eff"] / J                                     # friction helps it to brake
    out = shake * TOOL["kg"] * hard * r
    say("belt, when it brakes at its limit", M["limit"] * M["ratio"] * M["eff"] / WHEEL["r"] * 1000 + 0, 1100, "N", "20 mm wide, 5 mm pitch; to be confirmed by its maker")
    # The bolt: the tool leans on 45 degrees of it.
    y, z, s = BOLT["y"][1] - BOLT["y"][0], BOLT["z"][1] - BOLT["z"][0], math.sqrt(0.5)
    say("bolt: a tool pulls at it, braked at the limit", out, 6 * s * z * 60, "N", f"{math.degrees(hard):.0f} degrees/s2, doubled")
    tip = REACH - 20 * s - FREE + 3
    say("bolt: its nose bends", out * tip / (z * y * y / 6), 250, "MPa", "X153CrMoV12, 58 HRC")
    say("bolt: pressure of the nose on the flange", 0.418 * math.sqrt(out / s * 210000 / (z * 20)), 1200, "MPa", "a line of 7 mm")
    say("bolt: its pin on the land", out / (2 * BOLT["pin"][1] * SLIDE["deep"]), 80, "MPa", "bronze slide; the land is upright, so nothing pushes the slide back")
    drive = LOCK["spring"][0] / 2 * (1 - 0.12) / (1 + 0.12)
    say("bolt: friction of one, of what its spring gives", 100 * 0.15 * 180 * 9 * 7 * STEEL * G * 4 / drive, 25, "%", "four times its weight, for coolant and dirt")
    # The jaw: weight and swing tip the holder in its groove.
    fast = TOOL["kg"] * math.radians(VMAX) ** 2 * r
    tilt = shake * math.hypot(fast, TOOL["kg"] * a * r) * (TOOL["cg"] - 8) / 1000
    say("jaw: outwards", shake * fast, 2000, "N", "its closed side takes that, not the bolt")
    say("jaw: its lip under a holder that tips", (tilt * 1000 / 35 + shake * w) * (JAW["out"] - JAW["edge"]) / (18 * 4 ** 2 / 6), 400, "MPa", "18 mm of the lip, 4 thick, 42CrMo4 hardened")
    # The cylinder: a hollow rod through it, so its ring is what pushes.
    push = 0.6 * math.pi / 4 * (CYL["bore"] ** 2 - (2 * CYL["rod"]) ** 2)
    say("cylinder: both tools out at once", 2 * w + 2 * PULL + LOCK["spring"][1], 0.7 * push, "N", f"bore 50, {push:.0f} N at 6 bar, 70 % of it")
    stuck = push * r
    say("arm: a tool is stuck, all the cylinder's force at one end", stuck * (REACH - 45) / REACH * 1000 / (49 * 24 ** 2 / 6), 160, "MPa", "7075-T651 beside the hub, without the channel")
    say("shaft: the same", stuck * 1000 / (math.pi * (SHAFT["r"] ** 4 - SHAFT["bore"] ** 4) / 4 / SHAFT["r"]), 200, "MPa", "hardened spline shaft, hollow")
    say("bearings of the shaft: the same", stuck * 1000 / BEARING["span"], 9000, "N", "rotary ball spline of 32; its rating to be confirmed")
    say("screws of the arm: the same", stuck * 1000 / (3 * FLANGE["screws"]) + push / 6, 8000, "N", "six M6, 12.9")
    k = spring()
    say("swing after a stop, ramps as before", sway(False)[0], 0.5, "mm", f"{math.sqrt(k / J) / 2 / math.pi:.0f} Hz with two tools; half a turn in {sway(False)[1]:.2f} s")
    say("swing after a stop, like a cam", sway(True)[0], 0.05, "mm", f"half a turn in {cam(180):.2f} s, a quarter in {cam(90):.2f}")
    say("a heavy tool in one jaw alone: its weight and pull at the bearings", ((w * REACH + fast * (TOOL["cg"] + LIFT)) / BEARING["span"] + fast) * shake, 9000, "N", "the other jaw empty")
    return rows, {"arm": arm, "J": J, "j": j, "hz": math.sqrt(k / J) / 2 / math.pi, "k": k, "hard": math.degrees(hard)}


def solve(size=12.0):
    """The arm with a tool of 5 kg in each jaw, held at the flange of its shaft: how far it gives, how
    hard it is strained, how it rings. The tools are bars of steel as heavy as they are, grown on."""
    from netgen.occ import Glue, OCCGeometry
    from ngsolve import (BilinearForm, CoefficientFunction, GridFunction, H1, Id, InnerProduct, Integrate, LinearForm, Mesh, Norm, Sym, Trace, VectorH1, dx, grad, sqrt)
    from mill_plates import poly, rod
    arm = body() - rod("z", (0, 0), 1, -60, -59)
    long = TOOL["kg"] / STEEL / (math.pi * TOOL["r"] ** 2)
    parts = [arm.mat("arm")]
    foot = rod("z", (0, 0), FLANGE["r"], Z["deep"] - 4, Z["deep"]) - rod("z", (0, 0), 9.0, Z["deep"] - 5, Z["deep"] + 1)
    foot.faces.Min((0, 0, 1)).name = "held"
    parts.append(foot.mat("steel"))
    for s, name in ((1, "right"), (-1, "left")):
        jaw = poly([(s * x, s * y) for x, y in outlines()["lip"]], "z", *JAW["z"][:1], JAW["z"][1] - JAW["z"][0]) - arm
        neck = rod("z", (s * REACH, 0), JAW["edge"], -20, 0)
        mass = rod("z", (s * REACH, 0), TOOL["r"], -TOOL["cg"] - long / 2, -TOOL["cg"] + long / 2) - neck
        parts += [jaw.mat("steel"), (neck + mass).mat(name)]
    geo = OCCGeometry(Glue(parts))
    mesh = Mesh(geo.GenerateMesh(maxh=size))
    mesh.Curve(2)
    E = mesh.MaterialCF({"arm": 71000.0}, default=210000.0)
    rho = mesh.MaterialCF({"arm": ALU}, default=STEEL)                                 # kg/mm3
    nu = 0.3
    mu, lam = E / 2 / (1 + nu), E * nu / (1 + nu) / (1 - 2 * nu)
    X = VectorH1(mesh, order=2, dirichlet="held")
    u, v = X.TnT()
    eps = lambda q: Sym(grad(q))
    sig = lambda q: 2 * mu * eps(q) + lam * Trace(eps(q)) * Id(3)
    a = BilinearForm(InnerProduct(sig(u), eps(v)) * dx).Assemble()
    inv = a.mat.Inverse(X.FreeDofs(), "sparsecholesky")
    vol = {n: Integrate(CoefficientFunction(1), mesh, definedon=mesh.Materials(n)) for n in ("right", "left")}
    push = 0.6 * math.pi / 4 * (CYL["bore"] ** 2 - (2 * CYL["rod"]) ** 2)
    acc = math.radians(ACCEL)
    cases = {
        "both tools drawn out": {"right": (0, 0, -PULL - TOOL["kg"] * G), "left": (0, 0, -PULL - TOOL["kg"] * G)},
        "one is stuck, all the force on it": {"right": (0, 0, -push)},
        "swinging and braking": {n: (s * TOOL["kg"] * math.radians(VMAX) ** 2 * REACH / 1000, s * TOOL["kg"] * acc * REACH / 1000, -TOOL["kg"] * G) for n, s in (("right", 1), ("left", -1))},
    }
    out = {"nodes": mesh.nv, "kg": vol["right"] * STEEL, "cases": {}}
    gf = GridFunction(X)
    for name, loads in cases.items():
        f = LinearForm(X)
        for n, q in loads.items():
            f += CoefficientFunction(tuple(c / vol[n] for c in q)) * v * dx(definedon=mesh.Materials(n))
        f.Assemble()
        gf.vec.data = inv * f.vec
        s = sig(gf)
        dev = s - Trace(s) / 3 * Id(3)
        mises = sqrt(1.5 * InnerProduct(dev, dev))
        # The average of each element: corners that are sharp only in the model do not count alone.
        each = Integrate(mises, mesh, definedon=mesh.Materials("arm"), element_wise=True)
        size_of = Integrate(CoefficientFunction(1), mesh, definedon=mesh.Materials("arm"), element_wise=True)
        top = max(e / q for e, q in zip(each, size_of) if q > 0)
        at = gf(mesh(REACH, 0, -8))
        out["cases"][name] = (top, *(1000 * c for c in at))
    # Lowest ways it rings: a few vectors through the inverse again and again, sorted out between turns.
    import numpy as np
    from scipy.linalg import eigh
    m = BilinearForm(rho * 1e-3 * InnerProduct(u, v) * dx).Assemble().mat              # N s2/mm: kg/1000
    free = np.array(list(X.FreeDofs()), dtype=float)
    rng, vecs = np.random.default_rng(1), []
    for _ in range(8):
        q = gf.vec.CreateVector()
        q.FV().NumPy()[:] = rng.standard_normal(len(free)) * free
        vecs.append(q)
    for _ in range(12):
        new = []
        for q in vecs:
            w = gf.vec.CreateVector()
            w.data = inv * (m * q).Evaluate()
            new.append(w)
        low = lambda op: np.array([[InnerProduct(p, h) for p in new] for h in [(op * r).Evaluate() for r in new]])
        ka, ma = low(a.mat), low(m)
        lams, turn = eigh((ka + ka.T) / 2, (ma + ma.T) / 2)
        block = np.stack([w.FV().NumPy().copy() for w in new], axis=1) @ turn
        for i, q in enumerate(vecs):
            q.FV().NumPy()[:] = block[:, i]
    out["hz"] = [math.sqrt(max(0.0, q)) / 2 / math.pi for q in lams[:5]]
    return out


if __name__ == "__main__":
    rows, m = report()
    print(f"two tools of {TOOL['kg']:g} kg, centre of gravity {TOOL['cg']:g} mm from the face; loads on jaws and bolts doubled for shocks")
    print(f"the arm {m['arm']:.2f} kg; {m['J']:.3f} kg m2 with both tools, {m['j']:.3f} without; {m['k']:.0f} Nm/rad, {m['hz']:.1f} Hz")
    bad = 0
    for what, value, limit, unit, more in rows:
        ok = value <= limit
        bad += not ok
        print(f"{'ok ' if ok else 'BAD'} {what:58s} {value:9.2f} of {limit:7.6g} {unit:4s} {more}")
    print("moves with 5 kg tools:  degrees/s2  degrees/s  half a turn, s  motor, Nm  sideways, N  still swings, mm")
    for a in (2000, 3000, 4500, 6000):
        v = VMAX * math.sqrt(a / ACCEL)
        nm = m["J"] * math.radians(a) / MOTOR["ratio"] / MOTOR["eff"] + MOTOR["rotor"] * math.radians(a) * MOTOR["ratio"]
        print(f"{'  taken' if a == ACCEL else '':24s}{a:10.0f} {v:10.0f} {cam(180, v, a):15.2f} {nm:10.2f} {TOOL['kg'] * math.radians(a) * REACH / 1000:12.0f} {sway(True, v=v, a=a)[0]:17.3f}")
    print("last degrees before the tools:  " + ",  ".join(f"{q:g} in {left(q)[0] * 1000:.0f} ms from {left(q)[1]:.0f} degrees/s" for q in (10.0, 5.0, 1.0)))
    if "--solve" in sys.argv:
        s = solve()
        print(f"finite elements, {s['nodes']} nodes, a tool of {s['kg']:.2f} kg in each jaw")
        for name, (top, x, y, z) in s["cases"].items():
            ok = top <= 160
            bad += not ok
            print(f"{'ok ' if ok else 'BAD'} {name:36s} {top:6.1f} of 160 MPa in the arm; a jaw gives {x:+.0f} {y:+.0f} {z:+.0f} um in x, y, z")
        print("    rings at " + ", ".join(f"{q:.0f}" for q in s["hz"]) + " Hz, its shaft held")
    sys.exit(1 if bad else 0)
