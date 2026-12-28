#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""The pots of the tool chain: their sizes, and what they carry with a heavy tool.

A pot sits in its carrier with a curved key on each side. Keys and slots are arcs about the
hinge of the lever, so the pot can only move along its swing, and nothing else can tip it.
A steel rail round the inside of the loop keeps it from doing even that. The rail is open
only above the lever: there the T-head of the lever stands in the T-slot of the pot.

mill_plates.py takes the parts list from here, mill_structure.py hands the outlines to the
page (Frame.chain.pot), and sim_mill.js draws them.

  python scripts/mill_pots.py        print loads and stresses, fail if one is too high

Coordinates: y to the rear and z out of the loop, from the point where the axis of the tool
meets the plane of the pots. An estimate by hand formulas, not a proof: a qualified engineer
has to check it, and the grip has to be tried on real holders.
"""
import math

G = 9.81
HINGE = -71.0, 39.0                     # of the lever, seen from a pot in the change place
REACH = 24.0, 60.0                      # length of the shank; the face of the tool from the plane

# The heaviest tool these parts are made for: kg, its centre of gravity from its face, its length.
TOOL = {"kg": 5.0, "cg": 80.0, "long": 185.0}
CHAIN_KG = 60.0                         # all the tools of the chain together
ONE_SIDE = 25.0                         # and how much more may hang on one side than on the other

KEY = {"r": (95.0, 105.0), "z": (-8.0, 13.0), "x": (19.0, 28.9), "play": 0.1}
CHEEK = {"r": 114.0, "x": (23.2, 29.5), "end": 13.4}
FRONT = 86.5                            # the pot keeps this far from the hinge, or it meets its carrier on the way
HEAD = {"wide": 22.0, "high": 6.2, "neck": 12.0, "at": 19.5, "z": -26.8, "long": 36.0, "play": 0.2}
LIPS = -32.5                            # inner face of the pot; the rail lies half a millimetre from it
RAIL = {"offset": (-38.0, -33.0), "y": (8.0, 33.0), "gap": 26.5}
OUTER = {"y": (-18.0, -14.2, -0.8, 3.0)}                       # guide of the rollers: front wall, groove, rear wall
INNER = {"y": (-15.0, -12.3, -3.7, -1.0), "offset": (-19.0, -14.6, -8.6), "gap": 32.0}     # and of the tabs
ROLLER = {"d": 13.0, "x": 21.0, "y": -7.5, "z": (17.2, 25.7), "load": 2200.0}      # track roller of 13 mm; N it may carry, an estimate
TABS = {"x": (20.0, 27.0), "z": (-14.0, -6.0)}
PLATE = -12.0, -4.0
# The grip: balls in a cage that stands in the hollow of the shank, pushed out by a cone and a
# spring into the groove that the spindle clamps at. `lip`: the edge they pull at, from the
# axis and from the face of the tool.
GRIP = {"balls": 6, "ball": 4.0, "circle": 7.8, "cage": 17.2, "cone": 30.0, "spring": 100.0, "lip": (9.0, 19.5), "mu": 0.12}

# A wheel of the chain turns on two 6005-2RS inside its hub, on a fixed axle: chain and belt pull
# between the bearings. From the plane of the pots: the bearings, the chain, the belt; the plate.
# A bought unit for ballscrews was looked at (FK15, FK20): both its bearings stand side by side
# behind the wheel, so the front one of an FK15 would take 3.8 kN, and an FK20 does not fit.
AXLE = {"d": 25.0, "bearings": (-28.0, -4.0), "chain": -25.0, "belt": -7.0, "plate": -43.0, "hub": (-34.0, 2.0, 30.0), "flange": (32.0, 8.0), "nut": (15.0, 8.0), "C0": 6550.0}


def about(r, z):
    """y of the point at height z, r from the hinge."""
    return HINGE[0] + math.sqrt(r * r - (z - HINGE[1]) ** 2)


def arc(r, z0, z1, n=10):
    return [(about(r, z), z) for z in (z0 + (z1 - z0) * k / n for k in range(n + 1))]


def outlines():
    """Side views, y and z, all pushed along x: the block of the pot with its T-slot, its key
    and a cheek of the carrier with the slot open to the inside."""
    h, t = HEAD, HEAD["play"]
    a, n = h["at"], h["neck"] / 2 + t
    w, low, top = h["wide"] / 2 + t, h["z"] - t, h["z"] + h["high"] + t
    begin = HINGE[1] - math.sqrt(FRONT ** 2 - (5 - HINGE[0]) ** 2)
    block = [(34, LIPS), (34, 19)] + arc(FRONT, 19, begin) + [(5, LIPS), (a - n, LIPS), (a - n, low), (a - w, low), (a - w, top), (a + w, top), (a + w, low), (a + n, low), (a + n, LIPS)]
    (r0, r1), (z0, z1), p = KEY["r"], KEY["z"], KEY["play"]
    key = arc(r0, z0, z1) + arc(r1, z1, z0)
    end = CHEEK["end"]
    cheek = [(PLATE[0], z0), (about(r0 - p, z0) - 0.8, z0), (about(r0 - p, z0 + 1), z0 + 1)] + arc(r0 - p, z0 + 1.5, end) + arc(r1 + p, end, z0 + 1) + [(about(r1 + p, z0) + 0.8, z0)] + arc(CHEEK["r"], z0, 16) + [(4.5, 16), (4.5, 12), (PLATE[0], 12)]
    r = lambda q: [[round(u, 2), round(v, 2)] for u, v in q]
    return {"block": r(block), "key": r(key), "cheek": r(cheek)}


def page():
    """What the page draws from."""
    return {**outlines(), "keyX": KEY["x"], "cheekX": CHEEK["x"], "rail": [*RAIL["offset"], *RAIL["y"], RAIL["gap"]], "outer": OUTER["y"],
            "inner": [*INNER["y"], *INNER["offset"], INNER["gap"]], "roller": [ROLLER["d"] / 2, ROLLER["x"], ROLLER["y"], *ROLLER["z"]],
            "axle": [AXLE["d"] / 2, *AXLE["hub"], *AXLE["flange"], *AXLE["nut"]], "tabs": [*TABS["x"], *TABS["z"]], "plate": PLATE, "grip": [GRIP["balls"], GRIP["ball"], GRIP["circle"], GRIP["cage"], REACH[1] - pull()[2]]}


def pull():
    """N along the axis to draw the tool off: without friction, with it; and how far from the
    face the centres of the balls stand."""
    g, b = GRIP, GRIP["ball"] / 2
    radial = g["spring"] / math.tan(math.radians(g["cone"]) + math.atan(g["mu"]))          # all balls together; the cone rubs
    a = math.acos((g["lip"][0] - g["circle"]) / b)
    f = math.atan(g["mu"])
    return radial * math.tan(a), radial * math.tan(a + f), g["lip"][1] - b * math.sin(a), radial


def bend(m, wide, high):
    """MPa in a bar of wide x high mm that m Nm bend over its height."""
    return m * 1000 / (wide * high ** 2 / 6)


def area(q):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(q, q[1:] + q[:1]))) / 2


def masses():
    """kg of a pot and of a carrier, both aluminium with keys, cage and rollers of steel."""
    o, al, st = outlines(), 2.8e-6, 7.85e-6
    pot = area(o["block"]) * 38 * al + (math.pi * 25 ** 2 - math.pi * 15 ** 2) * 26 * al + 2 * area(o["key"]) * 9.9 * st + math.pi * 8.6 ** 2 * 30 * st * 0.7
    carrier = 2 * area(o["cheek"]) * 6.3 * al + 46.4 * 8 * 20 * al + 2 * (math.pi * 6.5 ** 2 * 8.5 + math.pi * 2.5 ** 2 * 20) * st
    return pot, carrier


def cylinder(kg, cg, pot, lever=0.55, bore=40.0, bar=6.0):
    """How much of its force the cylinder needs at worst to lift the pot, 1 = all, without friction."""
    push, worst = math.pi * bore ** 2 / 4 * bar / 10, 0.0
    bodies = [(kg, -HINGE[0] + REACH[1] + cg, -HINGE[1]), (pot, -HINGE[0] + 25, -HINGE[1]), (lever, 45, -60)]
    for k in range(91):
        a = math.radians(k)
        load = sum(m * G * (y * math.cos(a) + z * math.sin(a)) for m, y, z in bodies)          # Nmm
        arm = 35 * math.cos(a - math.pi / 4)
        worst = max(worst, load / arm / push)
    return worst


def report():
    t, rows = TOOL, []
    say = lambda what, value, limit, unit, more="": rows.append((what, value, limit, unit, more))
    pot, carrier = masses()
    w = t["kg"] * G
    tip = w * (REACH[1] + t["cg"] - KEY["r"][0] + 74.0) / 1000                       # about the middle of the key, y = 21
    chain = (w * (REACH[1] + t["cg"] + 25) + pot * G * 45) / 1000                     # about the line of the chain
    hinge = (w * (REACH[1] + t["cg"] - HINGE[0]) + pot * G * (25 - HINGE[0])) / 1000
    shake = 2.0                                                                       # for starts, stops and knocks
    f = shake * tip * 1000 / 18 / 2                                                   # a couple over 18 mm of the key, two keys
    say("key: pressure in the slot", f / (9.0 * 5.7), 60, "MPa", "7075, hard anodised, on nitrided steel")
    say("carrier: hook beside the slot", bend(f * 22 / 1000, CHEEK["x"][1] - CHEEK["x"][0], CHEEK["r"] - KEY["r"][1]), 150, "MPa", "7075-T6")
    rail = shake * hinge * 1000 / (RAIL["y"][0] + 1.5 - HINGE[0])
    say("rail: pressure of a pot", rail / (38 * (13.3 - 8)), 10, "MPa", "polymer strip on steel; on its front edge alone")
    r = shake * chain * 1000 / (ROLLER["z"][1] - 4 + 11)                              # the roller outside against the tab inside
    say("track roller", r / 2, ROLLER["load"], "N", f"two for a carrier; on the ends of the loop {shake * chain * 1000 / (2 * ROLLER['x']):.0f} N each")
    say("tabs in their groove", r / (2 * 7 * 5.0), 20, "MPa", "polymer on hard anodised")
    # The lever: tool and pot on the T-head, and the arm that pulls the tool out of the grip.
    free, rough, at, radial = pull()
    m = shake * w * (REACH[1] + t["cg"] - HEAD["at"]) / 1000
    m2 = (rough * -(HEAD["z"] - 1)) / 1000                                            # the pot is down, the arm pulls
    big = max(m, m2)
    span = HEAD["wide"] - (HEAD["wide"] - HEAD["neck"]) / 2
    f = big * 1000 / span
    say("T-head: pressure on the lips", f / (HEAD["long"] * ((HEAD["wide"] - HEAD["neck"]) / 2 - 0.4)), 60, "MPa", "")
    say("T-head: its neck", bend(big, HEAD["long"], HEAD["neck"]), 300, "MPa", "42CrMo4, nitrided")
    say("pot: wall beside the T-slot", bend(f * 4.0 / 1000, 38, 3.1), 150, "MPa", "7075-T6")
    say("lever: its foot", bend(shake * hinge + m2, HEAD["long"], 13.5), 300, "MPa", "")
    # What pulls the tool out of the pot: its weight, and the swing, 0.46 s with cushions.
    peak = 1.5 * math.pi / 2 / 0.46
    out = t["kg"] * (G + peak ** 2 * (REACH[1] + t["cg"] - HINGE[0]) / 1000)
    say("tool hanging in the grip", 2 * out, free, "N", f"twice {out:.0f} N; with friction it holds {rough:.0f} N")
    each = radial / GRIP["balls"] / ((GRIP["lip"][0] - GRIP["circle"]) / (GRIP["ball"] / 2))
    say("one ball on the lip", each, 60, "N", "on the edge, not on the flank that the spindle pulls at")
    say("cylinder of the arm, both tools", 2 * w + 2 * rough, 0.7 * math.pi * 50 ** 2 / 4 * 0.6, "N", "bore 50 at 6 bar, 70 % of it")
    say("cylinder of the pot", 100 * cylinder(t["kg"], t["cg"], pot), 70, "%", "of its 750 N at 6 bar")
    # The motor of the chain, 24:1 on a radius of 80.9 mm.
    radius = 28 * 63.5 / 28 * 8 / 2 / math.pi / 1000
    moving = 28 * (pot + carrier) + 3.5
    say("motor of the chain: one side heavier", ONE_SIDE * G * radius / 24 / 0.9, 1.0, "Nm", "what it can hold for good is more")
    load = (moving + CHAIN_KG) * radius ** 2 / 24 ** 2
    fast = 360 * 7 / 30 * 2 * math.pi                                                 # rad/s2 at the motor, as AXES in hal/wasm/sim.cpp
    drag = 0.1 * (moving + CHAIN_KG) * G * radius / 24 / 0.9                          # an estimate: a tenth of the weight
    say("  and speeding up with all its tools", (load + 0.6e-4) * fast + drag + ONE_SIDE * G * radius / 24 / 0.9, 2.1, "Nm", "70 % of its peak")
    # An upper wheel: half the weight, a run of the chain on two sides with the pull of the
    # motor, 200 N from the slide. The driven one also has the belt, 1.5 times its pull.
    hang, turn = (moving + CHAIN_KG) * G / 2 + ONE_SIDE * G / 2, 1.7 * 24 * 0.9 / radius
    wheel = math.hypot(hang + 200, 200 + turn / 2)
    belt = 1.7 * 8 * 0.95 / 0.016 * 1.5
    A, (b0, b1) = AXLE, AXLE["bearings"]
    front = (wheel * (b1 - A["chain"]) + belt * (b1 - A["belt"])) / (b1 - b0)
    say("bearing in a wheel, static", shake * max(front, wheel + belt - front), A["C0"] / 1.5, "N", "6005-2RS; its C0 of 6.55 kN over 1.5")
    say("fixed axle at the plate", shake * (wheel * (A["chain"] - A["plate"]) + belt * (A["belt"] - A["plate"])) / (math.pi * A["d"] ** 3 / 32), 200, "MPa", "42CrMo4; it does not turn, so it does not bend to and fro")
    # The arm, 540 degrees/s and 3000 degrees/s2, a tool in each end 205 mm from its axis.
    say("lock of a jaw of the arm, sideways", shake * t["kg"] * math.radians(3000) * 0.205, 300, "N", f"two pins; outwards the jaw itself holds {shake * t['kg'] * math.radians(540) ** 2 * 0.205:.0f} N")
    return rows, {"pot": pot, "carrier": carrier, "moving": moving, "tip": tip, "chain": chain, "hinge": hinge, "inertia": load, "share": cylinder(2.56, 45, pot)}


if __name__ == "__main__":
    rows, m = report()
    print(f"tool of {TOOL['kg']:g} kg, centre of gravity {TOOL['cg']:g} mm from its face; loads doubled for shocks")
    print(f"a pot {m['pot']:.2f} kg, a carrier {m['carrier']:.2f} kg, everything that moves without tools {m['moving']:.1f} kg")
    print(f"moments: {m['tip']:.1f} Nm on the keys, {m['chain']:.1f} on the chain, {m['hinge']:.1f} on the hinge of the lever")
    print(f"inertia at the motor with {CHAIN_KG:g} kg of tools {m['inertia'] * 1e4:.2f} kg cm2; the face mill needs {100 * m['share']:.0f} % of the pot's cylinder\n")
    bad = 0
    for what, value, limit, unit, more in rows:
        ok = value <= limit
        bad += not ok
        print(f"{'  ' if ok else '! '}{what:38s}{value:8.1f} of {limit:7.1f} {unit:4s} {more}")
    raise SystemExit(bad > 0)
