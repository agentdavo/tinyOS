#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""The milling spindle of the browser machine: 15,000 rpm, Capto C3 (PSC 32), its tool
clamp, and the face-tooth coupling that holds it still for turning.

The simulated machine takes Capto C4 since December 2026. This file is still the C3 spindle: the gripper
for C4 is being designed and has not passed its strength check.

  python scripts/mill_spindle.py                                    prints the calculation
  python scripts/mill_spindle.py --page machines/sim_spindle.js     and writes the section for spindle.html

Not a finished design: nothing here has been made or measured. The bearings are from SKF's
catalogue of super-precision bearings, the motor from Siemens' (1FE1042-6WN, NC 61 and its
configuration manual), the encoder's ring from Renishaw's data sheet. C3's clamping force is
the guide value that Coromant gives, as quoted, 13 to 20 kN; it has to be checked against
ISO 26623. Everything goes on the shaft from behind: bearings, rotor, bearings, encoder.
Millimetres, N.
"""
import math
import sys

import numpy as np

from netgen.occ import Axes, Axis, Cone, Pnt, ThruSections, Vec, WorkPlane, gp_Ax2

import mill_plates as plates
from mill_plates import rod

FACE = 120.0                                           # the spindle's face above the tip of tool 1
RPM = 15000.0
E, RHO, G = 210e3, 7.85e-9, 81e3
OIL = 12.0                                             # MPa, 120 bar
PULL, WEAK = 15e3, 12e3                                # N on the tool when new, and when the springs have to be changed
CUT = 2000.0                                           # N, the largest turning force it is laid out for
REACH, SIDE = 100.0, 22.0                              # its arm below the coupling, and beside the axis

# Shaft from the face up: length, outside, bore.
SHAFT = [(24, 46, 19), (6, 76, 19), (16, 66, 19), (52, 60, 16), (10, 56, 16), (166, 44, 28.5), (8, 42, 28.5), (26, 40, 28.5), (24, 40, 28.5)]
PLUG = 12.0                                            # screwed into the end after the springs: long
TAIL = float(sum(q[0] for q in SHAFT))
FRONT, REAR = (52.5, 65.5, 78.5, 91.5), (288.0, 300.0)         # middles of the bearings
MOTOR = {"from": 112.0, "long": 157.0, "stator": 85.0, "jacket": 95.0, "bore": 44.0, "torque": (11.0, 14.0, 16.0), "rated": 12500.0, "max": 18000.0,
         "inertia": 0.33e-3, "mass": 6.5}               # 1FE1042-6WN: Nm all day, for 40 and 25 % of the time; rpm; kg m2; kg with the stator
SCREWS = [(s * 66.5, y) for s in (-1, 1) for y in (-45, -15, 15, 41)] + [(s * 28, y) for s in (-1, 1) for y in (-58.5, 57)]
# SKF: axial stiffness of a pair of steel bearings at preload A, N/um; attainable speed
# of one hybrid bearing with grease and with oil-air; what is left of it in the set.
SKF = {"71912 ACE/HCP4A": (115.0, 23000, 36000, 0.64), "71909 ACE/HCP4A": (85.0, 30000, 47000, 0.80)}
SMALLER = 0.92                                         # 71908 against 71909: fewer balls. An estimate, not from SKF
HYBRID, SET_OF_4 = 1.11, 2.0                           # factors on the stiffness, also SKF's


def radial(name):
    """One bearing sideways, N/um, from half the pair's axial stiffness: with all balls
    loaded alike it is cos2 / (2 sin2) of that. At rest; speed takes some of it away."""
    a = math.radians(25)
    return SKF[name][0] * HYBRID / 2 * math.cos(a) ** 2 / (2 * math.sin(a) ** 2)


K_FRONT, K_REAR = radial("71912 ACE/HCP4A"), radial("71909 ACE/HCP4A") * SMALLER
# The lock: teeth on a collar of the shaft and on the housing, side by side, and a ring that is pressed
# on both. It goes on the shaft from behind, over the shoulder of the bearings, before they do.
RING_R, RING_S, RING_OUT = (33.5, 38.0), (38.5, 43.0), 47.0
TEETH = 48
PISTON = (36.0, 47.0)                                  # what the oil presses on
LIFT, RING_H, COLLAR = 2.2, 8.5, 30.0                  # mm; COLLAR: where the teeth end, from the face
DISC = (28.0, 14.2, 1.5, 0.65)                         # disc spring to DIN 2093: outside, inside, thickness, free cone height
PARALLEL = 3
# The gripper makes the force of the springs larger: a cone on the drawbar spreads the segments,
# and the flank of the groove in the holder turns that into pull. How much depends on friction.
CONE, FLANK, MU = 10.0, 45.0, (0.06, 0.10, 0.14)       # degrees, degrees, friction from good to bad
STROKE = {"release": 7.4, "tool": 6.2}                 # mm of the drawbar: all of it, and from released to a clamped tool
HEAD, PUSH_OUT = 10.7, 0.5                             # its head from the face on a tool; how far it pushes the tool out


def gain(mu):
    """Pull on the tool for each newton of the springs."""
    r = math.degrees(math.atan(mu))
    return math.tan(math.radians(FLANK - r)) / math.tan(math.radians(CONE + r))


def disc_force(s):
    """One disc spring at deflection s, N (Almen and Laszlo, as in DIN 2092)."""
    De, Di, t, h = DISC
    k = De / Di
    k1 = ((k - 1) / k) ** 2 / ((k + 1) / (k - 1) - 2 / math.log(k)) / math.pi
    return 4 * 206e3 / (1 - 0.3 ** 2) * t ** 4 / (k1 * De ** 2) * s / t * ((h / t - s / t) * (h / t - s / (2 * t)) + 1)


# Its inertia says how large the rotor is: 25.3 mm in radius, 0.6 kg. It stiffens nothing here.
# With the springs and the drawbar in it (0.55 kg) the shaft weighs so many times its own steel.
ROTOR_R = ((MOTOR["inertia"] * 2 / (7850 * math.pi * 0.15) + (MOTOR["bore"] / 2e3) ** 4) ** 0.25) * 1e3
ROTOR_KG = math.pi * (ROTOR_R ** 2 - (MOTOR["bore"] / 2) ** 2) * 150 * RHO * 1e3
ROTOR = 1 + (ROTOR_KG + 0.55) / (RHO * math.pi / 4 * (44 ** 2 - 28.5 ** 2) * MOTOR["long"] * 1e3)


def inertia():
    """All that turns, without a tool, kg m2."""
    solid = sum(math.pi / 32 * 7850 * l * (D ** 4 - d ** 4) for l, D, d in SHAFT) * 1e-15
    ring = math.pi / 32 * 7850 * (10 * (75.0 ** 4 - 55.0 ** 4) + 22 * (55.0 ** 4 - 40.0 ** 4) + 14 * (52.0 ** 4 - 40.0 ** 4)) * 1e-15
    return solid + ring + MOTOR["inertia"] + 0.7 * 0.012 ** 2 / 2


def beam():
    """Shaft on springs, Timoshenko beam: stiffness at the face, natural frequencies."""
    at = [0.0]
    for l, *_ in SHAFT:
        n = max(1, round(l / 6))
        at += [at[-1] + l / n * (i + 1) for i in range(n)][:n] if n == 1 else [at[-1] + l / n * (i + 1) for i in range(n)]
    at = sorted(set(round(z, 4) for z in at) | set(FRONT) | set(REAR))
    ends = np.cumsum([q[0] for q in SHAFT])
    N = 2 * len(at)
    K, M = np.zeros((N, N)), np.zeros((N, N))
    for i, (a, b) in enumerate(zip(at, at[1:])):
        _, D, d = SHAFT[int(np.searchsorted(ends, (a + b) / 2))]
        L, A, I = b - a, math.pi / 4 * (D ** 2 - d ** 2), math.pi / 64 * (D ** 4 - d ** 4)
        p = 12 * E * I / (G * A * 0.55 * L ** 2)
        k = E * I / (L ** 3 * (1 + p)) * np.array([[12, 6 * L, -12, 6 * L], [6 * L, (4 + p) * L * L, -6 * L, (2 - p) * L * L],
                                                 [-12, -6 * L, 12, -6 * L], [6 * L, (2 - p) * L * L, -6 * L, (4 + p) * L * L]])
        rotor = ROTOR if MOTOR["from"] < (a + b) / 2 < MOTOR["from"] + MOTOR["long"] else 1.0      # the motor's rotor on it
        m = rotor * RHO * A * L / 420 * np.array([[156, 22 * L, 54, -13 * L], [22 * L, 4 * L * L, 13 * L, -3 * L * L],
                                                 [54, 13 * L, 156, -22 * L], [-13 * L, -3 * L * L, -22 * L, 4 * L * L]])
        s = slice(2 * i, 2 * i + 4)
        K[s, s] += k
        M[s, s] += m
    for z, k in [(z, K_FRONT) for z in FRONT] + [(z, K_REAR) for z in REAR]:
        K[2 * at.index(z), 2 * at.index(z)] += k * 1e3
    j = 2 * len(at) - 2
    M[j, j] += 0.35e-3                                 # the ring of the encoder and its sleeve, the end of the drawbar
    tool = 0.9e-3                                      # t: a C3 holder with a cutter, 45 mm in front
    M[0, 0] += tool
    M[0, 1] -= tool * 45
    M[1, 0] -= tool * 45
    M[1, 1] += tool * 45 ** 2 * 1.3
    f = np.zeros(N)
    f[0] = 1
    k_face = 1 / np.linalg.solve(K, f)[0] / 1e3
    w = np.sort(np.linalg.eigvals(np.linalg.solve(M, K)).real)
    return k_face, [math.sqrt(q) / 2 / math.pi for q in w[:3]]


def figures():
    k_face, hz = beam()
    r = sum(RING_R) / 2
    torque = CUT * SIDE / 1e3
    # Teeth of 60 degrees push apart with tan 30 of the tangential force; no tooth may
    # lift under the bending moment, for a ring of mean radius r that takes 2 M / r.
    apart = torque * 1e3 / r * math.tan(math.radians(30))
    tilt = 2 * CUT * REACH / r
    lock = OIL * math.pi * (PISTON[1] ** 2 - PISTON[0] ** 2)
    need, s2 = PULL / gain(MU[1]), 0.78 * DISC[3]
    s1 = 0.0
    while PARALLEL * disc_force(s1) < need and s1 < s2:
        s1 += 0.001
    # Clamped on a tool they are at s1, released at s2; without a tool the drawbar goes on.
    pairs = math.ceil(STROKE["tool"] / (s2 - s1))
    height = pairs * (PARALLEL * DISC[2] + DISC[3] - s1)
    release = PARALLEL * disc_force(s2) * 1.15
    at = MOTOR["torque"][0]
    return {"motor": at, "motor_burst": MOTOR["torque"][1], "power": at * MOTOR["rated"] / 9549, "k_axial": SKF["71912 ACE/HCP4A"][0] * HYBRID * SET_OF_4, "k_bearing": [K_FRONT, K_REAR],
            "grease": [q[1] * q[3] for q in SKF.values()], "oil": [q[2] * q[3] for q in SKF.values()], "rpm": RPM, "k_face": k_face, "hz": hz, "speed_factor": RPM * 72.5 / 1e6, "torque": torque, "apart": apart, "tilt": tilt, "lock": lock,
            "lock_safety": lock / (apart + tilt), "pull_at": s1, "springs": (pairs, PARALLEL, height), "spring_force": need, "pull": [need * gain(q) for q in MU], "release": release,
            "release_area": release / OIL, "length": TAIL, "inertia": inertia()}


def lobes(z, n=48):
    """The polygon of ISO 26623 for size 32, `z` mm behind the face: 22 mm on the gauge line at
    2.3, tapering 1:20; its lobes stand 0.7 out. The same as PSC.lobes in sim_tools.js."""
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        b = 3 * (a - math.pi / 2)
        r, k = (22 - (z - 2.3) / 20) / 2 - 0.7 * math.cos(b), 2.1 * math.sin(b)
        out.append((r * math.cos(a) - k * math.sin(a), r * math.sin(a) + k * math.cos(a)))
    return out


def receiver():
    """What is ground out of the shaft for the holder, after ISO 26623-2: the mouth, the
    polygon from 1 to 18.4 mm, room behind it, less the pin that turns the holder the right way."""
    def wire(z):
        wp = WorkPlane(Axes(Pnt(0, 0, FACE + z), n=Vec(0, 0, 1), h=Vec(1, 0, 0)))
        p = lobes(z)
        wp.MoveTo(*p[0])
        for q in p[1:]:
            wp.LineTo(*q)
        return wp.Close().Wire()
    at = (0, 0)
    room = ThruSections([wire(0.4), wire(18.6)]) + rod("z", at, 12.6, FACE - 1, FACE + 0.5) + rod("z", at, 11.6, FACE + 18.4, FACE + 20.4)
    return room - rod("y", (0, FACE + 16.5), 1, 9.4, 12)


def pieces():
    """The spindle's parts for the drawing: [Piece]; heights are absolute."""
    shop = plates.Shop()
    P = "spindle"
    at = (0, 0)
    z, solid = FACE, None
    for l, D, d in SHAFT:
        q = rod("z", at, D / 2, z, z + l) - rod("z", at, d / 2, z - 1, z + l + 1)
        solid = q if solid is None else solid + q
        z += l
    socket = receiver()
    shop.pieces.append(plates.Piece(P, "Shaft", "turned", z - FACE, solid - socket, [(0, 0), (60, 0), (60, 60), (0, 60)], stock="round 65",
                                    note=f"case hardened, C3 polygon ground, {TEETH} face teeth on its collar; balanced to G1"))
    turned = lambda name, r, bore, a, b, note="": shop.turned(P, name, "z", at, r, FACE + a, FACE + b, bore, note)
    bought = lambda name, r, bore, a, b, note: (turned(name, r, bore, a, b, note), setattr(shop.pieces[-1], "kind", "bought"))
    part = lambda name, solid, size, note, kind="bought", stock="": (shop.pieces.append(plates.Piece(P, name, "turned", size, solid, [(0, 0), (size, 0), (size, size), (0, size)], stock=stock, note=note)), setattr(shop.pieces[-1], "kind", kind))
    R, m0, m1 = plates.CARTRIDGE, MOTOR["from"], MOTOR["from"] + MOTOR["long"]
    c = COLLAR
    nose = rod("z", at, 50, FACE + 24, FACE + 36) + rod("z", at, 57.5, FACE + c, FACE + 36) - rod("z", at, RING_S[0], FACE + 23, FACE + c + 1) - rod("z", at, RING_OUT, FACE + c, FACE + 37)
    for i in range(16):
        a = 2 * math.pi * (i + 0.5) / 16
        nose -= rod("z", (53.4 * math.cos(a), 53.4 * math.sin(a)), 2.7, FACE + c - 1, FACE + 37)
    part("Nose housing", nose, 115, f"{TEETH} face teeth of 60 degrees, ground together with those on the shaft; cylinder of the lock; eight coolant nozzles in its rim; labyrinth to the shaft with air in it, its drain watched for coolant. 16 M5 hold it against the oil", "turned", "round 120")
    ring = rod("z", at, RING_OUT, FACE + c + LIFT, FACE + c + LIFT + RING_H) - rod("z", at, RING_R[0] - 0.3, FACE + c, FACE + 46) - rod("z", at, PISTON[0], FACE + c + LIFT + 3, FACE + 46)
    part("Locking ring", ring, 94, f"{TEETH} teeth over both rings, and a piston on its back; oil presses it down, eight springs lift it by {LIFT:g} mm", "turned", "round 100")
    top = c + LIFT + RING_H + 0.5
    cover = rod("z", at, 49, FACE + top, FACE + 46) + rod("z", at, PISTON[0], FACE + c + LIFT + 3.3, FACE + top + 1) - rod("z", at, RING_R[0], FACE + c, FACE + 47)
    part("Cover of the lock", cover, 98, "closes the oil chamber towards the bearings and is its inner wall; the oil pushes it against the housing, not against the bearings", "turned", "round 100")
    part("Switch of the lock", rod("x", (0, FACE + 33), 2.5, -58, -47.3), 11, "inductive, M5; two of them, up and down, for the control to compare")
    block = plates.box(-74, -66, FACE + 36, 74, 62, FACE + 46) + rod("z", at, R, FACE + 45, FACE + 107) - rod("z", at, 42.5, FACE + 45.9, FACE + 108) - rod("z", at, RING_OUT, FACE + 35, FACE + 42) - rod("z", at, 49, FACE + top, FACE + 46)
    for x, y in SCREWS:
        block -= rod("z", (x, y), 4.5, FACE + 35, FACE + 47)
    part("Front housing", block, 148, f"seat of the front bearings, honed; oil-air to each of them, water round it. Its flange closes the ram and is held by {len(SCREWS)} M8 in the ram's four walls", "turned", "forged, 150 x 130 x 75")
    for x, y in SCREWS:
        part("Screw M8 x 30, 12.9", rod("z", (x, y), 4, FACE + 40, FACE + 66) + rod("z", (x, y), 6.5, FACE + 36, FACE + 40), 13, "")
    turned("Motor housing", R, MOTOR["jacket"] / 2, 107, 275, "bored to 95 H7 for the cooling jacket of the motor, with its two O-rings; 8 l of water a minute")
    turned("Flange of the rear housing", R, 26, 275, 282, "screwed to the motor housing; the motor's cables go out through it")
    turned("Rear housing", R, 31, 282, 310, "the rear bearings slide in it as the shaft grows")
    for q in FRONT:
        bought("SKF 71912 ACE/HCP4A", 42.5, 30, q - 6.5, q + 6.5, "60 x 85 x 13, hybrid, 25 degrees; set of four (QBC), preload A, oil-air")
    turned("Locknut of the front bearings", 36, 28, 98, 107, "M56 x 1.5, ground square, balanced")
    bought("Cooling jacket of the motor", MOTOR["jacket"] / 2, MOTOR["stator"] / 2, m0, m1, "comes with the stator")
    bought("Siemens 1FE1042-6WN, stator", MOTOR["stator"] / 2, ROTOR_R + 0.5, m0, m1, "11 Nm all day, 14 for 40 % of the time, 18,000 rpm; two temperature sensors in the winding; its inner diameter is worked out from the rotor's inertia")
    bought("Siemens 1FE1042-6WN, rotor", ROTOR_R, MOTOR["bore"] / 2, m0 + 6, m1 - 6, "without a sleeve: shrunk on the shaft for good, before the rear bearings go on")
    for q in REAR:
        bought("SKF 71908 ACE/HCP4A", 31, 20, q - 6, q + 6, "40 x 62 x 12, hybrid, 25 degrees; back to back (DB), preload A")
    turned("Sleeve of the encoder ring", 27.5, 20, 306, 328, "its taper of 15 degrees centres the ring to 3 um; holds the rear bearings")
    bought("Encoder ring, 75 mm", 37.5, 27.5, 314, 324, "Renishaw RESA30-75A, BiSS-C, up to 25,000 rpm; six M3 on 65")
    part("Readhead of the encoder", plates.box(38.5, -9, FACE + 311, 54, 9, FACE + 327), 16, "Renishaw RESOLUTE, 26 bit, BiSS-C to an EL5042")
    n, par, h = figures()["springs"]
    low = 134.0                                        # with their seat on the step of the bore, under the rotor
    top = low + h
    for i in range(n):
        for k in range(par):
            a = low + i * h / n + k * DISC[2]
            bought("Disc spring 28 x 14.2 x 1.5", DISC[0] / 2, DISC[1] / 2, a, a + DISC[2] - 0.1, f"DIN 2093, {n} groups of {par}, greased for life")
    turned("Seat of the springs", 14, 7.2, 108, low, "hardened, on the step of the bore; its length sets the force")
    # The gripper. Clamped, the head of the drawbar stands HEAD from the face; on its way out it lets the
    # segments fall inwards by as much as they reach into the groove, and pushes the tool off at the end.
    slope, r0, r1 = math.tan(math.radians(CONE)), 6.6, 4.2
    long = (r0 - r1) / slope
    cone = lambda more, z: Cone(gp_Ax2(Pnt(0, 0, FACE + z), Vec(0, 0, 1)), r0 + more, r1 + more, long, 2 * math.pi)
    bar = cone(0, HEAD) + rod("z", at, r1, FACE + HEAD + long - 0.01, FACE + low - 7) + rod("z", at, 7, FACE + low - 7.01, FACE + TAIL + 11.5) + rod("z", at, 13, FACE + top + 0.2, FACE + top + 8)
    part("Drawbar", bar - rod("z", at, 1.5, FACE, FACE + TAIL + 13), TAIL + 11.5 - HEAD, f"tool steel; its head, a cone of {CONE:g} degrees, spreads the segments; coolant through its bore", "turned", "round 28")
    whole = rod("z", at, 8, FACE + 9, FACE + 30) + rod("z", at, 9, FACE + 12.7, FACE + 14.3) + rod("z", at, 9.2, FACE + 28, FACE + 30) - cone(0.1, HEAD) - rod("z", at, r1 + 0.1, FACE + 8, FACE + 31) - rod("z", at, r0 + 0.1, FACE + 8, FACE + HEAD + 0.01)
    for i in range(6):                                 # the segments that spread into the groove of the holder
        a = i * math.pi / 3 - 0.45
        seg = whole * plates.poly([(0, 0), (20 * math.cos(a), 20 * math.sin(a)), (20 * math.cos(a + 0.9), 20 * math.sin(a + 0.9))], "z", FACE + 7, 24)
        part("Clamping segment", seg, 21, f"tool steel, coated, ground; its flank of {FLANK:g} degrees pulls on the groove inside the holder", "turned", "round 20")
    t = TAIL + 7                                       # room for the target to come down with the drawbar
    turned("Plug of the shaft", 14.2, 8, TAIL - PLUG, TAIL, "screwed in after the springs, M30 x 1.5; guides the drawbar")
    turned("Claws on the shaft", 26, 20.2, TAIL - 4, t + 5, "take the force of the release piston, so the bearings feel nothing of it")
    turned("Target on the drawbar", 13, 7, t + 0.5, t + 4, "tells the sensor where the drawbar is")
    part("Sensor of the drawbar", plates.box(27, -6, FACE + t + 5.5, 45, 6, FACE + t + 15), 18, "analogue, 0.01 mm: released, clamped on a tool, clamped on nothing; a worn gripper or a chip shows as another place")
    turned("Release piston", 20, 6, t + 6, t + 18, f"{STROKE['release']:g} mm; pushes the drawbar with {OIL * 10:.0f} bar and the tool out by the last 0.5 mm; springs keep it 1.5 mm off the drawbar while it turns")
    turned("Release cylinder", 26, 20, t + 6, t + 34, "floats by 1 mm: it hooks into the claws and pulls the shaft up as hard as it pushes the drawbar down")
    cage = rod("z", at, 52, FACE + 310, FACE + t + 34) - rod("z", at, 44, FACE + 309, FACE + t + 26) - rod("z", at, 26.5, FACE + 309, FACE + t + 35) - plates.box(30, -13, FACE + 309, 60, 13, FACE + t + 18)
    for a in (0.7, 2.1, 3.6, 5.0):                      # openings: to set the readhead, for hoses
        cage -= plates.box(30, -14, FACE + 318, 60, 14, FACE + t + 18).Rotate(Axis(Pnt(0, 0, 0), Vec(0, 0, 1)), math.degrees(a) + 20)
    part("Lantern", cage, 104, "carries the release cylinder and the readhead", "turned", "round 104, bore 88")
    bought("Rotary union", 15, 3, t + 36, t + 62, "coolant and, for a tool change, air through the spindle")
    for name, x, y, z, note in (("Temperature of the front bearings", -43.8, 0, 79, "Pt1000 at the outer ring of the third bearing: a warning, then a stop"), ("Temperature of the rear bearings", -32.5, 0, 294, "Pt1000"),
                                ("Vibration sensor", -47.8, 0, 58, "IEPE or MEMS, 10 kHz, on the front housing: imbalance, bearings, chatter, a crash")):
        part(name, rod("z", (x, y), 1.2 if "Temp" in name else 4, FACE + z - 5, FACE + z + 5), 10, note)
    return shop.pieces


def section():
    """The spindle cut in the plane of the readhead, for machines/spindle.html: what each part
    looks like there, [(name, note, bought?, outlines)], x across and z from the face, mm."""
    out = {}
    for q in pieces():
        cut = q.solid * plates.box(-90, -0.02, 0, 90, 0.02, 700)
        loops = []
        for f in cut.faces:
            b = f.bounding_box
            if b[1].y - b[0].y > 1e-3 or f.center.y > 0:      # the side towards the reader
                continue
            for w in f.wires:                          # in this plane every edge is straight
                ends = [[(round(v.p.x, 2), round(v.p.z - FACE, 2)) for v in e.vertices] for e in w.edges]
                ends = [e for e in ends if len(e) == 2 and e[0] != e[1]]
                if len(ends) < 3:
                    continue
                loop, rest = list(ends[0]), ends[1:]
                while rest:
                    k = next((i for i, e in enumerate(rest) if loop[-1] in e), None)
                    if k is None:
                        break
                    e = rest.pop(k)
                    loop.append(e[1] if e[0] == loop[-1] else e[0])
                loops.append(loop[:-1] if loop[0] == loop[-1] else loop)
        if loops:
            at = out.setdefault(q.name, {"name": q.name, "note": q.note, "bought": q.kind == "bought", "n": 0, "loops": []})
            at["loops"].append(loops)
        if q.name in out:
            out[q.name]["n"] += 1
    return list(out.values())


def page(path):
    import json
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("// SPDX-License-Identifier: MIT OR Apache-2.0\n// Written by scripts/mill_spindle.py --page. Do not edit.\n"
                "const SpindleData = " + json.dumps({"figures": figures(), "stroke": STROKE, "push": PUSH_OUT, "springs": [134.0, figures()["springs"][2]], "lift": LIFT, "length": TAIL, "oil": OIL * 10, "weak": WEAK, "motor": MOTOR, "parts": section()}, separators=(",", ":")).replace('{"name"', '\n{"name"') + ";\n")


def main():
    f = figures()
    print(f"bearings: 4 x SKF 71912 ACE/HCP4A in front, 2 x 71908 ACE/HCP4A behind; speed factor {f['speed_factor']:.2f} million mm/min at {RPM:.0f} rpm")
    print(f"  the front set in preload A: {f['grease'][0]:.0f} rpm with grease, {f['oil'][0]:.0f} with oil-air")
    print(f"  one of them sideways: {K_FRONT:.0f} and {K_REAR:.0f} N/um; the front set along the axis: {f['k_axial']:.0f} N/um")
    print(f"motor: Siemens 1FE1042-6WN, {f['motor']:.0f} Nm all day and {f['motor_burst']:.0f} for 40 % of the time, {f['power']:.1f} kW from {MOTOR['rated']:.0f} rpm on")
    print(f"shaft: {f['length']:.0f} mm; stiffness at the face, sideways: {f['k_face']:.0f} N/um")
    print("natural frequencies with a tool: " + ", ".join(f"{q:.0f}" for q in f["hz"]) + f" Hz; it turns at {RPM / 60:.0f} Hz")
    print(f"lock: {f['lock'] / 1e3:.1f} kN at {OIL * 10:.0f} bar; {CUT:.0f} N of cutting force needs {(f['apart'] + f['tilt']) / 1e3:.1f} kN "
          f"({f['apart'] / 1e3:.1f} against the teeth climbing, {f['tilt'] / 1e3:.1f} against tilting): safety {f['lock_safety']:.2f}")
    n, par, h = f["springs"]
    print(f"clamp: {f['spring_force'] / 1e3:.1f} kN from {n} groups of {par} disc springs, {h:.0f} mm long, become {f['pull'][1] / 1e3:.1f} kN on the tool, "
          f"{f['pull'][2] / 1e3:.1f} to {f['pull'][0] / 1e3:.1f} with friction from {MU[2]} to {MU[0]}; {f['release'] / 1e3:.1f} kN to release, {f['release_area']:.0f} mm2 at {OIL * 10:.0f} bar")


if __name__ == "__main__":
    if sys.argv[1:2] == ["--page"]:
        page(sys.argv[2])
    main()
