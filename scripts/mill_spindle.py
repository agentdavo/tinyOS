#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""The milling spindle of the browser machine: 15,000 rpm, Capto C3 (PSC 32), its tool
clamp, and the face-tooth coupling that holds it still for turning.

  python scripts/mill_spindle.py        prints the calculation

A first layout, not a finished design. The bearings are from SKF's catalogue of
super-precision bearings; C3's clamping force is scaled by area from C6 and has to be
checked against ISO 26623 before anything is made. Millimetres, N.
"""
import math

import numpy as np

from netgen.occ import Axes, Pnt, ThruSections, Vec, WorkPlane

import mill_plates as plates
from mill_plates import rod

FACE = 120.0                                           # the spindle's face above the tip of tool 1
RPM = 15000.0
E, RHO, G = 210e3, 7.85e-9, 81e3
OIL = 12.0                                             # MPa, 120 bar
PULL = 12e3                                            # N on the tool: C6 has about 45 kN; (32/63)^2 of it
CUT = 2000.0                                           # N, the largest turning force it is laid out for
REACH, SIDE = 100.0, 22.0                              # its arm below the coupling, and beside the axis

# Shaft from the face up: length, outside, bore.
SHAFT = [(24, 46, 19), (9, 60, 19), (18, 52, 19), (52, 60, 16), (10, 56, 16), (150, 46, 16), (10, 46, 16), (26, 45, 16), (8, 48, 33), (138, 48, 33)]
FRONT, REAR = (57.5, 70.5, 83.5, 96.5), (280.0, 292.0)         # middles of the bearings
# SKF: axial stiffness of a pair of steel bearings at preload A, N/um; attainable speed
# of one hybrid bearing with grease and with oil-air; what is left of it in the set.
SKF = {"71912 ACE/HCP4A": (115.0, 23000, 36000, 0.64), "71909 ACE/HCP4A": (85.0, 30000, 47000, 0.80)}
HYBRID, SET_OF_4 = 1.11, 2.0                           # factors on the stiffness, also SKF's


def radial(name):
    """One bearing sideways, N/um, from half the pair's axial stiffness: with all balls
    loaded alike it is cos2 / (2 sin2) of that. At rest; speed takes some of it away."""
    a = math.radians(25)
    return SKF[name][0] * HYBRID / 2 * math.cos(a) ** 2 / (2 * math.sin(a) ** 2)


K_FRONT, K_REAR = radial("71912 ACE/HCP4A"), radial("71909 ACE/HCP4A")
RING_R, RING_S, RING_OUT = (23.0, 30.0), (30.5, 36.5), 36.5    # teeth on the shaft, on the housing
TEETH = 48
PISTON = (26.5, 36.5)
DISC = (31.5, 16.3, 2.0, 0.75)                         # disc spring: outside, inside, thickness, free cone height
PARALLEL, STROKE = 3, 5.0


def disc_force(s):
    """One disc spring at deflection s, N (Almen and Laszlo, as in DIN 2092)."""
    De, Di, t, h = DISC
    k = De / Di
    k1 = ((k - 1) / k) ** 2 / ((k + 1) / (k - 1) - 2 / math.log(k)) / math.pi
    return 4 * 206e3 / (1 - 0.3 ** 2) * t ** 4 / (k1 * De ** 2) * s / t * ((h / t - s / t) * (h / t - s / (2 * t)) + 1)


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
        rotor = 1.9 if 113 < (a + b) / 2 < 263 else 1.0      # the motor's rotor on it
        m = rotor * RHO * A * L / 420 * np.array([[156, 22 * L, 54, -13 * L], [22 * L, 4 * L * L, 13 * L, -3 * L * L],
                                                 [54, 13 * L, 156, -22 * L], [-13 * L, -3 * L * L, -22 * L, 4 * L * L]])
        s = slice(2 * i, 2 * i + 4)
        K[s, s] += k
        M[s, s] += m
    for z, k in [(z, K_FRONT) for z in FRONT] + [(z, K_REAR) for z in REAR]:
        K[2 * at.index(z), 2 * at.index(z)] += k * 1e3
    j = 2 * len(at) - 2
    M[j, j] += 0.5e-3                                  # disc springs and drawbar in the tail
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
    s1 = 0.0
    while PARALLEL * disc_force(s1) < PULL and s1 < DISC[3]:
        s1 += 0.001
    s2 = 0.8 * DISC[3]
    pairs = math.ceil(STROKE / (s2 - s1))
    height = pairs * (PARALLEL * DISC[2] + DISC[3] - s1)
    release = PARALLEL * disc_force(s2) * 1.15
    v = math.pi / 4 * 0.056 ** 2 * 0.142                # m3 of rotor; 20 kPa of shear with water cooling
    return {"motor": 2 * v * 20e3, "k_axial": SKF["71912 ACE/HCP4A"][0] * HYBRID * SET_OF_4, "k_bearing": [K_FRONT, K_REAR],
            "grease": [q[1] * q[3] for q in SKF.values()], "oil": [q[2] * q[3] for q in SKF.values()], "rpm": RPM, "k_face": k_face, "hz": hz, "speed_factor": RPM * 72.5 / 1e6, "torque": torque, "apart": apart, "tilt": tilt, "lock": lock,
            "lock_safety": lock / (apart + tilt), "pull_at": s1, "springs": (pairs, PARALLEL, height), "release": release,
            "release_area": release / OIL}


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
    turned("Tooth ring on the housing", RING_S[1], RING_S[0], 24, 33, f"{TEETH} face teeth of 60 degrees, ground together with those on the shaft")
    turned("Locking ring with its piston", RING_OUT, PISTON[0], 34, 48, f"{TEETH} teeth over both rings; oil presses it down, springs lift it by 3 mm")
    turned("Nose housing", 40, RING_OUT, 24, 46, "cylinder of the lock; labyrinth seal with air below")
    for m in FRONT:
        bought("SKF 71912 ACE/HCP4A", 42.5, 30, m - 6.5, m + 6.5, "60 x 85 x 13, hybrid, 25 degrees; set of four (QBC), preload A, oil-air")
    turned("Cartridge", 46, 42.5, 50, 112, "seat of the front bearings, honed")
    turned("Cooling jacket", 46, 42, 112, 272, "water in a groove round the stator")
    bought("Motor, stator", 42, 29, 118, 260, "frameless synchronous motor")
    bought("Motor, rotor", 28, 23, 118, 260, "shrunk on the shaft")
    for m in REAR:
        bought("SKF 71909 ACE/HCP4A", 34, 22.5, m - 6, m + 6, "45 x 68 x 12, hybrid, 25 degrees; back to back (DB), preload A; slides as the shaft grows")
    turned("Rear bearing housing", 46, 34, 272, 300)
    n, par, h = figures()["springs"]
    tail = sum(q[0] for q in SHAFT)
    for i in range(n):
        for j in range(par):
            a = tail - 2 - h + i * h / n + j * DISC[2]
            bought("Disc spring 31.5 x 16.3 x 2", DISC[0] / 2, DISC[1] / 2, a, a + DISC[2] - 0.2, f"{n} groups of {par}")
    turned("Drawbar", 5, 1.5, 30, tail + 8, "coolant through its bore")
    for i in range(6):                                 # the segments that spread into the groove of the holder
        a = i * math.pi / 3
        seg = (rod("z", at, 8.2, FACE + 8, FACE + 30) - rod("z", at, 5.2, FACE + 7, FACE + 31)) * plates.poly(
            [(0, 0), (20 * math.cos(a), 20 * math.sin(a)), (20 * math.cos(a + 0.9), 20 * math.sin(a + 0.9))], "z", FACE + 7, 24)
        shop.pieces.append(plates.Piece(P, "Clamping segment", "turned", 22, seg, [(0, 0), (17, 0), (17, 17), (0, 17)], stock="round 17", note="tool steel, ground; spreads into the groove inside the holder"))
    turned("Release piston", 30, 6, tail + 10, tail + 24, f"pushes the drawbar 5 mm with {OIL * 10:.0f} bar; claws hold the shaft by its collar meanwhile, so the bearings feel nothing of it")
    turned("Release cylinder", 36, 30, tail + 4, tail + 40)
    bought("Encoder ring, 75 mm", 37.5, 24, 304, 314, "Renishaw RESA30, BiSS-C")
    bought("Rotary union", 15, 3, tail + 42, tail + 70, "coolant through the spindle")
    return shop.pieces


def main():
    f = figures()
    print(f"bearings: 4 x SKF 71912 ACE/HCP4A in front, 2 x 71909 ACE/HCP4A behind; speed factor {f['speed_factor']:.2f} million mm/min at {RPM:.0f} rpm")
    print("  attainable in these sets, preload A: " + ", ".join(f"{g:.0f} rpm with grease, {o:.0f} with oil-air" for g, o in zip(f["grease"], f["oil"])))
    print(f"  one of them sideways: {K_FRONT:.0f} and {K_REAR:.0f} N/um; the front set along the axis: {f['k_axial']:.0f} N/um")
    print(f"motor: about {f['motor']:.0f} Nm all day, {f['motor'] * RPM / 9549:.0f} kW at {RPM:.0f} rpm (an estimate from its size)")
    print(f"stiffness at the face, sideways: {f['k_face']:.0f} N/um")
    print("natural frequencies with a tool: " + ", ".join(f"{q:.0f}" for q in f["hz"]) + f" Hz; it turns at {RPM / 60:.0f} Hz")
    print(f"lock: {f['lock'] / 1e3:.1f} kN at {OIL * 10:.0f} bar; {CUT:.0f} N of cutting force needs {(f['apart'] + f['tilt']) / 1e3:.1f} kN "
          f"({f['apart'] / 1e3:.1f} against the teeth climbing, {f['tilt'] / 1e3:.1f} against tilting): safety {f['lock_safety']:.2f}")
    n, par, h = f["springs"]
    print(f"clamp: {PULL / 1e3:.0f} kN from {n} groups of {par} disc springs, {h:.0f} mm long; {f['release'] / 1e3:.1f} kN to release, {f['release_area']:.0f} mm2 at {OIL * 10:.0f} bar")


if __name__ == "__main__":
    main()
