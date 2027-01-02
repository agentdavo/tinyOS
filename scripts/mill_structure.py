#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""The structure of the browser machine as OCCT solids, and what it does under load.

Base, bridge, carriage, ram, cradle and table are built as solids in the pose in which
the machine is weakest: Z right down, X and Y in the middle. Guides, screws and bearings
are layers with the stiffness of the real part. Finite elements then give the stiffness
between spindle and table, the sag, the first natural frequencies with their damping, and
how far the tool moves on the table when parts get warmer.

  python scripts/mill_structure.py                 the design: solids and all figures
  python scripts/mill_structure.py --set ram=18    with another size (see DESIGN)
  python scripts/mill_structure.py --step DIR      writes one STEP file per part
  python scripts/mill_structure.py --mesh FILE     writes the shapes for machines/sim_mill.js

Needs `pip install netgen-mesher ngsolve scipy`. Units: mm, N, t, s, so stress is MPa.
"""
import argparse
import json
import math
import os
import re
import sys
import tempfile

import numpy as np
from netgen.occ import Glue, OCCGeometry, Pnt, Vertex

import mill_plates as plates
import mill_joints
import mill_spindle
from mill_plates import BOLT_X, BOLT_Y, HALF, JOINT, LM, LY, PIVOT, TOP, Y_BLOCKS, Y_ENDS, Y_RAIL, Z_ENDS, Z_IN, Z_LOW, WALL, box, filling, rod, welded

# ----- sizes, mm. The outside keeps to what machines/sim_mill.js leaves room for.
BASELINE = {
    # Base
    "skin": 15.0,             # its plates
    "rib": 12.0,
    "pad": 25.0,              # under the Y rails
    "seat": 30.0,             # of the base under the side walls and the A housings
    "joint": 25.0,            # of the side walls, bolted to it
    "bolts": 20,              # M12 for each wall: 20, 10 to compare, or 0 for a joint that is solid all over
    "fill": "walls",          # polymer concrete in the side walls; or "all", "none"
    # Bridge
    "bridge": 12.0,           # its plates
    "face": 25.0,             # plate with the X rails
    "cells": 6,               # chambers, with a rib between any two
    "foot": 35.0,             # plate over the Y blocks
    "web": 20.0,              # stands on it, over the middle of the rail
    # Carriage
    "carriage": 25.0,
    "tower": 20.0,            # its plate above the bridge
    "cheek": 25.0,            # sides next to the ram
    "flange": 64.0,           # and how deep they are
    # Ram
    "ram": 15.0,
    "back": 20.0,             # plate with the Z rails
    "ramw": 74.0,             # half its width
    "damper": 10.0,           # tuned damper inside it, kg; 0 = none
    # Cradle: height of the box, its U-shaped sides, its skins
    "cradle": 46.0,           # thickness of the arms
    "floor": 66.0,            # height of its floor: a thinner one lets the table swing at 210 Hz
    "depth": 200.0,           # from the A axis to its underside
    "yoke": 80.0,             # half its width
    "yside": 15.0,
    "yskin": 12.0,
    # Bought parts
    "screw": 32.0,            # diameter of the ballscrews of X and Y; the drawing has SCREW in mill_plates.py
    "zscrew": 20.0,           # and of Z
    "apart": 112.0,           # X blocks, from the middle
    "rails": 75.0,            # X rails, from the middle of the bridge
    "upper": 734.0,           # height of the upper Z blocks
    "guide": "SPS20LR",       # Z; or "ball", "roller"
    "yguide": "SPS25LR",      # Y, and X, for their stiffness only: the sizes are LY in mill_plates.py
    "xguide": "SPS25LR",
}

# Four SPS20LR blocks on two standard 820 mm Z rails. BASELINE retains the
# earlier machine for the stiffness comparison and sensitivity study.
FIRST_CLEAR = dict(BASELINE, clear5=True, long_x=True, simple_legs=True, locating=True, upper=801.,
                   ramw=82., front_extent=110., ram=10., back=16., nose_plate=30., motor_seat=15.)
PRE_SUPPORT = dict(FIRST_CLEAR, stiff=True, upper=861., rails=87., back=20., cheek=16., front_extent=104.,
              nut_relief=8., reinforced=True, twin_index=True, box_saddle=True, tower=25.)
PRE_PAD = dict(PRE_SUPPORT, ribbed_ram=True, c_seat=True, c_annulus=True, ram=12.)
PRE_BED = dict(PRE_PAD, pad_extension=15.)
R15 = dict(PRE_BED, bed_three=True, bed_web=15., bed_window=36.)
R20T = dict(R15, bed_web=20., bed_return=True, mineral_E=42500.)
FEED_REFERENCE = dict(R20T, stock_bed="pad500", web_radius=30, nine=True, pad_extension=18., ram=20., back=24., ram_front=16.,
              ram_ports=True, ram_head=12., joint_mount=True, ear_um=9.45,
              mount_normal=380., mount_shear=145.)

# The 2 mm / 2.5 mm matched test scales the removable housing alone.
# The X screw acts at the guide patches, bypassing the boss in the FE mesh.
FEED = dict(FEED_REFERENCE,carrier="spread36",y_outboard="rib",feed_v2=True,
              ear_um=2.51326846,x_boss_um=0.667,y_mount_ratio=0.867)


# Keep the contact faces, reach and all external ram limits. Take flange
# depth from the gap below the lower internal motor seat.
LATERAL = dict(FEED, ram=24., ram_front=24., flange_extra=6, yside=24., cradle=54.)
PRECISION = dict(LATERAL, dik=True, x_boss_um=.396, outer_bar=26.)
# Keep the X tie and Z guide datums. Run the side returns past both X rows.
DEEP = dict(PRECISION, x_boss_um=.597, front_extent=130., flange=106., solid_backer=True, access_boss=True)
PAIR = dict(DEEP, access_boss="pair", x_boss_um=.313)
NECK = dict(PAIR, neck=True, front_extent=154., ram=26.)
DESIGN = dict(NECK, apart=118., cradle=60., floor_land=154.)


def x_path(d, travel=0):
    """Direct X load path in µm/kN. Use the screw shoulder as datum."""
    paired=plates.paired_x(d)
    shoulder=plates.nine_thread(d)[1]+plates.SEAT["x"]
    span=shoulder-plates.x_nut(d)+61/2-travel
    assert span>0
    return dict(core=4000*span/(210*math.pi*29.2**2),
                # Upper bound if all thrust passes through the extra 28 mm journal.
                journal=4000*28/(210*math.pi*20**2) if paired else 0.,
                bearing=1000/(1150 if paired else 650),nut=1000/(.8*810),
                mount=1000/MOUNT["x"],boss=d["x_boss_um"])

# E MPa, nu, density t/mm3, expansion 1/K, damping ratio. Usual handbook values;
# the damping of a mineral casting and of guides varies most from maker to maker.
STEEL = (210e3, 0.30, 7.85e-9, 11.5e-6, 0.0015)
WELDED = (210e3, 0.30, 7.85e-9, 11.5e-6, 0.002)      # S355J2+N, stress relieved
MINERAL = (35e3, 0.22, 2.35e-9, 12e-6, 0.012)  # Steel-matched target, confirm the cured CTE on samples.      # polymer concrete cast into the steel
# Stiffness of the bought parts, N/um: across the layer, sideways, and how much they damp.
# Guides of size 25, preloaded: vertical, sideways. THK prints curves for the SPS25LR with the
# light preload C1 only: 15 kN press it down by 9 um and lift it by 13 um. Scaled to the
# load rating of size 20 that is 1100 and 800; the medium preload C0 is stiffer. Size 25 takes
# 1.63 times the load of size 20 and is taken to be as much stiffer.
GUIDES = {"SPS25LR": ((1800, 1390),) * 3, "SPS20LR": ((1100, 850),) * 3, "ball": ((550, 400),) * 3, "roller": ((1100, 850),) * 3}
# Table: ZKLDF120, 120 x 210 x 40 mm, up to 4300 rpm; Schaeffler TPI 120 gives 1500 N/um axially,
# 400 radially and 5.5 kNm/mrad. YRTC120-XL, the same size for 900 rpm: 5800, 3640 and 18.2. A: a crossed roller bearing of 80 x 120 x 16 in each flange, estimated.
C_BEARING = (1500, 400)
STUB = 290.0                                          # the bearing of A from the middle
JOINT_DAMPING = 0.03
FOOT = 1000.0                                         # one levelling foot, N/um
SPAN = {"y": 285.0, "x": 282.0, "z": 230.0}          # free length of each screw
MOUNT = {"y": 710.0, "x": 4250.0, "z": 470.0}         # the seat of its fixed bearing along the screw, N/um, each solved as a part of its own


def screw_stiffness(d, axis, extra=0):
    """One ballscrew along its axis, N/um: shaft, nut, bearing and what holds the bearing,
    one behind the other. ZKLN2052 from 30 mm on, or the ZKLF1560 that a 20 mm screw can take."""
    core = math.pi / 4 * (d - 3.2) ** 2
    shaft, nut, bearing = 210e3 * core / (SPAN[axis]+extra) / 1e3, 14.0 * d, 650.0 if d >= 30 else 400.0
    return 1 / (1 / shaft + 1 / nut + 1 / bearing + 1 / MOUNT[axis])


def spindle_envelope():
    return (rod("z", (0, 0), plates.CARTRIDGE, 166, 430) - rod("z", (0, 0), 42.5, 180, 431) + box(-74, -66, 156, 74, 62, 166)
            + rod("z", (0, 0), 50, 144, 157) + rod("z", (0, 0), 23, 120, 144))


def build(d, bare=False):
    """The parts: {name: (solids, material)}, and the layers between them. `bare` gives
    the weldments alone, without rails, blocks and motors."""
    THIN = 4.0                                         # height of the layer between a block and its rail
    # Hold the coarse parent mesh comparable across shoulder machining
    # trials. Detailed CAD and local seat solves include the ring reliefs.
    pieces = plates.pieces(dict(d,smooth_mount=not bare))
    made = {n: welded(pieces, n) for n in ("base", "walls", "bridge", "carriage", "ram", "cradle")}
    if bare:
        return {n: ([q], WELDED) for n, q in made.items()}, {}
    fill = filling(d, [made["base"], made["walls"]]) if d["fill"] != "none" else []
    # A bolted joint carries only where the bolts press it together: under the washer and as
    # far to the side as the pressure spreads in the joint plate (VDI 2230, about 31 degrees).
    for q in made.pop("walls").solids:
        s = 1 if q.center.x > 0 else -1
        if not d["bolts"]:
            made["wallR" if s > 0 else "wallL"] = q
            continue
        q = q - box(min(s * WALL, s * HALF) - 1, 0, JOINT - 1, max(s * WALL, s * HALF) + 1, 720, JOINT + 4)
        for x in BOLT_X:
            for y in BOLT_Y if d["bolts"] == 20 else plates.PITS:
                q += rod("z", (s * x, y), 12 + 0.6 * d["joint"], JOINT, JOINT + 4)
        made["wallR" if s > 0 else "wallL"] = q
    zs, xs = (546 - d["rails"], 546 + d["rails"]), d["apart"]
    block, zr, centers, ends, _ = plates.z_layout(d)
    end, bw, rw = 380 if d.get("long_x") else 360, block["W"]/2, block["W1"]/2
    half, up = block["L1"] / 2, block["M1"]            # a block over its balls; height of a rail
    long, high, wide = LY["L1"] / 2, LY["M1"], LY["W1"] / 2          # the same on X and Y
    from mill_trunnion import block as cartridge
    for s in (-1,1):
        made["base"] += cartridge(s, detailed=False)
    def seat(z): return 275 if d.get("nine") and z>546 else 205
    for z in zs:
        made["bridge"] += box(-end, seat(z) - high, z - wide, end, seat(z), z + wide)
    for s in (-1, 1):
        for y in Y_BLOCKS:
            made["bridge"] += box(s * Y_RAIL - 36, y - long, TOP + high + THIN, s * Y_RAIL + 36, y + long, TOP + LY["M"])
        for z in zs:
            made["carriage"] += box(s * xs - long, seat(z) - LY["M"], z - 36, s * xs + long, seat(z) - high - THIN, z + 36)
        for z in centers:
            made["carriage"] += box(s * zr - bw, 62 + up + THIN, z - half, s * zr + bw, 62 + block["M"], z + half)
        made["ram"] += box(s * zr - rw, 62, ends[0], s * zr + rw, 62 + up, ends[1])
    at = plates.Z_THREAD[1] + plates.MOTOR["z"]
    zmotor = box(-29.5, 71.5, at, 29.5, 130.5, at + 148)          # with the brake: 2.3 kg
    # The spindle's housing is a tube; the shaft in it is only weight here. How its bearings give comes on top (NOSE_K in sim_physics.js).
    spindle = spindle_envelope()
    if d.get("joint_mount"):
        # Reserve 2 mm of the flange for twelve equivalent joint layers.
        # Leave the barrel clear to prevent a coincident-mesh stiffness bypass.
        spindle = (rod("z",(0,0),52,163,430)-rod("z",(0,0),42.5,180,431)
                   +box(-80,-82,156,80,62,164+d.get("flange_extra",0))+rod("z",(0,0),50,144,157)
                   +rod("z",(0,0),23,120,144))
    lift = 76 if d.get("projecting") else 0
    if lift:
        # 104 OD housing, 85 OD races. Shaft compliance enters separately.
        # Continue the annular wall through the flange with no solid bulkhead.
        spindle = (rod("z",(0,0),52,144,430)+box(-80,-82,232,80,62,240)
                   -rod("z",(0,0),42.5,168.4,431)+rod("z",(0,0),23,120,144))
    heavy = (sum(q.kg() for q in mill_spindle.pieces(d.get("flange_extra",0))) + 0.9) / spindle.mass * 1e-3       # with a tool, t/mm3
    if d.get("neck"):
        # The solid nose is a common load applicator. Account for the added
        # rotating steel here, and its bending only in the separate shaft beam.
        heavy += math.pi * (26**2 - 23**2) * 24 * plates.STEEL / spindle.mass * 1e-3
    housing = rod("z", (0, 0), plates.C_R, -d["depth"] + d["floor"] + PIVOT, -32)
    made["cradle"] += housing
    for side in (-1,1):
        # Condense the hub and journal onto the bearing interface.
        def hub(radius, x0, x1):
            return rod("x", (0,PIVOT),radius,*sorted((side*x0,side*x1)))
        made["cradle"] += (hub(65,248,270) + hub(45,270,STUB-4)) - hub(20,247,STUB)
    parts = {n: ([q], WELDED) for n, q in made.items()}
    parts.update({"spindle": ([spindle], (STEEL[0], STEEL[1], heavy) + tuple(STEEL[3:])), "zmotor": ([zmotor], (70e3, 0.3, 2.3 / 1000 / (59 * 59 * 148), 20e-6, 0.01)),
                  "table": ([rod("z", (0, 0), d.get("platter_radius",plates.TABLE), -30, 0)], STEEL)})
    if fill:
        parts["filling"] = (fill, (d.get('mineral_E', MINERAL[0]), *MINERAL[1:]))
    for s, name in ((-1, "railL"), (1, "railR")):
        parts[name] = ([box(s * Y_RAIL - wide, Y_ENDS[0], TOP, s * Y_RAIL + wide, Y_ENDS[1], TOP + high)], STEEL)
    # Layers: solid, direction across it, direction of travel, height, stiffness of one.
    layers = {}
    shift = {"x": plates.X_NUT-plates.x_nut(d), "y": plates.y_thread(d)[1]-plates.Y_THREAD[1],
             "z": 600-plates.z_nut(d)-d.get("study_lift",0)}
    if d.get("nine"):
        shift.update(x=216-SPAN["x"],y=24)
    drive = {a: screw_stiffness(d["zscrew" if a == "z" else "screw"], a, shift[a]) for a in SPAN}
    if d.get("dik"):
        # DIK3205-8. Keep the loaded span to the centre of the 61 mm
        # barrel, 80% of the tabulated nut rate and the old mount rate.
        drive["x"]=1000/sum(x_path(d).values())
    if d.get("joint_mount"):
        # Local plate compliance is in series with EACH Y screw, before
        # distributing its load over two guide patches on that side.
        drive["y"] = 1/(1/drive["y"] + d["ear_um"]/1000
                         + (d.get("y_mount_ratio",1.)-1)/MOUNT["y"])
        if not d.get("dik"):
            drive["x"] = 1/(1/drive["x"] + d.get("x_boss_um",0.)/1000)
        flange=lift+d.get("flange_extra",0)
        for i,xy in enumerate(plates.FLANGE_BOLTS):
            layers[f"mount{i}"]=(rod("z",xy,9,164+flange,166+flange),"z",None,
                                 (d["mount_normal"],d["mount_shear"]),0)
    X_BLOCK, Y_BLOCK, Z_BLOCK = (GUIDES[d[k]][i] for i, k in enumerate(("xguide", "yguide", "guide")))
    for s in (-1, 1):
        for y in Y_BLOCKS:
            layers[f"y{s}{y}"] = (box(s * Y_RAIL - wide, y - long, TOP + high, s * Y_RAIL + wide, y + long, TOP + high + THIN), "z", "y", Y_BLOCK, drive["y"] / 2)
        for z in zs:
            layers[f"x{s}{z}"] = (box(s * xs - long, seat(z) - high - THIN, z - wide, s * xs + long, seat(z) - high, z + wide), "y", "x", X_BLOCK, drive["x"] / 4)
        for z in centers:
            layers[f"z{s}{z}"] = (box(s * zr - rw, 62 + up, z - half, s * zr + rw, 62 + up + THIN, z + half), "y", "z", Z_BLOCK, drive["z"] / 4)
    # Equivalent journal faces. Left NU floats axially. Both ends
    # transmit drive torque. Credit independent axial locks only while indexed.
    lock = 500. if d.get('twin_index') and d.get('indexed', True) else 0.
    for name, a, k in (("aL", -STUB, (0.01+lock,480)), ("aR", STUB-4, (223+lock,500))):
        layers[name] = (rod("x", (0, PIVOT), 45, a, a+4) - rod("x", (0, PIVOT), 20, a-1, a+5), "x", None, k, 0)
    # K_theta = K_ax * (Ro²+Ri²)/4 = 5.484 MN m/rad (catalogue 5.5).
    contact = rod("z", (0, 0), plates.C_R, -32, -30)
    if d.get("c_annulus"):
        contact -= rod("z", (0, 0), 60, -33, -29)
    layers["c"] = (contact, "z", None, C_BEARING, 0)
    return parts, layers


def layer_law(solid, across, travel, k, drive):
    """Nine moduli (xx yy zz yz xz xy) of a layer that has the wanted stiffness."""
    lo, hi = solid.bounding_box
    axis = "xyz".index(across)
    h = hi[axis] - lo[axis]
    unit = h / (solid.mass / h) * 1e3                 # N/um over the area and height -> MPa
    normal, shear = k[0] * unit, k[1] * unit
    m = [normal] * 3 + [shear] * 3
    if travel:
        t = "xyz".index(travel)
        m[6 - axis - t] = drive * unit                # yz is 3, xz 4, xy 5
    return m


def solve(d, size=42.0, modes=24, quiet=False, where=False, static_check=None, spectrum=False, static_study=None, study_support=None, assembly=None):
    import ngsolve as ng
    import scipy.sparse as sp
    import scipy.sparse.linalg as sla
    ng.ngsglobals.msg_level = 0
    parts, layers = build(d)
    # Optional sensitivity cases can modify this run's solids and layers in memory.
    if study_support is not None:
        study_support(parts, layers)
    law, mass = {}, {}
    solids = []
    for name, (own, m) in parts.items():
        for s in own:
            if len(s.solids) != 1 or s.mass <= 0:
                sys.exit(f"{name} is not one solid piece but {len(s.solids)}")
            s.mat(name)
            solids.append(s)
        E, nu, rho, _, _ = m
        G, lam = E / 2 / (1 + nu), E * nu / (1 + nu) / (1 - 2 * nu)
        law[name] = (lam, [2 * G] * 3 + [G] * 3, rho, m[3], m[4])
        mass[name] = sum(s.mass for s in own) * rho * 1e3
    for name, (s, across, travel, k, drive) in layers.items():
        s.mat(name)
        solids.append(s)
        law[name] = (0.0, layer_law(s, across, travel, k, drive), 1e-9, 11.5e-6, JOINT_DAMPING)
    # What the A motor has to hold with the table on its side, Nm.
    tilts = [(parts[n][0][0].mass * parts[n][1][2], parts[n][0][0].center) for n in ("cradle", "table")]
    hang = sum(m * q.y for m, q in tilts), sum(m * (q.z - PIVOT) for m, q in tilts)
    hold = 9810 * math.hypot(*hang) / 1e3
    whole = Glue(solids)
    for f in whole.faces:
        c = f.center
        if d.get("nine") and abs(abs(c.x)-265)<0.01 and abs(c.z-94)<1:
            f.maxh=3
        if abs(c.z + 600) < 1e-3:
            f.name = "floor"
        elif abs(c.z - 120 - d.get("study_lift",0)) < 1e-3 and abs(c.x) + abs(c.y) < 1:
            f.name = "nose"
        elif abs(c.z) < 1e-3 and abs(c.x) + abs(c.y) < 1:
            f.name = "face"
    for finer in (1.0, 0.93, 0.85, 0.75):              # the mesher now and then trips over one size
        try:
            options = dict(optsteps3d=1) if d.get("nine") else {}
            mesh = ng.Mesh(OCCGeometry(whole).GenerateMesh(maxh=size * finer, grading=0.4, **options))
            if assembly:
                print("Mesh", mesh.ne, flush=True)
            break
        except Exception:
            mesh = None
    if mesh is None:
        sys.exit("no mesh for these sizes")
    V = ng.VectorH1(mesh, order=1 if assembly else 2)
    u, v = V.TnT()
    by = lambda i: mesh.MaterialCF({n: q[i] for n, q in law.items()})
    lam, rho, alpha = by(0), by(2), by(3)
    C = [mesh.MaterialCF({n: q[1][i] for n, q in law.items()}) for i in range(6)]

    def strain(w):
        g = ng.Grad(w)
        return [g[0, 0], g[1, 1], g[2, 2], g[1, 2] + g[2, 1], g[0, 2] + g[2, 0], g[0, 1] + g[1, 0]]

    def energy(a, b):
        ea, eb = strain(a), strain(b)
        # Polar shear. Preserve the resultant radial spring (average
        # of radial and tangential moduli) without locking A in torsion.
        y, z = ng.y, ng.z - PIVOT
        shear = 0
        right = d.get("a_torsion", 5e6 if d.get("indexed", True) else 120000.)
        left = d.get("a_left_torsion", right if d.get("twin_index") else 120000.)
        for n, kt in (("aL", left), ("aR", right)):
            # K [Nm/rad] = k [N/um] * mean squared radius [mm²]
            tangent = kt / ((45**2 + 20**2) / 2)
            radial = layers[n][3][1]
            delta = (radial - tangent) * 4000 / (math.pi * (45**2 - 20**2))
            # A separate high-stiffness tangential clamp also contributes
            # lateral restraint. Do not subtract it from the radial support.
            s = mesh.MaterialCF({n: 1.0}, default=0)
            r2 = y*y + z*z + 1e-10
            shear += s * (max(0.,delta)*(ea[5]*y + ea[4]*z)*(eb[5]*y + eb[4]*z)
                          - delta*(ea[4]*y - ea[5]*z)*(eb[4]*y - eb[5]*z)) / r2
        return shear + sum(C[i] * ea[i] * eb[i] for i in range(6)) + lam * (ea[0] + ea[1] + ea[2]) * (eb[0] + eb[1] + eb[2])

    feet = ng.CoefficientFunction(0)
    from mill_stock_bed import foot_rows
    foot_x = d.get("foot_x", 340 if d.get("stock_bed")=="pad500" else 315)
    for x in (-foot_x, foot_x):
        for y in foot_rows(d.get("stock_bed","")):
            feet += ng.IfPos(45 ** 2 - (ng.x - x) ** 2 - (ng.y - y) ** 2, 1, 0)
    foot_k = FOOT * 1e3 / (math.pi * 45 ** 2)
    a = ng.BilinearForm(V, symmetric=True)
    a += energy(u, v) * ng.dx + foot_k * feet * u * v * ng.ds("floor")
    a.Assemble()
    m = ng.BilinearForm(V, symmetric=True)
    m += rho * u * v * ng.dx
    m.Assemble()
    inv = a.mat.Inverse(V.FreeDofs(), inverse="sparsecholesky")
    if spectrum:
        print("Factored",V.ndof,"degrees of freedom",flush=True)
    area = {n: ng.Integrate(ng.CoefficientFunction(1) * ng.ds(n), mesh) for n in ("nose", "face")}

    def form(load):
        f = ng.LinearForm(V)
        f += load
        return f.Assemble().vec

    def answer(f):
        g = ng.GridFunction(V)
        g.vec.data = inv * f
        return g

    # Tool against table, as three functionals. Used as loads too, they are the cutting
    # force and its reaction, and by reciprocity they read any other load's answer.
    unit = [ng.CoefficientFunction(tuple(1.0 if j == i else 0.0 for j in range(3))) for i in range(3)]
    ask = [form(e / area["nose"] * v * ng.ds("nose") - e / area["face"] * v * ng.ds("face")) for e in unit]
    if assembly:
        return assembly(mesh, V, a, m, inv, law, mass, energy, strain, C, lam, rho, alpha, form, answer, ask, v, foot_k * feet * u * v * ng.ds('floor'))
    if static_study is not None:
        def contributions(g):
            # Unit-load strain work by material, converted from mm/N to µm/kN.
            values = ng.Integrate(energy(g, g), mesh, region_wise=True)
            return {k: float(x) * 1e6 for k, x in zip(mesh.GetMaterials(), values)}
        return static_study(mesh, v, form, answer, ask, contributions)
    if static_check is not None:
        return static_check(mesh, v, form, answer, ask)
    shape = [answer(f) for f in ask]                   # mm for 1 N
    names = mesh.GetMaterials()
    gap = lambda f: [float(ng.InnerProduct(g.vec, f)) * 1e3 for g in shape]

    def shares(per):
        got = {}
        for n, q in zip(names, per):
            key = {"y": "Y guides, screws", "x": "X guides, screw", "z": "Z guides, screw", "a": "A bearings", "c": "C bearing","m":"Spindle joint"}[n[0]] if n in layers else "side walls" if n in ("wallL", "wallR") else n
            got[key] = got.get(key, 0) + q
        total = sum(got.values())
        return {n: q / total for n, q in sorted(got.items(), key=lambda q: -q[1]) if q / total > 0.03}

    out = {"mass": mass, "hold": hold, "dofs": V.ndof, "stiffness": {}, "share": {}, "heat": {}}
    if spectrum:
        from mill_stiffness import compliance
        out["compliance"] = compliance(mesh,v,form,answer,ask).tolist()
        print("Static",1/np.diag(out["compliance"])[:3],flush=True)
    for i, axis in enumerate("xyz"):
        out["stiffness"][axis] = 1 / (float(ng.InnerProduct(shape[i].vec, ask[i])) * 1e3)
        # Where the energy sits is where it gives way.
        out["share"][axis] = shares(ng.Integrate(energy(shape[i], shape[i]), mesh, region_wise=True))
    weight = form(-9810 * rho * v[2] * ng.dx)
    out["sag"] = gap(weight)
    room = ng.Integrate(ng.CoefficientFunction(1), mesh, element_wise=True).NumPy()
    where_is = np.array([el.mat for el in mesh.Elements(ng.VOL)])

    def stress(g):
        """The highest mean stress of an element, in the filling and in steel."""
        e = strain(g)
        s = [C[i] * e[i] + (lam * (e[0] + e[1] + e[2]) if i < 3 else 0) for i in range(6)]
        mises = ng.sqrt(0.5 * ((s[0] - s[1]) ** 2 + (s[1] - s[2]) ** 2 + (s[2] - s[0]) ** 2) + 3 * (s[3] ** 2 + s[4] ** 2 + s[5] ** 2))
        q = ng.Integrate(mises, mesh, element_wise=True).NumPy() / room
        return float(q[where_is == "filling"].max(initial=0.0)), float(q[np.isin(where_is, [n for n in parts if n != "filling"])].max())
    out["stress_weight"] = stress(answer(weight))
    cut = [stress(g) for g in shape]
    out["stress_cut"] = [max(q[k] for q in cut) * 1000 for k in (0, 1)]
    # Warmer by one kelvin: everything, then only what carries the spindle.
    lift = ("bridge", "carriage", "ram", "spindle", "zmotor")
    ev = strain(v)
    for name, warm in (("all by 1 K", None), ("bridge to spindle by 1 K", lift), ("base alone by 1 K", ("base", "wallL", "wallR"))):
        on = mesh.MaterialCF({n: 1.0 if warm is None or n in warm else 0.0 for n in names})
        out["heat"][name] = gap(form(alpha * on * (sum(C[i] * ev[i] for i in range(3)) + 3 * lam * (ev[0] + ev[1] + ev[2])) * ng.dx))
    # Natural frequencies: inverse iteration on the pencil K x = w2 M x.
    rows = lambda q: sp.csr_matrix((np.array(q[2]), (np.array(q[0]), np.array(q[1]))), shape=(V.ndof, V.ndof))
    K, M = rows(a.mat.COO()), rows(m.mat.COO())
    lower = lambda q: q + sp.tril(q, -1).T if abs(q - q.T).max() > 1e-6 * abs(q).max() else q
    K, M = lower(K), lower(M)
    p, q = a.mat.CreateColVector(), a.mat.CreateColVector()

    def apply(x):
        p.FV().NumPy()[:] = np.ravel(x)
        q.data = inv * p
        return q.FV().NumPy().copy()
    w, vec = sla.eigsh(K, k=modes, M=M, sigma=0, OPinv=sla.LinearOperator(K.shape, matvec=apply), tol=1e-6)
    order = np.argsort(w)
    if spectrum:
        print("Modes Hz",np.sqrt(w[order])/(2*math.pi),flush=True)
    out["modes"], lively = [], []
    # Where a damper could sit: how far that place moves, in each mode.
    places = {"tower, at its top": ("carriage", ng.IfPos(ng.z - 930, 1, 0)), "ram, behind the spindle": ("ram", ng.IfPos(ng.z - 500, ng.IfPos(625 - ng.z, 1, 0), 0)),
              "ram, above the spindle": ("ram", ng.IfPos(ng.z - 660, ng.IfPos(790 - ng.z, 1, 0), 0))}
    touch = {}
    for n, (part, on) in places.items() if d["damper"] else ():
        at = mesh.Materials(part)
        size_of = ng.Integrate(on, mesh, definedon=at)
        fs = [form(on / size_of * v[i] * ng.dx(definedon=at)) for i in (0, 1)]
        touch[n] = (fs, [], [float(ng.InnerProduct(answer(f).vec, f)) for f in fs], [float(ng.InnerProduct(shape[i].vec, f)) for i, f in enumerate(fs)])
    g = ng.GridFunction(V)
    for i in order:
        g.vec.FV().NumPy()[:] = vec[:, i]
        if w[i] <= 0:
            sys.exit("a part is loose: a natural frequency of zero")
        per = np.array(list(ng.Integrate(energy(g, g), mesh, region_wise=True)))
        zeta = float(per @ np.array([law[n][4] for n in names]) / per.sum())
        r = [float(ng.InnerProduct(g.vec, f)) for f in ask]
        lively.append((w[i], zeta, r))
        for fs, amount, _, _ in touch.values():
            amount.append([float(ng.InnerProduct(g.vec, f)) for f in fs])
        out["modes"].append((float(np.sqrt(w[i]) / 2 / math.pi), zeta, max(range(3), key=lambda j: abs(r[j])), shares(per)))
        if where:
            mean = {n: [float(q) for q in ng.Integrate(g, mesh, definedon=mesh.Materials(n))] for n in ("base", "bridge", "carriage", "ram", "spindle", "zmotor", "cradle", "table")}
            out.setdefault("motion", []).append({n: [q / float(ng.Integrate(ng.CoefficientFunction(1), mesh, definedon=mesh.Materials(n))) for q in m] for n, m in mean.items()})
    # How the tool answers a force that swings: the modes, and what lies above them.
    om = 2 * math.pi * np.arange(20.0, 0.8 * out["modes"][-1][0], 0.5)
    out["dynamic"] = {}
    rest_of = lambda i: 1 / (out["stiffness"]["xyz"[i]] * 1e3) - sum(r[i] ** 2 / q for q, _, r in lively)
    for i, axis in enumerate("xyz"):
        g = rest_of(i) + sum(r[i] ** 2 / (q - om ** 2 + 2j * z * math.sqrt(q) * om) for q, z, r in lively)
        k = int(np.argmax(abs(g)))
        out["dynamic"][axis] = (float(1 / abs(g[k]) / 1e3), float(om[k] / 2 / math.pi))
    if d["damper"]:
        out["damper"] = tune(d["damper"], om, lively, {i: rest_of(i) for i in (0, 1)}, touch)
    if spectrum:
        out["participation"] = [r for _,_,r in lively]
        out["touch"] = {key: data[1:] for key,data in touch.items()}
    if not quiet:
        report(d, out)
    return out


def tune(kg, om, lively, rest, touch):
    """A block on springs with damping between: the best spring and damping for X and Y,
    each found by trying, at each place. Returns the weakest dynamic stiffness with it."""
    q = np.array([v[0] for v in lively])
    z = np.array([v[1] for v in lively])
    tool = np.array([v[2] for v in lively])
    swing = 1 / (q[:, None] - om ** 2 + 2j * z[:, None] * np.sqrt(q)[:, None] * om)
    got, m = {}, kg / 1000
    for name, (_, amount, own, cross) in touch.items():
        a = np.array(amount)
        got[name] = {}
        for i, axis in enumerate("xy"):
            t, p = tool[:, i], a[:, i]
            tt = rest[i] + (t ** 2) @ swing
            tp = cross[i] - (t * p / q).sum() + (t * p) @ swing
            pp = own[i] - (p ** 2 / q).sum() + (p ** 2) @ swing
            best = (0, 0, 0)
            for f in np.geomspace(40, 220, 60):
                w0 = 2 * math.pi * f
                for zeta in (0.05, 0.08, 0.12, 0.17, 0.24, 0.33, 0.45):
                    k = m * w0 ** 2 + 2j * zeta * m * w0 * om
                    pull = m * om ** 2 * k / (k - m * om ** 2)
                    g = tt + tp ** 2 * pull / (1 - pull * pp)
                    best = max(best, (float(1 / abs(g).max() / 1e3), float(f), zeta))
            got[name][axis] = best
    return got


def report(d, r):
    print("sizes   " + " ".join(f"{k}={v:g}" if isinstance(v, (int, float)) else f"{k}={v}" for k, v in d.items()))
    print("mass kg " + " ".join(f"{k} {v:.0f}" for k, v in r["mass"].items()) + f"; moving in Y {sum(r['mass'][k] for k in ('bridge', 'carriage', 'ram', 'spindle', 'zmotor')):.0f}; A holds {r['hold']:.0f} Nm")
    print("stiffness between spindle and table, N/um: " + " ".join(f"{k.upper()} {v:.1f}" for k, v in r["stiffness"].items()))
    for k, q in r["share"].items():
        print(f"  what gives way in {k.upper()}: " + ", ".join(f"{n} {100 * v:.0f} %" for n, v in q.items()))
    print("modes   " + ", ".join(f"{f:.0f} Hz ({100 * z:.1f} %, {'XYZ'[i]})" for f, z, i, _ in r["modes"][:8]))
    print("weakest against a swinging force, N/um: " + ", ".join(f"{k.upper()} {v:.2f} at {f:.0f} Hz" for k, (v, f) in r["dynamic"].items()))
    for f, _, _, q in r["modes"][:2]:
        print(f"  what gives way at {f:.0f} Hz: " + ", ".join(f"{n} {100 * v:.0f} %" for n, v in q.items()))
    print(f"weight  tool moves by {', '.join(f'{v:.1f}' for v in r['sag'])} um")
    for n, q in r.get("damper", {}).items():
        print(f"  with {d['damper']:g} kg damped in the {n}: " + ", ".join(f"{a.upper()} {v:.2f} (tuned to {f:.0f} Hz, {100 * z:.0f} %)" for a, (v, f, z) in q.items()))
    print("stress  weight {:.1f} MPa in the filling, {:.1f} in the steel; 1000 N at the tool {:.2f} and {:.1f}".format(*r["stress_weight"], *r["stress_cut"]))
    for k, q in r["heat"].items():
        print(f"warmer: {k}: " + ", ".join(f"{a} {v:+.2f}" for a, v in zip("XYZ", q)) + " um")
    print(f"({r['dofs']} unknowns)")


# What the search may change, and how far there is room for it in the machine.
ROOM = {"bridge": (8, 20), "face": (15, 30), "foot": (20, 38), "carriage": (15, 25), "tower": (12, 25), "cheek": (10, 24), "flange": (30, 100),
        "ram": (10, 24), "back": (12, 25), "cradle": (34, 54), "yside": (10, 24), "yskin": (8, 15)}


def score(r):
    """Higher is better: stiff against a steady and a swinging force, light, and a table
    that its motor can hold."""
    moving = sum(r["mass"][k] for k in ("bridge", "carriage", "ram", "spindle", "zmotor"))
    return (sum(math.log(v) for v in r["stiffness"].values()) / 3 + sum(math.log(v) for v, _ in r["dynamic"].values()) / 3
            - 0.5 * math.log(moving) - 0.25 * math.log(r["hold"]))


def trial(d):
    import ngsolve
    ngsolve.SetNumThreads(3)
    try:
        with ngsolve.TaskManager():
            r = solve(d, 70.0, modes=12, quiet=True)
        return score(r), r
    except (Exception, SystemExit) as e:               # a shape that cannot be built or meshed
        return -1e9, str(e)


def search(d, rounds):
    """Up the slope: every size a little, then all together, as far as it gets better."""
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(3) as pool:
        best, r = trial(d)
        print(f"start {best:.4f}", flush=True)
        reach = 0.35
        for n in range(rounds):
            step = {k: 0.12 * (hi - lo) * (1 if d[k] + 0.12 * (hi - lo) <= hi else -1) for k, (lo, hi) in ROOM.items()}
            got = pool.map(trial, [dict(d, **{k: d[k] + q}) for k, q in step.items()])
            slope = {k: (g - best) / step[k] * (hi - lo) if g > -1e8 else 0.0 for (k, (lo, hi)), (g, _) in zip(ROOM.items(), got)}
            print("  worth " + " ".join(f"{k} {v:+.3f}" for k, v in slope.items()), flush=True)
            top = max(abs(v) for v in slope.values()) or 1.0
            tries = [{**d, **{k: round(min(hi, max(lo, d[k] + f * slope[k] / top * (hi - lo))), 1) for k, (lo, hi) in ROOM.items()}} for f in (reach / 3, reach, 2 * reach)]
            g, i = max((g, i) for i, (g, _) in enumerate(pool.map(trial, tries)))
            if g > best + 1e-3:
                best, d = g, tries[i]
                reach *= (0.5, 1.0, 1.5)[i]
            else:
                reach /= 4
            print(f"round {n + 1}: {best:.4f} " + " ".join(f"{k}={d[k]:g}" for k in ROOM), flush=True)
    return d


def triangles(solid, outside=False):
    """OCCT's own triangles, all facing outwards: points in 0.01 mm, corners. With
    `outside` the walls of closed chambers are left out."""
    solid.MakeTriangulation()
    index, points, tri = {}, [], []
    places = []
    for face in solid.faces:                           # a file has the face where it was drawn; its placement is kept apart
        move = face.location.Transformation()
        at = [np.array(list(move(Vertex(Pnt(*q))).vertices[0].p)) for q in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))]
        places.append((at[0], np.array([q - at[0] for q in at[1:]])))
    one = all(np.allclose(q, 0) and np.allclose(turn, np.eye(3)) for q, turn in places)
    with tempfile.TemporaryDirectory() as tmp:
        for k, face in enumerate([solid] if one else solid.faces):
            at, turn = places[k]
            name = os.path.join(tmp, f"{k}.brep")
            face.WriteBrep(name)
            with open(name, encoding="ascii") as f:
                text = f.read()
            # The neighbours' triangles are there too, as they share edges; the record
            # of the face says which ones are its own.
            wanted = {int(q) for q in re.findall(r"\nFa\s+\S+\s+\S+\s+\S+\s+\S+\s+2\s+(\d+)", text)[:None if one else 1]}
            words = iter(text.split("\nTriangulations ", 1)[1].split())
            next(words)
            for n in range(max(wanted)):
                nodes, count, uv, normals = (int(next(words)) for _ in range(4))
                next(words)                            # how far it may be from the surface
                local = [float(next(words)) for _ in range(3 * nodes)]
                for _ in range(2 * nodes if uv else 0):
                    next(words)
                corners = [int(next(words)) - 1 for _ in range(3 * count)]
                for _ in range(3 * nodes if normals else 0):
                    next(words)
                if n + 1 not in wanted:
                    continue
                local = np.array(local).reshape(-1, 3)
                ids = []
                for q in np.floor((local @ turn + at) * 100 + 0.5 + 1e-4).astype(int).tolist():
                    if tuple(q) not in index:
                        index[tuple(q)] = len(points)
                        points.append(q)
                    ids.append(index[tuple(q)])
                for i in range(0, len(corners), 3):
                    t = [ids[c] for c in corners[i:i + 3]]
                    if len(set(t)) == 3:
                        tri.append(t)
    # Neighbours run along their common edge in opposite directions.
    edge = {}
    for i, t in enumerate(tri):
        for a, b in zip(t, t[1:] + t[:1]):
            edge.setdefault(frozenset((a, b)), []).append(i)
    # Four of them meet where two chambers touch along a corner.
    if any(len(q) % 2 for q in edge.values()):
        sys.exit("the triangles of a part do not close")
    seen, drop = set(), set()
    for start in range(len(tri)):
        if start in seen:
            continue
        seen.add(start)
        shell, todo = [], [start]
        while todo:
            i = todo.pop()
            shell.append(i)
            t = tri[i]
            for a, b in zip(t, t[1:] + t[:1]):
                both = edge[frozenset((a, b))]
                j = both[both[0] == i]
                if len(both) > 2 or j in seen:
                    continue
                seen.add(j)
                o = tri[j]
                if (a, b) in zip(o, o[1:] + o[:1]):
                    o.reverse()
                todo.append(j)
        size = sum(float(np.dot(points[tri[i][0]], np.cross(points[tri[i][1]], points[tri[i][2]]))) for i in shell)
        inside = shell_is_hollow(points, tri, shell, start)
        if inside and outside:
            drop.update(shell)
        elif (size < 0) != inside:
            for i in shell:
                tri[i].reverse()
    tri = [t for i, t in enumerate(tri) if i not in drop]
    used = {k: n for n, k in enumerate(dict.fromkeys(k for t in tri for k in t))}
    return [points[k] for k in used], [[used[k] for k in t] for t in tri]


def shell_is_hollow(points, tri, shell, start):
    """True for the wall of a chamber: it lies within the first, outer shell's box."""
    if len(shell) == len(tri):
        return False
    q = np.array(points)
    mine = q[[k for i in shell for k in tri[i]]]
    return bool((mine.min(0) > q.min(0)).all() and (mine.max(0) < q.max(0)).all())


SHOWN = ("base", "walls", "bridge", "carriage", "ram", "cradle", "rack", "arm", "conveyor", "covers", "bridge covers", "shutter", "shutter lower", "magazine cover", "cabinet", "door left", "door right") + plates.ENCLOSURE


def base_plates(items):
    """Keep plate boundaries for paint. The welded mesh still feeds the panel."""
    points, indices, spans = [], [], []
    for item in items:
        if item.part != 'base':
            continue
        for solid in item.solid.solids:
            verts, faces = triangles(solid, outside=True)
            offset = len(points) // 3
            points.extend(c for point in verts for c in point)
            indices.extend(offset + k for face in faces for k in face)
        spans.append([item.name, len(indices)])
    return '  "basePlates": ' + json.dumps(dict(p=points, t=indices, spans=spans), separators=(',', ':')) + ',\n'


def write_mesh(d, name):
    list_ = plates.pieces(d, holes=False)
    text = ("// SPDX-License-Identifier: MIT OR Apache-2.0\n// The frame of the machine, welded from the plates of scripts/mill_plates.py; made by\n"
            "// scripts/mill_structure.py --mesh. Do not edit. p: points in 0.01 mm, t: triangles.\n\"use strict\";\n\nconst Frame = {\n")
    if d.get('stock_bed')=='pad500':
        from mill_conveyor_rails import WAY
        text += f'  conveyorWay: {json.dumps(WAY)},\n'
    panel = plates.Shop(holes=False)
    plates.bridge(panel,dict(d,panel=True))
    extra = ('feet','guides') if d.get('stock_bed')=='pad500' else ()
    for n in (*SHOWN, *extra, "bridgePanel"):
        if d.get('nine') and n in ('rack','arm','bridge covers','shutter','shutter lower','magazine cover','bridgePanel'):
            continue
        p, t = [], []
        if n == 'base' and extra:
            # miniOS has 1024 points for the entire fixed link. Keep both
            # through channels. The browser uses the separate detailed plates.
            from mill_fork_bed import panel_envelope
            solids = panel_envelope(list_)
        elif n in extra or (extra and n in ('conveyor','covers')):
            solids = [s for q in list_ if q.part==n for s in q.solid.solids]
        else:
            part = welded(panel.pieces,"bridge") if n=="bridgePanel" else welded(list_,n)
            solids = part.solids
        for solid in solids:
            q, own = triangles(solid, outside=True)
            t += [[k + len(p) for k in c] for c in own]
            p += q
        text += f"  {json.dumps('conveyorGuides' if n == 'guides' else n)}: {{ p: {json.dumps([c for q in p for c in q], separators=(',', ':'))}, t: {json.dumps([c for q in t for c in q], separators=(',', ':'))} }},\n"
        if n == "base":
            text += base_plates(list_)
        print(f"{n:<14}{len(p):6} points {len(t):6} triangles")
    zs, xs = (546 - d["rails"], 546 + d["rails"]), d["apart"]
    block, zr, centers, ends, _ = plates.z_layout(d)
    guides = {"size": block, "rail": plates.LY_RAIL if block is LY else plates.LM_RAIL, "y": {"at": Y_RAIL, "base": TOP, "ends": Y_ENDS, "blocks": Y_BLOCKS, "size": LY, "rail": plates.LY_RAIL, "bolts": [y for x, y in plates.Y_BOLTS if x > 0],
              "foot": TOP + LY["M"] + d["foot"], "screw": plates.Y_SCREW, "high": plates.Y_HIGH, "thread": plates.y_thread(d), "nut": plates.Y_NUT[1]},
              "x": {"at": zs, "base": 205, "ends": (-380, 380) if d.get("long_x") else (-360, 360), "blocks": (-xs, xs), "nut": plates.x_nut(d)}, "z": {"at": zr, "base": 62, "ends": ends, "blocks": centers, "nut": plates.z_nut(d), "front": -d.get("front_extent",66), "width": 2*d["ramw"]},
              "screws": {"seat": plates.SEAT, "motor": plates.MOTOR, "coupling": plates.COUPLING, "servo": plates.SERVO, "servoZ": plates.SERVO_Z, "brake": plates.BRAKE, "d": plates.SCREW, "fixed": plates.FIXED, "x": (*plates.X_SCREW, *plates.X_THREAD), "z": (plates.Z_SCREW, *plates.Z_THREAD)}}
    guides["y"]["recess"] = 20 if d.get("simple_legs") else 0
    if d.get("nine"):
        guides["y"].update(foot=389,recess=9)
        if d.get("feed_v2"):
            from mill_nine import x_anchors
            guides["y"].update(anchors=plates.y_anchors(d),chainX=444)
            guides["x"].update(anchors=x_anchors(d))
        guides["x"].update(upper=275)
        guides["screws"]["x"]=(204,546,*plates.nine_thread(d))
        if plates.paired_x(d):
            guides["screws"].update(motor=dict(plates.MOTOR,x=plates.motor_offset(d)),
                                    fixed=dict(plates.FIXED,x=(26,56,19,20,10)))
    guides["z"]["holder"] = bool(d.get("clear5"))
    if d.get("clear5"):
        guides["size"] = dict(block,G=20.)
    joint = {"plane": JOINT, "top": JOINT + d["joint"], "x": BOLT_X, "y": BOLT_Y}
    tilt = {"arm": plates.ARM_OUT, "bed": plates.BED, "centre": plates.CENTRE, "table": plates.TABLE, "left": plates.A_LEFT, "right": plates.A_RIGHT, "flange": plates.A_FLANGE,
            "motor": plates.C_R, "low": -d["depth"], "floor": -d["depth"] + d["floor"], "yoke": d["yoke"], "slide": (*plates.SLIDE, plates.SLIDE_IN)}
    text += f"  joint: {json.dumps(joint, separators=(',', ':'))},\n"
    text += f"  drives: {json.dumps(plates.CABINET, separators=(',', ':'))},\n"
    text += f"  room: {json.dumps(plates.cabin(d), separators=(',', ':'))},\n"
    import mill_trunnion as tr
    tilt["pinion"] = tr.motor
    tilt["parts"] = []
    for item in tr.parts():
        points, facets = triangles(item.solid)
        tilt["parts"].append(dict(role=item.role, p=[c for q in points for c in q], t=[c for q in facets for c in q]))
    if d.get("c_seat"):
        import mill_c_table as ct
        tilt["cparts"] = []
        for item in ct.parts():
            points, facets = triangles(item.solid)
            tilt["cparts"].append(dict(name=item.name, role=item.role, p=[c for q in points for c in q], t=[c for q in facets for c in q]))
    text += f"  tilt: {json.dumps(tilt, separators=(',', ':'))},\n"
    if not d.get("nine"):
        text += f"  chain: {json.dumps({'motor': plates.CHAIN_MOTOR, 'lever': plates.LEVER, 'guide': plates.GUIDE, 'posts': [[round(v, 1) for v in q] for q in plates.GUIDE_POSTS], 'inner': [[round(v, 1) for v in q] for q in plates.INNER_POSTS], 'pot': plates.pots.page(), 'house': (plates.MAG_X, plates.MAG_Y, *plates.MAG_Z)}, separators=(',', ':'))},\n"
        text += f"  swing: {json.dumps(plates.swing.page(), separators=(',', ':'))},\n"
    text += f"  mandrel: {json.dumps(plates.HOB_MANDREL)},\n"
    text += f"  guides: {json.dumps(guides, separators=(',', ':'))},\n"
    text += "};\n\nif (typeof module !== \"undefined\") module.exports = Frame;\n"
    with open(name, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


GROUPS = {"base": "Base", "walls": "Side walls", "bridge": "Bridge", "carriage": "X carriage", "ram": "Z ram", "cradle": "Tilting cradle", "rack": "Tool changer", "arm": "Swap arm",
          "conveyor": "Chip conveyor", "covers": "Chutes and covers", "bridge covers": "Bridge covers", "shutter": "Shutter, upper leaf", "shutter lower": "Shutter, lower leaf", "magazine cover": "Cover of the magazine", "cabinet": "Electric cabinet", "door left": "Cabinet door, left", "door right": "Cabinet door, right", "cabin floor": "Enclosure: floor and gutters", "cabin front": "Enclosure: front",
          "cabin left": "Enclosure: left side", "cabin right": "Enclosure: right side", "cabin top": "Enclosure: roof", "cabin back": "Enclosure: back", "cabin door": "Enclosure: door", "cabin seals": "Enclosure: seals", "spindle": "Spindle", "bought": "Guides and drives", "trunnion": "A trunnion, clamp and drive", "cstage": "C table, bearing and seat"}

CODES = dict(zip(GROUPS, ("A", "W", "B", "C", "D", "E", "F", "L", "K", "G", "H", "J", "M", "N", "Q", "U", "V", "PA", "PF", "PL", "PR", "PT", "PB", "PD", "PS", "S", "X", "T", "CT")))


CODES["mandrel"] = "HM"
CODES.update(feet="LF",guides="CG")
GROUPS.update(feet="Levelling feet",guides="Conveyor guides")


def write_page(d, r, name):
    """Every piece with its shape and flat pattern, for machines/frame.html. Pieces that
    are the same share a line of the parts list."""
    whole = plates.pieces(d, joints=True)
    if d.get("nine"):
        import mill_rear
        whole.extend(mill_rear.items())
        whole.extend(plates.hob_stack())
    lines, shapes, count, like = {}, [], {}, {}
    import mill_trunnion as tr
    from pathlib import Path
    import mill_pack_fit
    cartridge=mill_pack_fit.stack() if d.get("dik") else mill_spindle.pieces()
    for p in whole + cartridge + plates.bought(d) + tr.parts():
        key = (p.part, p.name, p.kind, p.t, p.stock, tuple(round(q, 1) for q in p.size()), round(p.solid.mass, -1))
        if p.kind in ("plate", "sheet"):
            key = (p.part, p.name, p.kind, p.t)
            twin = next((i for i, q in enumerate(like.setdefault(key, [])) if mill_joints.same(q, p)), None)
            if twin is None:
                twin = len(like[key])
                like[key].append(p)
            key += (twin,)
        if key not in lines:
            count[p.part] = count.get(p.part, 0) + 1
            flat = [[round(u, 2), round(v, 2)] for u, v in p.flat]
            cut = p.kind in ("plate", "sheet")
            lines[key] = {"id": f"{CODES[p.part]}{count[p.part]:02d}", "part": p.part, "name": p.name, "kind": p.kind, "t": p.t, "size": [round(q, 1) for q in p.size()],
                          "kg": round(p.kg(), 2) if p.kind != "bought" or p.unit_mass is not None else None, "stock": p.stock, "note": p.note, "n": 0,
                          "flat": flat if cut else [], "holes": [[round(q, 2) for q in h] for h in p.holes] if cut else [],
                          "slots": [[[round(u, 2), round(v, 2)] for u, v in s] for s in p.slots],
                          "mark": mill_joints.mark(p, f"{CODES[p.part]}{count[p.part]:02d}") if p.kind == "plate" else None, "folds": [[round(a, 1), b] for a, b in p.folds]}
            lines[key]["i"] = len(lines) - 1
        lines[key]["n"] += 1
        q, t = triangles(p.solid)
        shapes.append({"i": lines[key]["i"], "p": [c // 10 for k in q for c in k], "t": [c for k in t for c in k]})
    bare = plates.pieces(d)
    fill = filling(d, [welded(bare, "base"), welded(bare, "walls")]) if d["fill"] != "none" else []
    out = {"design": d, "result": r, "spindle": mill_spindle.figures(), "groups": GROUPS, "order": mill_joints.ORDER, "fill": round(sum(q.mass for q in fill) / 1e6, 1),
           "lines": [{k: v for k, v in q.items() if k != "i"} for q in lines.values()], "shapes": shapes}
    if d.get("stock_bed")=="pad500":
        from mill_fork_bed import ORDER
        out["order"]=dict(out["order"],base=ORDER)
    if d.get("simple_legs"):
        out["order"] = dict(out["order"], bridge=mill_joints.ORDER["bridge"][:2]+[
            "Machine the nut plates before welding. Keep the step on the front face and the nut datum on the rear.",
            "Fixture each web and foot. Check the weld footprints and trial the M8 driver at both outer Y202 holes before welding.",
            "Finish the seats together. Fit and torque the gantry to the Y blocks before fitting the saddle, shutters and sides."])
    if d.get("nine"):
        out["design"] = dict(d,carriage=30)
        out["groups"] = dict(GROUPS, shutter="Linked front screen", mandrel="Hobbing mandrel")
        del out["groups"]["shutter lower"]
        out["order"]["bridge"] = [
            "Fixture the two 30 mm rail plates and step. Fit the eight ribs and both end webs before closing the box.",
            "Finish both seats and the Y feet together. Centre the 760 mm rails with 8 mm margins.",
            "Align the 20 mm foot spines with the webs at X +/-286. Torque inner rows from the centre and outer rows from outside before installing drives and covers.",
            "Install the direct drive on its seat with four M8 x 80 screws before the saddle obstructs front access.",
            "Fit both carriers with four M10 x 25 per side. Seat each Y nut last. Move the chain centre to X444."]
        out["order"]["carriage"] = [
            "Fit all 24 Z screws on the bench with approved retainers before fitting the DIK3205-8. Use six recessed M6 x 20 screws on the 46 mm boss. Fit the matched X pair and ZMA20/38 locknut. Check sliding at the left end.",
            "Fit spacers to X blocks with 32 M8 x 20 screws through the counterbores.",
            "Use split retainers to reach the two Ø24 ports. Install all 30 ties before transferring Z blocks to rails."]
    if d.get("dik"):
        from mill_pack import SELECTED
        out["pack"]=json.loads((Path(__file__).resolve().parents[1]/"machines"/"bearing_study.json").read_text())[SELECTED if d.get("neck") else "toward_face" if d.get("access_boss") else "spread"]
        out["order"]["spindle"]=["PSC40 bearing envelopes only. Keep gripper, tooth lock and lubrication design on hold.",
            "Front stack gaps 0 / 0 / 6 mm. Match inner and outer spacers. Confirm direct ring oil feed with SKF.",
            "Check axial float of the rear DB carrier after assembly and hot soak."]
    text = ("// SPDX-License-Identifier: MIT OR Apache-2.0\n// The parts of the frame and the spindle, made by scripts/mill_structure.py --page. Do not edit.\n"
            "// shapes: line of the parts list, points in 0.1 mm, triangles.\n\"use strict\";\n\nconst Parts = ")
    with open(name, "w", encoding="utf-8", newline="\n") as f:
        f.write(text + json.dumps(out, separators=(",", ":")).replace('{"i":', '\n{"i":').replace('{"id":', '\n{"id":') + ";\n")
    print(f"{len(lines)} lines, {len(shapes)} pieces")


def write_bed_voxels(name):
    """Both welded skins with the internal cavities for odd-even rasterisation."""
    shapes = {}
    for label, design in (("original", PRE_BED), ("revised", R15), ("reinforced", DESIGN)):
        shop = plates.Shop()
        plates.base(shop, design)
        points, faces = triangles(welded(shop.pieces, "base"), outside=False)
        shapes[label] = dict(p=[c for q in points for c in q], t=[c for q in faces for c in q])
    with open(name, "w", encoding="utf-8", newline="\n") as f:
        f.write("// SPDX-License-Identifier: MIT OR Apache-2.0\n// mill_structure.py --bed-voxels, points in 0.01 mm\n")
        f.write("const VoxelBeds = " + json.dumps(shapes, separators=(",", ":")) + ";\n")
        f.write('if (typeof module !== "undefined") module.exports = VoxelBeds;\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    ap.add_argument("--baseline", action="store_true", help="Original 690 mm Z rails and five-piece feet")
    ap.add_argument("--size", type=float, default=42.0, help="largest element, mm")
    ap.add_argument("--step", metavar="DIR")
    ap.add_argument("--mesh", metavar="FILE")
    ap.add_argument("--bed-voxels", metavar="FILE")
    ap.add_argument("--page", metavar="FILE", help="solve, then write the data of machines/frame.html")
    ap.add_argument("--search", type=int, metavar="ROUNDS", help="look for better sizes; about two minutes a round")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--result", metavar="FILE", help="with --page: take what --json printed instead of solving again")
    q = ap.parse_args()
    d = dict(BASELINE if q.baseline else DESIGN)
    for s in q.set:
        k, v = s.split("=")
        if k not in d:
            sys.exit(f"no size called {k}")
        d[k] = v if isinstance(d[k], str) else type(d[k])(float(v))
    if q.step:
        from netgen.occ import Compound
        os.makedirs(q.step, exist_ok=True)
        Compound([q.solid for q in plates.hob_stack()]).WriteStep(os.path.join(q.step, "mandrel.step"))
        list_ = plates.pieces(d)
        if d.get("stock_bed")=="pad500":
            detailed = plates.Shop(joints=True)
            import mill_fork_bed
            mill_fork_bed.make(detailed, detail=True)
            list_ = detailed.pieces+[q for q in list_ if q.part!="base"]
            Compound([q.solid for q in list_ if q.part=="feet"]).WriteStep(os.path.join(q.step,"levelling.step"))
        if d.get("nine"):
            import mill_rear
            list_ += list(mill_rear.items())
        if d.get("c_seat"):
            import mill_c_table as ct
            ct.floor_bores(list_)
            import mill_saddle
            mill_saddle.bores(list_, apart=d["apart"])
            stage=ct.parts()
            Compound([i.solid for i in stage]).WriteStep(os.path.join(q.step, "cstage.step"))
            next(i.solid for i in stage if i.name=="Platen, C").WriteStep(
                os.path.join(q.step, f"platen{2*plates.TABLE:g}.step"))
        Compound([i.solid for i in list_ if i.part == "magazine cover"]).WriteStep(
            os.path.join(q.step, "magazine.step"))
        for name in SHOWN[:8]:
            group = list_
            if d.get("nine") and name in ("arm","rack"):
                Compound([q.solid for q in group if q.part==name]).WriteStep(os.path.join(q.step,name+".step"))
                continue
            if d.get("feed_v2") and name in ("walls","carriage"):
                tool=plates.Shop(joints=True)
                if name=="walls":
                    plates.walls(tool,d)
                else:
                    import mill_nine
                    plates.carriage(tool,d)
                    mill_nine.saddle(tool,True,d.get("dik"),d.get("access_boss"),d["apart"])
                    mill_saddle.bores(tool.pieces, apart=d["apart"])
                Compound([q.solid for q in tool.pieces if q.part==name]).WriteStep(os.path.join(q.step,name+".step"))
                continue
            if d.get("nine") and name=="bridge":
                import mill_nine
                shop=plates.Shop(joints=True)
                mill_nine.bridge(shop,d)
                Compound([item.solid for item in shop.pieces if item.name in ("Housing screw","Nut housing")]).WriteStep(os.path.join(q.step,"y_mount.step"))
                Compound([item.solid for item in shop.pieces]).WriteStep(os.path.join(q.step,"bridge.step"))
                continue
            if name == "bridge" and d.get("nut_relief"):
                # Retain drilled M8 and block clearance details in the
                # merged STEP. Do not add laser tabs to the merged solid.
                shop = plates.Shop(joints=True)
                plates.bridge(shop,d)
                group = shop.pieces
            if name=='base' and d.get('stock_bed')=='pad500':
                Compound([q.solid for q in group if q.part=='base']).WriteStep(os.path.join(q.step,'base.step'))
                continue
            part = welded(group, name)
            if name == "base":
                for s in (-1, 1):
                    for x, y in plates.A_FEET:
                        part -= rod("z", (s*x, y), 5.1, JOINT-21, JOINT+1)
            part.WriteStep(os.path.join(q.step, name + ".step"))
        import mill_trunnion as tr
        Compound([i.solid for i in tr.parts()]).WriteStep(os.path.join(q.step, "trunnion.step"))
    if q.mesh:
        write_mesh(d, q.mesh)
    if q.bed_voxels:
        write_bed_voxels(q.bed_voxels)
    if q.step or q.mesh or q.bed_voxels:
        return
    if q.search:
        search(d, q.search)
        return
    if q.page and q.result:
        with open(q.result, encoding="utf-8") as f:
            write_page(d, json.load(f), q.page)
        return
    import ngsolve
    ngsolve.SetNumThreads(4)
    with ngsolve.TaskManager():
        r = solve(d, q.size, quiet=q.json)
    if q.page:
        write_page(d, r, q.page)
    if q.json:
        print(json.dumps(r))


if __name__ == "__main__":
    main()
