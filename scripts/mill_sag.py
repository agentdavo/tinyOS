#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""How the browser machine sags under its own weight as its axes move, and under a workpiece.

The solids and joints are those of scripts/mill_structure.py, moved to where the axes are.
Every pose is solved on its own; the two motors of A, one at each end of the cradle, hold
the angle that the encoder at the right end reads.

  python scripts/mill_sag.py            all poses, a table of micrometres and microradians
  python scripts/mill_sag.py --size 60  with smaller elements

Needs what mill_structure.py needs. Units: mm, N, t, s.
"""
import argparse
import math
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from netgen.occ import Axis, Glue, OCCGeometry, Pnt, X as DIR_X

import mill_structure as ms
from mill_plates import PIVOT

LOW = 120.0                       # height of the nose over the table in mill_structure's pose
WORK = (20.0, 60.0)               # a workpiece: kg, and how high its middle is over the table


PARTS = []                        # building them takes longer than solving: once in each process


def pose(x=0.0, y=0.0, z=0.0, a=0.0, size=70.0):
    """Nose and table: how far they move and turn. Own weight, then the workpiece alone."""
    import ngsolve as ng
    ng.ngsglobals.msg_level = 0
    if not PARTS:
        PARTS.extend(ms.build(ms.DESIGN))
    parts, layers = PARTS
    by = {"bridge": (0, y, 0), "carriage": (x, y, 0), "ram": (x, y, z), "spindle": (x, y, z), "zmotor": (x, y, z)}
    law, solids = {}, []
    turn = lambda s: s.Rotate(Axis(Pnt(0, 0, PIVOT), DIR_X), a)

    def place(name, s):
        if name in ("cradle", "table", "c"):
            return turn(s) if a else s
        move = by.get(name) or {"y": by["bridge"], "x": by["carriage"], "z": by["carriage"]}.get(name[0] if name in layers else "", (0, 0, 0))
        return s.Move(move) if any(move) else s
    for name, (own, m) in parts.items():
        E, nu, rho = m[:3]
        G, lam = E / 2 / (1 + nu), E * nu / (1 + nu) / (1 - 2 * nu)
        law[name] = (lam, [2 * G] * 3 + [G] * 3, rho)
        for s in own:
            s = place(name, s)
            s.mat(name)
            solids.append(s)
    for name, (s, across, travel, k, drive) in layers.items():
        law[name] = (0.0, ms.layer_law(s, across, travel, k, drive), 1e-9)
        s = place(name, s)
        s.mat(name)
        solids.append(s)
    whole = Glue(solids)
    sn, cs = math.sin(math.radians(a)), math.cos(math.radians(a))
    face = (0.0, PIVOT * sn, PIVOT - PIVOT * cs)          # the middle of the table's face
    nose = (x, y, LOW + z)
    for f in whole.faces:
        c = f.center
        if abs(c.z + 600) < 1e-3:
            f.name = "floor"
        elif math.dist((c.x, c.y, c.z), nose) < 0.5:
            f.name = "nose"
        elif math.dist((c.x, c.y, c.z), face) < 0.5:
            f.name = "face"
    for finer in (1.0, 0.93, 0.85, 0.75):
        try:
            mesh = ng.Mesh(OCCGeometry(whole).GenerateMesh(maxh=size * finer, grading=0.4))
            break
        except Exception:
            mesh = None
    if mesh is None:
        raise RuntimeError("no mesh")
    V = ng.VectorH1(mesh, order=2)
    u, v = V.TnT()
    cf = lambda i: mesh.MaterialCF({n: q[i] for n, q in law.items()})
    lam, rho = cf(0), cf(2)
    C = [mesh.MaterialCF({n: q[1][i] for n, q in law.items()}) for i in range(6)]
    # The bearing of C turns with the cradle, and so do the directions of its stiffness.
    tilted = mesh.MaterialCF({"c": 1.0}, default=0.0)
    R = ng.CoefficientFunction((1, 0, 0, 0, cs, -sn, 0, sn, cs), dims=(3, 3))
    one = ng.Id(3)
    T = tilted * R + (1 - tilted) * one

    def strain(w):
        g = T.trans * ng.Grad(w) * T
        return [g[0, 0], g[1, 1], g[2, 2], g[1, 2] + g[2, 1], g[0, 2] + g[2, 0], g[0, 1] + g[1, 0]]
    ea, eb = strain(u), strain(v)
    feet = ng.CoefficientFunction(0)
    for fx in (-315, 315):
        for fy in (-285, 185, 655):
            feet += ng.IfPos(45 ** 2 - (ng.x - fx) ** 2 - (ng.y - fy) ** 2, 1, 0)
    K = ng.BilinearForm(V, symmetric=True)
    K += (sum(C[i] * ea[i] * eb[i] for i in range(6)) + lam * (ea[0] + ea[1] + ea[2]) * (eb[0] + eb[1] + eb[2])) * ng.dx
    K += ms.FOOT * 1e3 / (math.pi * 45 ** 2) * feet * u * v * ng.ds("floor")
    K.Assemble()
    inv = K.mat.Inverse(V.FreeDofs(), inverse="sparsecholesky")
    P = ng.CoefficientFunction((ng.x, ng.y, ng.z))
    unit = [ng.CoefficientFunction(tuple(1.0 if j == i else 0.0 for j in range(3))) for i in range(3)]

    def rigid(on, at):
        """Forms whose value is the mean movement and turn of a round face or a part."""
        d = P - ng.CoefficientFunction(at)
        area = ng.Integrate(ng.CoefficientFunction(1) * on, mesh)
        forms = [unit[i] * v / area * on for i in range(3)]
        for i in range(3):
            j, k = (i + 1) % 3, (i + 2) % 3
            forms.append((d[j] * v[k] - d[k] * v[j]) / ng.Integrate((d[j] ** 2 + d[k] ** 2) * on, mesh) * on)
        return forms

    def vec(e):
        f = ng.LinearForm(V)
        f += e
        return f.Assemble().vec
    table = [vec(e) for e in rigid(ng.dx(definedon=mesh.Materials("table")), tuple(np.array(face) - 15 * np.array((0, -sn, cs))))]
    tool = [vec(e) for e in rigid(ng.ds("nose"), nose)]
    # The angle of A: how far the right stub, where the encoder is, turns against the base.
    # The two motors share one drive, so they push alike.
    ends = [vec(rigid(ng.dx(definedon=mesh.Materials(n)), (at, 0.0, PIVOT))[3]) for n, at in (("aL", 1 - ms.STUB), ("aR", ms.STUB - 1))]
    held, both = ends[1], ends[0].CreateVector()
    both.data = ends[0] + ends[1]
    kg = 9.81 * WORK[0]
    up = WORK[1]
    area = ng.Integrate(ng.CoefficientFunction(1) * ng.ds("face"), mesh)
    q = P - ng.CoefficientFunction(face)
    # The workpiece pulls straight down; its middle is above the face, so it also tips it.
    arm = np.cross((0, -sn * up, cs * up), (0, 0, -kg))
    J = ng.Integrate(q * q * ng.ds("face"), mesh) / 2
    push = -kg / area * v[2] + arm[0] / J * (q[1] * v[2] - q[2] * v[1])
    loads = [vec(-9810 * rho * v[2] * ng.dx), vec(push * ng.ds("face"))]

    def answer(f):
        g = ng.GridFunction(V)
        g.vec.data = inv * f
        return g
    grip = answer(both)                                # the motors take back what its encoder sees
    soft = float(ng.InnerProduct(grip.vec, held))
    out = []
    for f in loads:
        g = answer(f)
        g.vec.data -= float(ng.InnerProduct(g.vec, held)) / soft * grip.vec
        out.append([[float(ng.InnerProduct(g.vec, w)) * (1e3 if i < 3 else 1e6) for i, w in enumerate(ws)] for ws in (tool, table)])
    return out


def job(q):
    import ngsolve as ng
    ng.SetNumThreads(4)
    try:
        with ng.TaskManager():
            return pose(**q)
    except Exception as e:                             # a pose that cannot be meshed
        return f"{type(e).__name__}: {e}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--size", type=float, default=70.0)
    ap.add_argument("--workers", type=int, default=4)
    q = ap.parse_args()
    todo = [dict(x=x, y=y, z=z) for x, y, z in ((0, 0, 0), (-78, 0, 0), (78, 0, 0), (0, -100, 0), (0, 100, 0), (0, 0, 140), (78, 100, 140))] \
        + [dict(z=140, a=a) for a in (0, -30, 30, 60, 90)]          # up, or the table would reach into the spindle
    for t in todo:
        t["size"] = q.size
    with ProcessPoolExecutor(q.workers) as pool:
        for t, r in zip(todo, pool.map(job, todo)):
            name = " ".join(f"{k}{v:g}" for k, v in t.items() if k != "size")
            if isinstance(r, str):
                print(name, r)
                continue
            line = lambda w: " ".join(f"{e:7.2f}" for e in w[:3]) + " um " + " ".join(f"{e:7.1f}" for e in w[3:]) + " urad"
            print(f"{name:16s} tool  {line(r[0][0])}\n{'':16s} table {line(r[0][1])}\n{'':16s} work  {line(r[1][1])}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
