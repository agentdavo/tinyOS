#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare bridge ends on the same four elastic Y supports. N, mm.

Unit X/Y force at (0,0,120) transferred to four X rail footprints.
Runs independently of the ram study. No controller or simulator changes.
"""
import argparse
import json
import numpy as np
import ngsolve as ng
from netgen.occ import OCCGeometry

import mill_plates as p
import mill_structure as ms


def solve(simple, size):
    d = dict(ms.BASELINE, simple_legs=simple)
    shop = p.Shop(holes=False)
    p.bridge(shop, d)
    # Leave out the drive housings and through holes for both variants.
    body = p.welded([q for q in shop.pieces if q.kind == 'plate'], 'bridge')
    assert len(body.solids) == 1
    # Pads define mesh-conforming loading surfaces. Keep steel in both models.
    low = p.TOP + p.LY['M']
    for s in (-1, 1):
        x = s * p.Y_RAIL
        for y in p.Y_BLOCKS:
            b = p.LY['L1']/2
            body += p.box(x-36, y-b, low-9, x+36, y+b, low)
        x = s * d['apart']
        for z in (546-d['rails'], 546+d['rails']):
            body += p.box(x-b, 205-p.LY['M1'], z-17.5, x+b, 205, z+17.5)
    fy = 205-p.LY['M1']
    for f in body.faces:
        x, y, z = f.center
        if abs(z-low+9) < 1e-5:
            f.name = 'pads'
        if abs(y-fy) < 1e-5:
            f.name = 'rails'
    mesh = ng.Mesh(OCCGeometry(body).GenerateMesh(maxh=size, grading=.45))
    V = ng.VectorH1(mesh, order=2)
    u, v = V.TnT()
    E, nu = ms.STEEL[:2]
    G = E/(2*(1+nu))
    lam = 2*G*nu/(1-2*nu)
    def eps(w):
        g = ng.Grad(w)
        return .5*(g+g.trans)
    normal, side = ms.GUIDES[d['yguide']][1]
    rates = [side, ms.screw_stiffness(d['screw'],'y')/2, normal]
    a = ng.BilinearForm(V, symmetric=True)
    a += (2*G*ng.InnerProduct(eps(u),eps(v))+lam*ng.div(u)*ng.div(v))*ng.dx
    a += sum(k*1000/(72*2*b)*u[i]*v[i] for i,k in enumerate(rates))*ng.ds('pads')
    a.Assemble()
    inv = a.mat.Inverse(V.FreeDofs(), inverse='sparsecholesky')
    # Minimum-norm distributed tractions satisfying all six resultant equations.
    x, y, z = ng.x, ng.y, ng.z-120
    modes = [ng.CoefficientFunction(q) for q in
             [(1,0,0),(0,1,0),(0,0,1),(0,-z,y),(z,0,-x),(-y,x,0)]]
    gram = np.array([[ng.Integrate((r*t)*ng.ds('rails'),mesh) for t in modes] for r in modes])
    np.testing.assert_allclose(gram[0,0], 4*2*b*35)
    np.testing.assert_allclose(ng.Integrate(ng.CoefficientFunction(1)*ng.ds('pads'),mesh),4*2*b*72)
    result = []
    for coeff in np.linalg.inv(gram)[:2]:
        load = ng.LinearForm(V)
        load += sum(float(k)*(m*v) for k,m in zip(coeff,modes))*ng.ds('rails')
        load.Assemble()
        g = ng.GridFunction(V)
        g.vec.data = inv*load.vec
        result.append(float(ng.InnerProduct(g.vec, load.vec))*1000)
    return dict(simple=simple, maxh=size, dofs=V.ndof, um_per_N=result)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--size',type=float,default=48)
    opt = ap.parse_args()
    ng.SetNumThreads(1)
    ng.ngsglobals.msg_level = 0
    for simple in (False, True):
        print(json.dumps(solve(simple,opt.size)),flush=True)
