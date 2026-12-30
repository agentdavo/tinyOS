# SPDX-License-Identifier: MIT OR Apache-2.0
"""Modal screening on the isolated bed. X/Y trunnion-to-wall generalized forces."""
import math
import json
import numpy as np
import ngsolve as ng
from scipy import sparse as sp
from scipy.sparse import linalg as la
import mill_structure as ms


def modes(mesh, V, stiffness, inv, energy, cases, count, h, pocket):
    u, v = V.TnT()
    mass = ng.BilinearForm(V, symmetric=True)
    density = mesh.MaterialCF({'steel': ms.WELDED[2], 'fill': ms.MINERAL[2]})
    mass += density * u * v * ng.dx
    mass.Assemble()

    def matrix(a):
        i, j, val = a.mat.COO()
        m = sp.csr_matrix((np.array(val), (np.array(i), np.array(j))), shape=(V.ndof, V.ndof))
        if abs(m-m.T).max() > 1e-6 * abs(m).max():
            m += sp.tril(m, -1).T
        return m

    K, M = matrix(stiffness), matrix(mass)
    g = ng.GridFunction(V)
    b = g.vec.CreateVector()

    def apply(x):
        b.FV().NumPy()[:] = x.ravel()
        g.vec.data = inv * b
        return g.vec.FV().NumPy().copy()

    loads = []
    for name in ('loop X', 'loop Y'):
        f = ng.LinearForm(V)
        for coefficient, term in cases[name]:
            f += coefficient * term
        f.Assemble()
        loads.append(f.vec.FV().NumPy().copy())
    loads = np.array(loads)
    static = np.array([f @ apply(f) for f in loads])*1e6
    w, U = la.eigsh(K, k=count, M=M, sigma=0, OPinv=la.LinearOperator(K.shape, matvec=apply),
                    tol=1e-7, v0=np.random.default_rng(7).normal(size=V.ndof))
    assert w.min() > 0
    result = []
    filled = np.array([n == 'fill' for n in mesh.GetMaterials()])
    for i in np.argsort(w):
        vec = U[:, i]
        g.vec.FV().NumPy()[:] = vec
        total = vec @ (K @ vec)
        per = np.array(list(ng.Integrate(energy(g, g), mesh, region_wise=True)))/total
        core, steel = per[filled].sum(), per[~filled].sum()
        foot = 1 - core - steel
        assert min(foot, core, steel) > -1e-5
        # Assume no dissipation in the elastic floor springs.
        zeta = ms.WELDED[4]*steel + ms.MINERAL[4]*core
        freq = math.sqrt(w[i])/(2*math.pi)
        residue = (loads @ vec)**2/total*1e6
        result.append(dict(hz=freq, steel=steel, fill=core, foot=foot, damping=zeta,
                           static=residue.tolist()))
    assert (np.sum([m['static'] for m in result], axis=0) <= static*1.0001).all()
    print(json.dumps(dict(case=pocket, maxh=h, static=static.tolist(), modes=result)), flush=True)
