# SPDX-License-Identifier: MIT OR Apache-2.0
"""Whole mill, centred at A=0. Generate linear FE bases for browser studies."""
import argparse
import json
from pathlib import Path

import ngsolve as ng
import numpy as np
from scipy.sparse import csr_matrix, tril
from scipy.sparse.linalg import eigsh, LinearOperator
import mill_structure as ms

BUILD = Path(__file__).resolve().parents[1] / "build"
CASES = ("mounted","free","full", "released", "upper", "lower", "empty", "r15", "fine", "raised", "trial", "solid", "even")


def group(n):
    if n.startswith("mount"):
        return "Spindle joint"
    if n in ("wallL", "wallR", "railL", "railR"):
        return "walls"
    if n in ("aL", "aR"):
        return "A journals"
    if n == "c":
        return "C bearing"
    if n[0] in "xyz" and n[1:2] in ("1", "-"):
        return n[0].upper() + " slides"
    return n


def solve(case, count=36):
    lift = 185 if case == "raised" else 0
    design = ms.DESIGN if case in ("mounted","free") else ms.R15 if case=="r15" else ms.R20T
    d = dict(design,
             indexed=case not in ("released","free"), study_lift=lift, mineral_E=42500.)
    size = 36 if case == "fine" else 48
    if case == "even":
        d.update(ram=16.,ram_head=12.)
    if case == "solid":
        d.update(ram=15., ram_head=12.)
    if case == "trial":
        d.update(ram_front=15.,ram_head=8.,ram_ports=True)
    if case == "empty":
        d["fill"] = "none"

    def support(parts, layers):
        if "filling" in parts:
            solids, material = parts.pop("filling")
            for is_top, key in enumerate(("lower", "upper")):
                if case not in ("upper", "lower") or key == case:
                    parts[key] = ([s for s in solids if (s.center.z > 0) == bool(is_top)], material)
        if lift:
            from netgen.occ import Vec
            for key in ("ram", "spindle"):
                bodies, mat = parts[key]
                parts[key] = ([s.Move(Vec(0, 0, lift)) for s in bodies], mat)

    def reduce(mesh, V, a, mass, inv, law, kg, energy, strain, C, lam, rho, alpha, form, answer, ask, v, foot_term):
        print(case, V.ndof, mesh.ne, flush=True)
        names = mesh.GetMaterials()
        loads = list(ask)
        at_face = list(ask)
        # Unit lateral forces with an axial pressure couple on the work face.
        # r cross (-F) = -h Fy_basis for X, +h Fx_basis for Y.
        for i, coord in enumerate((ng.x, ng.y)):
            ds = ng.ds("face")
            centre = ng.Integrate(coord * ds, mesh)/ng.Integrate(ng.CF(1)*ds, mesh)
            arm = coord-centre
            moment = form((120+lift)*arm*v[2]/ng.Integrate(arm*arm*ds,mesh)*ds)
            # Copy before combining. Retain the force-only load for other heights.
            loads[i] = at_face[i].CreateVector()
            loads[i].data = at_face[i] + moment
        loads.append(form(-9810*rho*v[2]*ng.dx))
        ev = strain(v)
        for warm in (("base","wallL","wallR","railL","railR","lower","upper"),
                     ("carriage","spindle","bridge","ram","zmotor"),
                     ("cradle","table"), ("upper","lower")):
            on = mesh.MaterialCF({n: float(n in warm) for n in names})
            loads.append(form(alpha*on*(sum(C[i]*ev[i] for i in range(3))+3*lam*sum(ev[:3]))*ng.dx))
        F = np.stack([f.FV().NumPy() for f in loads])
        answers = [answer(f) for f in loads]
        U = np.stack([g.vec.FV().NumPy() for g in answers])
        static = F[:3] @ U.T * 1000  # µm per N, g or K
        np.testing.assert_allclose(static[:,:3], static[:,:3].T, rtol=1e-5, atol=1e-8)
        assert np.min(np.linalg.eigvalsh(static[:,:3])) > 0
        heights = {}
        if case in ("mounted","free"):
            for height in (0,70,120):
                values = []
                for i in range(3):
                    f = loads[i].CreateVector()
                    f.data = (1-height/120)*at_face[i] + (height/120)*loads[i]
                    values.append(float(1/(1000*ng.InnerProduct(f,answer(f).vec))))
                heights[height] = values
            np.testing.assert_allclose(heights[120],1/static[:,:3].diagonal())
        print("frame", 1/static[:,:3].diagonal(), "gravity", static[:,3], flush=True)

        def matrix(b):
            i,j,x = b.mat.COO()
            mat = csr_matrix((np.asarray(x), (np.asarray(i),np.asarray(j))), shape=(V.ndof,V.ndof))
            return mat + tril(mat,-1).T if abs(mat-mat.T).max() > 1e-6*abs(mat).max() else mat

        K, M = matrix(a), matrix(mass)
        b = a.mat.CreateColVector()
        g = ng.GridFunction(V)

        def apply(x):
            b.FV().NumPy()[:] = x.ravel()
            g.vec.data = inv*b
            return g.vec.FV().NumPy().copy()

        w, modes = eigsh(K, k=count, M=M, sigma=0, OPinv=LinearOperator(K.shape,matvec=apply),
                         tol=1e-7, v0=np.random.default_rng(3).normal(size=V.ndof))
        assert np.min(w) > 0
        np.testing.assert_allclose(modes.T @ (M @ modes), np.eye(count), atol=1e-6)
        hz = np.sqrt(w)/(2*np.pi)
        print("modes", hz, flush=True)

        floor = ng.BilinearForm(V, symmetric=True)
        floor += foot_term
        floor.Assemble()
        def distribution(field, total):
            shares = {}
            fractions = np.asarray(list(ng.Integrate(energy(field,field),mesh,region_wise=True,order=0)))/total
            for n, value in zip(names, fractions):
                shares[group(n)] = shares.get(group(n),0.) + float(value)
            shares["feet"] = float(ng.InnerProduct(field.vec, floor.mat*field.vec))/total
            norm = sum(shares.values())
            if abs(norm-1)>1e-5:
                print("Energy quadrature ratio", norm,flush=True)
            return {name: value/norm for name,value in shares.items()}

        result = dict(case=case, lift=lift, kg=kg, size=size, dofs=V.ndof, elements=mesh.ne,
                      bed=d.get('stock_bed','legacy'), static=static.tolist(), heights=heights, modes=[], parts=[distribution(answers[i],static[i,i]/1000) for i in range(3)])
        participation = (F[:3] @ modes).T
        residual = static[:,:3] - (participation.T*(1000/w))@participation
        assert np.linalg.eigvalsh(residual).min() > -1e-7
        for i, f in enumerate(hz):
            g.vec.FV().NumPy()[:] = modes[:,i]
            result["modes"].append(dict(hz=f, p=participation[i].tolist(),
                                        energy=distribution(g,w[i])))
        stem = BUILD / ("assembly_"+case)
        # Persist the actual nodal basis and connectivity for field projection.
        nodes = np.array([tuple(n.point) for n in mesh.vertices])
        tets = np.array([[n.nr for n in e.vertices] for e in mesh.Elements(ng.VOL)], dtype=np.int32)
        tags = np.array([group(e.mat) for e in mesh.Elements(ng.VOL)])
        assert len(nodes)*3 == V.ndof and tets.shape == (mesh.ne,4)
        for k in (0,1,2):
            assert V.GetDofNrs(ng.NodeId(ng.VERTEX,k)) == tuple(k+j*len(nodes) for j in range(3))
        fields = np.vstack((U,modes.T)).reshape(-1,3,len(nodes)).transpose(0,2,1)
        np.savez(stem.with_suffix(".npz"), xyz=nodes, tets=tets, tags=tags, fields=fields)
        stem.with_suffix(".json").write_text(json.dumps(result, allow_nan=False), encoding="utf8")
        print("Saved", stem, flush=True)

    ng.SetNumThreads(3)
    with ng.TaskManager():
        ms.solve(d, size=size, quiet=True, study_support=support, assembly=reduce)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("cases", choices=CASES, nargs="+")
    BUILD.mkdir(exist_ok=True)
    for key in ap.parse_args().cases:
        solve(key)
