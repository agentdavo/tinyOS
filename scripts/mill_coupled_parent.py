# SPDX-License-Identifier: MIT OR Apache-2.0
"""Generate the outer FE level. The rectangular ports must be filled by H8 solids."""
import argparse
from pathlib import Path
import json
import numpy as np
from scipy import sparse as sp
import ngsolve as ng
import mill_structure as ms
from mill_assembly import group

OUT = Path("build/coupled")
# Coordinates in mm, then the exposed (traction-free) sides of the insert.
# 0/1 = x-/x+, 2/3 = y-/y+, 4/5 = z-/z+.
PORTS = [
    ("ram", [-82,-22,488], [-62,34,560], [0,1]),
    ("ram", [62,-22,488], [82,34,560], [0,1]),
    ("cradle", [112,-80,-144], [160,-68,-96], [2]),
    ("cradle", [112,68,-144], [160,80,-96], [3]),
    ("carriage", [-154,124,594], [-114,144,654], [2]),
]


def cut(parts, layers):
    for name,lo,hi,free in PORTS:
        solids,mat = parts[name]
        assert mat[:3] == ms.WELDED[:3] and len(solids)==1
        body = solids[0]
        solids[0] = body - ms.box(*lo,*hi)
        np.testing.assert_allclose(body.mass-solids[0].mass,np.prod(np.subtract(hi,lo)),atol=1e-5)
    solids,mat = parts.pop("filling")
    for high,key in enumerate(("lower","upper")):
        parts[key] = ([s for s in solids if (s.center.z>0)==bool(high)],mat)


def matrix(form):
    i,j,x = form.mat.COO()
    a = sp.csr_matrix((np.asarray(x),(np.asarray(i),np.asarray(j))),shape=form.mat.shape)
    a.eliminate_zeros()
    return a+sp.tril(a,-1).T if abs(a-a.T).max()>1e-9*abs(a).max() else a


def export(mesh,V,a,m,inv,law,kg,energy,strain,C,lam,rho,alpha,form,answer,ask,v,foot_term):
    root=OUT/state
    xyz=np.array([tuple(n.point) for n in mesh.vertices])
    assert len(xyz)*3==V.ndof
    for k in (0,1,2):
        assert V.GetDofNrs(ng.NodeId(ng.VERTEX,k))==tuple(k+j*len(xyz) for j in range(3))
    faces=np.array([[n.nr for n in e.vertices] for e in mesh.Elements(ng.BND)])
    load=np.stack([f.FV().NumPy() for f in ask])
    ds=ng.ds("face")
    for i,coord in enumerate((ng.x,ng.y)):
        arm=coord-ng.Integrate(coord*ds,mesh)/ng.Integrate(ng.CF(1)*ds,mesh)
        moment=form(120*arm*v[2]/ng.Integrate(arm*arm*ds,mesh)*ds)
        load[i]+=moment.FV().NumPy()
    force=load.reshape(3,3,-1).transpose(0,2,1)
    np.testing.assert_allclose(force.sum(1),0,atol=1e-9)
    assert abs(np.cross(xyz,force).sum(1)).max()<.05
    root.mkdir(exist_ok=True,parents=True)
    (root/'ports.json').write_text(json.dumps(PORTS))
    np.savez(root/'mesh.npz',xyz=xyz,faces=faces,F=load.T)
    print(state,"parent",V.ndof,mesh.ne,flush=True)
    def save(name,op):
        sp.save_npz(root/(name+'.npz'),matrix(op),compressed=False)
    save('K',a)
    save('M',m)
    u=V.TrialFunction()
    # The damping basis mirrors Assembly.model. Foot loss is assumed zero.
    tags=mesh.GetMaterials()
    def loss(n):
        if group(n) in ('Spindle joint','X slides','Y slides','Z slides','A journals','C bearing'):
            return .03
        return law[n][4]
    def term(name,expr):
        b=ng.BilinearForm(V,symmetric=True)
        b+=expr*ng.dx
        b.Assemble()
        save(name,b)
    term('loss',mesh.MaterialCF({n:loss(n) for n in tags})*energy(u,v))
    eu,ev=strain(u),strain(v)
    for name,tag,terms in [('x','X slides',[5]),('y','Y slides',[3]),('c','C bearing',range(6)),
                           ('radial','C bearing',[3,4,5]),
                           ('z','Z slides',[0,1,2,4,5])]:
        mask=mesh.MaterialCF({n:float(group(n)==tag) for n in tags})
        term(name,mask*sum(C[i]*eu[i]*ev[i] for i in terms))

    print("Saved",root,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("states",nargs="+",choices=["mounted","free","nose"])
    ng.SetNumThreads(4)
    with ng.TaskManager():
        for state in parser.parse_args().states:
            ms.solve(dict(ms.DESIGN,indexed=state!="free",projecting=state=="nose"),size=48,quiet=True,
                     study_support=cut,assembly=export)
