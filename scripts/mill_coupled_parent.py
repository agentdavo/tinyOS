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


def balanced_load(mesh,V,form,v,xyz):
    # Fit both resultants and the full moment vector on asymmetric faceted
    # circles. Separate x/y normalisations leak torque when integral(x*y)!=0.
    load=np.zeros((3,V.ndof))
    for surface,sign in [("nose",1),("face",-1)]:
        ds=ng.ds(surface)
        basis=[ng.CF(1),ng.x,ng.y]
        gram=np.array([[ng.Integrate(i*j*ds,mesh) for j in basis] for i in basis])
        uniform,tx,ty=[sum(float(a)*b for a,b in zip(col,basis))
                       for col in np.linalg.inv(gram).T]
        for i in range(3):
            pressure=sign*uniform*v[i]
            if surface=="face" and i<2:
                pressure+=120*(tx,ty)[i]*v[2]
            applied=form(pressure*ds)
            load[i]+=applied.FV().NumPy()
    force=load.reshape(3,3,-1).transpose(0,2,1)
    np.testing.assert_allclose(force.sum(1),0,atol=1e-9)
    assert abs(np.cross(xyz,force).sum(1)).max()<1e-8
    return load


def export(mesh,V,a,m,inv,law,kg,energy,strain,C,lam,rho,alpha,form,answer,ask,v,foot_term):
    root=OUT/state
    xyz=np.array([tuple(n.point) for n in mesh.vertices])
    assert len(xyz)*3==V.ndof
    for k in (0,1,2):
        assert V.GetDofNrs(ng.NodeId(ng.VERTEX,k))==tuple(k+j*len(xyz) for j in range(3))
    faces=np.array([[n.nr for n in e.vertices] for e in mesh.Elements(ng.BND)])
    load=balanced_load(mesh,V,form,v,xyz)
    root.mkdir(exist_ok=True,parents=True)
    (root/'export.pending').touch()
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

    (root/'export.pending').unlink()
    print("Saved",root,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("states",nargs="+",choices=["mounted","free","nose","compact","feed","lateral","precision","deep","pair","neck","span"])
    ng.SetNumThreads(4)
    with ng.TaskManager():
        for state in parser.parse_args().states:
            design = {"precision":ms.PRECISION,"deep":ms.DEEP,"pair":ms.PAIR,"neck":ms.NECK,"span":ms.DESIGN,"lateral":ms.LATERAL,"feed":ms.FEED}.get(state,ms.FEED_REFERENCE)
            # Match both exposed inside faces to the actual side plate.
            PORTS[0][1][0]=-design["ramw"]
            PORTS[1][2][0]=design["ramw"]
            PORTS[0][2][0]=design["ram"]-design["ramw"]
            PORTS[1][1][0]=design["ramw"]-design["ram"]
            ms.solve(dict(design,indexed=state!="free",projecting=state=="nose",
                          platter_radius=125 if state=="compact" else 170 if state=="nose" else ms.plates.TABLE),size=48,quiet=True,
                     study_support=cut,assembly=export)
