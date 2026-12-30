# SPDX-License-Identifier: MIT OR Apache-2.0
"""Local static Y fixed-bearing seat compliance, independent of the drive spring.

One welded wall, fixed underside and uniform traction over the rear bearing
shoulder. Compare like for like at each mesh size. Units N and mm.
"""
import mill_structure as ms
import mill_plates as p
import ngsolve as ng
from netgen.occ import OCCGeometry


def trial(d, h):
    shop = p.Shop()
    p.walls(shop, d)
    comp = [q for q in shop.pieces if q.solid.center.x > 0]
    w = p.welded(comp, "walls")
    assert len(w.solids) == 1
    print("Extension", d.get("pad_extension", 0), "mesh", h,
          "steel kg", round(w.mass * 7.85e-6, 3), flush=True)
    for f in w.faces:
        if abs(f.center.z + 90) < .001:
            f.name = 'base'
        if abs(f.center.y - 507) < .001 and abs(f.center.x - p.Y_SCREW) < .01:
            f.name = 'apply'
            f.maxh = 5
    mesh=ng.Mesh(OCCGeometry(w).GenerateMesh(maxh=h))
    mesh.Curve(2)
    area=ng.Integrate(1,mesh.Boundaries('apply'))
    print('area',area,'elements',mesh.ne,flush=True)
    assert abs(area-1215.796)<10
    V=ng.VectorH1(mesh,order=2,dirichlet='base')
    u,v=V.TnT()
    mu=210000/2.6
    lam=2*mu*.3/.4
    a=ng.BilinearForm(V,symmetric=True)
    a+=(2*mu*ng.InnerProduct(ng.Sym(ng.Grad(u)),ng.Sym(ng.Grad(v)))+lam*ng.div(u)*ng.div(v))*ng.dx
    a.Assemble()
    inv=a.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')
    out=[]
    for axis in (0,1,2):
        f=ng.LinearForm(V)
        f+=v[axis]/area*ng.ds('apply')
        f.Assemble()
        x=f.vec.CreateVector()
        x.data=inv*f.vec
        out.append(round(1e6*ng.InnerProduct(x,f.vec),4))
    print('microns/kN xyz',out,flush=True)


if __name__ == "__main__":
    ng.SetNumThreads(2)
    with ng.TaskManager():
        for h in (34, 21):
            for design in (ms.PRE_PAD, ms.DESIGN):
                trial(design, h)
