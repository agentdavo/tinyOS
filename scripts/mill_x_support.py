# SPDX-License-Identifier: MIT OR Apache-2.0
"""Local axial flexibility of the direct X motor mount and boss, and Z bearing head."""
import json
from pathlib import Path
import ngsolve as ng
from netgen.occ import OCCGeometry
import mill_structure as ms
import mill_plates as p
import mill_nine as n


def station(kind,rev):
    shop=p.Shop(joints=True)
    if kind=="z":
        # Same three pilot holes for both runs. Only the rib relief changes.
        p.carriage(shop,ms.DESIGN)
        head=next(q.solid for q in shop.pieces if q.name=="Head for the Z bearing")
        top=p.Z_THREAD[1]+p.SEAT["z"]
        if not rev:
            head+=p.rod("z",(0,p.Z_SCREW),16,986,top)-p.rod("z",(0,p.Z_SCREW),11,985,top+1)
        # Include a short section of the actual 30 mm saddle web.
        head+=p.box(-100,124,976,100,154,986)
        return head.UnifySameDomain(),976,top
    if kind=="motor":
        n.bridge(shop,ms.DESIGN if rev=='pair' else dict(ms.DEEP,feed_v2=rev))
        mount=next(q for q in shop.pieces if q.name=='Mount of the X motor')
        # Same ideal fixed rear land in both versions. Restrict the
        # load to the annular bearing shoulder.
        return mount.solid,237,120 if rev=='pair' else 162
    if isinstance(rev,int) and not isinstance(rev,bool):
        n.x_holder(shop,rev,12,True,"pair")
        return p.welded(shop.pieces,"carriage"),154,n.PAIR_FACE
    if rev=="access":
        n.x_holder(shop,n.ACCESS_BOSS,12,True,True)
        return p.welded(shop.pieces,"carriage"),154,n.ACCESS_FACE
    if rev=="dik":
        n.x_holder(shop,n.DIK_BOSS,12,True)
        return p.welded(shop.pieces,"carriage"),154,n.DIK_FACE
    n.x_holder(shop,28 if rev else 20,12 if rev else 8)
    return p.welded(shop.pieces,"carriage"),154,-54


def axial(kind,rev,h):
    s,base,face=station(kind,rev)
    assert len(s.solids)==1
    for f in s.faces:
        if abs((f.center.z if kind=='z' else f.center.y)-base)<1e-5:
            f.name='base'
        if abs((f.center.z if kind=='z' else f.center.x)-face)<1e-5:
            f.name='load'
            f.maxh=3
    mesh=ng.Mesh(OCCGeometry(s).GenerateMesh(maxh=h,grading=.45))
    mesh.Curve(2)
    V=ng.VectorH1(mesh,order=2,dirichlet="base")
    u,v=V.TnT()
    a=ng.BilinearForm(V,symmetric=True)
    a+=(2*(210000/2.6)*ng.InnerProduct(ng.Sym(ng.Grad(u)),ng.Sym(ng.Grad(v)))+
        (210000*.3/1.3/.4)*ng.div(u)*ng.div(v))*ng.dx
    a.Assemble()
    ds=ng.ds('load')
    mask=ng.CF(1)
    if kind=='nut':
        r,w=(38,29.5) if (rev in ("dik","access") or type(rev) is int) else (40,31)
        mask=ng.IfPos(r**2-(ng.y-204)**2-(ng.z-546)**2,ng.IfPos(w**2-(ng.y-204)**2,1,0),0)
    # Match thrust and zero first moments despite clipping and hole asymmetry.
    import numpy as np
    basis=[ng.CF(1),ng.y-204,ng.z-546]
    if kind=='z':
        basis=[ng.CF(1),ng.x,ng.y-p.Z_SCREW]
        r2=ng.x**2+(ng.y-p.Z_SCREW)**2
        mask=ng.IfPos(30**2-r2,ng.IfPos(r2-17.5**2,1,0),0)
    moments=np.array([[ng.Integrate(i*j*mask*ds,mesh) for i in basis] for j in basis])
    if kind=="motor":
        assert abs(moments[0,0]-np.pi*(26**2-(19 if rev else 17)**2))<10,moments
    else:
        assert 1050<moments[0,0]<2500,moments
    coeff=np.linalg.solve(moments,[1,0,0])
    assert coeff[0]>40*(abs(coeff[1])+abs(coeff[2]))
    f=ng.LinearForm(V)
    f+=v[2 if kind=='z' else 0]*sum(float(k)*b for k,b in zip(coeff,basis))*mask*ds
    f.Assemble()
    x=f.vec.CreateVector()
    x.data=a.mat.Inverse(V.FreeDofs(),inverse="sparsecholesky")*f.vec
    um=float(ng.InnerProduct(x,f.vec))*1e6
    assert um>0
    return dict(kind=kind,revised=rev,h=h,um=um,kg=s.mass*p.STEEL)


if __name__=='__main__':
    Path('build').mkdir(exist_ok=True)
    ng.SetNumThreads(4)
    rows=[]
    with ng.TaskManager():
        for kind in ('z','nut','motor'):
            for h in (10,6):
                for rev in ((False,True,'dik','access',40,46,50) if kind=='nut' else (False,True,'pair') if kind=='motor' else (False,True)):
                    row=axial(kind,rev,h)
                    print(row,flush=True)
                    rows.append(row)
    Path('build/x_support.json').write_text(json.dumps(rows,indent=2))
