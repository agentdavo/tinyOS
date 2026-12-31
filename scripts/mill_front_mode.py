# SPDX-License-Identifier: MIT OR Apache-2.0
"""Front wall between inner skins. Welded root and sides, free top."""
import csv
import math
from pathlib import Path
import ngsolve as ng
from netgen.occ import OCCGeometry
import mill_plates as p
import mill_stock_bed as stock

def check(width,h):
    t=12.7
    top=stock.TOP+(-317.3+66)*math.tan(p.SLOPE)
    front=p.box(-244,-330,-587.3,244,-317.3,top)
    for x in [-68,68]:
        front-=p.rod('y',(x,-505),50,-340,-300)
    if width:
        front+=p.box(-244,-317.3,top-t,244,-317.3+width,top)
    for face in front.faces:
        x,y,z=face.center
        if abs(abs(x)-244)<.001 or abs(z+587.3)<.001:face.name='support'
        elif abs(y+330)<.001:face.name='face'
    mesh=ng.Mesh(OCCGeometry(front).GenerateMesh(maxh=h))
    V=ng.VectorH1(mesh,order=2,dirichlet='support')
    u,v=V.TnT()
    a=ng.BilinearForm(V,symmetric=True)
    G=210000/2.6
    a+=(2*G*ng.InnerProduct(ng.Sym(ng.Grad(u)),ng.Sym(ng.Grad(v)))+1.5*G*ng.div(u)*ng.div(v))*ng.dx
    m=ng.BilinearForm(V,symmetric=True)
    m+=7.85e-9*u*v*ng.dx
    a.Assemble()
    m.Assemble()
    inv=a.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')
    vals,U=ng.solvers.PINVIT(a.mat,m.mat,inv,num=4,maxit=22,printrates=False)
    hz=[math.sqrt(k)/(2*math.pi) for k in vals]
    # Distributed over a 60 x 25 mm characteristic patch on the top edge.
    w=ng.exp(-((ng.x/30)**2+((top-ng.z)/25)**2))
    f=ng.LinearForm(V)
    f+=w*v[1]*ng.ds('face')
    f.Assemble()
    area=ng.Integrate(w*ng.ds('face'),mesh)
    um=1e6*ng.InnerProduct(f.vec,inv*f.vec)/area**2
    row=[width,h,V.ndof,round(front.mass*7.85e-6,3),round(um,3),*[round(k,1) for k in hz[:3]]]
    print(row,flush=True)
    return row

if __name__=='__main__':
    ng.SetNumThreads(3)
    out=Path('build/snap-bed')
    out.mkdir(exist_ok=True,parents=True)
    with ng.TaskManager(),(out/'front.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['return mm','mesh mm','DOF','panel kg','normal um per kN','Hz 1','Hz 2','Hz 3'])
        for h in [26,17]:
            for width in [0,30,40]:
                w.writerow(check(width,h))
                f.flush()
