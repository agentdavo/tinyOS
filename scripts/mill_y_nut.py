# SPDX-License-Identifier: MIT OR Apache-2.0
"""Local Y nut ear bending. Unit thrust against rigid welded faces, dimensions in mm."""
import json
import math
from pathlib import Path
import ngsolve as ng
from netgen.occ import OCCGeometry, X
import mill_structure as ms
import mill_plates as p

def ear(thickness, brace=False, side=1, rear=0, step=False):
    x,z=p.Y_SCREW,p.Y_HIGH
    end=p.Y_NUT[1]+rear
    y=end-thickness
    # Retain the Y219..231 tongue. Add material only outboard of X322.
    outline=[(296,400),(322,400),(322,337),(401,337),(401,420),(383,438),(296,438)]
    def box(l,b,h,r,e,t):
        return p.box(*((l,b,h,r,e,t) if side==1 else (-r,b,h,-l,e,t)))
    a=p.poly([(side*i,j) for i,j in outline],"y",y,thickness)
    a-=box(295,y-1,399,322,219,439)
    if step:
        a-=box(295,y-1,336,342,211,439)
    a-=p.rod("y",(side*x,z),25.2,y-1,end+1)
    for k in [60,90,120,240,270,300]:
        t=math.radians(k)
        a-=p.rod("y",(side*(x+32.5*math.cos(t)),z+32.5*math.sin(t)),3.4,y-1,end+1)
    if brace:
        # Rear return under the bottom skin. Rising edge clears the fixed bearing.
        a+=p.poly([(231,356),(231,438),(307,438),(307,422),(246,356)],"x",324 if side==1 else -334,10)
    return a.UnifySameDomain()

def solve(t,brace,h,rear=0,step=False):
    a=ear(t,brace,rear=rear,step=step)
    # Model only the supported parts of the top face. The front plate extends
    # to X380 over Y205..230. The bottom skin extends to X360 behind it.
    a.faces[X<296.001].name="fixed"
    for f in a.faces:
        if abs(f.center.z-400)<1e-5 and f.center.x<322:f.name="fixed"
        if abs(f.center.z-438)<1e-5:f.name="top"
        if abs(f.center.y-231-rear)<1e-5:f.name="rear"
    mesh=ng.Mesh(OCCGeometry(a).GenerateMesh(maxh=h))
    V=ng.VectorH1(mesh,order=2,dirichlet="fixed")
    u,v=V.TnT()
    E,nu=210000.,.3
    eps=lambda w:ng.Sym(ng.Grad(w))
    K=ng.BilinearForm(V,symmetric=True)
    K+=(E/(1+nu)*ng.InnerProduct(eps(u),eps(v))+E*nu/((1+nu)*(1-2*nu))*ng.div(u)*ng.div(v))*ng.dx
    support=ng.IfPos(ng.y-205,ng.IfPos(230-ng.y,ng.IfPos(380-ng.x,1,0),ng.IfPos(360-ng.x,1,0)),0)
    K+=1e7*support*ng.InnerProduct(u,v)*ng.ds("top")
    K.Assemble()
    inv=K.mat.Inverse(V.FreeDofs(),inverse="sparsecholesky")
    patch=ng.IfPos(961-(ng.x-369)**2,ng.IfPos(1600-(ng.x-369)**2-(ng.z-378)**2,1.,0.),0.)
    area=ng.Integrate(patch*ng.ds("rear"),mesh)
    assert 2000<area<3200,area
    load=ng.LinearForm(V)
    load+=patch*v[1]/area*ng.ds("rear")
    load.Assemble()
    sol=ng.GridFunction(V)
    sol.vec.data=inv*load.vec
    c=ng.InnerProduct(load.vec,sol.vec)*1e6
    drive=ms.screw_stiffness(32,"y",10-rear)
    return dict(t=t,rear=rear,step=step,brace=brace,h=h,kg=a.mass*p.STEEL,area=area,um_per_kN=c,
                screw=drive,series=1/(1/drive+c/1000),dofs=V.ndof)

if __name__=="__main__":
    ng.SetNumThreads(3)
    rows=[]
    with ng.TaskManager():
        for h in (9,6):
            for t,rear,step in [(26,6,False),(30,10,False),(26,0,True),(30,6,True)]:
                row=solve(t,False,h,rear,step)
                rows.append(row)
                print(row,flush=True)
        Path("build/y_trials.json").write_text(json.dumps(rows,indent=2))
        rows=[]
        for h in (9,6):
            for t,brace in [(20,False),(26,False),(30,False),(20,True),(26,True)]:
                row=solve(t,brace,h)
                print(row,flush=True)
                rows.append(row)
    Path("build/y_nut.json").write_text(json.dumps(rows,indent=2))
