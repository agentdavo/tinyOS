# SPDX-License-Identifier: MIT OR Apache-2.0
"""Undrilled, bonded bridge comparison. Run from repository root with mesh size in mm."""
from pathlib import Path
import sys,json
import mill_structure as ms, mill_plates as p
from mill_plates import box
import mill_nine as design
out=Path("build")
out.mkdir(exist_ok=True)
shop=p.Shop()
design.bridge(shop,ms.DESIGN)
items=[(q.name,q.solid) for q in shop.pieces if q.name not in ("Nut housing","Housing screw","Fixed seat pad","Floating seat pad","Mount of the X motor","Cover of the X bearing","Housing of the left X bearing")]
form="current"
from netgen.occ import OCCGeometry
import ngsolve as ng
ng.SetNumThreads(2)
h=int(sys.argv[1]) if len(sys.argv)>1 else 16

a=items[0][1]
for n,b in items[1:]:a+=b
a=a.UnifySameDomain()
kg=a.mass*p.STEEL
print("bridge",len(a.solids),kg,flush=True)
assert len(a.solids)==1
for f in a.faces:
 x,y,z=f.center
 if abs(y-205)<1e-5:f.name='low'
 if abs(y-275)<1e-5:f.name='high'
# Fix only the two feet by adding four shallow landing patches
for s in (-1,1):
 for y in [142,344]:
  l,r=sorted((s*252,s*322))
  a+=box(l,y-79,364,r,y+79,365)
for f in a.faces:
 x,y,z=f.center
 if abs(z-364)<1e-5:f.name='fixed'
 if abs(y-205)<1e-5:f.name='low'
 if abs(y-275)<1e-5:f.name='high'
mesh=ng.Mesh(OCCGeometry(a).GenerateMesh(maxh=h,grading=.46,segmentsperedge=.55,curvaturesafety=1.1,closeedgefac=.35))
V=ng.VectorH1(mesh,order=2,dirichlet="fixed")
u,v=V.TnT()
E,nu=210000.,.3
eps=lambda w:ng.Sym(ng.Grad(w))
K=ng.BilinearForm(V,symmetric=True)
K+=(E/(1+nu)*ng.InnerProduct(eps(u),eps(v))+E*nu/((1+nu)*(1-2*nu))*ng.div(u)*ng.div(v))*ng.dx
K.Assemble()
print(h,V.ndof,flush=True)
inv=K.mat.Inverse(V.FreeDofs(),inverse="sparsecholesky")

data={'design':form,'h':h,'kg':kg,'dofs':V.ndof}
for off in [0,165]:
 for axis in [1,2]:
  L=ng.LinearForm(V)
  for name,z in [('low',459),('high',633)]:
   mask=ng.IfPos(17.5**2-(ng.z-z)**2,ng.IfPos(79**2-(ng.x-(off+112))**2,1.,ng.IfPos(79**2-(ng.x-(off-112))**2,1.,0.)),0.)
   ds=ng.ds(name,bonus_intorder=10)
   area=ng.Integrate(mask*ds,mesh)
   print(name,area,flush=True)
   assert 9800<area<12000
   weight=0.5 if axis==2 else ((633-120)/174 if z==459 else -(459-120)/174)
   L+=weight*mask*v[axis]/area*ds
  L.Assemble()
  sol=ng.GridFunction(V)
  sol.vec.data=inv*L.vec
  data[str(off)+'_YZ'[axis]]=ng.InnerProduct(L.vec,sol.vec)*1e6
print(data)
(out/('bridge-'+form+'-'+str(h)+'.json')).write_text(json.dumps(data,indent=2))
