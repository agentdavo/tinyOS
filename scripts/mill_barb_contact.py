# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check the nominal tooth contacts on a contour-fitted plane stress mesh."""
import csv
import numpy as np
import ngsolve as ng
from netgen.geom2d import SplineGeometry
from mill_barb import OUT, T, coupon

def check(h,catch):
    # Both jaws under equal and opposite loads, backed on the left.
    path=coupon(catch)
    geo=SplineGeometry()
    nodes=[geo.AppendPoint(float(x),float(z)) for x,z in path]
    n=4 if catch else 3
    for i,(x,z) in enumerate(path):
        j=(i+1)%len(path)
        x1,z1=path[j]
        name='free'
        if x==x1==-112.25:name='fixed'
        if z==z1 and z in (-11.5,-12.35):name=f'b{3 if z==-12.35 else int(x//4)}'
        if z==z1 and z in (11.5,12.35):
            n-=1
            name=f't{n}'
        geo.Append(['line',nodes[i],nodes[j]],bc=name)
    assert n==0
    mesh=ng.Mesh(geo.GenerateMesh(maxh=h))
    V=ng.VectorH1(mesh,order=2,dirichlet='fixed')
    u,v=V.TnT()
    eps=lambda w:ng.Sym(ng.Grad(w))
    def stress(w):
        e=eps(w)
        return 210000/1.3*(e+.3/.7*ng.Trace(e)*ng.Id(2))
    a=ng.BilinearForm(V,symmetric=True)
    a+=T*ng.InnerProduct(stress(u),eps(v))*ng.dx
    a.Assemble()
    inv=a.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')
    forces=[]
    for i,width in enumerate([.4,.4,.4]+([.8] if catch else [])):
        f=ng.LinearForm(V)
        f+=-v[1]/width*ng.ds(f't{i}')
        f+=v[1]/width*ng.ds(f'b{i}')
        f.Assemble()
        forces.append(f)
    for i,d in ([(0,.5),(3,1.35)] if catch else [(0,.5),(2,.5)]):
        g=ng.GridFunction(V)
        g.vec.data=inv*forces[i].vec
        p=2*d/ng.InnerProduct(g.vec,forces[i].vec)
        g.vec.data=p*g.vec
        disp=.5*np.array([ng.InnerProduct(g.vec,f.vec) for f in forces])
        # One active tooth is admissible if the other two have lifted from the wall.
        assert abs(disp[i]-d)<1e-6
        if i==0:assert min(disp[:3])>=.5-1e-6
        s=stress(g)
        vm=ng.sqrt(s[0,0]**2+s[1,1]**2-s[0,0]*s[1,1]+3*s[0,1]**2)
        pts=[]
        for x0,z0,r,start,end in [(-91.25,68,4.15,0,180),(-76.75,68,4.15,0,180),
                                   (-65,26.25,15.9,180,270),(-65,26.25,22.1,180,270)]:
            for t in np.deg2rad(np.linspace(start,end,121)):
                pts.append((x0+r*np.cos(t),z0+r*np.sin(t)))
        for z in np.linspace(26.25,68,150):
            pts.extend([(-87.1,z),(-80.9,z)])
        peak=max(float(vm(mesh(x,z))) for x,z in pts)
        ux,uz=g(mesh(14.26,12.34)) if catch else (0,0)
        row=[802 if catch else 801,h,'seated' if i==0 else 'entry',p,peak,*disp]
        row+= [14.25+ux-T,12.35+uz-11] if catch else ['','','']
        print(' '.join(f'{x:.4f}' if not isinstance(x,str) else x for x in row),flush=True)
        yield row

if __name__=='__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    with (OUT/'contact.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['coupon','pitch mm','condition','normal N','sampled flexure MPa',
                    'tooth 1 mm','tooth 2 mm','tooth 3 mm','catch mm','axial gap mm','radial overlap mm'])
        for h in (1.5,.8):
            for catch in (False,True):w.writerows(check(h,catch))
