# SPDX-License-Identifier: MIT OR Apache-2.0
"""Quadratic 3-D compliance matrix and principal tensile stress, MPa, N, mm."""
from c42_shape import *
import ngsolve as n
from c42_contact import patch
from c42_stress import regions
import numpy as np

n.SetNumThreads(1)
def model(trial,h,rad=.83):
    solid=jaw(trial,rad)
    for f in solid.faces:
        x,y,z=f.center
        if abs(y)>.01:continue
        if abs(x-px)<.02 and abs(z-pz)<.02:f.name='pin'
        if abs(x-4.029)<.05 and abs(z-trial)<.01:f.name='cam'
        if 8.9<x<9.6 and 18<z<19.55:f.name='tool';f.maxh=h/4
        if abs(x-10.4)<.15 and abs(z-27.9)<.01:f.name='ret'
    m=n.Mesh(o.OCCGeometry(solid).GenerateMesh(maxh=h,curvaturesafety=1.2)).Curve(2)
    V=n.VectorH1(m,order=2,dirichlet='pin')
    u,v=V.TnT()
    E,nu=p.d.E,p.d.nu
    def sig(u):
        e=n.Sym(n.Grad(u))
        return E/(1+nu)*(e+nu/(1-2*nu)*n.Trace(e)*n.Id(3))
    K=n.BilinearForm(V,symmetric=True)
    K+=n.InnerProduct(sig(u),n.Sym(n.Grad(v)))*n.dx
    K.Assemble()
    inv=K.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')
    x,y,z=n.x,n.y,n.z
    a=p.d.rho*(p.rpm*pi/30)**2
    sp=n.Integrate(a*x,m)
    arm=n.Integrate(a*x*(pz-z),m)/sp
    pts=m.MapToAllElements(n.IntegrationRule(n.ET.TET,2),n.VOL)
    X,Y,Z=n.CF((x,y,z))(pts).T
    r=np.hypot(X,Y)
    basis=[];loads=[];disp=[]
    masks=regions({'coords':np.array([X,Y,Z])},trial)
    data=[dict(np.load(out/(name+'.npz'))) for name in ['fine','tight']]
    for case,(i,j) in enumerate([(19301,0),(18554,1),(15780,4),(2043,5),(8647,5),(7642,2),(11847,5),(20743,2),(19301,0),(15780,4)]):
        d=data[int(case>=8)]
        fy,fs,Q,_=patch(d,i,j,c=.032,n=48,field=True)
        beta=np.deg2rad(d['b'][i,j])
        rc=d['fx'][i,j]
        arc=rc*n.atan2(y,x)
        g=(z-jz)*cos(beta)-(n.sqrt(x*x+y*y)-jx)*sin(beta)
        q=np.pad(Q,1)
        dx=fy[1]-fy[0];dy=fs[1]-fs[0]
        w=n.VoxelCoefficient((float(fy[0]-dx),float(fs[0]-dy),0.),(float(fy[-1]+dx),float(fs[-1]+dy),1.),
            np.stack([q,q]),True,n.CF((arc,g,0.)))
        rhs=n.LinearForm(V)
        F=d['F'][i,j]
        for side,direction,factor in [('cam',0,F[0]),('cam',2,F[1]),('tool',0,F[2]),('tool',2,F[3]),('ret',0,-12)]:
            tr=w if side=='tool' else n.CF(1.)
            area=n.Integrate(tr,m,definedon=m.Boundaries(side),order=8)
            assert area>1,(side,area)
            if side=='tool':normal=area
            rhs+=factor*tr*v[direction]/area*n.ds(side,bonus_intorder=6)
        rhs+=F[5]*a*n.InnerProduct(n.CF((x,y,0)),v)*n.dx
        rhs.Assemble()
        sol=n.GridFunction(V)
        sol.vec.data=inv*rhs.vec
        stress=np.linalg.eigvalsh(sig(sol)(pts).reshape(-1,3,3))[:,-1]
        k=np.argmax(stress)
        print(h,m.ne,i,j+1,Q.max(),normal/d['normal'][i,j],*[stress[keep].max() for keep in masks.values()],X[k],Y[k],Z[k],5 if case>=8 else 10,sep=',',flush=True)
if __name__=='__main__':
    print('h,tets,row,jaw,peak,normal_ratio,outside,neck,rear,inner,toe,lip,pin,all,x,y,z,own_um')
    for h in [.76,.52]:model(14.5,h)





