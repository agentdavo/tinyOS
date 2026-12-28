# SPDX-License-Identifier: MIT OR Apache-2.0
"""Quadratic 3-D compliance matrix and principal tensile stress, MPa, N, mm."""
from c42_shape import *
import ngsolve as n
import numpy as np

n.SetNumThreads(1)
def model(trial,h,rad=.83):
    solid=jaw(trial,rad)
    for f in solid.faces:
        x,y,z=f.center
        if abs(y)>.01:continue
        if abs(x-px)<.02 and abs(z-pz)<.02:f.name='pin'
        if abs(x-4.029)<.05 and abs(z-trial)<.01:f.name='cam'
        if abs(x-9.43)<.05 and abs(z-19.192)<.01:f.name='tool'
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
    print('mesh',trial,h,m.ne,'spin',sp,flush=True)
    for side,direction in [('cam',0),('cam',2),('tool',0),('tool',2),('ret',0),('spin',0)]:
        rhs=n.LinearForm(V)
        if side=='spin':
            rhs+=a*n.InnerProduct(n.CF((x,y,0)),v)*n.dx
        else:
            area=n.Integrate(n.CF(1),m,definedon=m.Boundaries(side))
            assert area>1,(side,area)
            rhs+=v[direction]/area*n.ds(side)
        rhs.Assemble()
        sol=n.GridFunction(V)
        sol.vec.data=inv*rhs.vec
        basis.append(sol)
        loads.append(rhs)
        disp.append(sol(pts))
    C=np.array([[n.InnerProduct(b.vec,f.vec) for b in basis] for f in loads])
    assert np.allclose(C,C.T)
    S=np.stack([sig(b)(pts).reshape(-1,9)[:,[0,4,8,1,2,5]] for b in basis])
    F=np.array([2600.,530.,-3100.,-2500.,-12.,0.])
    t=np.einsum('inj,i->nj',S,F)
    stress=np.linalg.eigvalsh(t[:,[0,3,4,3,1,5,4,5,2]].reshape(-1,3,3))[:,-1]
    j=np.argmax(stress)
    print('reference',stress[j],X[j],Y[j],Z[j],C[:4]@F,flush=True)
    np.savez(out/f'jaw{trial:g}_{rad:g}_{h:g}.npz',arm=arm,C=C,S=S.astype('f'),coords=np.array([X,Y,Z]),sp=sp,h=h)
if __name__=='__main__':
    for station in [14,15,16,17,18,19]:
        model(station,.94)

