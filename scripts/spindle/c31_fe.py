# SPDX-License-Identifier: MIT OR Apache-2.0
"""Quadratic 3-D compliance matrix and principal tensile stress, MPa, N, mm."""
from c31_shape import *
import ngsolve as n
import numpy as np
import json,sys
n.SetNumThreads(1)
def model(trial,h,dump=False):
    solid=jaw(trial)
    for f in solid.faces:
        x,y,z=f.center
        if abs(y)>.01:continue
        if abs(x-8.5)<.02 and abs(z-28)<.02:f.name='pin'
        if abs(x-4.21)<.05 and abs(z-14.075)<.01:f.name='cam'
        if abs(x-7.82)<.06 and abs(z-14.756)<.01:f.name='tool'
        if abs(x-8.8)<.15 and abs(z-21.2)<.01:f.name='ret'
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
    norm=dict(compliance=C[:4,:4].tolist(),spin=sp,trial=trial,h=h)
    for speed in (0,1):
        P=p.forces(.06,4000,sp*speed)
        F=np.array([*P['cam'],*P['tool'],-12.,speed])
        s=n.GridFunction(V)
        for f,b in zip(F,basis):s.vec.data+=float(f)*b.vec
        T=sig(s)(pts).reshape(-1,3,3)
        stress=np.linalg.eigvalsh(T)[:,-1]
        d=np.linalg.norm(s(pts),axis=1)*1000
        regions={'all':r>0,'front':(Z>14.88)&(Z<16.1)&(r>7),'rear':(Z>17.8)&(Z<20.12)&(r>7),
                 'pin':Z>25,'lip':(Z<14.88)&(r>7)}
        for name,mask in regions.items():
            j=np.where(mask,stress,-np.inf).argmax()
            print(name,'S1, x,y,z,r',np.round([stress[j],X[j],Y[j],Z[j],r[j]],2))
        print('u max um',round(max(d),3),'P N',-F[3],'compliance um/N',1000*F[:4]@C[:4,:4]@F[:4]/F[3]**2,flush=True)
        if dump and speed:
            # Save strain response only at runtime for the six-load-case envelope.
            S=np.stack([sig(b)(pts).reshape(-1,9)[:,[0,4,8,1,2,5]] for b in basis])
            np.savez(out/'influence.npz',S=S,D=np.array(disp),coords=np.array([X,Y,Z]))
            (out/'compliance.json').write_text(json.dumps(norm,indent=2))
if __name__=='__main__':
    for i in (0,1,2):model(i,.7)
    model(2,.48,True)
