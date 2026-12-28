# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent 3D jaw check on the trimmed OCCT solid. Quadratic displacement, N mm."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from front_cad import segment,p
import netgen.occ as occ
import ngsolve as n
import numpy as np
import math
n.SetNumThreads(1)

def model(h):
    solid=segment()
    for face in solid.faces:
        x,y,z=face.center
        for name,a,b in [('pin',8.5,28),('cam',4.223,14.074),('tool',7.83,14.756),('ret',8.758,21.2)]:
            if abs(x-a)<.02 and abs(z-b)<.02:face.name=name
    mesh=n.Mesh(occ.OCCGeometry(solid).GenerateMesh(maxh=h,curvaturesafety=1.2)).Curve(2)
    V=n.VectorH1(mesh,order=2,dirichlet='pin')
    print('3D jaw',h,mesh.ne,V.ndof,flush=True)
    u,v=V.TnT()
    E,nu=p.d.E,p.d.nu
    def eps(w):return n.Sym(n.Grad(w))
    def sig(w):
        return E/(1+nu)*(eps(w)+nu/(1-2*nu)*n.Trace(eps(w))*n.Id(3))
    K=n.BilinearForm(V,symmetric=True)
    K+=n.InnerProduct(sig(u),eps(v))*n.dx
    K.Assemble()
    inv=K.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')
    x,y,z=n.x,n.y,n.z
    a=p.d.rho*(p.rpm*math.pi/30)**2
    spin=n.Integrate(a*x,mesh)
    cz=n.Integrate(a*x*z,mesh)/spin
    print('centroid z, spin N',cz,spin)
    for factor,speed in [(1,0),(1.25,1)]:
        P=p.forces(.06,p.new,spin*speed,cz)
        rhs=n.LinearForm(V)
        for label in ('tool','cam','ret'):
            F,Z=P[label]
            patch=mesh.Boundaries(label)
            area=n.Integrate(n.CF(1),mesh,definedon=patch)
            assert area>1.7
            if label!='ret':print(label,round(area,3),round(factor*math.hypot(F,Z)/area,2))
            rhs+=factor/area*n.InnerProduct(n.CF((F,0,Z)),v)*n.ds(label)
        rhs+=speed*a*n.InnerProduct(n.CF((x,y,0)),v)*n.dx
        rhs.Assemble()
        sol=n.GridFunction(V)
        sol.vec.data=inv*rhs.vec
        S=sig(sol)
        dev=S-n.Trace(S)/3*n.Id(3)
        von=n.sqrt(1.5*n.InnerProduct(dev,dev))
        pts=mesh.MapToAllElements(n.IntegrationRule(n.ET.TET,2),n.VOL)
        arr=n.CF((x,y,z,von,n.Norm(sol)*1e3))(pts)
        X,Y,Z,Q,U=arr.T
        assert np.isfinite(arr).all()
        print('factor, rpm, global peak, xyz, root, pin neighbourhood, U um',factor,speed*p.rpm,
              round(Q.max(),2),np.round(arr[Q.argmax(),:3],3),
              round(Q[(np.hypot(X,Y)>7.02)&(Z>14.95)&(Z<15.9)].max(),2),
              round(Q[Z>25].max(),2),round(U.max(),3),flush=True)
        if h==.7 and speed: plot(arr)

def plot(arr):
    from front_step import dest
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(11,4.5))
    x,y,z,s,d=arr.T
    # Project the maximum through thickness per small bin. No smoothing.
    from scipy.stats import binned_statistic_2d
    grid,a,b,_=binned_statistic_2d(z,x,s,statistic='max',bins=(125,46))
    im=ax.pcolormesh(a,b,grid.T,cmap='inferno',vmin=0,vmax=s.max())
    ax.set_aspect('equal')
    ax.set(title='Jaw   /   Peak equivalent stress through width      •      1.25 × contact load at 15,000 rpm',
           xlabel='Distance behind spindle face (mm)',ylabel='Radial coordinate (mm)')
    fig.colorbar(im,ax=ax,label='von Mises (MPa)')
    fig.text(.12,.014,'Fixed pin bore    •    Prescribed surface tractions    •    Design study. Not released for manufacture.',size=9)
    fig.tight_layout(rect=(0,.05,1,1))
    fig.savefig(dest/'jaw_stress.png',dpi=150)
    plt.close(fig)

if __name__=='__main__':
    for h in (1,.7):model(h)
