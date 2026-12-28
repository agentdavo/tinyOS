# SPDX-License-Identifier: MIT OR Apache-2.0
"""Condensation of the unmodified 4a.2 jaw on a work-conjugate surface basis. N and mm."""
from c42_shape import *
import ngsolve as n
from c42_contact import patch
from c42_stress import regions
import numpy as np

n.SetNumThreads(1)
from c42_contact import width
import scipy.sparse as sp
import matplotlib.tri as tri
from scipy.interpolate import BSpline
from time import perf_counter
out=out.parent/'4a3'
out.mkdir(exist_ok=True)
top=np.arccos((8.16+.82-jx)/(.82+.83))
lo=-.12
def spl(x,k):
    knots=np.r_[np.zeros(3),np.linspace(0,1,k-2),np.ones(3)]
    return sp.csr_matrix(BSpline.design_matrix(np.clip(x,0,1),knots,3))
def atlas(x,y,z):
    R=np.hypot(x,y)
    return (np.arctan2(z-jz,R-jx)-lo)/(top-lo),np.arctan2(y,x)/np.arcsin(width(R)/(2*R))
def make(h,trial=14.5,rad=.83,local=None):
    solid=jaw(trial,rad)
    for f in solid.faces:
        x,y,z=f.center
        if abs(y)>.01:continue
        if abs(x-px)<.02 and abs(z-pz)<.02:f.name='pin'
        if abs(x-4.029)<.05 and abs(z-trial)<.01:f.name='cam'
        if 8.9<x<9.6 and 18<z<19.55:f.name='tool';f.maxh=h/4 if local is None else local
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
    loads=[]
    for side,direction in [('cam',0),('cam',2),('ret',0),('spin',0)]:
        rhs=n.LinearForm(V)
        if side=='spin':
            rhs+=a*n.InnerProduct(n.CF((x,y,0)),v)*n.dx
        else:
            area=n.Integrate(n.CF(1),m,definedon=m.Boundaries(side))
            rhs+=v[direction]/area*n.ds(side)
        rhs.Assemble()
        loads.append(rhs.vec.FV().NumPy().copy())
    return m,V,inv,sig,sp.csr_matrix(np.array(loads).T)

def surface(m,V):
    els=[e for e in m.Elements(n.BND) if e.mat=='tool']
    ix=np.array([V.GetDofNrs(e)[:6] for e in els])
    vertices,idx=np.unique(ix[:,:3],return_inverse=True)
    points=np.array([tuple(m[n.NodeId(n.VERTEX,int(v))].point) for v in vertices])
    g,u=atlas(*points.T)
    triangles=idx.reshape(-1,3)
    T=tri.Triangulation(g,u,triangles.copy())
    # TriFinder can reorder vertices. Keep original element ordering for the basis.
    finder=T.get_trifinder()
    b0=np.array([.18,.31,.51])
    check=np.array([np.array(V.components[0].GetFE(e).CalcShape(*b0[:2])) for e in els])
    assert np.allclose(check[:,:3],b0)
    pairs=np.array([[0,1],[0,2],[1,2]])
    want=-.5*b0[pairs[:,0]]*b0[pairs[:,1]]
    perm=np.argmin(abs(check[:,3:,None]-want),axis=2)
    assert np.allclose(check[:,3:],want[perm])
    def sample(a,b):
        ii=finder(a,b)
        if np.any(ii<0):
            assert np.mean(ii<0)<.01,np.mean(ii<0)
            ii=np.where(ii<0,finder(np.clip(a,.0001,.999),np.clip(b,-.998,.998)),ii)
        assert ii.min()>=0
        v=triangles[ii]
        bar=np.linalg.solve(np.stack([g[v],u[v],np.ones_like(g[v])],1),
                            np.stack([a,b,np.ones_like(a)],1)[:,:,None])[:,:,0]
        ed=-.5*bar[:,pairs[:,0]]*bar[:,pairs[:,1]]
        basis=np.c_[bar,np.take_along_axis(ed,perm[ii],axis=1)]
        return sp.csr_matrix((basis.ravel(),ix[ii].ravel(),np.arange(0,6*len(ii)+1,6)),shape=(len(ii),V.ndof//3))
    return sample

def basis(m,V,k,l,radial=True):
    # Integrate displacement against cubic spline pressure functions on the physical face.
    a=(np.arange(k*7)+.5)/(k*7);b=2*(np.arange(l*7)+.5)/(l*7)-1
    S=sp.kron(spl(a,k),spl((b+1)/2,l),format='csr')
    aa,bb=np.meshgrid(a,b,indexing='ij')
    R=jx+.83*np.cos(lo+aa.ravel()*(top-lo))
    half=np.arcsin(width(R)/(2*R))
    az=bb.ravel()*half
    weight=.83*(top-lo)*R*half*2/len(az)
    M=surface(m,V)(aa.ravel(),bb.ravel())
    # Galerkin projection onto the spline basis with force and displacement duals
    P=S.T@sp.diags(weight)
    G=(P@S).toarray()
    B=sp.csr_matrix(np.linalg.inv(G))
    def mapped(w):return (M.T@sp.diags(w)@P.T@B).tocsc()
    Z=mapped(np.ones_like(az))
    X=mapped(np.cos(az)) if radial else Z
    Y=mapped(np.sin(az)) if radial else Z*0
    return sp.bmat([[X,None],[Y,None],[None,Z]],format='csc')

def reduce(h,k,l,radial=True):
    start=perf_counter()
    m,V,inv,sig,base=make(h)
    print('mesh',m.ne,V.ndof,perf_counter()-start,flush=True)
    B=sp.hstack([basis(m,V,k,l,radial),base],format='csc')
    active=np.unique(B.indices)
    block=B[active].T.tocsr()
    rhs=V.CreateVector() if hasattr(V,'CreateVector') else n.GridFunction(V).vec.CreateVector()
    sol=rhs.CreateVector()
    D=np.empty((B.shape[1],)*2)
    for i in range(len(D)):
        rhs.FV().NumPy()[:]=0
        rhs.FV().NumPy()[active]=block[i].toarray().ravel()
        sol.data=inv*rhs
        D[:,i]=block@sol.FV().NumPy()[active]
        if i%100==0:print(i,len(D),perf_counter()-start,flush=True)
    print('sym',np.max(abs(D-D.T)),np.linalg.eigvalsh(D)[0],flush=True)
    assert np.allclose(D,D.T,atol=1e-11)
    np.savez(out/f'basis{h:g}_{k}_{l}_{int(radial)}.npz',D=D,h=h,k=k,l=l,radial=radial,ne=m.ne)
if __name__=='__main__':
    reduce(.76,9,24)
    reduce(.52,13,34)



