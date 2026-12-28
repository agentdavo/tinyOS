# SPDX-License-Identifier: MIT OR Apache-2.0
"""Meridian CST numerical mesh only. Trial dimensions mm, N, MPa. No CAD dependencies."""
from pathlib import Path
import numpy as np
from scipy.spatial import Delaunay,cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from matplotlib.path import Path as Poly
out=Path(__file__).resolve().parents[2]/'build/spindle/4a1'
out.mkdir(exist_ok=True,parents=True)
px,pz=11.65,36.5
E,nu=210000.,.3
t=np.arange(6)*np.pi/3;U=np.stack([np.cos(t),np.sin(t)],1)
a=np.deg2rad(7);eta=np.deg2rad(40)
n0=np.array([np.cos(eta),np.sin(eta)])
t0=np.array([-np.sin(eta),np.cos(eta)])
r0=.835
O=np.array([9,18.5])+(1-r0)*np.array([np.cos(np.deg2rad(44)),np.sin(np.deg2rad(44))])
span=.93;arm=1.30;rs=arm+span
S=O-span*n0
kt=E*np.pi*2.6**2/4/74
# Front profile is an equivalent variable-width stress section. No manufacture definition.
def model(style='rock',zc=19.,xc=4.35,h=.12):
    pts=[]; group={}
    def edge(x,y,tag=''):
        count=max(2,int(np.ceil(np.linalg.norm(np.subtract(y,x))/h)))
        if tag:group[tag]=np.arange(len(pts),len(pts)+count+1)
        pts.extend(np.linspace(x,y,count+1)[:-1])
    def line(*seq):
        for x,y in zip(seq,seq[1:]):edge(x,y)
    def arc(C,R,p,q,tag=''):
        count=max(5,int(np.ceil(R*abs(q-p)/h)))
        if tag:group[tag]=np.arange(len(pts),len(pts)+count+1)
        w=np.linspace(p,q,count+1)[:-1]
        pts.extend(C+R*np.stack([np.cos(w),np.sin(w)],1))
    da=.90/rs
    if style=='rock':
        def point(v):return S+rs*(n0*(1-np.cos(v))+t0*np.sin(v))
        s1,s2=point(-da),point(da);theta=eta-da
    else:
        s1,s2=S-.90*t0,S+.90*t0;theta=eta
    c1=(xc+.55*np.tan(a),zc-.55);c2=(xc-.55*np.tan(a),zc+.55)
    line(c1,(4.88,17.18),(8.46,17.18),s1)
    if style=='rock':arc(S+rs*n0,rs,np.pi+eta+da,np.pi+eta-da,'seat')
    else:edge(s1,s2,'seat')
    fr=.82
    cen=s2+fr*np.array([np.cos(theta),np.sin(theta)])
    arc(cen,fr,np.pi+theta,np.pi)
    neck=cen[0]-fr
    edge((neck,cen[1]),(neck,23.55))
    arc(np.array([neck+2.65,23.55]),2.65,np.pi,np.pi/2)
    line((neck+2.65,26.2),(11.1,26.2),(11.1,27),(10.7,27.4))
    edge((10.7,27.4),(10.7,28.4),'band')
    line((10.7,28.4),(11.1,28.8),(11.1,30.2),(14.65,33.8),(14.65,39.6),
         (8.35,39.6),(8.35,33.7),(3.89,24),(3.89,21),c2)
    edge(c2,c1,'cam')
    group['cam'][-1]=0
    wall=Poly(np.array(pts))
    start=len(pts)
    arc(np.array([px,pz]),1.91,0,2*np.pi)
    pin=np.arange(start,len(pts))
    def inside(q):return wall.contains_points(q)&(np.linalg.norm(q-[px,pz],axis=1)>1.91-1e-8)
    x,z=np.mgrid[3.89:14.66:h,17.18:39.61:h]
    x[:,::2]+=h*.5
    allp=np.stack([x.ravel(),z.ravel()],1)
    qp=allp[inside(allp)]
    X=np.vstack([pts,qp[cKDTree(pts).query(qp)[0]>.64*h]])
    I=Delaunay(X).simplices
    I=I[inside(X[I].mean(1))]
    x,z=X[I].transpose(2,0,1)
    A=.5*((x[:,1]-x[:,0])*(z[:,2]-z[:,0])-(x[:,2]-x[:,0])*(z[:,1]-z[:,0]))
    I,x,z,A=[m[A>1.e-10] for m in (I,x,z,A)]
    assert min(A)>1.e-10 and len(np.unique(I))==len(X)
    def diff(a):return (np.roll(a,-1,1)-np.roll(a,1,1))/(2*A[:,None])
    B=np.zeros((len(I),3,6))
    B[:,0,::2]=B[:,2,1::2]=diff(z)
    B[:,1,1::2]=B[:,2,::2]=-diff(x)
    # Plane stress for structural section only. Contact is a separate elastic half-space solution.
    D=E/(1-nu**2)*np.array([[1,nu,0],[nu,1,0],[0,0,(1-nu)/2]])
    coord=X[I].mean(1)
    xx,zz=coord.T
    width=np.minimum(np.clip(8.6-(zz-26.4)*.5,6.24,8.6),2*.574*(xx-1.6))
    V=width*A
    K=(B.transpose(0,2,1)@D@B)*V[:,None,None]
    dof=(I[:,:,None]*2+np.arange(2)).reshape(-1,6)
    ids=np.broadcast_to(dof[:,None,:],K.shape)
    neq=len(X)*2
    K=coo_matrix((K.ravel(),(ids.transpose(0,2,1).ravel(),ids.ravel())),shape=(neq,neq)).tocsc()
    F=np.zeros((neq,7))
    for tag,start in [('cam',0),('seat',2),('band',5)]:
        i=group[tag];x,z=X[i].T
        w=np.sin(np.linspace(0,np.pi,len(i)))**2
        if tag=='seat' and style=='rib':
            y=(X[i]-S)@t0;w=np.exp(-((abs(y)-.60)/.18)**4)
        w=w/w.sum()
        F[2*i,start]=w
        if tag=='band':continue
        F[2*i+1,start+1]=w
        if tag=='seat':
            cx=w@x;cz=w@z
            j=w@((x-cx)**2+(z-cz)**2)
            F[2*i,4]=-(z-cz)*w/j
            F[2*i+1,4]=(x-cx)*w/j
            # consistent rotation mode and displacements at nominal seat centre
            F[:,2]+=(cz-S[1])*F[:,4]
            F[:,3]+=(S[0]-cx)*F[:,4]
    sp=7.85e-9*(500*np.pi)**2*xx*V
    for k in range(3):np.add.at(F[:,6],2*I[:,k],sp/3)
    free=np.ones(neq,bool);free[pin*2]=False;free[pin*2+1]=False
    u=np.zeros_like(F)
    u[free]=splu(K[free,:][:,free]).solve(F[free])
    C=F.T@u
    assert np.allclose(C,C.T) and np.linalg.eigvalsh(C)[0]>0
    print(style,zc,xc,h,len(I),'neck',neck,'spin',sp.sum(),'V',V.sum(),flush=True)
    return dict(C=C,coord=coord,sigma=D@B@u[dof],spin=sp.sum(),armW=sp@(pz-zz)/sp.sum(),neck=neck,zc=zc,xc=xc,h=h)
if __name__=='__main__':
    for key in ('rock','rib'):
        for name,z,x,h in [('old',18,4.1,.12),('new',19,4.35,.12),('fine',19,4.35,.073)]:
            np.savez(out/f'{key}_{name}.npz',**model(key,z,x,h))


