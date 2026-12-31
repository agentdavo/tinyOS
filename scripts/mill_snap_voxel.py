# SPDX-License-Identifier: MIT OR Apache-2.0
"""Local 3-D H8 voxel solve. Symmetry at the sheet midplane, N, mm and MPa."""
import sys
from pathlib import Path
from itertools import product
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from matplotlib.path import Path as Polygon
from mill_snap_profile import coupon

CORNERS=np.array(list(product([0,1],repeat=3)))
def matrices(size):
    E,nu=210000.,.30
    G=E/(2*(1+nu))
    C=G*np.diag([2.,2.,2.,1.,1.,1.])
    C[:3,:3]+=2*G*nu/(1-2*nu)
    def B(q):
        m=np.zeros((6,24))
        for j,p in enumerate(CORNERS):
            s=2*p-1
            a,b,c=(s[i]*np.prod(np.delete(1+s*q,i))/(4*size[i]) for i in range(3))
            m[:,3*j:3*j+3]=[[a,0,0],[0,b,0],[0,0,c],[b,a,0],[0,c,b],[c,0,a]]
        return m
    k=np.zeros((24,24))
    for q in (2*CORNERS-1)/np.sqrt(3):
        m=B(q)
        k+=m.T@C@m*np.prod(size)/8
    return k,C@B(np.zeros(3))

def solve(h):
    layers=round(6.35/h)
    size=np.array([h,h,6.35/layers])
    origin=np.array([-120.,-40.,0.])
    # Include the ligament on both sides of the slots and a short rigidly
    # backed root. Free tip at the right. No stiffness credited to a weld.
    ij=np.indices((round(148/h),round(217/h))).reshape(2,-1).T
    xy=origin[:2]+(ij+.5)*h
    x,z=xy.T
    mask=Polygon(coupon(30)).contains_points(xy)
    mask&=((z>=138)|((x>=-96)&(x< -88)&(z>=30))|
           ((z<30)&(z>=-6)&(x>=-96)&(x<=26)&(((x>=-62)&(z<=4))|((x< -62)&(np.hypot(x+62,z-30)<=34)&(np.hypot(x+62,z-30)>=26)))))
    ij=ij[mask]
    def crest(pts):
        return (pts[:,0]>=14)&(pts[:,0]<=17.01)&(pts[:,1]<-6+.51*h)
    pts,cent,u,vm,scale,tip=flexure(ij,size,origin,crest)
    root=(cent[:,1]>110)&(cent[:,1]<161)
    bend=(cent[:,1]<50)&(cent[:,0]<-50)
    pos=cent[np.argmax(vm)]
    print('N / tip X / root95 / rootMax / kneeMax / totalMax / location',
          2*scale,tip,np.percentile(vm[root],95),vm[root].max(),vm[bend].max(),vm.max(),pos,flush=True)
    out=Path('build/snap-bed')
    out.mkdir(parents=True,exist_ok=True)
    np.savez(out/f'flex-{h}.npz',cent=cent,vm=vm,pts=pts,disp=u.reshape(-1,3),size=size,
             force=2*scale,tip=tip)

def flexure(ij,size,origin,crest,restraint=None):
    """Fixed upper edge, unit mean +Z deflection on crest, half thickness."""
    layers=round(6.35/size[2])
    h=size[0]
    cells=np.column_stack((np.repeat(ij,layers,axis=0),np.tile(np.arange(layers),len(ij))))
    vertices,ids=np.unique((cells[:,None,:]+CORNERS).reshape(-1,3),axis=0,return_inverse=True)
    ids=ids.reshape(-1,8)
    pts=vertices*size+origin
    cent=(cells+.5)*size+origin
    elem=(3*ids[:,:,None]+np.arange(3)).reshape(-1,24).astype(np.int32)
    k,S=matrices(size)
    # Assemble in bands to keep memory bounded.
    nd=3*len(pts)
    K=None
    for first in range(0,len(elem),6000):
        part=elem[first:first+6000]
        A=coo_matrix((np.tile(k.ravel(),len(part)),(np.repeat(part,24,axis=1).ravel(),
                 np.tile(part,(1,24)).ravel())),shape=(nd,nd)).tocsc()
        K=A if K is None else K+A
    fixed=np.zeros((len(pts),3),bool)
    if restraint is None:
        fixed[pts[:,1]>=pts[:,1].max()-.01]=True
    else:
        restraint(pts,fixed)
    fixed[pts[:,2]==0,2]=True
    free=~fixed.ravel()
    force=np.zeros((len(pts),3))
    bucket=crest(pts)
    force[bucket,1]=np.where((pts[bucket,2]==0)|(pts[bucket,2]==6.35),.5,1)
    assert force.sum()>0
    f=force.ravel()/force.sum()
    u=np.zeros(nd)
    print(h,len(elem),free.sum(),'solving',flush=True)
    u[free]=splu(K[free][:,free],permc_spec='MMD_AT_PLUS_A',diag_pivot_thresh=0).solve(f[free])
    scale=1/(f@u)
    u*=scale
    residual=K@u-scale*f
    assert scale>0 and np.linalg.norm(residual[free])<.0001
    assert abs(u@(K@u)-scale)<.001
    stress=u[elem]@S.T
    a,b,c,d,e,g=stress.T
    vm=np.sqrt(.5*((a-b)**2+(b-c)**2+(c-a)**2)+3*(d*d+e*e+g*g))
    tip=np.average(u.reshape(-1,3)[bucket,0],weights=force[bucket,1])
    return pts,cent,u,vm,scale,tip

if __name__=='__main__':solve(float(sys.argv[1]))
