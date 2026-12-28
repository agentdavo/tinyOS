# SPDX-License-Identifier: MIT OR Apache-2.0
"""Corner clearances, CAD insertion and swing tests. Crown only removes material."""
import numpy as np
from c31_shape import *
import front_check as checks
from c31_share import cases
def margins():
    d=cases(4)
    B,G,R,L=d[3:7]
    q,a=d[15],np.radians(d[16])
    C,Z,end=p.k.geometry((B,G,R,L))
    def gap(x,z):
        t=p.pz-(x-p.px)*np.sin(a)+(z-p.pz)*np.cos(a)+q
        X=p.px+(x-p.px)*np.cos(a)+(z-p.pz)*np.sin(a)
        # Longest land l15, latest exit start and shortest entry l12.
        u=t-L-1.5
        v=B+np.maximum(.30-u,0)*tan(pi/6)+np.clip(u-2.2,0,1.4)*tan(pi/12)+np.maximum(u-3.6,0)*tan(pi/6)
        v=np.where(t>Z+R*np.sin(end),v,C+np.sqrt(np.maximum(0,R**2-(t-Z)**2)))
        v=np.where(t<Z,np.minimum(G,B+np.maximum(u+2.65,0)),v)
        return min(np.where(t<=19.1,v-X,100))
    x,z,aa=blend(front)
    for name,u,v,r,beg,finish in [('lip',p.k.jx,p.k.jz,p.k.lip,0,aa),('front',x,z,front,aa-180,-180),('rear',neck+rear,17.9,rear,180,90)]:
        print(name,'min radial gap',min(gap(u+r*cos(w),v+r*sin(w)) for w in np.radians(np.linspace(beg,finish,201))))
    j=shift(jaw().Rotate(pivot,4.5),.32)
    for z0,z1 in [(0,17),(17,19.1)]:
        lo,hi=5,8.5
        for _ in range(16):
            r=(lo+hi)/2
            if (j*tube(r,14,z0,z1)).mass>1e-7:lo=r
            else:hi=r
        print('folded',z0,z1,hi,7.475-hi)
    def newgrip(turn,slide,q=0):
        _,cam,pin,body=gripper(turn,slide,q)
        return shift(jaw().Rotate(pivot,turn),q),cam,pin,body
    checks.gripper=newgrip
    checks.motion()
    assert not checks.fail
if __name__=='__main__':margins()
