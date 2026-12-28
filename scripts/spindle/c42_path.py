# SPDX-License-Identifier: MIT OR Apache-2.0
"""Meridional sweep + side section at limit of the trimmed toe."""
from c42_cad import *
from c42_contact import width
from c4_profile import groove
def grid():
    pts=[]
    for start,end,mid,_ in edges4(.82,station,.83):
        if min(start[1],end[1])>26:continue
        if mid is None:x=np.linspace(start,end,151)
        else:
            x=np.array([start,mid,end])
            o=np.linalg.solve(2*(x[1:]-x[0]),(x[1:]**2-x[0]**2).sum(1))
            ang=np.unwrap(np.arctan2(*(x-o).T[::-1]))
            g=np.linspace(ang[0],ang[-1],201)
            x=o+np.linalg.norm(x[0]-o)*np.column_stack([np.cos(g),np.sin(g)])
        pts.extend(x)
    return np.array(pts).T
def clear(s,ang,off,B,G,L,R,h,shoulder=9):
    dr=max(0.,s-tip+shoulder)
    th=radians(ang)
    C,Z,e,z1,E=groove(B,G,R,L,h)
    y=width(X)/2
    x=np.sqrt(X**2-y*y)
    def move(x):
        return px+(x-px)*cos(th)+(H-pz)*sin(th),pz+off-(x-px)*sin(th)+(H-pz)*cos(th)
    xx,z=move(x);rr=np.hypot(xx,y)
    r0,z0=move(X)
    def hole(z):
        z=z+dr
        return np.where(z<Z,np.clip(B+z-(L+2-3.25),B,G),
          np.where(z<z1,C+np.sqrt(np.maximum(0,R**2-(z-Z)**2)),
           np.where(z<L+2+h,B+(L+2+h-z)/np.sqrt(3),
             np.where(z<=24.1,B+np.maximum(0,z-L-3.4)*tan(pi/12),20))))
    def cam(z):return np.interp(z+s,*np.array(head).T[::-1])
    return [min(np.min(r0-cam(z0)),np.min(rr-cam(z))),np.min(xx-np.sqrt(3)*y),
        min(np.min(hole(z)-rr),np.min(hole(z0)-r0)),B-rr[z<24.1].max(),r0.min()-.8,
        np.min(hole(z)[H<17]-rr[H<17]),z0.min()-(12.74-s)]
X,H=grid()
def small_path():
    # Reseat for each corner by taking the maximum reach along the cone at first lip contact.
    from scipy.optimize import brentq
    from itertools import product
    with open(out/'small.csv','w') as f:
        print('B,G,L,R,h,s0,q0,angle0,half,cam_min,adj_min,holder_min,transfer_final,toe_min,button_min,fold_s',file=f)
        for B,G,L,R,h in product([8.95,8.975],[9.95,9.975],[17.385,17.615],[.9,1.],[.3,.5]):
            C,Z,e,z1,E=groove(B,G,R,L,h)
            q0=Z-18.5+(R-1)*sin(radians(44))-.008
            def gaps(s,q):
                return clear(s,follower(s,q),q,B,G,L,R,h,9.15)
            # At minimum R, the rigid jaw first seats further rearward.
            if gaps(-q0,q0)[2]>0:
                q0=brentq(lambda q:gaps(-q,q)[2],q0,q0+.055)
                s0=-q0
            else:s0=brentq(lambda s:gaps(s,q0)[2],-q0,1.6)
            ss=np.linspace(s0,stroke,111)
            release_q=poses(stroke)[1]
            def at(s):return gaps(s,np.interp(s,[s0,s0+.54],[q0,release_q]))
            m=np.array([at(s) for s in ss])
            print(B,G,L,R,h,s0,q0,follower(s0,q0),at((s0+stroke)/2)[2],*m.min(0)[:3],m[-1,3],*m.min(0)[5:],ss[np.argmax(m[:,3]>.05)],sep=',',file=f)
    a=np.loadtxt(out/'small.csv',delimiter=',',skiprows=1)
    assert len(a)==32
    print('corners',a.shape,'min',a.min(0),'max',a.max(0))
def sweep():
    with open(out/'path.csv','w') as file:
        print('s,angle,q,cam,adjacent,holder,transfer,tube,toe_bore,button_axial,small_cam,small_adj,small_holder,small_transfer,small_tube,small_toe,small_button',file=file)
        for s in np.unique(np.r_[np.linspace(0,stroke,378),stroke/2]):
            a,q,u=poses(s)
            small=clear(s,a,q,8.95,9.95,17.5,1.,.3,9.15)
            print(s,a,q,*clear(s,a,q,9.,10.,17.5,1.,.4),*small,sep=',',file=file)
    m=np.loadtxt(out/'path.csv',skiprows=1,delimiter=',')
    print('min',m.min(0))
    print(np.round(m[[0,50,100,150,170,180,189,201,226,256,300,-1],:10],4))
if __name__=='__main__':sweep();small_path()






