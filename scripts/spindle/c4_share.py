# SPDX-License-Identifier: MIT OR Apache-2.0
"""Reduced forward seating equilibrium. mm N rad. Design inputs estimates, not catalogue."""
from pathlib import Path
import numpy as np
from itertools import product
out=Path(__file__).resolve().parents[2]/'build/spindle/4a'
data=np.load(out/'jaw.npz')
C=data['C'];spin=float(data['sp'])
px,pz=11.65,36.5
r=.83
jx,jz=9+.17*np.cos(np.deg2rad(44)),18.5+.17*np.sin(np.deg2rad(44))
a=np.pi*7/180
t=np.arange(6)*np.pi/3
U=np.stack([np.cos(t),np.sin(t)],1)
kt=210000*np.pi*2.6**2/4/74
def groove(B,G,L,R,h):
    E=B+h/np.sqrt(3)
    for _ in range(15):E=B+(h+1-np.sqrt(1-(E-G+1)**2))/np.sqrt(3)
    D=G-R
    Z=L+1+np.sqrt(1-(E-G+1)**2)-np.sqrt(R**2-(E-D)**2)
    return D,Z,np.arccos((E-D)/R)
def solve(rows,fixed=False,pack=12100,draw=3640,stiff=kt,bias=0):
    mu,speed,life,B,G,L,R,h,lob,phi,psi,bore,mask=rows.T[:,:,None]
    def wave(ang):return np.cos(t*lob+ang)*(lob>0)
    B=B+.025*wave(bore);G=G+.025*wave(psi);L=L+.015*wave(phi)
    own=.010*((mask.astype(int)>>np.arange(6))&1)
    D,Z,end=groove(B,G,L,R,h)
    m=np.tan(a+np.arctan(mu))
    def eval4(y,report=False,parts=False):
        b,P=y[:,:6],1000*y[:,6:12]
        u,v=y[:,12:13],y[:,13:14]
        x=y[:,14:]
        ratio=1/np.tan(b-np.arctan(mu))
        X=D+(R-r)*np.cos(b)
        z=Z+(R-r)*np.sin(b)
        fx=X+r*np.cos(b)
        fz=z+r*np.sin(b)
        H=P*ratio
        W=spin*speed
        th=0;B1=H
        for _ in range(4):
            A=B1*m
            load=np.stack(np.broadcast_arrays(B1,A,-H,-P,-12+0*H,speed),-1)
            d=load@C[:4].T
            w=(X-px-d[:,:,2])
            th=np.arcsin((jx-px)/np.hypot(jx-px,jz-pz))-np.arcsin(w/np.hypot(jx-px,jz-pz))
            s,c=np.sin(th),np.cos(th)
            q=z-(pz-(jx-px)*s+(jz-pz)*c)-d[:,:,3]
            xc=px+(4.1-px)*c+(18-pz)*s+d[:,:,0]
            zc=pz-(4.1-px)*s+(18-pz)*c+d[:,:,1]
            pinX=H+12-W-B1
            pinZ=P-A
            torque=(pz+q-fz)*H+(fx-px)*P+12*8.6-W*7.65+mu*1.9*np.hypot(pinX,pinZ)
            B1=torque/(pz-zc+(xc-px)*m)
        # Shoe moves rearward on pull. Weight equivalent in spin includes guide block and half tie.
        side=abs(pinX-349*speed)
        N=side*(1+2*2/21)
        T=pinZ+mu*N
        tie=q+own-u+(T-1900)/stiff
        cam=xc-4.1+np.tan(a)*(zc+q-18-v)-x@U.T
        g1=T.sum(1,keepdims=True)-pack*life+1750*u
        g2=A.sum(1,keepdims=True)-draw*life+270*v
        g3=x if fixed else (B1@U+(552-10*speed)*x-bias)/20000
        if parts:return np.stack([T/20000,A/10000,B1*U[:,0]/20000,B1*U[:,1]/20000],axis=1)
        res=np.hstack([tie,cam,g1/20000,g2/10000,g3])
        if report:return dict(b=np.rad2deg(b),end=np.rad2deg(end),P=P,T=T,N=N,x=x,q=q,v=v,u=u,th=np.rad2deg(th),
            F=load,normal=P/(np.sin(b)-mu*np.cos(b)),fx=fx,fz=fz,err=abs(res).max(1),pin=np.hypot(pinX,pinZ),
            M=np.linalg.norm((P*fx-H*fz)@U,axis=1),Ma=np.linalg.norm((P*fx)@U,axis=1))
        return res
    y=np.tile(np.r_[np.full(6,.79),np.full(6,2.5),0.,0.,0.,0.],(len(rows),1))
    for it in range(20):
        f=eval4(y)
        if np.max(abs(f))<2e-9:break
        base=eval4(y,parts=True)
        J=np.zeros((len(y),16,16))
        for i in [0,6,12,13,14,15]:
            h1=1e-6
            yp=y.copy()
            if i<12:
                yp[:,i:i+6]+=h1
                df=(eval4(yp)-f)/h1
                for j in range(6):
                    J[:,j,i+j]=df[:,j];J[:,6+j,i+j]=df[:,6+j]
                J[:,12:,i:i+6]=(eval4(yp,parts=True)-base)/h1 if not fixed else 0
                if fixed:J[:,12:14,i:i+6]=(eval4(yp,parts=True)-base)[:,:2]/h1
            else:
                yp[:,i]+=h1
                J[:,:,i]=(eval4(yp)-f)/h1
        dy=np.linalg.solve(J,f[:,:,None])[:,:,0]
        y-=dy/np.maximum(1,abs(dy[:,:6]).max(1,keepdims=True)/.16)
    return eval4(y,True)
def cases():
    return np.array([[mu,w,life,9,10,17.5,.95,.4,l,0,0,0,1] for mu,w,life,l in product([.06,.1,.14],[0,1],[1,.9],range(4))])
if __name__=='__main__':
    q=cases();d=solve(q)
    print('mu spin life lob pull min max beta min max x um v M Ma err')
    print(np.round(np.column_stack([q[:,:3],q[:,8],d['P'].sum(1),d['P'].min(1),d['P'].max(1),d['b'].min(1),d['b'].max(1),1000*np.linalg.norm(d['x'],axis=1),d['v'],d['M'],d['Ma'],d['err']])[::3],3))








