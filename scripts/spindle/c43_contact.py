# SPDX-License-Identifier: MIT OR Apache-2.0
"""Couple a flexible 3D jaw to a holder half space. Positive cell forces compress.
Units N, mm, rad, MPa. Friction is a prescribed closing direction, not cyclic slip."""
from pathlib import Path
import numpy as np
from scipy import sparse as sp
from scipy.fft import rfft2,irfft2
from scipy.linalg import solve
from scipy.interpolate import BSpline
from c42_contact import groove,width,U,t,px,pz,patch,out as previous
out=previous.parent/'4a3'
top=np.arccos((8.16+.82-(9+.17*np.cos(np.deg2rad(44))))/(.82+.83))
lo=-.12
jx,jz=9+.17*np.cos(np.deg2rad(44)),18.5+.17*np.sin(np.deg2rad(44))
slope=np.tan(np.deg2rad(7))
def spl(x,k):
    knots=np.r_[np.zeros(3),np.linspace(0,1,k-2),np.ones(3)]
    return sp.csr_matrix(BSpline.design_matrix(np.clip(x,0,1),knots,3))
def data(name):
    return dict(np.load(previous/(name+'.npz')))
def kernel(n,m,du,dv):
    x=np.arange(-n,n)[:,None]*du
    y=np.arange(-m,m)[None,:]*dv
    def I(u,v):return u*np.arcsinh(v/abs(u))+v*np.arcsinh(u/abs(v))
    # Holder only. The jaw's entire compliance comes from the volume mesh.
    K=sum(i*j*I(x+i*du/2,y+j*dv/2) for i in (-1,1) for j in (-1,1))
    return K*(1-.3**2)/(np.pi*210000*du*dv)
def getfe(tag):
    return dict(np.load(out/('basis'+tag+'.npz')))
class Jaw:
    def __init__(self,d,i,j,fe,n,m,own,crown=.032):
        row=d['rows'][i]
        mu,spin,life,B,G,L,R,h,ol,ph,pg,pb,mask,og,ob=row
        self.n,self.m=n,m
        self.j=j
        self.mu=mu;self.mc=np.tan(np.arctan(mu)+np.deg2rad(7))
        self.own=own*((int(mask)>>j)&1)
        self.spin=spin; self.R=R
        self.D=fe['D']; self.size=k=int(fe['k']);l=int(fe['l'])
        self.ext=np.array([1,self.mc,-12,spin])
        self.b0=np.deg2rad(d['b'][i,j])
        self.cam0=d['F'][i,j,0]
        self.oldpin=np.array([-d['F'][i,j,2]+12-114.15*spin-self.cam0,d['P'][i,j]-self.cam0*self.mc])
        # Arc coordinate on blank and fraction of local chord arc.
        ga=(np.arange(n)+.5)*np.pi/2/n
        u=(np.arange(m)+.5)*2/m-1
        self.g=ga
        self.S=sp.kron(spl((ga-lo)/(top-lo),k),spl((u+1)/2,l),format='csr')
        g=np.repeat(ga,m)
        rb=jx+.83*np.cos(g)
        ang=np.tile(u,n)*np.arcsin(width(rb)/(2*rb))
        self.az=ang;self.ca=np.cos(ang)
        relief=-crown*np.log(1-.985*(2*rb*np.sin(ang)/width(rb))**2)/(-np.log(1-.985))
        self.r=rb-relief*np.cos(g); self.z=jz+(.83-relief)*np.sin(g)
        self.x=self.r*self.ca
        self.du=.83*np.pi/2/n
        rref=jx+.83*np.cos(self.b0)
        self.dv=2*rref*np.arcsin(width(rref)/(2*rref))/m
        self.area=self.du*self.dv
        self.lat=ang*rb
        self.K=kernel(n,m,self.du,self.dv)
        self.fft=rfft2(np.fft.ifftshift(self.K))
        a=t[j]+ang
        self.cx,self.cz,self.end=groove(B+.025*np.cos(ob*a+pb)*(ob>0),G+.025*np.cos(og*a+pg)*(og>0),
                            L+.015*np.cos(ol*a+ph)*(ol>0),R,h)
        self.rx=self.ca*(self.z-pz);self.rz=px-self.x
        # Start on the old tangent circle. Later updates use computed FE motion.
        self.corr=np.zeros(2*n*m+2)
        dr=d['fx'][i,j]-.83*np.cos(self.b0)-jx
        dz=d['fz'][i,j]-.83*np.sin(self.b0)-jz
        self.geometry(dr+np.zeros_like(g),dz+np.zeros_like(g))
        self.active=self.allowed&(abs(g-self.b0)<.23)
    def geometry(self,dr,dz):
        xx=self.r+dr-self.cx;zz=self.z+dz-self.cz
        norm=np.hypot(xx,zz)
        self.b=np.arctan2(zz,xx)
        self.c=xx/norm;self.s=zz/norm
        self.allowed=(self.b>=0)&(self.b<=self.end)
        self.free=self.R-norm+dr*self.c+dz*self.s
        self.hx=self.c+self.mu*self.s;self.hz=self.s-self.mu*self.c
        self.H=self.hx*self.ca
        self.P=self.hz
        self.tr=self.rx*self.c+self.rz*self.s
    def displ(self,f,B):
        load=np.r_[-(self.S.T@(self.hx*f)),-(self.S.T@(self.hz*f)),B,B*self.mc,-12,self.spin]
        d=self.D@load
        self.load=load
        return self.S@d[:self.S.shape[1]],self.S@d[self.S.shape[1]:-4],d[-4:]
    def holder(self,f):
        return irfft2(self.fft*rfft2(f.reshape(self.n,self.m),s=self.K.shape))[:self.n,:self.m].ravel()
    def block(self):
        # Eliminate active pressure. Four columns are constant, heel q, hinge theta, cam B.
        a=np.flatnonzero(self.active)
        S=self.S[a];c=self.c[a];s=self.s[a]
        A=sp.hstack([S.multiply(c[:,None]),S.multiply(s[:,None])],format='csr')
        W=sp.hstack([S.multiply(self.hx[a,None]),S.multiply(self.hz[a,None])],format='csr')
        G=A@self.D[:-4,:]
        K=(W@G[:,:-4].T).T
        u,v=divmod(a,self.m)
        K+=self.K[self.n+u[:,None]-u,self.m+v[:,None]-v]
        cr,cz=self.corr[:-2].reshape(2,-1)
        g=self.free[a]-cr[a]*c-cz[a]*s+12*G[:,-2]-self.spin*G[:,-1]
        rhs=np.column_stack([-g,s,self.tr[a],G[:,-4]+self.mc*G[:,-3]])
        self.aff=solve(K,rhs,check_finite=False)
        # Remaining equations comprise tie, cone and moment equilibrium.
        ux,uz=self.oldpin/np.linalg.norm(self.oldpin)
        side=np.sign(self.oldpin[0]-349*self.spin)*(1+4/21)*self.mu
        H,P=self.H[a],self.P[a]
        W0=114.15*self.spin
        pin=12-W0
        g0=12*8.6-W0*7.26534446
        row=self.D[-4]+slope*self.D[-3]
        J=np.array([(P+side*H)/6500,-W@row[:-4],
                    (pz-self.z[a])*H+(self.x[a]-px)*P+1.9*self.mu*(ux*H+uz*P)])
        # The cam rotates about the same pin. First-order lever with surface reaction at 14.5.
        C=np.array([[self.own+(side*(pin-349*self.spin)-1900)/6500,1,0,(-self.mc-side)/6500],
                    [self.corr[-2]+slope*self.corr[-1]-12*row[-2]+self.spin*row[-1],slope,14.5-pz+slope*(px-4.1),row[-4]+row[-3]*self.mc],
                    [g0+1.9*self.mu*ux*pin,0,0,-(pz-14.5+(4.1-px)*self.mc)-1.9*self.mu*(ux+uz*self.mc)]])
        self.a=a
        return C+J@self.aff
    def update(self,y):
        self.y=q,theta,B=y
        f=np.zeros_like(self.x)
        f[self.a]=self.aff@np.r_[1.,y]
        self.f=f
        x,z,dc=self.displ(f,B)
        cr,cz=self.corr[:-2].reshape(2,-1)
        self.dr=x+cr+self.rx*theta
        self.dz=z+cz+q+self.rz*theta
        self.pinx=f@self.H+12-114.15*self.spin-B
        self.pinz=f@self.P-self.mc*B
        self.gap=self.free-self.dr*self.c-self.dz*self.s+self.holder(f)
        # Primal-dual active set. Negative normal forces detach, negative gaps add contact.
        self.active=self.allowed&(f-self.gap/self.K[self.n,self.m]>.0000001)
        return np.count_nonzero(self.active!= (np.isin(np.arange(len(f)),self.a)))
def linear(jaws,row,rod):
    A=np.zeros((22,22));r=np.zeros(22)
    for j,g in enumerate(jaws):
        C=g.block()
        s=slice(3*j,3*j+3);A[s,s]=C[:,1:];r[s]=-C[:,0]
        A[3*j,18]=-1
        A[3*j+1,19:]=np.r_[-slope,-U[j]]
        A[18,3*j]=-6500
        A[19,3*j+2]=g.mc
        A[20:,3*j+2]=U[j]
    A[18,18]=1750+6*6500
    A[19,19]=270
    A[20:,20:]=np.eye(2)*(rod-10*row[1])
    r[18]=11700*row[2]-6*1900+6500*sum(g.own for g in jaws)
    r[19]=2300*row[2]
    state=np.linalg.solve(A,r)
    count=sum(g.update(state[3*j:3*j+3]) for j,g in enumerate(jaws))
    return state,count
def coupled(d,i,fe,n,m,own=.010,rod=552,verbose=False):
    row=d['rows'][i]
    jaws=[Jaw(d,i,j,fe,n,m,own) for j in range(6)]
    trace=[]
    for it in range(25):
        for k in range(30):
            state,cnt=linear(jaws,row,rod)
            if not cnt:break
        if cnt:raise ValueError(('active',cnt))
        assert state[18]<.32
        db=0.;gap=0.;bad=0;diff=0
        for g in jaws:
            b=g.b
            active=g.active
            prev=g.oldpin.copy()
            g.oldpin=np.array([g.pinx,g.pinz])
            diff=max(diff,np.linalg.norm(prev-g.oldpin))
            g.geometry(g.dr,g.dz)
            db=max(db,np.max(abs(b[active]-g.b[active])))
            bad+=np.count_nonzero(active&~g.allowed)
            true=g.free-g.dr*g.c-g.dz*g.s+g.holder(g.f)
            gap=max(gap,-true[g.allowed].min(),np.max(abs(true[active])))
            g.active&=g.allowed
        trace.append([it,k+1,db,gap,bad,diff,max(g.f.max()/g.area for g in jaws)])
        if verbose:print(np.round(trace[-1],9),state[18:],flush=True)
        if db<1e-7 and gap<1e-8 and bad==0 and diff<.001:break
    return jaws,state,np.array(trace)
if __name__=='__main__':
    d=data('fine')
    fe=getfe('0.76_9_24_1')
    for i in (19301,20743):
        jaws,state,hist=coupled(d,i,fe,25,66,verbose=True)
        print('P, H, peak, centroid',[(g.f@g.P,g.f@g.H,g.f.max()/g.area,g.f@g.lat/g.f.sum()) for g in jaws])





