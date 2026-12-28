# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC 40 pad study, mm, radians, N. Contact centres follow the groove. No CAD."""
from c41_section import *
from itertools import product
br=.60; bw=6.1; thick=.36; height=.65
kn=2*E*bw*thick/height
ks=kn/(2*(1+nu))
kr=kn*br**2
def groove(B,G,L,R,h):
    E=B+h/np.sqrt(3)
    for _ in range(15):E=B+(h+1-np.sqrt(1-(E-G+1)**2))/np.sqrt(3)
    D=G-R
    Z=L+1+np.sqrt(1-(E-G+1)**2)-np.sqrt(R**2-(E-D)**2)
    return D,Z,np.arccos((E-D)/R)
def solve(rows,style,station='new',r=r0,drag=None,pack=12100,draw=3640,stiff=kt,bias=0,wear=None,seat=1.,fixed=False,reset=0.,limit=.32,frictions=None):
    fe=np.load(out/f'{style}_{station}.npz')
    C=fe['C'];spin=float(fe['spin']);wArm=float(fe['armW'])
    rc=float(fe['xc']);zc0=float(fe['zc'])
    mu,speed,life,B,G,L,R,h,lob,phi,psi,bore,mask=rows[:,:13].T[:,:,None]
    def wave(ang,idx):return np.cos(t*idx+ang)*(idx>0)
    def order(i):return lob if rows.shape[1]==13 else rows[:,i:i+1]
    B=B+.025*wave(bore,order(14));G=G+.025*wave(psi,order(13));L=L+.015*wave(phi,lob)
    own=.010*((mask.astype(int)>>np.arange(6))&1)
    D,Z,end=groove(B,G,L,R,h)
    mc,mp,mg,ms=(mu,mu,mu,mu) if frictions is None else frictions
    m=np.tan(a+np.arctan(mc))
    W=spin*speed
    def eval4(y,report=False):
        b,P=y[:,:6],1000*y[:,6:12]
        u,v=y[:,12:13],y[:,13:14]
        x=y[:,14:]
        alpha=np.arctan(mu);delta=b-alpha
        H=P/np.tan(delta);Fn=P/np.sin(delta)
        cb,sb=np.cos(b),np.sin(b)
        X=D+(R-r)*cb;z=Z+(R-r)*sb
        fx=X+r*cb;fz=z+r*sb
        th=0;B1=H;M=0*H;rot=0*H
        if style=='rock':
            base=r*np.sin(alpha)
            low=delta+np.arcsin((base-ms*rs*seat)/arm)
            high=delta+np.arcsin((base+ms*rs*seat)/arm)
        for _ in range(6):
            A=B1*m
            load=np.stack(np.broadcast_arrays(B1,A,-H,-P,M,-12+0*H,speed),-1)
            d=load@C[:5].T
            e=eta-th+d[:,:,4]
            ce,se=np.cos(e),np.sin(e)
            normal=Fn*np.cos(delta-e);shear=Fn*np.sin(delta-e)
            if style=='rock':
                if drag is None:
                    gam=np.clip(e+np.deg2rad(reset),low,high)
                else:gam=delta+np.arcsin((base+drag*ms*rs)/arm)
                cga,sga=np.cos(gam),np.sin(gam)
                dx=rs*ce-arm*cga
                dz=rs*se-arm*sga
                gamrel=gam-e
            else:
                # Two axial ribs and a rigid shoe. Translation and rotation are energy conjugate.
                compr=normal/(kn*seat);side_d=shear/(ks*seat)
                gamrel=M/(kr*seat)
                gam=e+gamrel
                dx=span*np.cos(gam)-compr*ce+side_d*se
                dz=span*np.sin(gam)-compr*se-side_d*ce
            M=(dz+r*sb)*H-(dx+r*cb)*P
            w=X-dx-px-d[:,:,2]
            length=np.hypot(S[0]-px,S[1]-pz)
            th=np.arcsin((S[0]-px)/length)-np.arcsin(w/length)
            s,c=np.sin(th),np.cos(th)
            q=z-dz-(pz-(S[0]-px)*s+(S[1]-pz)*c)-d[:,:,3]
            xc=px+(rc-px)*c+(zc0-pz)*s+d[:,:,0]
            zc=pz-(rc-px)*s+(zc0-pz)*c+d[:,:,1]
            pinX=H+12-W-B1;pinZ=P-A
            torque=(pz+q-fz)*H+(fx-px)*P+12*8.6-W*wArm+mp*1.9*np.hypot(pinX,pinZ)
            B1=torque/(pz-zc+(xc-px)*m)
        side=abs(pinX-349*speed)
        N=side*(1+2*2/21)
        T=pinZ+mg*N
        tie=q+own-u+(T-1900)/stiff
        cam=xc-rc+np.tan(a)*(zc+q-zc0-v)-x@U.T
        parts=np.stack([T/20000,A/10000,B1*U[:,0]/20000,B1*U[:,1]/20000],1)
        g1=T.sum(1,keepdims=True)-pack*life+1750*u
        stop=np.maximum(0.,-g1)
        held=g1<20000*(u-limit)
        g1=np.maximum(g1,20000*(u-limit))
        parts[:,0]=np.where(held,0,parts[:,0])
        g2=A.sum(1,keepdims=True)-draw*(life if wear is None else wear)+270*v
        g3=x if fixed else (B1@U+(552-10*speed)*x-bias)/20000
        res=np.hstack([tie,cam,g1/20000,g2/10000,g3])
        if report:
            residual=np.maximum(abs(B1-load[:,:,0]),abs(M-load[:,:,4]))
            return dict(stop=stop,xc=xc,zc=zc+q,slip=np.rad2deg(delta-e),b=np.rad2deg(b),end=np.rad2deg(end),P=P,T=T,N=N,x=x,q=q,v=v,u=u,th=np.rad2deg(th),
                F=load,normal=Fn*np.cos(alpha),fx=fx,fz=fz,err=abs(res).max(1),local=residual.max(1),
                support=normal,shear=shear,gam=np.rad2deg(gamrel),Mpad=M,pin=np.hypot(pinX,pinZ),
                M=np.linalg.norm((P*fx-H*fz)@U,axis=1),Ma=np.linalg.norm((P*fx)@U,axis=1))
        return res,parts
    y=np.tile(np.r_[np.full(6,.79),np.full(6,2.5),0.,0.,0.,0.],(len(rows),1))
    for it in range(18):
        f,base=eval4(y)
        if np.max(abs(f))<2e-9:break
        J=np.zeros((len(y),16,16))
        for i in [0,6,12,13,14,15]:
            h1=1e-6
            yp=y.copy()
            if i<12:
                yp[:,i:i+6]+=h1
                fy,parts=eval4(yp)
                df=(fy-f)/h1
                js=np.arange(6)
                J[:,js,js+i]=df[:,:6];J[:,6+js,js+i]=df[:,6:12]
                J[:,12:,i:i+6]=(parts-base)/h1
                if fixed:J[:,14:,i:i+6]=0
            else:
                yp[:,i]+=h1
                J[:,:,i]=(eval4(yp)[0]-f)/h1
        dy=np.linalg.solve(J,f[:,:,None])[:,:,0]
        y-=dy/np.maximum(1,abs(dy[:,:6]).max(1,keepdims=True)/.16)
    return eval4(y,True)
def grid():
    a=list(product([.06,.08,.10,.14],[0,1],[1,.95],[8.975,9.05],[9.975,10.025],[17.4,17.6],[.9,1],[.3,.5]))
    for i,x in enumerate(a):
        yield (*x,0,0,0,0,i%62+1)
        for j in (1,2,3):
            for k,(b,c) in enumerate(product(np.arange(4)*np.pi/2,[0,np.pi])):
                yield (*x,j,0,b,c,(1,21,7,42,30,15,5,31)[k])
    for mu,j,m in product([.06,.08,.10,.14],range(4),range(1,63)):
        yield (mu,0,1,9,10,17.5,.95,.4,j,0,0,0,m)
    gen=np.random.default_rng(4026)
    for _ in range(3600):
        x=a[gen.integers(len(a))]
        yield (*x,gen.integers(1,4),*gen.uniform(0,2*np.pi,3),gen.integers(1,63))





