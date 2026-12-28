# SPDX-License-Identifier: MIT OR Apache-2.0
"""One piece rotating jaw. N, mm, rad, MPa. Input geometry and stiffness are estimates."""
from c41_matrix import matrix,groove,np,out,t,U,kt,px,pz,a,product
out=out.parent/'4a2'
def solve(rows,fe,station,r=.83,pack=12100,draw=3640,stiff=kt,error=.010,bias=0,limit=.32,frictions=None,fixed=False,wear=None,rod=552):
    C=fe['C'];spin=float(fe['sp']);wArm=float(fe['arm'])
    jx,jz=9+(1-r)*np.cos(np.deg2rad(44)),18.5+(1-r)*np.sin(np.deg2rad(44))
    mu,speed,life,B,G,L,R,h,lob,phi,psi,bore,mask=rows[:,:13].T[:,:,None]
    def wave(ang,idx):return np.cos(t*idx+ang)*(idx>0)
    def order(i):return lob if rows.shape[1]==13 else rows[:,i:i+1]
    B=B+.025*wave(bore,order(14));G=G+.025*wave(psi,order(13));L=L+.015*wave(phi,lob)
    own=error*((mask.astype(int)>>np.arange(6))&1)
    D,Z,end=groove(B,G,L,R,h)
    mc,mp,mg=(mu,mu,mu) if frictions is None else frictions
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
        th=0;B1=H
        for _ in range(5):
            A=B1*m
            load=np.stack(np.broadcast_arrays(B1,A,-H,-P,-12+0*H,speed),-1)
            d=load@C[:4].T
            w=(X-px-d[:,:,2])
            th=np.arcsin((jx-px)/np.hypot(jx-px,jz-pz))-np.arcsin(w/np.hypot(jx-px,jz-pz))
            s,c=np.sin(th),np.cos(th)
            q=z-(pz-(jx-px)*s+(jz-pz)*c)-d[:,:,3]
            xc=px+(4.1-px)*c+(station-pz)*s+d[:,:,0]
            zc=pz-(4.1-px)*s+(station-pz)*c+d[:,:,1]
            pinX=H+12-W-B1
            pinZ=P-A
            torque=(pz+q-fz)*H+(fx-px)*P+12*8.6-W*wArm+mp*1.9*np.hypot(pinX,pinZ)
            B1=torque/(pz-zc+(xc-px)*m)
        side=abs(pinX-349*speed)
        N=side*(1+2*2/21)
        T=pinZ+mg*N
        tie=q+own-u+(T-1900)/stiff
        cam=xc-4.1+np.tan(a)*(zc+q-station-v)-x@U.T
        parts=np.stack([T/20000,A/10000,B1*U[:,0]/20000,B1*U[:,1]/20000],1)
        g1=T.sum(1,keepdims=True)-pack*life+1750*u
        stop=np.maximum(0.,-g1)
        held=g1<20000*(u-limit)
        g1=np.maximum(g1,20000*(u-limit))
        parts[:,0]=np.where(held,0,parts[:,0])
        g2=A.sum(1,keepdims=True)-draw*(life if wear is None else wear)+270*v
        g3=x if fixed else (B1@U+(rod-10*speed)*x-bias)/20000
        res=np.hstack([tie,cam,g1/20000,g2/10000,g3])
        if report:
            residual=abs(B1-load[:,:,0])
            return dict(stop=stop,xc=xc,zc=zc+q,b=np.rad2deg(b),end=np.rad2deg(end),P=P,T=T,N=N,x=x,q=q,v=v,u=u,th=np.rad2deg(th),
                F=load,normal=Fn*np.cos(alpha),fx=fx,fz=fz,err=abs(res).max(1),local=residual.max(1),
                pin=np.hypot(pinX,pinZ),
                M=np.linalg.norm((P*fx-H*fz)@U,axis=1),Ma=np.linalg.norm((P*fx)@U,axis=1))
        return res,parts
    y=np.tile(np.r_[np.full(6,.86),np.full(6,2.5),0.,0.,0.,0.],(len(rows),1))
    for it in range(18):
        f,base=eval4(y)
        if np.max(abs(f))<2e-9:break
        J=np.zeros((len(y),16,16))
        J[:,:6,12]=-1
        J[:,6:12,13]=-np.tan(a)
        J[:,6:12,14:]=-U
        J[:,12,12]=np.where(y[:,12]>=limit-1e-10,1.,1750/20000)
        J[:,13,13]=270/10000
        J[:,14:,14:]=np.eye(2)*(1 if fixed else ((rod-10*speed)/20000)[:,:,None])
        for i in [0,6]:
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

def cases():
    rows=[];coef=[]
    for mus in product([.06,.10],repeat=5):
        for spin,life,lob,R,h,m in product((0,1),(.95,1.),range(4),(.9,1.),(.3,.5),(7,21)):
            rows.append([mus[0],spin,life,9,10,17.5,R,h,lob,0,0,0,m,lob,lob])
            coef.append(mus[1:4])
    q=matrix()
    return np.vstack([q,rows]),np.vstack([np.tile(q[:,0:1],(1,3)),coef])
def batch(q,fr,fe,station,**kw):
    data=[]
    for i in range(0,len(q),1400):
        d=solve(q[i:i+1400],fe,station,frictions=fr[i:i+1400].T[:,:,None],**kw)
        data.append(d)
    return {k:np.concatenate([d[k] for d in data]) for k in d}
def mesh(z,r=.83,h=.94):
    return dict(np.load(out/f'jaw{z:g}_{r:g}_{h:g}.npz'))
if __name__=='__main__':
    q,fr=cases()
    d=batch(q[::25],fr[::25],mesh(14),14,r=.85,stiff=6500,pack=12000,draw=2180)
    for k,v in d.items():print(k,v.min(),v.max())
    print(d['P'].sum(1).min())




