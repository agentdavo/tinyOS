# SPDX-License-Identifier: MIT OR Apache-2.0
"""Frictionless normal contact. Finite 3D patch on two elastic half spaces.
Cell pressures MPa. Lateral crown and exact free circular gaps in mm.
"""
import numpy as np
from scipy.fft import rfft2,irfft2
from c42_solve import *
E,nu,r0=210000,.30,.83
drop=.020;lf=.985;wan=7.4;ease=.65
def contact(N,R,angle,end,x,relief=drop,w=wan,run=ease,n=40,logfactor=lf,r=r0,case=None,tilt=0,field=False):
    # x = pitch radius, y = local lateral arc, s = meridian tangent distance.
    L=2*x*np.arcsin(w/(2*x))
    dx,dy=1.08/n,L/(4*n)
    s=(np.arange(n)+.5-n/2)*dx
    y=(np.arange(4*n)+.5-2*n)*dy

    gap=(r-np.sqrt(r*r-s*s))-(R-np.sqrt(R*R-s*s))
    gap=gap[:,None]
    if logfactor:
        gap=gap-relief*np.log(1-logfactor*(2*x*np.sin(y/x)/w)**2)/(-np.log(1-logfactor))
    else:
        gap=gap+relief*np.clip((abs(x*np.sin(y/x))-w/2+run)/run,0,1)**2
    s=s[:,None]
    dn=ds=0.
    if case is not None:
        row,j=case
        mu,sp,life,B,G,L,R,h,m,phase,p1,p2,mask,mg,mb=row
        def locus(g):
            X=B+.025*np.cos(mb*g+p2)*(mb>0)
            Y=G+.025*np.cos(mg*g+p1)*(mg>0)
            Z=L+.015*np.cos(m*g+phase)*(m>0)
            return groove(X,Y,Z,R,h)
        D0,Z0,_=locus(t[j])
        D,Z,end=locus(t[j]+y/x)
        dn=(D-D0)*np.cos(angle)+(Z-Z0)*np.sin(angle)
        ds=-(D-D0)*np.sin(angle)+(Z-Z0)*np.cos(angle)
    gap=gap+dn+tilt*y+np.sqrt(R**2-(s-ds)**2)-np.sqrt(R**2-s**2)
    bound=np.broadcast_to(((s-ds)<=R*np.sin(end-angle))&((s-ds)>=-R*np.sin(angle)),gap.shape)
    assert bound.any()
    # Integral of 1/r over each rectangular cell including the singular self cell.
    X=(np.arange(-n,n)+.0)[:,None]*dx
    Y=(np.arange(-4*n,4*n)+.0)[None,:]*dy
    def I(u,v):return u*np.arcsinh(v/abs(u))+v*np.arcsinh(u/abs(v))
    K=sum(i*j*I(X+i*dx/2,Y+j*dy/2) for i in (-1,1) for j in (-1,1))/(np.pi*(E/2/(1-nu**2)))
    fft=rfft2(np.fft.ifftshift(K))
    scale=1/K.sum()
    def compliance(v):return irfft2(fft*rfft2(v,s=K.shape))[:n,:4*n]
    # Projection onto the compressive simplex preserves total normal load exactly.
    def project(v):
        v[~bound]=-1e8
        m=np.sort(v.ravel())[::-1]
        t=(np.cumsum(m)-N/(dx*dy))/np.arange(1,m.size+1)
        return np.maximum(v-t[np.count_nonzero(m>t)-1],0)
    q=project(-scale*gap)
    v=q.copy()
    for i in range(1200):
        w0=project(v-scale*(compliance(v)+gap))
        v=w0+i/(i+3)*(w0-q)
        q=w0
        if i%25==0:
            a=gap+compliance(q)
            err=max(a[q>0])-np.min(a[bound])
            if err<.0000002:break
    assert abs(q.sum()*dx*dy-N)<.01 and err<1e-6,(err,N)
    high=bound&~np.roll(bound,-1,axis=0)
    low=bound&~np.roll(bound,1,axis=0)
    high[-1]=bound[-1];low[0]=bound[0]
    if field:return y,s[:,0],q,bound
    return np.array([q.max(),np.sum(q>0)*dx*dy,q[high].max(),q[low].max(),q[:,[0,-1]].max(),np.max(abs(s[:,0][np.max(q,axis=1)>0])),np.sum(q*y)/q.sum(),err*1e6,np.min((R*np.sin(end-angle)-s+ds)[q>0])-dx/2,np.min((s-ds+R*np.sin(angle))[q>0])-dx/2])

def width(x):
    k=.574
    return np.minimum(8.6,2*k*(np.sqrt((1+k*k)*x*x-k*k*1.96**2)-1.96)/(1+k*k))
def patch(a,i,j,r=.83,c=.020,n=32,field=False):
    q=a['rows'];b=np.deg2rad(a['b'][i,j]);e=np.deg2rad(a['end'][i,j])
    x=a['fx'][i,j]
    return contact(a['normal'][i,j],q[i,6],b,e,x,relief=c,w=width(x),r=r,case=(q[i],j),n=n,field=field)
def screen(d,r):
    q=d['rows'];N=d['normal'];x=d['fx']
    b=np.deg2rad(d['b']);R=q[:,6,None];e=np.deg2rad(d['end'])
    half=np.sqrt(4*N/width(x)/(np.pi*115385*(1/r-1/R)))
    edge=R*np.sin(e-b)-half
    # Sample free gaps round the chord to identify worst loaded, tilted and bowed faces.
    dn=[];ds=[]
    for s in np.linspace(-1,1,17):
        mu,sp,life,B,G,L,rr,h,m,phase,p1,p2,mask,mg,mb=q.T[:,:,None]
        g=t+s*np.arcsin(width(x)/(2*x))
        D,Z,ee=groove(B+.025*np.cos(mb*g+p2)*(mb>0),G+.025*np.cos(mg*g+p1)*(mg>0),L+.015*np.cos(m*g+phase)*(m>0),R,h)
        dx=D-x+R*np.cos(b);dz=Z-d['fz']+R*np.sin(b)
        dn.append(dx*np.cos(b)+dz*np.sin(b))
        ds.append(R*np.sin(ee-b)-half-dx*np.sin(b)+dz*np.cos(b))
    dn=np.array(dn);spread=np.ptp(dn,axis=0)
    p=2*N/(np.pi*width(x)*half)
    score=p*(1+spread/.075)
    return [N,-edge,-np.min(ds,axis=0),p,score,p*(1+np.maximum(dn[0],dn[-1])/.03),spread,p*(1-np.minimum(dn[0],dn[-1])/.03)]
def study():
    with open(out/'contact.csv','w') as f:
        print('own,r,crown_um,n,row,jaw,mu,w,N,b,end,peak,area,upper,lower,side,extent,offset,res_nm,gapUpper,gapLower',file=f)
        for err,name in [(10,'fine'),(5,'tight')]:
            a=dict(np.load(out/(name+'.npz')))
            q=a['rows']
            for r in ([.83,.84,.85,.86] if err==10 else [.83]):
                if r!=.83:
                    q0,fr=cases()
                    a=batch(q0,fr,mesh(14.5,.83,.52),14.5,r=r,pack=11700,draw=2300,stiff=6500)
                    q=a['rows']=q0
                values=screen(a,r)
                which={(18554,1)}
                for mask in [(q[:,0]<=.1),(q[:,0]>.1),(q[:,0]<=.1)&(np.arange(len(q))>=17392)]:
                    for v in values:
                        ok=mask&(q[:,2]>=.95)
                        which.add(np.unravel_index(np.where(ok[:,None],v,-np.inf).argmax(),v.shape))
                for i,j in sorted(which):
                    for c,n in [(12,24),(20,24),(32,24)]+([(20,48)] if r==.83 else []):
                        print(err,r,c,n,i,j+1,q[i,0],width(a['fx'][i,j]),a['normal'][i,j],a['b'][i,j],a['end'][i,j],*patch(a,i,j,r,c*.001,n),sep=',',file=f,flush=True)
if __name__=='__main__':study()

