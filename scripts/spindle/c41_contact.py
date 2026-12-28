# SPDX-License-Identifier: MIT OR Apache-2.0
"""Frictionless normal contact. Finite 3D patch on two elastic half spaces.
Cell pressures MPa. Lateral crown and exact free circular gaps in mm.
"""
import numpy as np
from scipy.fft import rfft2,irfft2
from c41_matrix import *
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
    return np.array([q.max(),np.sum(q>0)*dx*dy,q[high|low].max(),q[:,[0,-1]].max(),np.max(abs(s[:,0][np.max(q,axis=1)>0])),np.sum(q*y)/q.sum(),err*1e6])
def screen(style):
    d=dict(np.load(out/(style+'.npz')));q=d['rows']
    N=d['normal'];b=np.deg2rad(d['b']);e=np.deg2rad(d['end'])
    i=d['valid']; R=q[:,6]
    est=np.zeros_like(b);width=np.zeros_like(b)
    for rad in (.9,.95,1.):
        ns=np.arange(1500,7501,500)
        z=np.stack([contact(v,rad,.8,1.5,9.65,n=32) for v in ns])
        m=R==rad;est[m]=np.interp(N[m],ns,z[:,0]);width[m]=np.interp(N[m],ns,z[:,4])
    clear=np.minimum(R[:,None]*np.sin(e-b),R[:,None]*np.sin(b))-width
    print(style,flush=True)
    cases=set()
    for name,ok in [('base',i&(q[:,0]<=.1)&(np.arange(len(q))<17392)),('mid',i&(q[:,0]<=.1)&(np.arange(len(q))>=17392)),('challenge',i&(q[:,0]==.14))]:
        print(name,ok.sum(),'projected patch hits',sum((clear[ok]<=0).any(1)),'max pressure',est[ok].max(),flush=True)
        for val in [-clear,est,N]:
            cases.add(np.unravel_index(np.argmax(np.where(ok[:,None],val,-1e9)),val.shape))
    # Deliberately include a mid-size holder with correlated radial errors, and mixed phase.
    mid=i&(q[:,0]==.1)&(np.arange(len(q))>=17392)
    for order in (1,2,3):
        ok=mid&(q[:,8]==order)&(q[:,13]==order)&(q[:,14]==order)
        cases.add(np.unravel_index(np.argmax(np.where(ok[:,None],N,-1e9)),N.shape))
    for j,k in sorted(cases):
        args=N[j,k],R[j],b[j,k],e[j,k],d['fx'][j,k]
        p0=contact(*args,n=40)
        p1=contact(*args,n=40,case=(q[j],k))
        p2=contact(*args,n=60,case=(q[j],k))
        print(j,k+1,q[j,0],q[j,[8,13,14]].astype(int),'N',round(N[j,k]),'straight',np.round(p0[:4],1),'lobed',np.round(p1[:4],1),'fine',np.round(p2,3),flush=True)
if __name__=='__main__':
    for key in ['rock','rib']:screen(key)


