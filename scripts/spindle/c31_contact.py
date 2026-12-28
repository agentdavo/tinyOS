# SPDX-License-Identifier: MIT OR Apache-2.0
"""Frictionless normal contact. Finite 3D patch on two elastic half spaces.
Cell pressures MPa. Lateral crown and exact free circular gaps in mm.
"""
import numpy as np
from scipy.fft import rfft2,irfft2
from c31_shape import out,wan,ease,drop,p,lf
import sys
def contact(N,R,angle,end,x,relief=drop,w=wan,run=ease,n=40,logfactor=lf):
    # x = pitch radius, y = local lateral arc, s = meridian tangent distance.
    L=2*x*np.arcsin(w/(2*x))
    dx,dy=.72/n,L/(4*n)
    s=(np.arange(n)+.5-n/2)*dx
    y=(np.arange(4*n)+.5-2*n)*dy
    r=p.k.lip
    gap=(r-np.sqrt(r*r-s*s))-(R-np.sqrt(R*R-s*s))
    gap=gap[:,None]
    if logfactor:
        gap=gap-relief*np.log(1-logfactor*(2*x*np.sin(y/x)/w)**2)/(-np.log(1-logfactor))
    else:
        gap=gap+relief*np.clip((abs(x*np.sin(y/x))-w/2+run)/run,0,1)**2
    bound=(s<=R*np.sin(end-angle))&(s>=-R*np.sin(angle))
    # Integral of 1/r over each rectangular cell including the singular self cell.
    X=(np.arange(-n,n)+.0)[:,None]*dx
    Y=(np.arange(-4*n,4*n)+.0)[None,:]*dy
    def I(u,v):return u*np.arcsinh(v/abs(u))+v*np.arcsinh(u/abs(v))
    K=sum(i*j*I(X+i*dx/2,Y+j*dy/2) for i in (-1,1) for j in (-1,1))/(np.pi*p.k.Estar)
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
    hit=bool(q[np.where(bound)[0][[0,-1]]].max()>1)
    print('3D N R beta w relief mesh peak MPa area mm2 edge MPa clipped residual nm',
          *np.round([N,R,np.degrees(angle),w,relief,n,q.max(),np.sum(q>0)*dx*dy,q[:,0].max()],4),
          hit,round(err*1e6,3),flush=True)
    return s,y,q
if __name__=='__main__':
    for d in [0,.006,.010,.016,.024]:
        contact(4900,.75,.65,1.31,8.05,d)
