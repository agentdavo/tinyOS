# SPDX-License-Identifier: MIT OR Apache-2.0
"""Geometry-only surface derivative and grinding point screen. No CAD."""
from c47 import *
import c46_grind as path
from c44_contact import width,jx
def run():
    p=np.loadtxt(out/'selected.txt')
    path.out=out
    path.relief=lambda _,g,v:surface(p,g,v)
    path.access()
    v=np.linspace(0,1,8001)
    x=np.maximum(v-orig.v0,0);t=np.minimum(1,x/orig.ramp)
    k,b=orig.k,orig.b;u=k*v*v
    d1=np.where(v<=orig.v0,2*b*k*v*u/(1-u),
        orig.s0+orig.h0*x+(orig.h1-orig.h0)*(x-orig.ramp*(t-t**3+.5*t**4)))
    d2=np.where(v<=orig.v0,2*b*k*u*(3-u)/(1-u)**2,
        orig.h0+(orig.h1-orig.h0)*t*t*(3-2*t))
    q=[]
    for g in np.linspace(0,90,721):
        W=width(jx+.83*np.cos(np.radians(g)))/2
        apex=1000*surface(p,g,0.)
        edge=1000*surface(p,g,1.)
        A=edge-apex-orig.B
        slope=(2*A*v+d1)/(1000*W)
        R=(1+slope**2)**1.5*1000*W**2/(d2+2*A)
        assert min(slope)>=0 and A>0
        q.append([g,apex,edge,A,min(R),np.degrees(np.arctan(slope[-1]))])
    print('minimum',np.min(q,0),'maximum',np.max(q,0))
    np.savetxt(out/'profile.csv',q,delimiter=',',header='angle,centre_um,edge_um,A_um,Rmin_mm,end_deg',comments='')
if __name__=='__main__':run()
