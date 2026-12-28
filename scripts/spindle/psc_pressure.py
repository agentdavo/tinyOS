# SPDX-License-Identifier: MIT OR Apache-2.0
"""Contact screening in N and mm. Hardness is a comparison, never an allowable pressure."""
from math import pi,sqrt,sin,asin,tan,cos,atan,radians,degrees,hypot
from itertools import product
import numpy as np
import psc_profile as iso
from scipy.optimize import brentq

E=210000
nu=.30
Estar=E/(2*(1-nu**2))
# External example only, verify actual hardness and depth on holder groove.
HV58=653
HV60=697
Hholder,Hjaw=(q*9.80665 for q in (HV58,HV60))
def hertz(normal,R,L):
    w=normal/L
    a=sqrt(4*w*R/(pi*Estar))
    return a,2*w/(pi*a),2*a*L

def eject():
    # Ejection on the annular end of the hollow, never on thread crests.
    for stop in iso.hollow_limits:
        print('hollow mm, first touch travel, ejection at full command',stop,nose-stop,stop-(nose-travel))
    print('eject OD clearance through small bore, required radial margin over hollow',
          2*(iso.bore_range[0]-button),button-12.3/2)
    print('H10 upper deviation, end surface strength and seal clearance remain open')
    print('usable release reserve over 1.5 gap and 1.0 float',9.5-travel-2.5)
    assert button<min(iso.bore_range) and nose-travel<min(iso.hollow_limits)
nose,button,travel=10.85,6.72,5.5

# Meridional force balance with pivot friction. Angles in radians. x is radial, z increases into shaft.
pivot=(8.5,28)
cam_center=(4.30,14.10)
pin=1.6
n=6
width=6.30
def force(beta,alpha,contact,spring,mu,spin=0,cam=cam_center,mu2=None,mup=None):
    # Compressing the holder. Pin friction acts against jaw opening outward.
    x,z=contact
    cx,cz=cam
    xp,zp=pivot
    mu2=mu if mu2 is None else mu2
    mup=mu if mup is None else mup
    if beta<=atan(mu2):return 0,0
    axial=spring/n
    radial=axial/tan(alpha+atan(mu))
    d=1/tan(beta-atan(mu2))
    moment=radial*(zp-cz)-axial*(xp-cx)-12*(zp-21.2)+spin*(zp-22)
    P=0
    for _ in range(14):
        reaction=hypot(radial-P*d-12+spin,axial-P)
        P=(moment-mup*pin*reaction)/((zp-z)*d+x-xp)
    return n*P,P/(sin(beta)-mu2*cos(beta))

def tip_rotated(center,angle):
    dx,dz=center[0]-pivot[0],center[1]-pivot[1]
    return pivot[0]+dx*cos(angle)+dz*sin(angle),pivot[1]-dx*sin(angle)+dz*cos(angle)

def pressure(N,R,r,x):
    # Opposite signs of curvature for an internal support.
    if R<=r:raise ValueError('no point model for conformal/interfering radii')
    length=2*x*asin(width/(2*x))
    return hertz(N,1/(1/r-1/R),length)

# Jaw nose radius and centre station are design choices. Derive tangent, not a prescribed angle.
lip=.60
jz=14.352
Cr,Cz,end,zend,edge=iso.groove()
jx=Cr+sqrt((iso.groove_R-lip)**2-(jz-Cz)**2)
beta=atan((jz-Cz)/(jx-Cr))
patch=(Cr+iso.groove_R*cos(beta),Cz+iso.groove_R*sin(beta))
def tangent(B,G,R,L):
    C,Z,stop,ze,X=iso.groove(B,G,R,L)
    # Outside tangency to internal arc, including the rotation of the rocker.
    # Solve analytically for intersection between two circles.
    xp,zp=pivot
    U,V=xp-C,zp-Z
    A,Bj=jx-xp,jz-zp
    m=U*A+V*Bj
    q=U*Bj-V*A
    radius=R-lip
    from math import atan2,acos
    c=(radius**2-A*A-Bj*Bj-U*U-V*V)/(2*hypot(m,q))
    if not -1<=c<=1:return None
    angle=atan2(q,m)+acos(c)
    if angle>pi:angle-=2*pi
    x,z=tip_rotated((jx,jz),angle)
    if x<C:return None
    b=atan2(z-Z,x-C)
    if not 0<b<stop:return None
    return b,(C+R*cos(b),Z+R*sin(b)),angle,min(b,stop-b)*R

def choose():
    def limits(angle):
        return [force(beta,radians(angle),patch,F,u,spin)[0] for F,u,spin in
                ((3600,.1,0),(4000,.06,65))]
    low=brentq(lambda a:limits(a)[1]-16000,4,14)
    high=brentq(lambda a:limits(a)[0]-10400,4,14)
    # Retain 4 kN if feasible at nominal shape. Balance fractional margins.
    trial=round(brentq(lambda a:limits(a)[1]/16000+limits(a)[0]/10400-2,low,high),2)
    return low,high,trial
amin,amax,cone=choose()
def sample():
    print('lip radius, centre and contact, beta deg, admissible nominal cone bracket and chosen',
          lip,jx,jz,patch,degrees(beta),amin,amax,cone)
    print('approximate indentation pressure MPa for screening only',Hholder,Hjaw)
    for mu in (.06,.08,.10,.14):
        for spring,spin in ((3600,0),(4000,65)):
            pull,N=force(beta,radians(cone),patch,spring,mu,spin)
            print('mu, spring, spin, pull, N, half width, peak, area',mu,spring,spin,pull,N,*pressure(N,.75,lip,patch[0]))
    for npts in (2,9,15):
        # Include all corners and interior of all load-controlling size intervals.
        cases=list(product(*[np.linspace(u,v,npts) for u,v in (iso.bore_range,iso.bottom_range,
                         (.65,.75),(13.4,13.6))]))
        records=[]
        for data in cases:
            B,G,R,L=data
            sol=tangent(*data)
            if sol is None:continue
            b,q,angle,edge_dist=sol
            low=force(b,radians(cone),q,3600,.10)[0]
            high,N=force(b,radians(cone),q,4000,.06,65)
            if low<=0 or high<=0 or b<atan(.10):continue
            a,peak,A=pressure(N,R,lip,q[0])
            records.append((degrees(b),low,high,a,peak,A,edge_dist-a,degrees(angle),*data))
        r=np.array(records).reshape(-1,12)
        print('mesh/total, interior, full patch, also force window',npts,len(cases),len(r),
              sum(r[:,6]>0),sum((r[:,6]>0)&(r[:,1]>=10400)&(r[:,2]<=16000)))
        for label,t in [('geometric',r),('unclipped',r[r[:,6]>0])]:
            if len(t):
                print(label,'min/max on beta, worn, new, a, MPa, area, margin, swing')
                print(np.round(t[:,:8].min(0),4),np.round(t[:,:8].max(0),4))
        if npts==2:print('corner results',np.round(r,4))
    for l in (13.4,13.45,13.5,13.55,13.6):
        sol=tangent(7.5,8.25,.75,l)
        print('L sweep',l,sol)
        if sol:
            h,c,angle,d=sol
            print(degrees(h),force(h,radians(cone),c,3600,.1),force(h,radians(cone),c,4000,.06,65))
if __name__=='__main__':
    sample()
    eject()
