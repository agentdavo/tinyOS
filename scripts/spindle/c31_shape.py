# SPDX-License-Identifier: MIT OR Apache-2.0
"""3a.1 jaw trials. Lengths mm, design estimates. The baseline definitions remain available."""
from front_cad import *
from math import atan2,sqrt
out=p.b.root/'build/spindle/3a1'
out.mkdir(exist_ok=True,parents=True)
neck=7.08
rear=2.20
front=.62
wan=6.70
inter=1.29
# Logarithmic crown normal to the lip. Quadratic run used for comparison only.
ease=.45
drop=.020
lf=.985
def arc(cx,z,r,a,b):
    return tuple((cx+r*cos(radians(t)),z+r*sin(radians(t))) for t in ((a+b)/2,b))
def blend(R):
    x=neck+R
    dz=sqrt((R+p.k.lip)**2-(x-p.k.jx)**2)
    return x,p.k.jz+dz,degrees(atan2(dz,x-p.k.jx))
def outline(trial):
    pts=p.path()
    if trial==0:return pts
    # Root spans z=17.9 to 20.1, tangent into unmodified garter seat.
    idx=pts.index((neck,19.55))
    pts[idx:idx+2]=[(neck,20.1-rear),arc(neck+rear,20.1-rear,rear,180,90)]
    if trial>=2:
        x,z,deg=blend(front)
        v=pts[5][0][1]
        start=degrees(atan2(v[1]-p.k.jz,v[0]-p.k.jx))
        pts[6:9]=[arc(p.k.jx,p.k.jz,p.k.lip,start,deg),arc(x,z,front,deg-180,-180)]
        # Keep the full web through the neck. Smoothly open towards the sector.
        i=pts.index((5.55,24))
        pts[i:i+2]=[(5.55,25.5),(3.65,19.7),(3.65,17)]
    return pts
def edges(trial):
    pts=outline(trial)
    x=pts[0]
    for y in pts[1:]:
        tag='free'
        via=None
        if isinstance(y[1],str):y,tag=y
        if isinstance(y[0],tuple):via,y=y
        yield x,y,via,tag
        x=y
@cache
def jaw(trial=2):
    if trial==0:return segment()
    s=o.Revolve(profile(edges(trial)),axis,90).Rotate(axis,-45)
    b,w=(inter,wan/2) if trial>=2 else (p.intercept,3.15)
    c=b+w/p.slope
    s=s*polygon([(b,0),(c,-w),(13,-w),(13,w),(c,w)],8,26)
    for sign in (-1,1):
        s=s-Box((-1,2.70 if sign>0 else -6,22),(15,6 if sign>0 else -2.70,32))
    return s-drill((p.px,-5,p.pz),(p.px,5,p.pz),p.pr+p.pclear)
if __name__=='__main__':
    print(blend(front))
    for i in range(3):
        s=jaw(i)
        print(i,s.mass,[(tuple(round(a,3) for a in f.center),round(f.mass,3)) for f in s.faces if abs(f.center[1])<.01 and 12.9<f.center[2]<16])
        for alpha,shiftz,slide in [(0,0,0),(4.5,.32,5.5),(-.5,.32,-.8)]:
            j=shift(s.Rotate(pivot,alpha),shiftz)
            print(alpha,[(key,round((j*q).mass,7)) for key,q in [('bore',holder(True) if not alpha else tube(7.475,12,0,19.1)),('cam',shift(cam(),-slide)),('next',rot(j,60)),('body',shift(carrier(),shiftz))]])
