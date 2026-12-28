# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC40, design estimates mm. All geometry exploratory. No change to the 32 study."""
from front_cad import *
from math import sqrt
from c31_shape import arc
out=p.b.root/'build/spindle/4a'
out.mkdir(exist_ok=True,parents=True)
px,pz=11.65,36.5
pivot4=Axis(Pnt(px,0,pz),Vec(0,1,0))
lip=.83
jx,jz=9+.17*cos(radians(44)),18.5+.17*sin(radians(44))
neck=8.16
wan=8.6
ease,drop,lf=.65,.020,.985
slope=tan(radians(7))
def edges4(trial):
    R=trial
    x=neck+R
    dz=sqrt((R+lip)**2-(x-jx)**2)
    z=jz+dz
    deg=degrees(atan2(dz,x-jx))
    path=[(4.1+.55*slope,17.45),(5.35,17.18),(8.7,17.18),
          (jx, jz-lip),arc(jx,jz,lip,-90,34),arc(jx,jz,lip,34,54),arc(jx,jz,lip,54,deg),
          arc(x,z,R,deg-180,-180),(neck,23.55),arc(neck+2.65,23.55,2.65,180,90),
          (11.1,26.2),(11.1,27),(10.7,27.4),(10.7,28.4),(11.1,28.8),(11.1,30.2),
          (14.65,33.8),(14.65,39.6),(8.35,39.6),(8.35,33.7),(3.89,24),(3.89,20),
          (4.1-.55*slope,18.55)]
    a=path[0]
    for b in path[1:]+path[:1]:
        via=None
        if isinstance(b[0],tuple):via,b=b
        yield a,b,via,''
        a=b
@cache
def jaw(trial=.82):
    s=o.Revolve(profile(edges4(trial)),axis,90).Rotate(axis,-45)
    c=1.60+wan/2/.574
    s=s*polygon([(1.60,0),(c,-wan/2),(16,-wan/2),(16,wan/2),(c,wan/2)],12,30)
    cut=Face(wire([(0,y,z) for y,z in [(4.4,26.4),(6,26.4),(6,42),(3.12,42),(3.12,31.5)]])).Extrude(Vec(16,0,0))
    s=s-cut-rot(cut,180).Move((16,0,0))
    return s-drill((px,-5,pz),(px,5,pz),1.91)
if __name__=='__main__':
    q=jaw()
    print(q.mass,q.center,[(tuple(round(a,3) for a in f.center),round(f.mass,3)) for f in q.faces if abs(f.center[1])<.01])
    print(p.seat,p.end,p.recess,palette,p.d.tools[0])






