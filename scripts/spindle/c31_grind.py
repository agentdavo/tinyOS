# SPDX-License-Identifier: MIT OR Apache-2.0
"""Crown grinding surface, process model and blank. mm. Separate from structural FE mesh."""
from c31_shape import *
from math import log
import front_step
import csv
def relief(y):
    return drop*log(1-lf*(2*y/wan)**2)/log(1-lf)
def tooling():
    def section(y):
        r=p.k.lip-relief(y)-.0004
        def P(t):
            b=radians(t)
            return Pnt(sqrt((p.k.jx+r*cos(b))**2-y*y),y,p.k.jz+r*sin(b))
        pts=[P(t) for t in range(-2,87,4)]
        e=o.SplineInterpolation(pts)
        v=[pts[-1],Pnt(pts[-1][0],y,15.31),Pnt(9.,y,15.31),Pnt(9.,y,pts[0][2]),pts[0]]
        return Wire([e]+[Segment(a,b) for a,b in zip(v,v[1:])])
    return o.ThruSections([section(-(wan/2+.01)*cos(pi*j/40)) for j in range(41)])
@cache
def ground():
    cut=tooling()
    print("tool",len(cut.solids),cut.mass,cut.bounding_box,flush=True)
    return jaw()-cut
if __name__=='__main__':
    front_step.dest=out
    for name,s in [('jaw_blank',jaw()),('jaw_ground',ground())]:
        print(name,len(s.solids),len(s.shells),s.mass,len(s.faces))
        assert len(s.solids)==len(s.shells)==1 and 395<s.mass<397
        if name=="jaw_ground":assert jaw().mass-s.mass>.004
        r=front_step.exchange(s,out/(name+'.step'),[name])
        assert r[-1]
    print('zero pitch reference set by gauge after cup grind')
    with (out/'crown.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['abs_y_mm','relative_setback_um'])
        for i in range(101):
            y=i*wan/200
            w.writerow([round(y,5),round(1000*relief(y),6)])
