# SPDX-License-Identifier: MIT OR Apache-2.0
"""In-memory segment variants. No part exports or modifications to 3a.1 data."""
import c31_shape as s, c31_fe as fe
from math import radians,sin,cos,acos,degrees
from pathlib import Path
root=s.out.parent/'3a2'
base=s.outline
def run(name,h=.48):
    dest=root/name
    dest.mkdir(exist_ok=True,parents=True)
    fe.out=dest
    s.front=.52 if name=='small' else .62
    def shape(t):
        pts=base(t)
        if name=='compound':
            # tangent biarc: R0.50 exit, R0.76 into neck, common tangent angle.
            X,Z,A=s.blend(.62)
            a,b=.50,.76
            x=s.p.k.jx+(s.p.k.lip+a)*cos(radians(A))
            z=s.p.k.jz+(s.p.k.lip+a)*sin(radians(A))
            ang=-degrees(acos((s.neck+b-x)/(a-b)))
            xx=x+(a-b)*cos(radians(ang))
            zz=z+(a-b)*sin(radians(ang))
            pts[7:8]=[s.arc(x,z,a,A-180,ang),s.arc(xx,zz,b,ang,-180)]
        return pts
    s.outline=shape
    s.jaw.cache_clear()
    print('variant',name,shape(2)[6:9],flush=True)
    fe.model(2,h,True)
if __name__=='__main__':
    for name in ('base','small','compound'):run(name)
    run('fine',.385)

