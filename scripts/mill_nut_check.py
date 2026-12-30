# SPDX-License-Identifier: MIT OR Apache-2.0
"""Nominal fit of the doubled-outboard Y ear and six rear fasteners per nut."""
import math
from pathlib import Path
from netgen.occ import Compound, OCCGeometry, Vec
from mill_y_nut import ear, p, ms

def check():
    walls=p.Shop()
    p.walls(walls,ms.DESIGN)
    bridge=p.Shop(joints=True)
    p.bridge(bridge,ms.DESIGN)
    components=[]
    near=[]
    for side in (-1,1):
        x=369*side
        plate=next(q.solid for q in bridge.pieces if q.name=="Nut plate" and q.solid.center.x*side>0)
        reference=ear(26,side=side,step=True)
        assert (reference-plate).mass+(plate-reference).mass<.001
        for part in bridge.pieces:
            if part.solid is not plate:assert (part.solid*plate).mass<.001,part.name
        flange=p.rod("y",(x,378),40,231,243)*p.box(x-31,230,337,x+31,244,419)
        flange+=p.rod("y",(x,378),25,186,231)
        flange-=p.rod("y",(x,378),16,185,244)
        bolts=[]
        tools=[]
        for k in [60,90,120,240,270,300]:
            c=(x+32.5*math.cos(math.radians(k)),378+32.5*math.sin(math.radians(k)))
            flange-=p.rod("y",c,4.5,230,244)
            # Shank trimmed to pilot diameter in threads for the clearance check.
            bolts.append(p.rod("y",c,6.5,243,251)+p.rod("y",c,4,231,243)+p.rod("y",c,3.4,213,231))
            tools.append(p.rod("y",c,8,251,351))
        assert (flange*plate).mass<1e-4
        for i,b in enumerate(bolts):
            for s in [plate,flange]+bolts[:i]+bolts[i+1:]:
                assert (s*b).mass<1e-4 and (s*tools[i]).mass<1e-4
        # Every moving part stays between the front and rear housing planes.
        for part in walls.pieces:
            if part.name not in ("Mount of the Y motor","Housing of the front Y bearing"):continue
            if part.solid.center.x*side<0:continue
            end=240 if part.name.startswith("Mount") else -200
            obs=part.solid
            bound=obs.bounding_box
            gap=bound[0][1]-251-end if end>0 else 186+end-bound[1][1]
            assert gap>=5.99
            near.append(round(gap,3))
            for q in [plate,flange]+bolts:
                assert (q.Move(Vec(0,end,0))*obs).mass<1e-4
            for i in (6,10):
                if end>0:print("rear shift",i,"min distance",min(b.Move(Vec(0,end+i,0)).Distance(obs) for b in bolts),
                    "overlap mm³",sum((b.Move(Vec(0,end+i,0))*obs).mass for b in bolts))
        components.extend([plate,flange]+bolts)
    dest=Path("build/y_mount.step")
    Compound(components).WriteStep(str(dest))
    assert len(OCCGeometry(str(dest)).shape.solids)==len(components)
    print("Housing gaps",near,"mm, 12 bolt paths checked bare at mid stroke")
if __name__=="__main__":
    check()
