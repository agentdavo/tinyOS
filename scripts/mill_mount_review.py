# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check the current display spindle against actual rams and the current flange."""
from pathlib import Path
from itertools import combinations
import math
import json
from netgen.occ import OCCGeometry, Compound
import mill_spindle as s
import mill_structure as ms
import mill_plates as p

B=Path(__file__).resolve().parents[1]/"build"
bolt=p.FLANGE_BOLTS
def cylinder(at,r,a,b):
    return p.rod("z",at,r,a,b)

def review():
    pieces=s.pieces()
    def item(name):
        return next(q.solid for q in pieces if q.name==name)
    flange=item("Front housing")
    lantern=item("Lantern")
    head=item("Readhead of the encoder")
    nose=item("Nose housing")
    switch=item("Switch of the lock")
    fasteners=[q.solid for q in pieces if q.name.startswith("Screw M8")]
    assert len(fasteners)==len(bolt)==12
    result={}
    shop=p.Shop()
    p.ram(shop,ms.DESIGN)
    plates=[q for q in shop.pieces if q.kind=="plate"]
    lower=next(q.solid for q in plates if q.name=="Nose")
    upper=p.welded([q for q in plates if q.name!="Nose"],"ram")
    ram=lower+upper
    tabbed=p.Shop(joints=True)
    p.ram(tabbed,ms.DESIGN)
    import mill_joints
    parts=[q for q in tabbed.pieces if q.kind=="plate"]
    mill_joints.join(parts,p.seats(ms.DESIGN),locating=True)
    for a,b in combinations(parts,2):
        assert (a.solid*b.solid).mass<.001,(a.name,b.name)
    for q in pieces:
        assert (q.solid*ram).mass<.001,(q.name,(q.solid*ram).mass)
    # Bottom 30 mm is one full end plate. Upper walls start at Z196.
    tools=[]
    for xy in bolt:
        x,y=xy
        assert min(80-abs(x),62-y,y+82)>=10
        assert math.hypot(x,y)>57.5+8
        # Major-diameter envelopes, no thread drawing. 4 mm bottom allowance.
        assert (lower*cylinder(xy,4,166,190)).mass<1e-4
        assert abs((lower*cylinder(xy,4,190,196)).mass-96*math.pi)<1e-3
        tools.append(cylinder(xy,8,60,148))
    assert (flange*lower).mass<1e-4
    for i,(tool,bolt_solid) in enumerate(zip(tools,fasteners)):
        for q in [flange,lower,nose,switch]+fasteners[:i]+fasteners[i+1:]:
            assert (q*bolt_solid).mass<1e-4 and (q*tool).mass<1e-4
    installed=lower+upper
    assert len(installed.solids)==1
    # Continuous bounding sweep from below, including the offset readhead.
    for shape in (lantern,head,cylinder((0,0),53,165,430),cylinder((0,0),52,165,493),
                  p.box(38.5,-9,165,54,9,447),cylinder((0,0),15,165,521)):
        assert (installed*shape).mass<1e-4
    result.update(pattern=bolt,tool_to_nose=min(math.hypot(*pt)-57.5-8 for pt in bolt),
                  edge=min(min(80-abs(x),62-y,y+82)-6.5 for x,y in bolt),
                  lever=166-120,head_to_slot=2,lantern_to_pocket=2,
                  rear_remaining=62-54,thread_depth=20)
    dest=B/"spindle_mount.step"
    package=Compound([upper,lower,flange,nose,lantern,head]+fasteners)
    package.WriteStep(str(dest))
    assert len(OCCGeometry(str(dest)).shape.solids)==len(package.solids)
    (B/"spindle_mount.json").write_text(json.dumps(result,indent=2))
    print(result)

if __name__=="__main__":
    B.mkdir(exist_ok=True)
    review()
