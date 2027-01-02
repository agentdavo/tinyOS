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
    extra=ms.DESIGN["flange_extra"]
    face=166+extra
    from mill_pack_fit import stack
    pieces=stack()
    def item(name):
        return next(q.solid for q in pieces if q.name==name)
    flange=item("Front housing")
    lantern=item("Lantern")
    head=item("Readhead of the encoder")
    nose=(item("Nose housing lip")+item("Nose housing envelope")+item("Lock shoe envelope"))
    seal=item("Purge labyrinth")+item("Labyrinth shoulder")
    switch=next(q.solid for q in s.pieces(extra) if q.name=="Switch of the lock")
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
    # Bottom 30 mm is one full end plate. Check the final flange datum and every nominal hole.
    tools=[]
    assert abs(lower.bounding_box[0].z-face)<1e-4
    assert abs(flange.bounding_box[0].z-156)<1e-4
    assert abs(fasteners[0].bounding_box[1].z-face-19)<1e-4
    for xy in bolt:
        x,y=xy
        assert min(80-abs(x),62-y,y+82)>=10
        assert math.hypot(x,y)>57.5+8
        # Major-diameter envelopes, no thread drawing. 5 mm depth beyond the screw and 6 mm of solid backing.
        assert (lower*cylinder(xy,4,face,face+24)).mass<1e-4
        assert abs((lower*cylinder(xy,4,face+24,face+30)).mass-96*math.pi)<1e-3
        tools.append(cylinder(xy,8,60,148))
    assert (flange*lower).mass<1e-4
    for i,(tool,bolt_solid) in enumerate(zip(tools,fasteners)):
        for q in [flange,lower,nose,seal,switch]+fasteners[:i]+fasteners[i+1:]:
            assert (q*bolt_solid).mass<1e-4 and (q*tool).mass<1e-4
    installed=lower+upper
    assert len(installed.solids)==1
    # Continuous bounding sweep from below, including the offset readhead.
    for shape in (lantern,head,cylinder((0,0),53,165,430),cylinder((0,0),52,165,493),
                  p.box(38.5,-9,165,54,9,447),cylinder((0,0),15,165,521)):
        assert (installed*shape).mass<1e-4
    result.update(pattern=bolt,tool_to_nose=min(math.hypot(*pt)-57.5-8 for pt in bolt),
                  edge=min(min(80-abs(x),62-y,y+82)-6.5 for x,y in bolt),
                  lever=face-120,head_to_slot=2,lantern_to_pocket=2,
                  rear_remaining=62-54,thread_depth=19)
    dest=B/"spindle_mount.step"
    package=Compound([upper,lower,flange,nose,seal,lantern,head]+fasteners)
    package.WriteStep(str(dest))
    assert len(OCCGeometry(str(dest)).shape.solids)==len(package.solids)
    (B/"spindle_mount.json").write_text(json.dumps(result,indent=2))
    print(result)

def projecting():
    """C4 envelope with nominal race seats and a lock keep-out."""
    d = dict(ms.FEED,projecting=True)
    shop = p.Shop(joints=True)
    p.ram(shop,d)
    import mill_joints
    plates = [q for q in shop.pieces if q.kind=="plate"]
    mill_joints.join(plates,p.seats(d),locating=True)
    for a,b in combinations(plates,2):
        assert (a.solid*b.solid).mass<.001,(a.name,b.name)
    wall = p.welded(plates,"ram")
    assert len(wall.solids)==1
    def ann(ro,ri,a,b):
        return cylinder((0,0),ro,a,b)-cylinder((0,0),ri,a-1,b+1)
    # Separate the lock reserve, bearing pack, clamping space, motor envelope.
    rings = [ann(42.5,30,168.4+15*i,181.4+15*i) for i in range(4)]
    lock = ann(57.5,23,144,156)
    barrel = ann(52,42.5,156,232)
    flange = p.box(-80,-82,232,80,62,242)-cylinder((0,0),42.5,231,243)
    motor = ann(53,47.5,242,395)
    screws = []
    for xy in bolt:
        flange -= cylinder(xy,4.5,231,243)
        screws.append(cylinder(xy,6.5,224,232)+cylinder(xy,4,232,262))
    package = [wall,lock,barrel,flange,motor,*rings,*screws]
    for a,b in combinations(package,2):
        assert (a*b).mass<.001
    for xy in bolt:
        tool = cylinder(xy,8,60,224)
        assert all((tool*q).mass<.001 for q in package)
    for sweep in (cylinder((0,0),53,241,430),p.box(38.5,-9,241,54,9,447),
                  cylinder((0,0),52,241,493),cylinder((0,0),15,241,521)):
        assert (wall*sweep).mass<.001
    path = B/"projecting_envelope.step"
    Compound(package).WriteStep(str(path))
    assert len(OCCGeometry(str(path)).shape.solids)==len(package)
    print("Trial ram, mounting and insertion envelopes clear. STEP",path)


if __name__=="__main__":
    B.mkdir(exist_ok=True)
    review()
    projecting()
