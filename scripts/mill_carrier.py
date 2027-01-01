# SPDX-License-Identifier: MIT OR Apache-2.0
"""Export the actual machined right carrier for the CPU voxel comparison."""
import json
import math
import numpy as np
from netgen.occ import Compound
from mill_structure import DESIGN, triangles
import mill_nine as n
import mill_plates as p
from pathlib import Path

Path('build').mkdir(exist_ok=True)
cases = {}
for variant in ('m8','m10','rib','deep','six','face36','spread','spread36'):
    shop = p.Shop()
    n.feet(shop,True,variant)
    body = next(q.solid for q in shop.pieces if q.name=='Nut housing' and q.solid.center.x>0)
    pts, faces = triangles(body)
    cases[variant] = dict(bolts=n.carrier_bolts(variant),kg=body.mass*p.STEEL,p=[v/10 for point in pts for v in point],t=[i for face in faces for i in face])
Path('build/carriers.json').write_text(json.dumps(cases))

# Check installed solids on both sides, against both bearing housings at travel limits.
fixed=p.Shop()
p.walls(fixed,DESIGN)
bought=p.bought(DESIGN)
ends=[q for q in bought+fixed.pieces if q.name in (
    "Servo motor, Y","Mount of the Y motor","Cover of the Y bearing",
    "Housing of the front Y bearing","Fixed bearing of the screw, Y","Locknut, Y",
    "Coupling, Y","Floating bearing of the screw, Y")]
def check(a,b,shift=0):
    if a is b:return
    shape=a.solid.Move((0,shift,0)) if shift else a.solid
    l,h=shape.bounding_box
    m,u=b.solid.bounding_box
    if min(min(h[i],u[i])-max(l[i],m[i]) for i in range(3))<1e-5:return
    overlap=(shape*b.solid).mass
    assert overlap<0.001,(a.name,b.name,shift,overlap)
assert len(ends)==16
for variant in ("deep","spread","face36","spread36"):
    shop=p.Shop(joints=True)
    n.feet(shop,True,variant)
    moving=shop.pieces+[q for q in bought if q.name in ("Nut, Y","Nut screw, Y")]
    for i,q in enumerate(moving):
        for other in moving[:i]:
            check(q,other)
        for other in ends:
            for travel in (-200,240):
                check(q,other,travel)
    # Each X block is prismatic. Extrude the outer rectangle of the lower
    # blocks over +/-165 mm with the full 180.1 mm block length included.
    for side in (-1,1):
        z,seat=n.X_SEATS[0]
        mid=side*DESIGN["apart"]
        length=165+p.LY["L"]/2
        sweep=p.box(mid-length,seat-p.LY["M"],z-p.LY["W"]/2,
                    mid+length,seat-p.LY["H3"],z+p.LY["W"]/2)
        for q in moving:
            assert (sweep*q.solid).mass<1e-5,(variant,side,q.name,"X block sweep")
    print(variant,"both carriers, end bearings and X sweeps clear")
    # Rigid group of identical springs. Equilibrate both moments of the
    # non-rectangular group. Signed normal forces include compression.
    yz=np.array(n.carrier_bolts(variant),float)
    ctr=yz.mean(0)
    arms=yz-ctr
    force=1000
    moment=force*(ctr[1]-p.Y_HIGH)
    shear=moment*np.column_stack((-arms[:,1],arms[:,0]))/np.sum(arms**2)
    shear[:,0]+=force/len(yz)
    normal=arms@np.linalg.solve(arms.T@arms,[-force*(p.Y_SCREW-322),0.])
    reactions=np.column_stack((normal,shear))
    offsets=np.column_stack((np.full(len(yz),322-p.Y_SCREW),yz-[231,p.Y_HIGH]))
    np.testing.assert_allclose(reactions.sum(0),[0,force,0],atol=1e-8)
    np.testing.assert_allclose(np.cross(offsets,reactions).sum(0),0,atol=1e-8)
    print("Max shear and absolute normal demand (N)",np.linalg.norm(shear,axis=1).max(),abs(normal).max())
    if variant=="spread36":
        # At Y182, the nearest vertical counterbores are 20 mm away.
        land=min(abs(y-182) for u,y in p.Y_BOLTS)-7.5-4.25
        assert land>=8
        # Check insertion with the Y screws and flange absent. Both M10
        # driver paths and the block driver below the window roof must be clear.
        # sim_y_access_test.js checks the handles before the carriers are fitted.
        for side in (-1,1):
            for y,z in yz:
                tool=p.rod("x",(y,z),8,*sorted((side*330,side*430)))
                for q in shop.pieces:
                    if q.name!="Housing screw":
                        assert (tool*q.solid).mass<1e-5,(q.name,y,z)
            for u,y in p.Y_BOLTS:
                tool=p.rod("z",(side*(286+u),y),8,389,423)
                for q in shop.pieces:
                    if q.name not in ('Foot','Nut housing','Housing screw'):
                        assert (tool*q.solid).mass<1e-5,(q.name,u,y)
        print("New drill land",land,"mm. All 8 side and 32 block driver paths through foot assembly clear.")
        Compound([q.solid for q in shop.pieces if q.solid.center.x>0]).WriteStep("build/carrier_trial.step")

# Nearest corners of both fixed supports to the moving M10 heads.
edge=p.Y_SCREW-30
start=p.y_thread(DESIGN)[1]+p.SEAT['y']-10
rear=math.hypot(edge-340,max(0,start-(262+240+8)))
front=math.hypot(edge-340,max(0,182-200-8-(p.y_thread(DESIGN)[0]+10)))
print("Ear to mount, rear head and front head bounds, mm",edge-338,rear,front)
assert edge-338>=5 and rear>3 and front>=3
