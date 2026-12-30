# SPDX-License-Identifier: MIT OR Apache-2.0
"""Export the actual machined right carrier for the CPU voxel comparison."""
import json
import mill_nine as n
import mill_plates as p
from mill_structure import triangles
from pathlib import Path

cases = {}
for variant in ('m8','m10','rib','deep','six'):
    shop = p.Shop()
    n.feet(shop,True,variant)
    body = next(q.solid for q in shop.pieces if q.name=='Nut housing' and q.solid.center.x>0)
    pts, faces = triangles(body)
    cases[variant] = dict(p=[v/10 for point in pts for v in point],t=[i for face in faces for i in face])
Path('build/carriers.json').write_text(json.dumps(cases))

# Check installed solids on both sides, against both bearing housings at travel limits.
import math
from mill_structure import DESIGN
shop=p.Shop(joints=True)
n.feet(shop,True)
fixed=p.Shop()
p.walls(fixed,DESIGN)
bought=p.bought(DESIGN)
moving=shop.pieces+[q for q in bought if q.name in ("Nut, Y","Nut screw, Y")]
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
for i,q in enumerate(moving):
    for other in moving[:i]:
        check(q,other)
    for other in ends:
        for travel in (-200,240):
            check(q,other,travel)
print("Installed Y carrier and end bearing intersections clear")
# Bounding corner at full rear travel. The M10 heads are cylindrical along X.
edge=p.Y_SCREW-30
start=p.y_thread(DESIGN)[1]+p.SEAT['y']-10
gap=math.hypot(edge-340,max(0,start-(262+240+8)))
print("Ear to mount, head to mount, mm",edge-338,gap)
assert edge-338>=5 and gap>3

# Elastic rigid bolt group, no joint separation or preload model. Newtons per 1 kN.
force=1000
polar=4*(10**2+21.5**2)
torsion=force*((377+420)/2-p.Y_HIGH)
shear=math.hypot(force/4+torsion*21.5/polar,torsion*10/polar)
normal=force*(p.Y_SCREW-322)/(4*10)
print("Largest screw shear and separating demand per 1 kN, N",shear,normal)
