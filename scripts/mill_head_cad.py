#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Export the trial weldments and mirrored foot layouts for review only."""
from itertools import combinations
import csv
import math
from netgen.occ import Compound

import mill_joints
import mill_plates as p
from mill_head_study import ROOT, TRIAL, BASE, weights

OUT = ROOT/'build'/'head_study'
LEGS = ('Foot', 'Web of the leg', 'Nut plate', 'Rib of the leg')


def dxf(q, path):
    # R12, dimensions in mm. Datum bores and bolt circles are references.
    lines = ['0','SECTION','2','ENTITIES']
    for poly in [q.flat, *q.slots]:
        for (x,y),(u,v) in zip(poly,poly[1:]+poly[:1]):
            lines.extend([0,'LINE',8,'PROFILE',10,x,20,y,11,u,21,v])
    for x,y,r in q.holes:
        lines.extend([0,'CIRCLE',8,'MACHINE_REFERENCE',10,x,20,y,40,r])
        if q.name=='Foot':
            lines.extend([0,'CIRCLE',8,'CBORE_20_DEEP',10,x,20,y,40,7.5])
    if q.name=='Nut plate' and 'mill 8 deep' in q.note:
        s = 1 if q.solid.center.x>0 else -1
        for a,b in ((400,438),(438,400)):
            lines.extend([0,'LINE',8,'MILL_FRONT_8_DEEP',10,s*296,20,a,11,s*322,21,b])
    lines.extend([0,'ENDSEC',0,'EOF'])
    path.write_text('\n'.join(map(str,lines))+'\n',encoding='ascii')


def assembly(d, part):
    shop = p.Shop(joints=True)
    getattr(p,part)(shop,d)
    tabs = mill_joints.join(shop.pieces,p.seats(d),locating=d.get("locating",False))[part]
    pieces = [q for q in shop.pieces if q.kind=='plate']
    for q in pieces:
        assert q.solid.mass > 0 and len(q.solid.solids)==1, q.name
    for q,r in combinations(pieces,2):
        (a,b),(c,d2) = q.solid.bounding_box,r.solid.bounding_box
        if any(min(b[i],d2[i])-max(a[i],c[i])<1e-5 for i in range(3)):
            continue
        overlap = (q.solid*r.solid).mass
        assert overlap < 1e-4, (q.name,r.name,overlap)
    print(part,'plates',len(pieces),'tabs',tabs,'kg',sum(q.kg() for q in pieces),flush=True)
    return shop.pieces


def legs(parts, trial, directory=OUT):
    for s,label in [(-1,'left'),(1,'right')]:
        group = [q for q in parts if q.name in LEGS and q.solid.center.x*s>0]
        print(label,len(group),'plates, kg',sum(q.kg() for q in group),flush=True)
        foot = next(q for q in group if q.name=='Foot')
        assert len(foot.holes)==16
        # Check a 14 mm wide side path in the bare weldment. Keep the
        # 33 mm screw upright under the bridge, then drop into the recess.
        for x,y,r in foot.holes:
            a,b = sorted((x, s*p.Y_RAIL + math.copysign(42,x-s*p.Y_RAIL)))
            access = p.box(a,y-7,400.01,b,y+7,437.99) + p.rod('z',(x,y),7,400.01,437.99)
            for q in group:
                assert (access*q.solid).mass<1e-4,(q.name,x,y)
            if trial:
                sweep = p.rod('z',(x,y),6.6,380,434) + p.rod('z',(x,y),4.1,365,380)
                assert (sweep*foot.solid).mass < 1e-5
                assert 25+8+1 < 438-400
                assert 25-(foot.t-20) < 10.5
        if trial:
            assert len(group)==3
            for q in group:
                dxf(q,directory/f"{label}_{q.name.replace(' ','_')}_{q.t:g}mm.dxf")
            Compound([q.solid for q in group]).WriteStep(str(directory/(label+'.step')))


def longer_seats():
    # Alternative to the short face in the stiffness comparison. Leave the
    # motor, covers, bridge box and screw datums in place.
    group = assembly(dict(TRIAL,long_x=True),'bridge')
    plate = next(q for q in group if q.name=='Front, for the rails')
    rails = []
    for z in (546-TRIAL['rails'],546+TRIAL['rails']):
        rail = p.box(-380,205-p.LY['M1'],z-17.5,380,205,z+17.5)
        # Contact band inside the plate and the rectangular rail envelope.
        band = p.box(-380,205,z-17.5,380,206,z+17.5)
        assert abs((plate.solid*band).mass-760*35)<.01
        for q in group:
            if q.kind=='milled':
                assert (q.solid*rail).mass<1e-4
        rails.append(rail)
    print('760 face kg',plate.kg())
    dxf(plate, OUT/'X_face_760_25mm.dxf')
    Compound([q.solid for q in group]).WriteStep(str(OUT/'bridge_760.step'))
    Compound(rails).WriteStep(str(OUT/'X_rail_envelopes.step'))
    with (OUT/'rail_mounts.csv').open('w',newline='',encoding='utf-8') as f:
        rows = csv.writer(f)
        rows.writerow(['axis','rail','hole','X_mm','Y_mm','Z_mm','normal','thread'])
        for s in (-1,1):
            for i in range(19):
                rows.writerow(['X',s,i+1,-360+40*i,205,546+s*75,'-Y','M8'])
                rows.writerow(['Z',s,i+1,s*64,62,186+40*i,'+Y','M8'])
            for i in range(21):
                rows.writerow(['Y',s,i+1,s*286,-130+40*i,p.TOP,'+Z','M8'])
    return group


def inventory(filename,bridge,carriage,ram,directory=OUT):
    with (directory/filename).open('w',newline='',encoding='utf-8') as f:
        rows=csv.writer(f)
        rows.writerow(['group','name','type','thickness_mm','kg','note'])
        for items in (bridge,carriage,ram):
            for q in items:
                rows.writerow([q.part,q.name,q.kind,q.t,round(q.kg(),4),q.note])


def run():
    OUT.mkdir(parents=True, exist_ok=True)
    base = assembly(BASE,'bridge')
    legs(base,False)
    bridge = assembly(TRIAL,'bridge')
    legs(bridge,True)
    ram = assembly(TRIAL,'ram')
    carriage = assembly(TRIAL,'carriage')
    print('Ram steel CAD vs estimate',sum(q.kg() for q in ram),weights(TRIAL)[0]-2*.760*4.1)
    b,x,centers,(lo,hi),top = p.z_layout(TRIAL)
    print('Margins at +326 and -44, block gap, roof and side',
          min(centers)-b['L']/2-lo-326,hi-44-max(centers)-b['L']/2,
          max(centers)-min(centers)-b['L'],p.CABIN['top']-2-top-326,p.WALL-165-TRIAL['ramw'])
    assert x-b['W']/2 > 27 and x+b['W1']/2 <= TRIAL['ramw']
    assert x-b['W1']/2 > 36
    for name,items in [('bridge',bridge),('carriage',carriage),('ram',ram)]:
        Compound([q.solid for q in items]).WriteStep(str(OUT/(name+'.step')))
    inventory('parts.csv',bridge,carriage,ram)
    inventory('parts_760.csv',longer_seats(),carriage,ram)


if __name__=='__main__':
    run()
