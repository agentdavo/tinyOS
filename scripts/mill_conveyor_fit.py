# SPDX-License-Identifier: MIT OR Apache-2.0
"""Rear-insert conveyor trial on the reinforced bed. All lengths mm."""
import mill_plates as p
import mill_structure as ms
import mill_fork_bed as bed

from mill_conveyor_rails import rails, WAY, DEPTH, FLOOR, TRACK, LOAD, SIDE

def liner(shop):
    # Separate removable parts. End all downturned edges above the closed nose.
    for s in (-1,1):
        shop.fold('covers','Raised side chute',3,'y',[(242*s,-239.42),(242*s,-284.42),
                  (116*s,-396.92),(116*s,-424)],-271.5,-190)
    shop.fold('covers','Raised floor lip',2,'x',[(-191.5,p.fall(-190)-2),(-191.5,-424)],-114,114)
    shop.fold('cabin floor','Apron over return',3,'x',[(-466.5,-128),(-466.5,-181.7),(-311,-269.86),(-273,-282),(-273,-299)],-242,242)
    shop.plate('covers','Front splash dam',2,'y',-274,
               [(-240,-299),(-240,-300),(-115,-403),(-115,-424),(115,-424),(115,-403),
                (240,-300),(240,-299)],note='Seal apron and both end seams. Prototype for splash tests.')

BELT={'Hinged belt, upper run','Hinged belt, lower run','Sprocket shaft of the conveyor','Gear motor of the conveyor'}

def fixtures(d=None, holes=True):
    if d is None:d=ms.DESIGN
    parts=p.Shop()
    p.conveyor(parts,WAY,DEPTH)
    parts.pieces.extend(q for q in p.bought(dict(d,conveyor_way=WAY)) if q.part=='conveyor')
    fixed=p.Shop(holes=holes)
    p.covers(fixed,d)
    p.cabinet(fixed,d.get("stock_bed")=="pad500")
    p.enclosure(fixed,d)
    takeoff=('Apron','Drip edge of the front','Drip edge of the floor','Chute beside the conveyor')
    old=[q for q in fixed.pieces if q.name in takeoff]
    fixed.pieces[:]=[q for q in fixed.pieces if q.name not in takeoff]
    liner(fixed)
    if d.get('stock_bed')=='pad500':
        import math
        # Removable liner over both cross ties. Carry the changer stand on
        # welded support webs through sealed interfaces, not a free sheet.
        r=math.radians(10)
        h=p.fall(450)
        path=[(-190,p.fall(-190)),(450,h),(700,h+250*math.tan(r))]
        mid=p.beside(path,-1.5)
        fixed.fold('covers','Removable bed liner',3,'x',mid,-228,228,
                   note='Stainless, 25 degree bend. Seal edges and clamp through onto support webs.')
        for x in (-58,46):
            fixed.plate('covers','Arm pedestal web',12,'x',x,
                        [(344,-130),(432,-130),(432,p.fall(432)-3/math.cos(p.SLOPE)),
                         (344,p.fall(344)-3/math.cos(p.SLOPE))],note='Fit on back tie after machining.')
        for x in (-16,6):
            pole=lambda y:h+(y-450)*math.tan(r)-3/math.cos(r)
            fixed.plate('covers','Chain pedestal web',10,'x',x,
                        [(654,-130),(698,-130),(698,pole(698)),(654,pole(654))])
    rails(fixed,parts)
    return parts.pieces,fixed.pieces,old

def overlaps(a,b):
    lo,hi=a.bounding_box
    mi,mx=b.bounding_box
    if any(min(j,l)-max(i,k)<1e-4 for i,j,k,l in zip(lo,hi,mi,mx)):return 0.
    return (a*b).mass

def check(base):
    moving,fixed,old=fixtures()
    sweep=p.box(-128,-312,FLOOR,128,p.beside(WAY,DEPTH)[1][0],-432)
    # Straight section envelope includes the front closure, side walls, belt,
    # fasteners within the envelope and the full width of the upper cover.
    # Everything aft of the start of the incline travels away from these parts.
    end=sweep.bounding_box[1].y
    print('Before, intrusions',[(q.name,round(overlaps(q.solid,sweep))) for q in old])
    obstacles=base+fixed
    for q in obstacles:
        a,b=q.solid.bounding_box
        if a.x<231 and b.x>-128 and a.z<128 and b.z>-700:
            assert b.y<end,(q.name,b.y)
        assert overlaps(q.solid,sweep)<.01,(q.name,overlaps(q.solid,sweep))
    for i,q in enumerate(moving):
        for r in moving[:i]+obstacles:
            assert overlaps(q.solid,r.solid)<.01,(q.name,r.name)
    for i,q in enumerate(fixed):
        if q.part=='guides' or q.name in ['Apron over return','Raised floor lip','Raised side chute','Front splash dam']:
            for r in base+fixed[:i]:
                assert overlaps(q.solid,r.solid)<.01,(q.name,r.name,overlaps(q.solid,r.solid))
    # Sweep the entire underside through the rear mouth. Include drift to
    # either side roller and 1 mm sag. Only the tyre may touch the track.
    wheels=[q for q in moving if q.name.startswith(('Load ','Side ')) and q.name!='Side of the trough']
    for kind,stations in [('Load',LOAD),('Side',SIDE)]:
        tyres=[q for q in wheels if q.name==kind+' rubber tyre']
        assert len(tyres)==2*len(stations)
        for q in tyres:
            a,b=q.solid.bounding_box
            if kind=='Load':
                assert abs(a.z-TRACK)<.001 and a.y>-308 and b.y<698
            else:
                assert abs(max(abs(a.x),abs(b.x))-129)<.001
    for name in set(q.name for q in wheels):
        rows=[q for q in wheels if q.name==name and q.solid.center.x>0]
        lo,hi=zip(*(q.solid.bounding_box for q in rows))
        x0=min(a.x for a in lo)-1.5
        x1=max(a.x for a in hi)+1.5
        z0=TRACK if name=='Load rubber tyre' else min(a.z for a in lo)-1
        for sign in (-1,1):
            a,b=sorted([sign*x0,sign*x1])
            travel=p.box(a,min(v.y for v in lo),z0,b,max(v.y for v in hi)+1032,max(v.z for v in hi))
            for r in obstacles:
                assert overlaps(travel,r.solid)<.01,(name,'in transit',r.name)
    body=p.box(-129.5,-312,FLOOR-1,129.5,end,-432)
    for r in obstacles:
        assert overlaps(body,r.solid)<.01,('offset trough',r.name)
    print('20 moving wheels, +/-1.5 mm parallel drift, 1 mm vertical sag checked')
    # The two lugs live behind the base and sweep under the cabinet.
    # The keepers are fitted last and removed first.
    for sign in [-1,1]:
        x1,x2=sorted((128*sign,174*sign))
        path=p.box(x1,704,-510,x2,1745,-465)
        for r in obstacles:
            if not r.name.startswith('Keeper'):
                assert overlaps(path,r.solid)<.01,('lug path',r.name)
    assert abs(FLOOR+DEPTH+432)<1e-6
    print('Straight sweep, end position, guide and apron checks passed')
    return moving,fixed

if __name__=='__main__':
    shop=p.Shop(joints=True)
    bed.make(shop,detail=True)
    check(shop.pieces)
