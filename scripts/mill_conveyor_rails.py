# SPDX-License-Identifier: MIT OR Apache-2.0
"""Rollers on the removable conveyor, plain tracks on the machined bed. Units mm."""
import mill_plates as p

BASE=-587.3
TRACK=BASE+3
FLOOR=TRACK+24+4
LIFT=FLOOR-p.WAY[0][1]
WAY=[(y,z+LIFT) for y,z in p.WAY]
DEPTH=p.DEEP-LIFT
STATIONS=(-245,-125,72,274,510,606)
LOAD=(-280,-85,125,335,540,675)
SIDE=(-294,58,305,624)
def drills():
    for s in (-1,1):
        for y in STATIONS:
            for x in (56,114):yield s*x,y,'Guide plate'
        for y in [666,680]:yield s*193,y,'Keeper'

def part(shop,name,solid,group='guides'):
    shop.pieces.append(p.Piece(group,name,'bought',0,solid,[(0,0),(1,1)]))

def rails(shop,trough):
    # Offset adjacent sheets to their common mitre instead of overlapping
    # two square-cut ends at the inside of each bend.
    for name,t,z in [('Cover',2,DEPTH),('Bottom',3,0)]:
        outer=p.beside(WAY,z)
        inner=p.beside(WAY,z-t if z else t)
        if z:
            outer[0]=(p.LIP+4,outer[0][1])
            inner[0]=(p.LIP+4,inner[0][1])
        else:
            outer[-1]=(1435,outer[-1][1])
            inner[-1]=(1435,inner[-1][1])
        for i,run in enumerate(['level','climbing','head']):
            q=next(q for q in trough.pieces if q.name==name+', '+run)
            q.solid=p.poly([outer[i],outer[i+1],inner[i+1],inner[i]],'x',-125,250)
    for s in (-1,1):
        def box(l,a,b,r,c,d):
            return p.box(min(s*l,s*r),a,b,max(s*l,s*r),c,d)
        def mount(name,solid):
            for x,y,label in drills():
                if label!=name or x*s<0:continue
                lo,hi=solid.bounding_box
                if not lo.y<y<hi.y:continue
                solid-=p.rod('z',(x,y),3.4,BASE-1,BASE+7)
                part(shop,name+' screw head',p.rod('z',(x,y),5,hi.z,hi.z+(4 if label=='Guide plate' else 6)))
            part(shop,name+' foot',solid)
        # Keep both bolt lines out of the tread path. The upstand flares
        # beyond the last web. Mount the guides after final machining.
        plate=[(46,-308),(132.5,-308),(132.5,660),(146.2,698),(46,698)]
        mount('Guide plate',p.poly([(s*x,y) for x,y in plate],'z',BASE,3))
        outline=[(130.5,-308),(132.5,-308),(132.5,660),(146.2,698),
                 (144,698),(130.5,660)]
        shop.plate('guides','Guide upstand',24,'z',TRACK,[(s*x,y) for x,y in outline])
        # The discharge end rests independently on the floor.
        leg=next(q for q in trough.pieces if q.name=='Leg' and q.solid.center.x*s>0)
        leg.solid=(leg.solid-box(80,1360,-701,136,1420,-686)).Move((0,20,0))
        part(trough,'Leg shoe',box(83,1385,-692,133,1435,-686),'conveyor')
        part(trough,'Leg rubber pad',box(83,1385,-700,133,1435,-692),'conveyor')
        def wheel(name,shape):part(trough,name,shape,'conveyor')
        for y in LOAD:
            z=TRACK+12
            a,b=sorted((s*75,s*97))
            c,d=sorted((s*69,s*103))
            def cyl(r):return p.rod('x',(y,z),r,a,b)
            axle=p.rod('x',(y,z),4,c,d)
            wheel('Load rubber tyre',cyl(12)-cyl(8))
            wheel('Load bearing envelope',cyl(8)-axle)
            wheel('Load axle',axle)
            for x in (69,98):
                wheel('Load axle ear',box(x,y-10,z-7,x+5,y+10,FLOOR)-axle)
        for y in SIDE:
            # Stub axle below a welded pad. Recess the side roller within
            # the underside so the 256 mm trough fits the 268 mm webs.
            pin=p.rod('z',(117*s,y),4,BASE+11,FLOOR)
            wheel('Side mount',box(104,y-10,FLOOR-5,125,y+10,FLOOR)-pin)
            def roller(r):return p.rod('z',(117*s,y),r,BASE+13,BASE+25)
            wheel('Side rubber tyre',roller(12)-roller(8))
            wheel('Side bearing envelope',roller(8)-pin)
            wheel('Side axle',pin)
        # Pads seat on the front plate either side of the tensioner holes.
        part(shop,'Front rubber stop',box(86,-317.3,-450,120,-312,-436))
        # Lug stays outside the base. Keeper enters from the rear after seating.
        part(trough,'Rear lug',box(128,704,-510,174,713,-465),'conveyor')
        mount('Keeper',box(180,659,BASE,207,699,BASE+6))
        part(shop,'Keeper post',box(180,698,BASE+6,205,718,-452))
        part(shop,'Keeper web',box(180,690,BASE+6,205,698,-452))
        part(shop,'Keeper jaw',box(140,718,-508,205,726,-452))
        part(shop,'Keeper rubber buffer',box(142,714,-505,172,718,-470))
        part(shop,'Keeper cap',box(140,701,-459,180,718,-452))
        part(shop,'Keeper rubber lift pad',box(142,702,-463,172,716,-459))
