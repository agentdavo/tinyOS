#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Build the four-block Z revision, export profiles and check swept volumes in mm."""
import csv
import math
from netgen.occ import Compound
from mill_head_study import CLEAR as d, BASE, ROOT, p, weights
import mill_head_cad as cad

OUT = ROOT/'build'/'head_clearance'
X, Y, Z = (-165,165), (-200,240), (-44,326)
box, rod = p.box, p.rod


def check(name, bounds, parts, omit=()):
    """Use a conservative extrusion including the entire stroke and 5 mm each end."""
    for part in parts:
        if hasattr(part, 'solid'):
            if part.name in omit:
                continue
            solid, desc = part.solid, part.name
        else:
            solid, desc = part, 'guide or drive envelope'
        for envelope in bounds:
            (a,b),(c,e) = solid.bounding_box,envelope.bounding_box
            if all(min(b[i],e[i])-max(a[i],c[i])>1e-5 for i in range(3)):
                volume = (solid*envelope).mass
                assert volume<1e-4, (name,desc,volume,solid.bounding_box)
    print('PASS',name,flush=True)


def nut(axis, at, face, stroke=(0,0), g=0):
    """Outer envelopes. The wide flanges have flats and six projecting M8 heads."""
    lo,hi=face+stroke[0]-g,face+stroke[1]+g
    if axis=='z':
        return [rod(axis,at,18+g,lo-40,hi),rod(axis,at,27+g,lo,hi+11)]
    a,b=at
    if axis=="x":
        flats=box(lo,a-29.5-g,b-39-g,hi+12,a+29.5+g,b+39+g)
        return [rod(axis,at,23+g,lo-61,hi),rod(axis,at,38+g,lo,hi+12)*flats]
    flats=(box(lo,a-31-g,b-41-g,hi+12,a+31+g,b+41+g) if axis=='x'
           else box(a-31-g,lo,b-41-g,a+31+g,hi+12,b+41+g))
    solids=[rod(axis,at,25+g,lo-45,hi),rod(axis,at,40+g,lo,hi+12)*flats]
    for deg in (60,90,120,240,270,300):
        t=math.radians(deg)
        solids.append(rod(axis,(a+32.5*math.cos(t),b+32.5*math.sin(t)),6.5+g,lo+12,hi+20))
    return solids


def guides():
    b,x,centres,(lo,hi),top=p.z_layout(d)
    assert b is p.LM and d['guide']=='SPS20LR' and len(centres)==2
    assert centres[0]-b['L']/2-lo-Z[1]>=5 and hi+Z[0]-centres[1]-b['L']/2>=5
    assert top+Z[1]<p.cabin(d)['top']-2 and d['ramw']+X[1]<p.WALL
    assert centres[1]-centres[0]>b['L'] and x+b['W1']/2<=d['ramw']
    margin = 380 - max(map(abs,X)) - d['apart'] - p.LY['L']/2
    assert margin >= 5, margin
    print(f"X block end margin {margin:.2f} mm, travel {X}")
    assert p.Y_BLOCKS[0]+Y[0]-p.LY['L']/2>=p.Y_ENDS[0]
    assert p.Y_BLOCKS[1]+Y[1]+p.LY['L']/2<=p.Y_ENDS[1]
    rails,blocks,holes=[],[],[]
    for s in (-1,1):
        m=s*x
        rails.append(box(m-15,62,lo,m+15,78,hi))
        for z in centres:
            blocks.append(box(m-30,66,z-75.25,m+30,90,z+75.25))
        for i in range(1+int((hi-lo-40)/30)):
            holes.append(['Z',s,i+1,m,62,lo+20+30*i,'+Y','M6'])
        assert holes[-1][5]==hi-20
        h=546+s*d['rails']
        seat=275 if d.get("nine") and s>0 else 205
        rails.append(box(-380,seat-18.2,h-17.5,380,seat,h+17.5))
        for m in (-d['apart'],d['apart']):
            blocks.append(box(m-90.05,seat-31,h-36,m+90.05,seat-4.5,h+36))
        for i in range(19):
            holes.append(['X',s,i+1,-360+40*i,seat,h,'-Y','M8'])
        m=s*p.Y_RAIL
        rails.append(box(m-17.5,-150,334,m+17.5,690,352.2))
        for y in p.Y_BLOCKS:
            blocks.append(box(m-36,y-90.05,338.5,m+36,y+90.05,365))
        for i in range(21):
            holes.append(['Y',s,i+1,m,-130+40*i,p.TOP,'+Z','M8'])
    with (OUT/'rail_mounts.csv').open('w',newline='',encoding='utf-8') as f:
        rows=csv.writer(f)
        rows.writerow(['axis','rail','hole','X_mm','Y_mm','Z_mm','normal','thread'])
        rows.writerows(holes)
    assert len(holes)==134 and len(blocks)==12
    with (OUT/'Z_block_mounts.csv').open('w',newline='',encoding='utf-8') as f:
        rows=csv.writer(f)
        rows.writerow(['rail','row_centre_Z','X_mm','Y_mm','Z_mm','thread','tap_depth_mm'])
        for s in (-1,1):
            for z in centres:
                for dx in (-20,20):
                    for dz in (-45,0,45):
                        rows.writerow([s,z,s*x+dx,62+b['M'],z+dz,'M6',10])
    return rails+blocks


def fabrication():
    """Count actual mating pairs and export a reference profile for each plate."""
    from copy import copy
    import mill_joints as j
    profile=OUT/'chassis'
    profile.mkdir(exist_ok=True)
    with (OUT/'locators.csv').open('w',newline='',encoding='utf-8') as f:
        rows=csv.writer(f)
        rows.writerow(['weldment','plates','tabs_before','tabs_after','closed_cuts_before','closed_cuts_after'])
        for part in j.MATE:
            shop=p.Shop(joints=True)
            getattr(p,part)(shop,d)
            plate=[q for q in shop.pieces if q.kind=='plate']
            old=[copy(q) for q in plate]
            before=j.join(old,p.seats(d))[part]
            after=j.join(plate,p.seats(d),locating=d['locating'])[part]
            assert after<=before
            line=[part,len(plate),before,after,sum(len(q.slots) for q in old),sum(len(q.slots) for q in plate)]
            rows.writerow(line)
            print('Locators',line,flush=True)
            for i,(q,r) in enumerate(zip(plate,old)):
                assert len(q.solid.solids)<=len(r.solid.solids) and q.solid.mass>0,(part,q.name)
                if part in ('base','walls','cradle'):
                    cad.dxf(q,profile/f"{part}_{i+1:02}_{q.name.replace(' ','_').replace('/','-')}_{q.t:g}mm.dxf")


def check_nine(refs):
    """Use the same stepped seats, screw offsets and jointed parts as frame.html."""
    from mill_nine import X_SEATS
    parts=p.pieces(d,joints=True)
    bridge,carriage,ram,walls=([q for q in parts if q.part==name]
                               for name in ('bridge','carriage','ram','walls'))
    for h,seat in X_SEATS:
        plate=next(q for q in bridge if q.name==('Upper' if h>546 else 'Lower')+' rail plate')
        land=box(-380,seat,h-17.5,380,seat+1,h+17.5)
        assert abs((plate.solid*land).mass-760*35)<.01
        # Full swept block and spacer prisms against the bridge. The rail
        # itself is a bought part and fits inside the carriage raceways.
        for name,half,front,rear in (
                ("block",p.LY["L"]/2,seat-p.LY["M"],seat-p.LY["H3"]),
                ("spacer",p.LY["L1"]/2,154,seat-p.LY["M"])):
            span = d["apart"]+half
            check(f"X {name} Z{h} full stroke",
                  [box(X[0]-span,front,h-36,X[1]+span,rear,h+36)],bridge)
    assert len([q for q in bridge if q.name in ('Rib','End') and q.holes==[(366,552,30)]])==10
    check("Wider X saddle full stroke",[box(X[0]-d["apart"]-82,124,423,
                                            X[1]+d["apart"]+82,154,716)],bridge)
    print('PASS stepped rail lands and ten Ø60 apertures')
    holder=next(q.solid for q in ram if q.name=='Holder of the Z nut')
    check('Z carrier seated on back',[holder],ram+carriage+refs,('Holder of the Z nut',))
    xs=(204,546)
    check('X nut at saddle',nut('x',xs,p.x_nut(d),g=5),carriage+refs,('X nut boss',))
    check('X nut across bridge',nut('x',xs,p.x_nut(d),X,5),bridge)
    check('X screw',[rod('x',xs,21,*p.nine_thread(d))],carriage+refs+bridge,('X nut boss','Mount of the X motor'))
    check('Z nut through carriage',nut('z',(0,p.Z_SCREW),p.z_nut(d),Z,5),
          carriage+refs+ram+nut('x',xs,p.x_nut(d)),('Holder of the Z nut',))
    check('Z screw',[rod('z',(0,p.Z_SCREW),15,*p.Z_THREAD)],carriage+refs+ram)
    for s in (-1,1):
        at=(s*p.Y_SCREW,p.Y_HIGH)
        # The four M10 heads travel with the nut, installed before the flange.
        # X340 to the flange flat at X342 is a 2 mm static gap on each side.
        bolts=[q for q in bridge if q.name=='Housing screw']
        assert len(bolts)==8
        check('Y nut to fixed M10 heads (2 mm)',nut('y',at,p.Y_NUT[1],g=2),bolts)
        check('Y nut at foot (5 mm)',nut('y',at,p.Y_NUT[1],g=5),bridge+refs,('Nut housing','Housing screw'))
        check('Y nut along pad',nut('y',at,p.Y_NUT[1],Y,5),walls)
        check('Y screw',[rod('y',at,21,*p.y_thread(d))],bridge+refs+walls,('Nut housing','Mount of the Y motor'))


def run():
    OUT.mkdir(parents=True,exist_ok=True)
    refs=guides()
    if d.get("nine"):
        return check_nine(refs)
    bridge,carriage,ram=[cad.assembly(d,k) for k in ('bridge','carriage','ram')]
    cad.legs(bridge,True,OUT)
    walls=p.Shop(joints=True)
    p.walls(walls,d)
    pads=[q for q in walls.pieces if q.name=='Rail pad' or q.kind=='milled']
    cad.inventory('parts.csv',bridge,carriage,ram,OUT)
    for name,group in [('bridge',bridge),('carriage',carriage),('ram',ram),('Y_supports',pads)]:
        Compound([q.solid for q in group]).WriteStep(str(OUT/(name+'.step')))
        if name=='Y_supports':
            continue
        for i,q in enumerate(group):
            if q.kind=='plate' and q.name not in cad.LEGS:
                cad.dxf(q,OUT/f"{name}_{i+1:02}_{q.name.replace(' ','_')}_{q.t:g}mm.dxf")
    for h in (546-d['rails'],546+d['rails']):
        plate=next(q for q in bridge if q.name=='Front, for the rails')
        assert abs((plate.solid*box(-380,205,h-17.5,380,206,h+17.5)).mass-760*35)<.01
    zf=p.z_nut(d)
    holder=next(q.solid for q in ram if q.name=='Holder of the Z nut')
    check('Z carrier seated on back',[holder],ram+carriage+refs,('Holder of the Z nut',))
    check('X holder in carriage',[q.solid for q in carriage if q.name=='Holder of the X nut'],
          carriage+refs,('Holder of the X nut',))
    shafts,hardware=[],[]
    for axis,at,thread,face,stroke in [
            ('x',p.X_SCREW,p.X_THREAD,p.x_nut(d),X),
            ('z',(0,p.Z_SCREW),p.Z_THREAD,zf,Z),
            *[('y',(s*p.Y_SCREW,p.Y_HIGH),p.y_thread(d),p.Y_NUT[1],Y) for s in (-1,1)]]:
        r=10 if axis=='z' else 16
        shafts.append(rod(axis,at,r,*thread))
        hardware+=nut(axis,at,face)
        fixed=nut(axis,at,face,g=5)
        swept=nut(axis,at,face,stroke,5)
        screw=[rod(axis,at,r+5,*thread)]
        if axis=='x':
            check('X nut at carriage',fixed,carriage+refs,('Holder of the X nut',))
            check('X nut across bridge',swept,bridge)
            check('X screw',screw,carriage+refs+bridge,('Holder of the X nut','Mount of the X motor'))
        elif axis=='y':
            check(f'Y nut at foot {at[0]}',fixed,bridge+refs,('Nut plate',))
            check('Y nut along pad',swept,pads)
            check('Y screw',screw,bridge+refs+pads,('Nut plate','Mount of the Y motor'))
        else:
            check('Z nut through carriage',swept,carriage+refs+ram+nut('x',p.X_SCREW,p.x_nut(d)),('Holder of the Z nut',))
            check('Z screw',screw,carriage+refs+ram)
    Compound(refs+shafts+hardware).WriteStep(str(OUT/'envelopes.step'))
    print('Nominal mass model, reference / revised',weights(BASE),weights(d))
    for group,name in [(bridge,'bridge'),(carriage,'carriage'),(ram,'ram')]:
        # The old through-bore breaks out on both sides of the narrow nose.
        # Sum its surviving material only, without certifying it as one plate.
        original=p.Shop(joints=True)
        getattr(p,name)(original,BASE)
        cad.mill_joints.join(original.pieces,p.seats(BASE))
        old=original.pieces
        print(name,'CAD steel difference kg',sum(q.kg() for q in group)-sum(q.kg() for q in old))
    _,x,(lower,upper),_,_=p.z_layout(d)
    for reach in (0,100):
        arm=(lower+upper)/2-(120+Z[0]-reach)
        reaction=.25+arm/(2*(upper-lower))
        print('Lower block kN per kN at reach',reach,'Y',reaction,'X transverse',reaction,
              'plus X roll component',78/(4*x))
    fabrication()


if __name__=='__main__':
    run()
