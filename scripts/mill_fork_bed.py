# SPDX-License-Identifier: MIT OR Apache-2.0
"""Front-entry welded bed. All dimensions mm. Engineering design, not lift-rated."""
import math
import mill_plates as p
import mill_stock_bed as bed
from mill_conveyor_rails import drills

ROWS = bed.foot_rows('padT')
FEET = [(x,y) for x in (-340,340) for y in ROWS]
BEAR = (-160,430)
FOOT_TOP = -600
END = 674.6
ORDER = [
    "Fixture sole and foot rails from below. Complete W1 flush longitudinal joints, inspect and check flatness.",
    "Make each inverted roof, bearer and web as an open U. Complete W2 and gauge the lands before fitting.",
    "Seat both channels. Complete W3 externally before installing the cross plates and outer walls.",
    "Fit cross members, front closure, side ribs, spine and end closures. Inspect W4 before closing each bay.",
    "Fit seats and upper ties. After stabilising, finish both seats, six pad faces and all threaded holes from common datums.",
    "Gauge both passages after finishing. See LEVELLING.md for weld schedule, support stack and release holds."
]

def make(shop, detail=False):
    # Use only the upper locators of the stock design. Regenerate every
    # affected blank as a 2D profile so DXF and solid use identical cut lines.
    import mill_snap_pack
    source=p.Shop(joints=True)
    bed.make(source,'padT')
    mill_snap_pack.locate(source.pieces)
    def rect(*a,**kw): shop.rect('base',*a,**kw)
    def plate(*a,**kw): shop.plate('base',*a,**kw)
    rect('Sole',12.7,'z',-600,-265,-330,265,700,
         note='W1 flush underside. Drill M6 guide and keeper pattern after welding.')
    if detail:
        for x,y,_ in drills():
            shop.pieces[-1].holes.append((x,y,2.5))
            shop.pieces[-1].solid-=p.rod('z',(x,y),2.5,-597.3,-586)
    for sign in (-1,1):
        def ends(a,b):return sorted((sign*a,sign*b))
        def slab(name,x0,x1,z,t,end,note):
            l,r=ends(x0,x1)
            rect(name,t,'z',z,l,-330,r,end,note=note)
        slab('Foot rail',265,388,-600,31.75,700,'Face six seats. Blind Ø26 × 12 pilot at each station. No through holes.')
        for y in ROWS:
            shop.pieces[-1].holes.append((340*sign,y,13))
            shop.pieces[-1].solid-=p.rod('z',(340*sign,y),13,-601,-588)
        rect('Inboard web',15,'x',ends(145,160)[0],-330,-587.3,655,-490,note='W2 to roof. W3 outside the passage.')
        rect('Outer bearer',35.3,'x',ends(340,375.3)[0],-330,-568.25,700,-490,
             note='Machine from rectangular stock. W2 to roof, W3 to rail.')
        plate('Pocket roof',20,'z',-490,[(sign*x,y) for x,y in
             [(145,-330),(375.3,-330),(375.3,700),(220,700),(220,655),(145,655)]],
             note='Finish 5 mm relief underneath between webs. Retain full lands at Y -220 to -100 and 370 to 490. See W2.')
        for a,b in ((-331,-220),(-100,370),(490,701)):
            l,r=ends(160,340)
            shop.pieces[-1].solid-=p.box(l,a,-491,r,b,-485)
    for q in source.pieces:
        name=q.name
        if name in ('Sole','Foot pad'):continue
        s=1 if q.solid.center.x>0 else -1
        if name in ('Inner skin','Outer skin'):
            lower=-470 if name=='Inner skin' else -568.25
            poly=[(-317.3,lower),(700,lower),*q.flat[-3:]]
            plate(name,round(q.t,3),'x',q.at0,poly,note='Outer fill and vent ports are post-weld operations. Seal flush.')
            skin=shop.pieces[-1]
            for slot in q.slots:
                if min(z for y,z in slot)>-470:
                    skin.slots.append(slot)
                    skin.solid-=p.poly(slot,'x',q.at0-1,q.t+2)
            if detail and name=='Outer skin':
                for y in (-180,0,100,220,370,550,653):
                    for z,r in ((-375,16),(-285,5)):
                        skin.holes.append((y,z,r))
                        skin.solid-=p.rod('x',(y,z),r,q.at0-1,q.at0+q.t+1)
        elif name=='Seat rib':
            station=round(q.at0+q.t/2)
            edge=[(375.3,-470)]
            if station in (-49,632):
                edge.extend((v,u) for u,v in mill_snap_pack.tab(-248,375.3,30,10))
            poly=[(263.05,-470),*edge,(375.3,-113),(328.425,-113),
                  (328.425,-324),(307.575,-324),(307.575,-113),(263.05,-113)]
            plate(name,12.7,'y',q.at0,[(s*x,z) for x,z in poly],[(s*316,-395,32)])
        elif name=='Spine':
            rect(name,19.05,'x',q.at0,-57,-323,END,-113)
        elif name=='End wall':
            l,r=sorted((s*263.05,s*375.3))
            rect(name,25.4,'y',END,l,-470,r,-113,note='Four blind M12 cabinet taps from rear. 18 usable, 22 maximum depth.')
            if detail:
                for x in (282,354):
                    for z in (-444,-356):
                        shop.pieces[-1].holes.append((s*x,z,5.1))
                        shop.pieces[-1].solid-=p.rod('y',(s*x,z),5.1,678,701)
        elif name=='Seat':
            q.note+=' mm. Post-machine wall and trunnion M12 pattern, 18 usable, and dowel seats.'
            if detail:
                for x,y in p.A_FEET+[(x,y) for x in p.BOLT_X for y in p.BOLT_Y]:
                    q.holes.append((s*x,y,5.1))
                    q.solid-=p.rod('z',(s*x,y),5.1,-111,-89)
                for y in p.PIN_Y:
                    q.holes.append((s*p.PIN_X,y,6))
                    q.solid-=p.rod('z',(s*p.PIN_X,y),6,-108,-89)
            shop.pieces.append(q)
        elif name=='Front':
            z=q.flat[-1][1]
            a=[(145,-587.3),(145,-470),(375.3,-470),(375.3,-568.25),(388,-568.25),(388,z)]
            plate(name,q.t,'y',q.at0,a+[(-x,b) for x,b in reversed(a)],q.holes)
        elif name=='Cross member':
            q.flat=[(-244,-470),(-145,-470),(-145,-587.3),(-134,-587.3),(-134,-424),
                    (134,-424),(134,-587.3),(145,-587.3),(145,-470),(244,-470),*q.flat[18:]]
            # Preserve the existing bevel and deck tenons.
            q.solid-=p.box(-245,q.at0-1,-601,245,q.at0+q.t+1,-587.3)
            for x in (-245,145):
                q.solid-=p.box(x,q.at0-1,-601,x+100,q.at0+q.t+1,-470)
            shop.pieces.append(q)
        else:shop.pieces.append(q)

def feet(offset=0):
    """Nominal M36 pitch envelope. Pilot does not carry vertical load."""
    assert -4<=offset<=4
    items=[]
    for x,y in FEET:
        def disc(r,a,b):return p.rod('z',(x,y),r,a,b)
        def hexagon(width,z,h):
            return p.poly([(x+width/math.sqrt(3)*math.cos(k*math.pi/3),
                            y+width/math.sqrt(3)*math.sin(k*math.pi/3)) for k in range(6)],'z',z,h)
        def add(name,d,h,shape,note):
            items.append(p.Piece('feet',name,'turned',0,shape,[(0,0),(d,h)],
                                 note=note,stock='Normalised C45'))
        # Screw and base pad are integral. Lock to the upper shoe after adjustment.
        shoe=disc(45,-646,-600)+disc(12.5,-600,-590)-disc(18,-647,-604)
        add('Upper shoe',90,56,shoe,'Ø25 × 10 pilot. M36×2-6H blind socket, thread mill. Ø90 seat.')
        add('Lock ring',64,12,hexagon(55,-658,12)-disc(18,-659,-645),'AF55 M36×2-6H. Counterhold the spindle.')
        z=-700-offset
        stem=disc(60,z,z+20)+hexagon(46,z+20,14)+disc(18,z+34,z+88)
        add('Levelling spindle and pad',120,88,stem,'One piece. AF46, M36×2-6g. Ø120 × 20 flat floor pad. Remove for transport.')
    return items

def panel_envelope(items):
    """Low-detail fixed link only. No pilot bores, ports or internal ribs."""
    shown = [q.solid for q in items if q.part == "base" and q.name in
             ("Sole","Inboard web","Outer bearer","Front","Pocket roof","Seat")]
    for s in (-1,1):
        a,b = sorted((s*265,s*388))
        shown.append(p.box(a,-330,-600,b,700,-568.25))
        a,b = sorted((s*244,s*388))
        shown.append(p.poly([(-317.3,-470),(700,-470),(700,-113),
                             (-57,-113),(-317.3,-290)],"x",a,b-a))
    for x,y in FEET:
        shown.append(p.box(x-45,y-45,-700,x+45,y+45,-600))
    return shown
