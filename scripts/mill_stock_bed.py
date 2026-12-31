# SPDX-License-Identifier: MIT OR Apache-2.0
"""Stock plate lower bed. All values in mm. The upper structure stays metric."""
import math
import mill_plates as p

# sole, outer wall, inner wall, internal ribs, cross plates, top ties, seat spine depth
SNAP=('padN','padP','padR','padS','padT')
TRIALS={
    'padN':(12.7,12.7,12.7,12.7,12.7,12.7,210),
    'padP':(12.7,12.7,15.875,12.7,12.7,15.875,210),
    'padS':(15.875,12.7,19.05,12.7,12.7,15.875,210),
    'padT':(12.7,12.7,19.05,12.7,12.7,15.875,210),
    'padR':(12.7,12.7,19.05,12.7,12.7,15.875,210),
    'padK':(15.875,15.875,15.875,12.7,15.875,15.875,236),
    'padL':(19.05,15.875,15.875,12.7,12.7,15.875,236),
    'padM':(12.7,19.05,19.05,12.7,15.875,15.875,236),
    'padG':(12.7,12.7,19.05,12.7,12.7,12.7,236),
    'padH':(12.7,12.7,19.05,12.7,15.875,15.875,236),
    'padJ':(12.7,12.7,19.05,12.7,19.05,19.05,236),
    'padE':(12.7,12.7,12.7,12.7,12.7,12.7,210),
    'padF':(12.7,15.875,15.875,12.7,9.525,12.7,210),
    'padD':(12.7,12.7,12.7,12.7,12.7,12.7,210),
    'padA':(12.7,12.7,12.7,12.7,12.7,12.7,210),
    'padB':(12.7,15.875,15.875,12.7,9.525,12.7,210),
    'padC':(12.7,12.7,15.875,12.7,9.525,12.7,210),
    'pads': (12.7,15.875,15.875,12.7,9.525,12.7,190),
    'padlight': (9.525,12.7,15.875,12.7,9.525,12.7,190),
    'padfirm': (12.7,15.875,15.875,12.7,12.7,15.875,190),
    'deep':(12.7,12.7,12.7,12.7,9.525,12.7,180),
    'bulk':(12.7,15.875,15.875,12.7,12.7,12.7,180),
    'econ':(12.7,12.7,15.875,9.525,9.525,12.7,180),
    'stock': (12.7,12.7,12.7,9.525,9.525,9.525,110),
    'heavy': (15.875,15.875,15.875,12.7,12.7,12.7,140),
    'lean': (9.525,9.525,12.7,9.525,9.525,9.525,110),
}
SEAT=23
X=244
Y0=-330
Y1=700
Z0=-600
TOP=p.JOINT-SEAT

def extended(layout):
    return layout not in ('stock','lean','heavy')

def foot_rows(layout):
    return (-260,185,630) if layout.startswith('pad') else (-285,185,655)

def shoe(layout):
    return 19.05 if layout.startswith('pad') else 0

def pocket(layout):
    sole,outer,inner,rib,*_=TRIALS[layout]
    return X+inner,p.HALF-outer,(-49+rib/2 if extended(layout) else 92),Y1-rib,Z0+sole,TOP

def full(layout):
    return layout.startswith('pad') and layout[-1].isupper()

def core(layout,sign):
    lo,hi,y0,y1,b,z=pocket(layout)
    rib=TRIALS[layout][3]
    start=lo if sign>0 else -hi
    if full(layout):
        a=Y0+rib
        y=-66
        top=z+(a+66)*math.tan(p.SLOPE)
        shape=p.poly([(a,b),(y1,b),(y1,z),(y,z),(a,top)],'x',start,hi-lo)
    else:
        shape=p.box(start,y0,b,start+hi-lo,y1,z)
    if shoe(layout):
        for row in foot_rows(layout):
            if full(layout) or row>0:
                shape-=p.rod('z',(sign*315,row),22,b-1,b+70)
    return shape

def make(shop,layout):
    sole,outer,inner,rib,cross,cap,spine=TRIALS[layout]
    lo,hi,front,rear,low,top=pocket(layout)
    snap=layout in SNAP
    P='base'
    def rect(name,*args,**kw):shop.rect(P,name,*args,**kw)
    def plate(name,*args,**kw):shop.plate(P,name,*args,**kw)
    feet=[(x,y,13) for x in (-315,315) for y in foot_rows(layout)]
    fill=[(x,y,28) for x in (-316,316) for y in ((340,540) if snap else (280,500))]
    if extended(layout):fill += [(x,0,28) for x in (-316,316)]
    if full(layout):fill += [(x,-150,28) for x in (-316,316)]
    rect('Sole',sole,'z',Z0,-388,Y0,388,Y1,feet+fill)
    if shoe(layout):
        for x,y,r in feet:
            left,right=(lo,hi) if x>0 else (-hi,-lo)
            rect('Foot pad',shoe(layout),'z',low,left,y-48,right,y+48,[(x,y,r)],
                 note='Fully bed on sole and weld to both vertical skins before closing.')

    # Straight seat and rib datums. No interleaved notches or tab slots.
    lip=-66
    a=Y0+rib
    def edge(y):return top+(y-lip)*math.tan(p.SLOPE)
    for sign in (-1,1):
        def pair(u,v):return (u,v) if sign>0 else (-v,-u)
        bottom,upper=pair(lo,hi)
        start,end=pair(X,388)
        for xa,xb,name in [(hi,388,'Outer skin'),(X,lo,'Inner skin')]:
            plate(name,xb-xa,'x',pair(xa,xb)[0],
                  [(a,low),(Y1,low),(Y1,top),(lip,top),(a,edge(a))])
        rect('Seat',SEAT,'z',top,start,lip,end,Y1,note='Face 25.4 stock to 23 after stabilisation')
        # Longitudinal web makes a tee with the seat. Two rows of transverse
        # ribs land on its sides, keeping full contact with the seat.
        x=318
        spine_t=19.05 if layout in ('padK','padL','padM','padR','padS','padT') else rib
        sx=pair(x-spine_t/2,x+spine_t/2)[0]
        rect('Spine',spine_t,'x',sx,lip+9,top-spine,rear,top)
        stations=(-49,49,160,397,632) if extended(layout) else (-49,49,front-rib/2,160,397,632)
        if shoe(layout):stations=(-49,49,115,397,560)
        if full(layout):stations=(-49,49,305,555)
        if layout in ('padD','padG','padH','padJ','padK','padL','padM'):stations=(-49,49,120,565)
        if layout in ('padE','padF'):stations=(-49,49,155,397,660)
        if snap:stations=(-49,49,160,287,470,632)
        for station in stations:
            y=station-rib/2
            holes=[(sign*316,-380,34)] if station>=110 or (extended(layout) and station==49) else []
            if full(layout):holes=[(sign*316,-412 if spine>210 else -395,32)]
            arch=snap and station in (160,632)
            rest=low+shoe(layout) if arch or station in (155,660) else low
            w=spine_t/2+.9*shop.gap
            bottom_slot=top-spine-shop.gap
            outline=[(lo,rest),(hi,rest),(hi,top),(x+w,top),
                     (x+w,bottom_slot),(x-w,bottom_slot),(x-w,top),(lo,top)]
            if snap:
                from mill_snap_profile import arc,finger
                if arch:
                    outline[1:1]=[(287,rest),(287,rest+54)]+arc(315,rest+54,28,180,0,12)+[(343,rest)]
                if station in (49,470):
                    holes=[(sign*(hi-43),-393,21)]
                    outline[2:2]=[(hi+u,v-505) for u,v in finger(8 if shop.gap else 3)]
            plate('Seat rib',rib,'y',y,[(sign*u,v) for u,v in outline],holes)
            if snap and station in (49,470):
                skin=next(q for q in shop.pieces if q.name=='Outer skin' and sign*q.solid.center.x>0)
                slot=[(station+a,-505+b) for a,b in [(-7.25,-5),(7.25,-5),(7.25,10),(-7.25,10)]]
                skin.slots.append(slot)
                skin.solid-=p.poly(slot,'x',skin.at0-1,outer+2)
        rect('End wall',rib,'y',rear,bottom,low,upper,top)
        # Front closure of filled bay is continuous below the spine.

        shop.slant(P,'Nose cover',rib,'x',(a,edge(a)),(lip,edge(lip)),bottom,upper)
    rect('Front',rib,'y',Y0,-388,low,388,edge(a),[(-68,-505,50),(68,-505,50)])
    if layout=='padT':
        rect('Front return',12.7,'z',edge(a)-12.7,-X,a,X,a+40,
             note='Flush with the front edge, close into both inner walls.')
    # Cross members close the front shear panel. The top edges
    # follow its angle in the FE model. Shop blanks include bevel allowance.
    cs=math.cos(p.SLOPE)
    roof=lambda y:p.fall(y)-6/cs
    deck=-130
    shop.slant(P,'Front tie',cap,'x',(-110,roof(-110)),(206,roof(206)),-X,X)
    rect('Back tie',cap,'z',deck-cap,-X,258,X,Y1)
    members=(-49,49,185,365,Y1-cross/2) if extended(layout) else (-49,49,185,287,507,Y1-cross/2)
    if full(layout):members=(-40,175,390,Y1-cross/2)
    if snap:members=(-40,175,390,646)
    for station in members:
        y=station-cross/2
        z=deck-cap if station>206 else roof(y+cross)-cap/cs
        plate('Cross member',cross,'y',y,[(-X,low),(-134,low),(-134,-424),
                         (134,-424),(134,low),(X,low),(X,z),(-X,z)])
        if station<206:
            tool=p.poly([(y,roof(y)-cap/cs),(y+cross,z),(y+cross,0),(y,0)],'x',-250,500)
            shop.pieces[-1].solid-=tool
