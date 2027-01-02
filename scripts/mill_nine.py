# SPDX-License-Identifier: MIT OR Apache-2.0
"""Nine-bay bridge. Nominal finished sizes in mm."""
import mill_plates as p
from mill_plates import box, rod

WEB_X = (-382,-286,-240,-144,-48,48,144,240,286,382)
X_SEATS = ((459,205),(633,275))


def bridge(shop,d):
    offset=p.nine_thread(d)[0]+278
    front,end=(-42,-14) if p.paired_x(d) else (0,0)
    profile = [(235,458),(426,458),(426,642),(305,642),(305,482),(235,482)]
    for x in WEB_X:
        shop.plate("bridge", "End" if abs(x)==382 else "Rib", 12, "x", x-6, profile,
                   [(366,552,d['web_radius'])])
        if not shop.cut:
            shop.pieces[-1].solid -= rod("x",(366,552),d["web_radius"],x-7,x+7)
    shop.rect("bridge","Upper rail plate",30,"y",275,-388,496,388,656)
    shop.plate("bridge","Lower rail plate",30,"y",205,
               [(-388,438),(-232,438),(-232,390),(232,390),(232,438),(388,438),(388,496),(-388,496)])
    shop.rect("bridge","Step",14,"z",482,-388,235,388,305)
    shop.rect("bridge","Bottom",20,"z",438,-388,235,388,426)
    shop.rect("bridge","Top",14,"z",642,-388,305,388,426)
    shop.rect("bridge","Back",14,"y",426,-388,438,388,656)
    detail = bool(shop.gap) or not shop.cut
    feet(shop, detail, d.get("carrier", "deep"))
    if detail:
        legacy = p.Shop()
        p.bridge(legacy,d)
        for q in legacy.pieces:
            if q.name in ('Mount of the X motor','Cover of the X bearing','Housing of the left X bearing'):
                q.solid = q.solid.Move((offset-28 if q.name.startswith('Housing') else -120+end,32,0))
                shop.pieces.append(q)
        if d.get("feed_v2"):
            mount,cover=[next(q for q in shop.pieces if q.name==name) for name in ("Mount of the X motor","Cover of the X bearing")]
            # Close the rear of the coupling bay, keeping the front open.
            mount.solid+=box(200+end,225,520,249+end,237,572)
            for z0 in (504,582):
                mount.solid+=box(139+front,174,z0,249+end,237,z0+6)
            mount.note="Direct X drive. Four M8 x 80. Open front for coupling. Machine the seat and motor pilot together."
            shop.rect("bridge","Fixed seat pad",38,"y",237,139+front,504,249+end,588)
            pad=shop.pieces[-1]
            if shop.gap:
                for x,z in x_anchors(d):
                    mount.solid-=rod("y",(x,z),4.5,173,238)
                    pad.solid-=rod("y",(x,z),3.4,236,259)
                for u in (-21,21):
                    for v in (-21,21):
                        cover.solid-=rod("x",(204+u,546+v),2.75,189+end,199+end)
                        mount.solid-=rod("x",(204+u,546+v),2.1,176+end,191+end)
                for u in (-p.SERVO["holes"],p.SERVO["holes"]):
                    for v in (-p.SERVO["holes"],p.SERVO["holes"]):
                        mount.solid-=rod("x",(204+u,546+v),2.1,248+end,265+end)
            if p.paired_x(d):
                # Pass both head and bit straight through the motor flange
                # and the edge of the rear wall before fitting the servo.
                for u in (-21,21):
                    for v in (-21,21):
                        mount.solid-=rod("x",(204+u,546+v),5.5,184,251)
                mount.note+=" Four Ø11 access bores on a 42 mm square. Fit cover before coupling and motor."
            mount.solid=mount.solid.UnifySameDomain()
        else:
            shop.rect("bridge","Fixed seat pad",38,"y",237,139,510,249,582)
        shop.rect("bridge","Floating seat pad",38,"y",237,offset-302,520,offset-282,572)
        if p.paired_x(d) and shop.gap:
            housing=next(q for q in shop.pieces if q.name=="Housing of the left X bearing")
            for at in float_anchors(d):
                housing.solid-=rod("y",at,3.3,184,238)
                shop.pieces[-1].solid-=rod("y",at,2.5,236,255)


def carrier_bolts(variant):
    if variant == "m8":
        return [(y,z) for y in (241,256) for z in (401,421)]
    rows = {"m10":(400,420), "rib":(400,420), "six":(377,400,420),
            "deep":(377,420), "face36":(377,420), "spread":(377,420), "spread36":(377,420)}
    return [(182 if variant.startswith("spread") and (y,z)==(242,377) else y,z)
            for y in (242,262) for z in rows[variant]]


def feet(shop,detail,variant='deep'):
    import math
    top=389
    def add(name,solid):
        if name in ('Housing screw','Nut housing') and not detail:
            return
        lo,hi=solid.bounding_box
        t,w,h=sorted(round(hi[i]-lo[i],3) for i in range(3))
        shop.pieces.append(p.Piece('bridge',name,'milled',t,solid,[(0,0),(w,0),(w,h),(0,h)],
                                   note='Finished envelope. Use solid for machining features.'))
    for sgn in [-1,1]:
     def X(a,b):return sorted([sgn*a,sgn*b])
     def bx(x,y,z,X1,Y1,Z1):
      l,r=X(x,X1);return box(l,y,z,r,Y1,Z1)
     def cx(y,z,rad,a,b):return rod('x',(y,z),rad,*X(a,b))
     def cy(x,z,rad,a,b):return rod('y',(sgn*x,z),rad,a,b)
     foot=bx(234,46,365,322,440,top)-bx(230,44,364,252,104,top+1)
     if detail:
      for u,v in p.Y_BOLTS:
       for rad,z in [(4.5,364),(7.5,380)]:foot-=rod('z',(sgn*(286+u),v),rad,z,top+1)
     bolts=carrier_bolts(variant)
     extended=any(z==377 for y,z in bolts)
     if extended and detail:
         for y,z in bolts:
             if z==377:foot-=cx(y,z,4.25,301,323)
     add('Foot',foot)
     # Centre the continuous spine on the guide and on the matching diaphragm.
     # Keep the bottom chord intact between the two, with both flanks open.
     profile=[(62,top),(440,top),(440,438),(206,438),(206,417),(62,417)]
     shop.plate('bridge','Foot spine',20,'x',X(276,296)[0],profile)
     big=variant!='m8'
     start=272 if big else 264
     def cheek(l,r):
        a=bx(l,220,top,r,440,438)
        win=bx(l-1,start,top-1,r+1,424,422)+bx(l-1,start+6,421,r+1,418,428)
        for y in [start+6,418]:win+=cx(y,422,6,l-1,r+1)
        return (a-win).UnifySameDomain()
     add('Inner cheek',bx(234,220,top,276,272,438))
     add('Heel',bx(234,424,top,276,440,438))
     outer=cheek(296,322)
     nutcase=bx(322,205,337,414,231,432)-bx(321,204,336,330,232,372)
     nutcase+=bx(322,231,390,338 if big else 336,start,436 if big else 432)
     if extended:
        nutcase+=bx(322,231,365,338,start,390)
     if variant.startswith("spread"):
        # Front lug reaches the free space midway between block screws at Y162/202.
        nutcase+=bx(322,170,365,338,231,410)
     if variant.endswith("36"):
        # Leave the bottom clear of the unrelieved rail pad at full forward travel.
        # Lower X block sweeps down to Z423 at the extreme X positions.
        nutcase+=bx(322,195,340,414,205,416)-bx(321,194,339,330,206,372)
     if variant=='rib' or extended:
        nutcase+=p.poly([(sgn*338,231),(sgn*390,231),(sgn*338,269)],'z',430,6)
     nutcase-=cy(373,378,25.2,194,232)
     for ang in (60,90,120,240,270,300):
      rad=math.radians(ang)
      nutcase-=cy(373+32.5*math.cos(rad),378+32.5*math.sin(rad),3.4,204,232)
     seat,drill,clear,head_r = (330,4.25,5.5,8) if big else (331,3.4,4.5,6.5)
     for y,z in bolts:
       if detail and z>389:outer-=cx(y,z,drill,301,323)
       nutcase-=cx(y,z,clear,321,339)
       nutcase-=cx(y,z,head_r+1,seat,339)
       end=seat+(10 if big else 8)
       head=cx(y,z,head_r,seat,end)-cx(y,z,4 if big else 3,end-5,end+1)
       if detail:
           head+=cx(y,z,clear-.5,322,seat)+cx(y,z,drill,seat-25,322)
       add('Housing screw',head)
       if detail and variant in ('deep','spread36'):
           shop.pieces[-1].note='M10 x 25. 17 mm nominal engagement. Fit before the nut flange.'
     add('Carrier pad',outer)
     add('Nut housing',nutcase.UnifySameDomain())
     if variant=='spread36' and detail:
         shop.pieces[-1].note='Relieved 36 mm flange. Lower M10 at Y182/262 and upper M10 at Y242/262. Mount with four M10 x 25 before the six M8 nut screws.'
     elif variant=='deep' and detail:
         shop.pieces[-1].note='Integral 6 mm top rib. Four M10 x 25 through the side, six M8 for the nut flange.'


X_ANCHORS=[(x,546+s*r) for x,r in ((149,27),(222,33)) for s in (-1,1)]


def float_anchors(d):
    return [(p.nine_thread(d)[0]-14,546+s*21.5) for s in (-1,1)]


def x_anchors(d):
    if p.paired_x(d):
        return [(x,546+s*r) for x,r in ((107,27),(208,33)) for s in (-1,1)]
    return X_ANCHORS


DIK_ANGLES=(45,90,135,225,270,315)
DIK_FACE=-44
DIK_BOSS=40
ACCESS_FACE=-52
ACCESS_BOSS=24
PAIR_FACE=-94
PAIR_BOSS=46


def x_holder(shop, thickness=28, rib=12, dik=False, access=False):
    import math
    face=PAIR_FACE if access=="pair" else ACCESS_FACE if access else DIK_FACE if dik else -54
    back=face-thickness
    shop.milled('carriage','X nut boss','x',back,face,[(154,502),(241,502),(241,590),(154,590)],
                'Finish Ø46 H7 pilot and six M6 taps on Ø63 after welding. Fit DIK3205-8 before mounting saddle.' if dik else
                'Machine the pilot and six M8 taps on 65 PCD after welding. Fit flange before mounting saddle.')
    boss=shop.pieces[-1]
    boss.solid-=rod('x',(204,546),23 if dik else 25.2,back-1,face+1)
    if shop.gap:
        for angle in DIK_ANGLES if dik else (60,90,120,240,270,300):
            t=math.radians(angle)
            r=31.5 if dik else 32.5
            at=(204+r*math.cos(t),546+r*math.sin(t))
            boss.solid-=rod("x",at,2.5 if dik else 3.4,face-22,face+1)
    if access:
        if access=="pair":
            # Put the thick boss outside the Z drivers. Leave the flange open
            # for its six recessed screws and the lower X block access path.
            for z,t in [(502,12),(580,10)]:
                shop.plate('carriage','Nut gusset',t,'z',z,[(back,154),(-190,154),(back,237)])
                shop.plate('carriage','Nut toe',t,'z',z,[(face,154),(-38,154),(face,168)])
            return
        # Keep both X=-84 and -44 driver columns clear. The upper rib
        # starts 7 mm above Z573, the lower ends 14 mm below Z528.
        for z,t in [(502,12),(580,10)]:
            shop.plate('carriage','Nut gusset',t,'z',z,[(back,154),(-144,154),(back,237)])
            shop.plate('carriage','Nut toe',t,'z',z,[(face,154),(0,154),(face,168)])
        return
    for z in (502,590-rib):
        shop.plate('carriage','Nut gusset',rib,'z',z,[(back,154),(-130,154),(back,231)])


def saddle(shop, revised=False, dik=False, access=False, apart=112):
    width = apart + 82
    for q in shop.pieces[:]:
        if q.part!='carriage':
            continue
        if q.name in ('Holder of the X nut','Spacer of the X block'):
            shop.pieces.remove(q)
        elif q.name=='Main plate':
            b=box(-width,124,423,width,154,716)+box(-114,124,716,114,154,986)
            q.solid=b-box(-33,123,511,33,134,961)
            q.t=30
            q.note='Mill the central relief from the rear face before drilling the saddle.'
            q.windows=[]
            q.flat=[(-width,423),(width,423),(width,716),(114,716),(114,986),(-114,986),(-114,716),(-width,716)]
        elif q.name in ('Tie','Tie, upper','Tower rib','Side gusset'):
            q.solid-=box(-200,148,670,200,154,986)
    for x in (-apart,apart):
        for z,y in X_SEATS:
            shop.milled('carriage','Spacer of the X block','x',x-79.05,x+79.05,
                        [(154,z-36),(y-31,z-36),(y-31,z+36),(154,z+36)],'Fit to X blocks before installing saddle')
            if y==275:
                for r in (-48,0,48):
                    shop.pieces[-1].solid-=rod("y",(x+r,z),9,153,245)
    thickness,rib=(28,12) if revised else (20,8)
    x_holder(shop,PAIR_BOSS if access=="pair" else ACCESS_BOSS if access else DIK_BOSS if dik else thickness,rib,dik,access)


def floor(shop):
    import math
    y=450
    h=p.fall(y)
    a=[(92,p.fall(92)),(y,h),(700,h+250*math.tan(math.radians(10)))]
    b=p.beside(a,-15)
    b[2]=(700,a[2][1]-15/math.cos(math.radians(10)))
    trim=p.poly([b[1],b[2],(700,400),(b[1][0],400)],'x',-231,462)
    for q in shop.pieces[:]:
        if q.part!='base':
            continue
        if q.name in ('Floor, rear','Back shelf'):
            shop.pieces.remove(q)
        elif q.name in ('Floor rib, long','Back'):
            q.solid-=trim
    for i in range(2):
        shop.plate('base','Rear floor bend',462,'x',-231,[a[i],a[i+1],b[i+1],b[i]])
