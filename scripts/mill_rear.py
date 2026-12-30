# SPDX-License-Identifier: MIT OR Apache-2.0
"""Preferred C4 changer. Geometry and checks only, no live drive commands.
Run from repository root with the mill CAD Python environment. mm, kg, N.
Renold Synergy GY10B2 https://www.renold.com/media/228864/renold-synergy-tables.pdf
Sprocket tooth lands, attachment links and pocket lock are packaging studies.
"""
from pathlib import Path
import math
import json
import mill_plates as p
from netgen.occ import Compound, Axis, Pnt, Dir
from math import pi,sin,cos,hypot,atan2,dist
B=p.box
def C(x,y,z,r,h):return p.rod("z",(x,y),r,z,z+h)
R=32*15.875/(2*pi)
P=63.5
A=math.sqrt((7*P)**2-(3*P)**2)
rear=684+A
phi=math.atan2(3*P,A)
alpha=pi/2-phi
total=28*P
def point(s,r=144):
 s%=total
 if s>total/2:
  x,y,u,v=point(total-s,r)
  return -x,y,-u,v
 if s<R*alpha:
  ang=s/R;u,v=sin(ang),-cos(ang)
  return u*r,684+v*r,u,v
 s-=R*alpha
 if s<7*P:
  return s*sin(phi)+r*cos(phi),684+s*cos(phi)-r*sin(phi),cos(phi),-sin(phi)
 s-=7*P
 if s<R*(pi/2+phi):
  a=s/R-phi
  return 3*P+r*cos(a),rear+r*sin(a),cos(a),sin(a)
 return total/2-(s+R*alpha+7*P),rear+r,0,1
def path(s,r=144):return point(s,r)[:2]
def blade(x,y,a,w,t,z,h):
 u,v=cos(a),sin(a)
 return p.poly([(x+i*u-j*v,y+i*v+j*u) for i,j in [(-w/2,-t/2),(w/2,-t/2),(w/2,t/2),(-w/2,t/2)]],'z',z,h)
def tube(x,y,z,r,t,h):return C(x,y,z,r,h)-C(x,y,z-1,r-t,h+2)

pitch = P/4
cross = 16.59
levels = (384,384+cross)
# Origin at pot axis. Positive x is radially outward.
outline=[(-71,-14),(-20,-28),(15,-28),(28,-15),(28,15),(15,28),(-20,28),(-71,14)]
studs=[(-33,-16),(-33,16)]
def bracket(z):
 a=p.poly(outline,'z',z,6)-C(0,0,z-1,22.1,8)
 for x,y in studs:a-=C(x,y,z-1,3.3,8)
 for t in [-1,1]:a-=C(-63.35,t*pitch/2,z-1,3.05,8)
 return a

def carrier():
 yield 'Top bracket',bracket(413)
 yield 'Lower bracket',bracket(366)
 yield 'C4 socket',tube(0,0,366,22,5.6,53)
 yield 'Shoulder',tube(0,0,360,26,9.6,6)
 yield 'Lock body',tube(0,0,388,16,3,31)
 yield 'Cap',tube(0,0,419,24,19,3)
 yield 'Button',C(0,0,391,4.7,33)
 for x,y in studs:
  yield 'Spacer',tube(x,y,372,6,2.7,41)
  yield 'Tie screw',C(x,y,366,3,53)+C(x,y,419,5,5)
 # Replaceable wear pad centred on the runway, between the root and cartridge
 yield 'Wear pad',B(-56,-10,361,-48,10,366)

def link(outer,extended):
 for z in levels:
  if not outer:
   for x in (-pitch/2,pitch/2):yield 'Roller',tube(x,0,z-4.75,5.08,2.5,9.5)
  # Link profiles reduced to bounding strips, with holes for the pins.
  for side in [-1,1]:
   h=z+side*(7.35 if outer else 5.65)-.775
   a=B(-pitch/2,-7.3,h,pitch/2,7.3,h+1.55)
   for x in (-pitch/2,pitch/2):
    a+=C(x,0,h,7.3,1.55)
    a-=C(x,0,h-1,2.58,4)
   yield 'Outer link' if outer else 'Inner link',a.UnifySameDomain()
 if outer:
  for x in (-pitch/2,pitch/2):
   yield 'Attachment pin' if extended else 'Pin',C(x,0,365 if extended else 374.6,2.54,55 if extended else 35.4)

def place(items,x,y,angle):
 axis=Axis(Pnt(0,0,0),Dir(0,0,1))
 for name,a in items:yield name,a.Rotate(axis,math.degrees(angle)).Move((x,y,0))

def parts():
 pot=list(carrier())
 links=[list(link(False,False)),list(link(True,False)),list(link(True,True))]
 for i in range(112):
  s=i*pitch
  x,y,u,v=point(s,R)
  # The two pins of one attachment share the same outer link.
  idx=2 if i%4==0 else int(i%2==0)
  x1,y1=path(s-pitch/2,R);x2,y2=path(s+pitch/2,R)
  for name,a in place(links[idx],(x1+x2)/2,(y1+y2)/2,atan2(y2-y1,x2-x1)):
   yield name,'chain',a
  if i%4==0:
   x,y=path(s)
   for name,a in place(pot,x,y,atan2(v,u)):yield name,'pots',a
 for j,(x,y) in enumerate([(0,684),(-190.5,rear),(190.5,rear)]):
  for z in levels:
   a=tube(x,y,z-4,75,48,8)
   for i in range(6):
    angle=i*pi/3
    a-=C(x+49*cos(angle),y+49*sin(angle),z-5,12,10)
   yield 'Sprocket blank','mag',a
  yield 'Hub','mag',C(x,y,357,27,56)
  yield 'Bearing housing','mag',C(x,y,316,42,41)
  if j==2:
   yield 'Take-up slide','mag',B(x-44,y-44,302,x+44,y+44,316)
  yield ['Nose post','Chain drive','Tensioner'][j],'mag',C(x,y,232,42,70 if j==2 else 84)
 # Inner support for each wear pad. Running face 361.
 for j in range(7):
  ss=[total*(j+i/32)/7 for i in range(33)]
  shape=[path(s,86) for s in ss]+[path(s,98) for s in reversed(ss)]
  yield 'Runway','mag',p.poly(shape,'z',353,8)
 frame=B(-223,rear-23,206,223,rear+23,232)
 for sign in [-1,1]:
  frame+=blade(sign*95.25,(684+rear)/2,atan2(A,sign*190.5),444.5,34,206,26)
 for x,y in ((0,684),(-190.5,rear),(190.5,rear)):
  frame+=C(x,y,206,46,26)
 for j in range(14):
  s=j*total/14
  x,y,u,v=point(s,92)
  angle=atan2(v,u)
  yield 'Guide rib','mag',blade(x,y,angle,10,18,232,121)
  frame+=blade(x-45*u,y-45*v,angle,94,18,206,26)
 yield 'Magazine spine','mag',frame.UnifySameDomain()


def screen():
    # One double-acting rodless cylinder, 196 mm stroke. Drive carriage
    # and opposed synchroniser fit inside the head. Supplier fit is open.
    yield 'Rodless cylinder','shield',B(-78,326,364,224,350,382)
    yield 'Screen carriage','F1',B(-14,326,362,14,338,364)
    yield 'Screen shut limit','shield',B(-5,322,365,5,326,375)
    yield 'Screen open limit','shield',B(191,322,365,201,326,375)
    yield 'Screen header','shield',B(-228,320,361,228,322,384)
    yield 'Header cover','shield',B(-228,322,382,228,354,384)
    yield 'Screen sill','shield',B(-230,320,p.fall(322),230,322,6)
    for s in (-1,1):
        def side(x,y,z,u,v,w):
            return B(x if s>0 else -u,y,z,u if s>0 else -x,v,w)
        yield 'Screen jamb','shield',side(190,320,6,249,322,361)
        for i in range(4):
            # A 4 mm lap at the three sliding joints on each side.
            x=i*49
            y=326+3*i
            yield 'Front screen','F'+str(s*(i+1)),side(x-(4 if i else 0),y,-12,x+49,y+2,362)
    yield 'Centre wiper','F-1',B(-6,324,-12,6,326,362)


def assembly():
    # Build in the neutral pose. Keep the original arm module's dimensions
    # separate so legacy studies can be repeated in the same process.
    import runpy
    from types import SimpleNamespace
    arm = SimpleNamespace(**runpy.run_module("mill_arm"))
    shapes = []
    def add(name,k,solid):
        shapes.append((name,k,solid))
    def plane(y):return p.fall(450)+(y-450)*math.tan(math.radians(10))
    def pan(y):return plane(700)+(y-700)*.02
    def yz(poly,x=-231,w=462):return p.poly(poly,"x",x,w)
    def slope(f,y0,y1,u,v,x,w):
     return yz([(y0,f(y0)+u),(y1,f(y1)+u),(y1,f(y1)+v),(y0,f(y0)+v)],x,w)
    tray=slope(pan,700,1280,-4,0,-378,756)
    posts=[]
    for x in [-294,254]:posts.append(slope(pan,700,1277,-64,-4,x,40))
    posts.append(slope(pan,rear-24,rear+24,-38,-4,-254,508))
    for x in [-100,80]:
     posts.append(yz([(rear-16,pan(rear-16)),(rear+16,pan(rear+16)),(rear+16,206),(rear-16,206)],x,20))
    posts.append(C(0,676,80,20,126)-slope(plane,650,700,-50,0,-25,50))
    shapes.extend(screen())
    # Shaft-driven swing head with underside rotary cartridge. Jaw kinematics are an envelope.
    arm.REACH=152;arm.FREE=152-arm.RING;arm.DEEP=97
    arm.HUB.update(top=-4,roof=-7,floor=-22)
    arm.draw.__globals__.update(REACH=arm.REACH,FREE=arm.FREE,DEEP=arm.DEEP)
    a=p.Shop();arm.draw(a,0,360)
    for q in a.pieces:
     if q.name=='Cover of a bolt':
      q.solid=q.solid*B(-124,-40,330,124,40,362)
     add(q.name,'arm',q.solid.Move((0,388,0)))
    # Coaxial translating spline with through bore, compact actuator reserve
    add('Spline bush','stand',tube(0,388,180,44,27,92))
    add('Drive pack','stand',tube(0,388,84,44,27,96))
    add('Stand','stand',B(-58,344,68,58,432,84)-C(0,388,67,18,18))
    for x in [-58,46]:add('Stand','stand',p.poly([(344,p.fall(344)),(432,p.fall(432)),(432,68),(344,68)],'x',x,12))

    for name,k,a in parts():add(name,k,a)
    for x in [-378,376]:add('Guard','guard',slope(pan,793,1280,0,320,x,2))
    add('Guard','guard',B(-376,1278,pan(1280),376,1280,450))
    add('Drip pan','floor',tray)
    for j,q in enumerate(posts):add('Pan supports','guard',q)
    return shapes


def items():
    for name,k,solid in assembly():
        part = {'mag':'rack','pots':'rack','chain':'rack','stand':'arm','arm':'arm',
                'guard':'magazine cover','floor':'covers'}.get(k)
        if not part: part='shutter'
        lo,hi=solid.bounding_box
        dims=sorted(hi[i]-lo[i] for i in range(3))
        yield p.Piece(part,name,'bought',0,solid,[(0,0),tuple(dims[1:])],
                      note='Packaging model. Verify supplier interfaces and swept clearances.')


def refresh_screen():
    import mill_structure as ms
    path=Path('machines/carousel_data.js')
    before,scene=path.read_text(encoding='utf8').split('const RearAssembly=',1)
    rows=json.loads(scene.split(';',1)[0])
    start=next(i for i,row in enumerate(rows) if row[1] in ('F-1','shield'))
    rows=[row for row in rows if row[1]!='shield' and row[1][0] not in 'FR']
    rows[start:start]=[[n,k,*ms.triangles(a)] for n,k,a in screen()]
    path.write_text(before+'const RearAssembly='+json.dumps(rows,separators=(',',':'))+';\nif(typeof module!=="undefined")module.exports=RearAssembly;\n',encoding='utf8')

def refresh_magazine():
 """Replace only the magazine in the displayed context, leaving the trial axes alone."""
 import mill_structure as ms
 target=Path('machines/carousel_data.js')
 before,scene=target.read_text(encoding="utf8").split('const RearAssembly=',1)
 items=json.loads(scene.split(';',1)[0])
 geometry=[]
 for name,k,a in parts():
  points,indices=ms.triangles(a)
  geometry.append([name,k,points,indices])
 start=next(i for i,row in enumerate(items) if row[1]=='mag')
 items=[row for row in items if row[1] not in ('mag','chain','pots')]
 items[start:start]=geometry
 result=json.dumps(items,separators=(',',':'))
 target.write_text(before+'const RearAssembly='+result+';\nif(typeof module!=="undefined")module.exports=RearAssembly;\n',encoding='utf8')

def refresh_bridge():
    import mill_nine, mill_structure as ms
    target=Path('machines/carousel_data.js')
    before,scene=target.read_text(encoding="utf8").split('const RearAssembly=',1)
    items=json.loads(scene.split(';',1)[0])
    start=next(i for i,row in enumerate(items) if row[1]=='bridge')
    shop=p.Shop(joints=True)
    mill_nine.bridge(shop,ms.DESIGN)
    keep={'M8 head','rail','servo','plug','motor shaft','coupling envelope','screw','bearing','nut lock','float'}
    items=[row for row in items if row[1]!='bridge' or row[0] in keep]
    items[start:start]=[[q.name,'bridge',*ms.triangles(q.solid)] for q in shop.pieces]
    result=json.dumps(items,separators=(',',':'))
    target.write_text(before+'const RearAssembly='+result+';\nif(typeof module!=="undefined")module.exports=RearAssembly;\n',encoding='utf8')

if __name__=='__main__':
 import sys
 if '--refresh' in sys.argv:
  refresh_screen()
  refresh_magazine()
  refresh_bridge()
 d=Path("build/rev7");d.mkdir(exist_ok=True,parents=True)
 items=list(carrier())
 Compound([q for n,q in items]).WriteStep(str(d/'C4-pocket.step'))
 print('Pocket steel equivalent kg',sum(q.mass for n,q in items)*7.85e-6)
