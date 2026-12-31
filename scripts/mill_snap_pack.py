# SPDX-License-Identifier: MIT OR Apache-2.0
"""Dry assembly. Run from root. Export nominal steel and trial rear installation."""
import math
import csv
import json
from itertools import combinations
from pathlib import Path
from netgen.occ import Compound
import mill_stock_bed as bed
import mill_stock_pack as stock
import mill_plates as p
import mill_base_pack as pack
import mill_conveyor_fit as feed
import mill_structure as ms

OUT=Path('build/snap-bed')
def tab(u,v,w,d):
    return [(u-w/2,v),(u-w/2,v+d-math.copysign(2,d)),(u-w/2+2,v+d),
            (u+w/2-2,v+d),(u+w/2,v+d-math.copysign(2,d)),(u+w/2,v)]

def slot(q,a,b,c,d,axis):
    shape=[(a,b),(c,b),(c,d),(a,d)]
    q.slots.append(shape)
    if q.name=='Front tie':
        co,si=math.cos(p.SLOPE),math.sin(p.SLOPE)
        _,y,z=q.frame[0]
        yz=[(y+co*u+si*v,z+si*u-co*v) for u,v in [(b,-1),(d,-1),(d,q.t+1),(b,q.t+1)]]
        q.solid-=p.poly(yz,'x',a-244,c-a)
    else:
        q.solid-=p.poly(shape,axis,q.at0-1,q.t+2)

def locate(items):
    sole=items[0]
    z=bed.Z0+sole.t
    decks=[next(q for q in items if q.name==name) for name in ['Front tie','Back tie']]
    count=0
    for q in items:
        if q.name in ['Inner skin','Seat rib','Cross member']:
            # Drop into the sole. The two arched webs land on spreaders.
            if q.name=='Inner skin':
                for y in reversed([-100,380]):
                    q.flat[1:1]=tab(y,z,32,-9)
                    slot(sole,q.at0-1,y-17,q.at0+q.t+1,y+17,'z')
            elif q.name=='Seat rib':
                y=q.at0+q.t/2
                side=1 if q.solid.center.x>0 else -1
                if y in (-49,632):
                    # Two rigid pilots per wall engage before either catch.
                    wall=next(r for r in items if r.name=='Outer skin' and r.solid.center.x*side>0)
                    j=q.flat.index((side*375.3,bed.TOP))
                    q.flat[j:j]=[(side*x,v) for v,x in tab(-248,375.3,30,34)]
                    slack=1 if y<0 else 2
                    slot(wall,q.at0-slack,-264,q.at0+q.t+slack,-232,'x')
                if y not in (160,632):
                    u=side*300
                    q.flat[1:1]=tab(u,z,26,-9)[::side]
                    slot(sole,u-14,q.at0-1,u+14,q.at0+q.t+1,'z')
            else:
                for j,x in [(5,186),(1,-186)]:
                    q.flat[j:j]=tab(x,z,30,-9)
                    slot(sole,x-16,q.at0-1,x+16,q.at0+q.t+1,'z')
                sloped=q.at0<206
                deck=decks[0 if sloped else 1]
                high=q.flat[-1][1]
                # Flat tab tops. The shoulders alone receive the slope bevel.
                head=high+(5 if sloped else 10)
                left,right=(-148,125) if sloped else (-125,148)
                for x in [right,left]:
                    q.flat[-1:-1]=tab(x,high,32,head-high)[::-1]
                    if sloped:
                        co,si=math.cos(p.SLOPE),math.sin(p.SLOPE)
                        v=(q.at0+110)/co-deck.t*si/co
                        span=q.t/co+5*si
                        slot(deck,x+244-17,v-1,x+244+17,v+span+1,'z')
                    else:
                        slot(deck,x-17,q.at0-1,x+17,q.at0+q.t+1,'z')
                count+=2
            axis='x' if q.name=='Inner skin' else 'y'
            q.solid=p.poly(q.flat,axis,q.at0,q.t)
            for x,y,r in q.holes:
                q.solid-=p.rod(axis,(x,y),r,q.at0-1,q.at0+q.t+1)
            if q.name=='Cross member' and sloped:
                # Only the shoulders are bevelled, leave each tenon full.
                y=q.at0
                tool=[(y,high-q.t*math.tan(p.SLOPE)),(y+q.t,high),(y+q.t,0),(y,0)]
                for a,b in [(-245,left-16),(left+16,right-16),(right+16,245)]:
                    q.solid-=p.poly(tool,'x',a,b-a)
    assert count==8 and len(sole.slots)==20

def verify(items):
    assert len(items)==39
    for a,b in combinations(items,2):
        assert feed.overlaps(a.solid,b.solid)<.01,(a.name,b.name)
    for q in items:
        assert len(q.solid.solids)==1,q.name
        if q.name!='Seat':assert q.solid.bounding_box[1].z<p.JOINT-2,q.name
    for deck in (q for q in items if q.name in ('Front tie','Back tie')):
        for height in [.3,1,3,5,8,10,14,18,24]:
            lifted=deck.solid.Move((0,0,height))
            for member in (q for q in items if q.name=='Cross member'):
                assert feed.overlaps(lifted,member.solid)<.01,(deck.name,height)
    for x,y,r in items[0].holes:
        if r==13:
            mandrel=p.rod('z',(x,y),12.999,-601,-517.3)
            pocket=p.rod('z',(x,y),22,-568.24,-517.3)
            for q in items:
                assert feed.overlaps(mandrel,q.solid)<.01 and feed.overlaps(pocket,q.solid)<.01,q.name

def template(s):
    s=stock.template(s,501).replace('Thick walls','Click-fit trial').replace('34 steel','39 steel')
    s=s.replace('501–534','701–739').replace("value='505'","value='728'")
    s=s.replace('20.85 mm open notch.', '20.85 mm open notch. Flexible ribs have a 1 mm latch rise.')
    s=s.replace('<section><small>MACHINING ACCESS','<section><a href="Install.html">Install conveyor</a> · <a href="Spring.html">Inspect spring</a></section><section><small>MACHINING ACCESS')
    return s.replace("value='728'","value='728'")

def run():
    OUT.mkdir(exist_ok=True,parents=True)
    shop=p.Shop(joints=True)
    bed.make(shop,'padT')
    items=shop.pieces
    locate(items)
    verify(items)
    moving,fixed=feed.check(items)
    print('Plate pairs, six foot bores and rear feed checked',flush=True)
    Compound([q.solid for q in items]).WriteStep(str(OUT/'Bed.step'))
    fixtures=[q for q in fixed if q.part=='guides' or q.name in
              ('Apron over return','Raised floor lip','Raised side chute','Front splash dam')]
    Compound([q.solid for q in moving]).WriteStep(str(OUT/'Rolling-conveyor.step'))
    Compound([q.solid for q in fixtures if q.name.startswith('Guide ')]).WriteStep(str(OUT/'Guide-plates.step'))
    Compound([q.solid for q in items+fixtures+moving]).WriteStep(str(OUT/'Installation.step'))
    with (OUT/'parts.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['ID','Part','Cut mm','Final mm','Centre X','Centre Y','Centre Z','Windows','ID height'])
        for n,q in enumerate(items,701):
            mark=pack.dxf(q,n,OUT)
            w.writerow([n,q.name,25.4 if q.name=='Seat' else round(q.t,3),round(q.t,3),*[round(a,2) for a in q.solid.center],len(q.slots),mark[2]])
    pack.viewer(items,701,OUT,template)
    print('plate steel kg',sum(q.solid.mass for q in items)*7.85e-6)
    # Reuse the exact CAD triangles in the offline installation view.
    meshes=[]
    for group,rows in [('plates',items),('conveyor',moving),('fixed',fixed)]:
        for q in rows:
            if group=='fixed' and q not in fixtures and q.part!='cabinet':continue
            meshes.append([group,q.name,ms.triangles(q.solid)])
    (OUT/'install.json').write_text(json.dumps(meshes))
    from mill_snap_views import installation,spring
    installation()
    spring()
    (OUT/'README.md').write_bytes(Path(__file__).with_name('mill_snap_review.md').read_bytes())
    import mill_conveyor_screen
    mill_conveyor_screen.write(OUT)
    from mill_conveyor_rails import drills,BASE
    with (OUT/'runner-drill.csv').open('w',newline='') as file:
        writer=csv.writer(file)
        writer.writerow(['X mm','Y mm','Post-machine thread','Through clearance mm','Fixture','Head height mm'])
        for x,y,label in drills():
            hole=p.rod('z',(x,y),3.4,-601,BASE+1)
            assert abs((hole*items[0].solid).mass-math.pi*3.4**2*12.7)<.01,(x,y)
            tool=p.rod('z',(x,y),6,BASE+12,BASE+92)
            for r in items+fixtures:
                assert feed.overlaps(r.solid,tool)<.01,(label,x,y,r.name)
            writer.writerow([x,y,'M6',6.8,label,4 if label=='Guide plate' else 6])

if __name__=='__main__':run()
