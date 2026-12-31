# SPDX-License-Identifier: MIT OR Apache-2.0
"""Cold fit test coupons. Run from repository root. All dimensions in mm."""
import csv
import json
from pathlib import Path
import numpy as np
from matplotlib.path import Path as Polygon
from mill_snap_profile import arc
from mill_snap_voxel import flexure

OUT=Path("build/barb-trial")
T=12.7
teeth=[1.6,5.9,10.2]
def nose(catch):
    path=[(-6,10.5),(0,10)]
    for x in teeth:
        path.extend([(x+.18,10),(x,11.5),(x+.4,11.5),(x+3.6,10)])
    if catch:
        path.extend([(14.25,10),(14.25,12.35),(15.05,12.35),(23,8)])
    else:
        path.append((17,8))
    x=path[-1][0]
    return path+[(x,5),(x-1,4),(-6,4)]

def upper(catch):
    return ([(0,18.5),(-65,18.5)] + arc(-65,26.25,7.75,-90,-180,16)
            +[(-72.75,68)]+arc(-76.75,68,4,0,180,20)
            +[(-80.75,26.25)] + arc(-65,26.25,15.75,180,270,16)
            +nose(catch)+[(-65,4)]+arc(-65,26.25,22.25,-90,-180,16)
            +[(-87.25,68)]+arc(-91.25,68,4,0,180,20)+[(-95.25,0)])

def profile(catch):
    a=upper(catch)
    return [(x,-z) for x,z in a]+a[-2::-1]

def coupon(catch):
    return [(-112.25,-92),(0,-92)]+profile(catch)+[(0,92),(-112.25,92)]

def solve(h,entry):
    # Local upper arm and its root. Thin header fixed 12 mm above both slots.
    # Reverse the unit solution to compress the upper jaw. Opposite jaw mirrors it.
    size=np.array([h,h,T/2/round(T/2/h)])
    origin=np.array([-100.,0.,0.])
    ij=np.indices((round(124/h),round(80/h))).reshape(2,-1).T
    xy=origin[:2]+(ij+.5)*h
    x,z=xy.T
    r=np.hypot(x+65,z-26.25)
    arm=((z>=68)|((z>=26.25)&(x>=-87.25)&(x<-80.75))|
         ((z<26.25)&(x<-65)&(r>=15.75)&(r<=22.25))|
         ((x>=-65)&(z<14)))
    cells=ij[arm & Polygon(coupon(True)).contains_points(xy)]
    def crest(pts):
        ix,iz,_=pts.T
        return ((ix>=14.24)&(ix<=15.06)&(iz>=12.35-h*.51) if entry else
                (ix>=1.59)&(ix<=2.01)&(iz>=11.5-h*.51))
    pts,cent,u,vm,scale,tip=flexure(cells,size,origin,crest)
    d=1.35 if entry else .5
    root=cent[:,1]>55
    beam=cent[:,0]<-10
    row=[h,'pass catch' if entry else 'seated',d,2*scale*d,vm[root].max()*d,
         vm[beam].max()*d,-tip*d]
    print(row,flush=True)
    return row

def export():
    import mill_plates as plate
    import mill_base_pack as pack
    from netgen.occ import Compound
    s=plate.Shop()
    for catch in (False,True):
        s.plate('trial','Split rib',T,'y',-T/2,coupon(catch))
    s.plate('trial','Slotted wall',T,'x',0,[(-48,-96),(48,-96),(48,96),(-48,96)],
            windows=[[(-7.25,-11),(7.25,-11),(7.25,11),(-7.25,11)]])
    for n,q in enumerate(s.pieces,801):
        assert len(q.solid.solids)==1
        q.slots=q.windows
        pack.dxf(q,n,OUT,(-20,46,12) if n==803 else (-53,46,12))
    wall=s.pieces[-1].solid
    assert abs(wall.mass-(96*192-14.5*22)*T)<1e-4
    for n,q in enumerate(s.pieces[:2],801):
        assert (q.solid*wall).mass>0  # intentional interference before deflection
        Compound([q.solid,wall.Move((28,0,0))]).WriteStep(str(OUT/f'{n}-open.step'))

def viewer():
    data=[dict(flat=coupon(c),nose=nose(c)) for c in (False,True)]
    html=Path(__file__).with_suffix('.html').read_text(encoding='utf8')
    (OUT/'Barb.html').write_text(html.replace('__PROFILES__',json.dumps(data)),encoding='utf8')

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    export()
    viewer()
    with (OUT/'stress.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['pitch mm','condition','per jaw mm','normal per jaw N',
                    'root max MPa','flexure max MPa','applied crest axial motion mm'])
        for h in [1,.625,.5]:
            for entry in [False,True]:
                w.writerow(solve(h,entry))
                f.flush()

if __name__=='__main__':main()
