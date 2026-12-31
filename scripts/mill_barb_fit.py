# SPDX-License-Identifier: MIT OR Apache-2.0
"""Dry layout check only. Seated jaw shape approximated for clearance."""
from netgen.occ import Compound
import mill_plates as p
import mill_stock_bed as bed
import mill_snap_pack as snap
from mill_barb import viewer, OUT, T, profile
import mill_edge_tab as edge

def run(short=False):
    out=edge.OUT if short else OUT
    out.mkdir(exist_ok=True,parents=True)
    (edge.viewer if short else viewer)()
    # Short-tab assembly is checked with a clearance envelope at the teeth.
    # The wall coupons for interference testing have smaller slots.
    r=11.51 if short else 11
    shop=p.Shop(joints=True)
    bed.make(shop,'padT')
    items=shop.pieces
    snap.locate(items)
    changed=[]
    for i,q in enumerate(items,701):
        side=1 if q.solid.center.x>0 else -1
        if q.name=='Outer skin':
            assert abs(q.t-T)<1e-6 and len(q.slots)==4
            for j,y in enumerate([49,470]):
                q.slots[j]=[(y+u,z-492) for u,z in [(-7.25,-r),(7.25,-r),(7.25,r),(-7.25,r)]]
            axis='x'
        elif q.name=='Seat rib' and q.at0+q.t/2 in (49,470):
            axis='y'
            assert abs(q.t-T)<1e-6
            a=q.flat.index((side*375.3,-519))
            b=q.flat.index((side*375.3,-491))
            def seated(x,z):
                # Project the loaded tip, taper into the straight arm.
                # Add 0.01 for CAD contact separation, leave the rib shoulders fixed.
                if not short and 3.9<=abs(z)<13 and x>=-65:
                    d=max(0,.51+.0068*(x-1.6))*min(1,(x+65)/59)
                    z-=d if z>0 else -d
                return side*(375.3+x),z-492
            q.flat[a:b+1]=[seated(x,z) for x,z in (edge.profile() if short else profile(False))]
        else:continue
        changed.append(i)
        temp=p.Shop()
        temp.plate('trial',q.name,q.t,axis,q.at0,q.flat,q.holes,windows=q.slots)
        q.solid=temp.pieces[-1].solid
    assert len(changed)==6
    snap.verify(items)
    print('Checked 39 plates, modified',changed,flush=True)
    Compound([q.solid for q in items]).WriteStep(str(out/('811-clearance-envelope.step' if short else '801-bed-fit.step')))

if __name__=='__main__':
    import sys
    run('--short' in sys.argv)
