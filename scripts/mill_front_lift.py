# SPDX-License-Identifier: MIT OR Apache-2.0
"""Front-entry skid envelope study. Engineering review only, not a lifting plan.
Run from the repo root. Dimensions mm, forces N, mass kg.
"""
from pathlib import Path
import csv
from itertools import combinations
import numpy as np
from netgen.occ import Compound
import mill_plates as p
import mill_conveyor_fit as check
import mill_snap_pack as snap
import mill_stock_bed as bed
import mill_structure as ms

OUT=Path('build/front-lift')
FACE=-570
FORK_LENGTH=1220
FORK_WIDTH=150
FORK_THICK=60
CENTRE=250
BEARERS=(-150,430)
CONTACT=-776
GROUND=-886
# hal/wasm/sim.cpp Y and Y2. Forward is the negative end.
Y_LIMITS=(-200,240)
MOVING={'bridge','carriage','ram','spindle','zmotor'}

def skid():
    # Trial RH sections with square-corner envelopes. No credit for welding
    # or fastenings here. Six seats at the sole's existing levelling pattern.
    bars=[]
    for side in (-1,1):
        x=315*side
        runner=p.box(x-50,-330,-680,x+50,700,-600)-p.box(x-42,-331,-672,x+42,701,-608)
        for y in bed.foot_rows('padT'):
            runner-=p.rod('z',(x,y),13,-610,-599)
            runner-=p.rod('z',(x,y),28,-681,-671)
        bars.append(runner)
        x=side*390
        bars.append(p.box(x-40,-330,GROUND,x+40,700,CONTACT)
                    -p.box(x-32,-331,GROUND+8,x+32,701,CONTACT-8))
    for y in BEARERS:
        bars.append(p.box(-430,y-60,-760,430,y+60,-680)
                    -p.box(-431,y-52,-752,431,y+52,-688))
        bars.append(p.box(-430,y-60,CONTACT,430,y+60,-760))
    return bars

def study():
    OUT.mkdir(parents=True,exist_ok=True)
    shop=p.Shop(joints=True)
    bed.make(shop,'padT')
    snap.locate(shop.pieces)
    sole=shop.pieces[0]
    bars=skid()
    for a,b in combinations(bars,2):
        assert check.overlaps(a,b)<.01
    for bar in bars:
        for q in shop.pieces:
            assert check.overlaps(bar,q.solid)<.01
    bores=sorted((x,y) for x,y,r in sole.holes if r==13)
    assert bores==sorted((x,y) for x in (-315,315) for y in bed.foot_rows('padT'))
    for x,y in bores:
        probe=p.rod('z',(x,y),12.99,-682,-581)
        assert all(check.overlaps(probe,a)<.01 for a in bars+[sole.solid])
    forks=[]
    for side in (-1,1):
        x=side*CENTRE
        # Sweep from the front with 20 mm lateral offset and from ground
        # level up to first contact. Taper, heel radius and tilt excluded.
        path=p.box(x-95,FACE-FORK_LENGTH,GROUND,x+95,FACE+FORK_LENGTH,CONTACT)
        assert all(check.overlaps(path,a)<.01 for a in bars)
        forks.append(p.box(x-FORK_WIDTH/2,FACE,CONTACT-FORK_THICK,
                           x+FORK_WIDTH/2,FACE+FORK_LENGTH,CONTACT))
    for pad in (bars[5],bars[7]):
        for fork in forks:
            # Rectangular full-length envelope only. Real toe may be tapered.
            assert abs(check.overlaps(pad,fork.Move((0,0,1)))-120*FORK_WIDTH)<.1
    Compound([q.solid for q in shop.pieces]+bars+forks).WriteStep(str(OUT/'Envelope-only.step'))
    density=ms.STEEL[2]*1000
    weights=[[q.mass*density,*q.center] for q in bars]
    print('Skid nominal kg',sum(r[0] for r in weights),flush=True)
    # Nominal structural mass scope only. Omit loose conveyor, enclosure,
    # control gear, tooling, fluids and any unknown installed equipment.
    parts,_=ms.build(dict(ms.DESIGN,stock_bed='padT',fill='all'))
    rows=[(name,[q.mass*mat[2]*1000,*q.center]) for name,(solids,mat) in parts.items() for q in solids]
    with (OUT/'mass.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['Model','kg','X mm','Y mm','Z mm'])
        for name,row in rows:w.writerow([name,*row])
        for row in weights:w.writerow(['Skid',*row])
    a=np.array([r for _,r in rows]+weights)
    kg=a[:,0].sum()
    x,y,z=np.average(a[:,1:],axis=0,weights=a[:,0])
    print('Structural subset + skid kg and CG, distance from assumed face',kg,x,y,z,y-FACE)
    assert MOVING <= parts.keys()
    moving=sum(row[0] for name,row in rows if name in MOVING)
    forward_edge=min(q.bounding_box[0][1] for name in MOVING for q in parts[name][0])
    print('Y moving subset kg, forward edge at minimum Y',moving,forward_edge+Y_LIMITS[0])
    # Positions are comparisons only. No axis restraint or transport stop model.
    with (OUT/'sensitivity.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['Y axis mm','moving edge Y mm','moving edge to assumed face mm',
                    'front block to rail end mm','rear block to rail end mm',
                    'Hypothetical fixed extra kg','extra Y mm','total kg','load centre mm',
                    'front reaction N','rear reaction N','CG inside Y span'])
        for dy in (Y_LIMITS[0],-190,0,Y_LIMITS[1]):
            edge=forward_edge+dy
            front_gap=p.Y_BLOCKS[0]+dy-p.LY['L']/2-p.Y_ENDS[0]
            rear_gap=p.Y_ENDS[1]-p.Y_BLOCKS[1]-dy-p.LY['L']/2
            assert min(front_gap,rear_gap)>0 and edge>FACE
            for extra in (0,250,500,750):
                for pos in ([0] if not extra else [-300,200,800]):
                    cy=(kg*y+moving*dy+extra*pos)/(kg+extra)
                    rear=(kg+extra)*9.81*(cy-BEARERS[0])/(BEARERS[1]-BEARERS[0])
                    front=(kg+extra)*9.81-rear
                    assert abs(front*BEARERS[0]+rear*BEARERS[1]-(kg+extra)*9.81*cy)<1e-6
                    w.writerow([dy,edge,edge-FACE,front_gap,rear_gap,extra,pos,kg+extra,
                                cy-FACE,front,rear,BEARERS[0]<cy<BEARERS[1]])

if __name__=='__main__':study()
