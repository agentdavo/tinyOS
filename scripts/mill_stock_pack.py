# SPDX-License-Identifier: MIT OR Apache-2.0
"""Numbered production-stock study. Run from root. Never submits an order."""
import csv
import math
from itertools import combinations
from pathlib import Path
import numpy as np
from netgen.occ import Compound
import mill_base_pack as pack
import mill_stock_bed as bed
import mill_plates as p
import mill_structure as ms
import mill_levelling as lev

OUT=Path('build/stock-bed')
CASE='padD'

def template(s,offset):
    s=s.replace('Low deck','Stock bed').replace('35 steel blanks','34 steel blanks').replace('101–135',f'{offset}–{offset+33}')
    s=s.replace("value='135'",f"value='{offset+4}';$('hide').checked=true")
    i=s.index('Centre sides')
    j=s.index('</p></section>',i)
    s=s[:i]+('Seat blanks start at 25.4 mm. Finish to 23 mm and drill after stabilising. Fit coolant hardware later.</p>'
             '<p>Six internal spreaders span the walls. Keep the Ø26 holes open during filling. '
             'Allow for measured plate thickness and weld shrinkage. Prototype only.')+s[j:]
    i=s.index('id===101?')
    j=s.index("'Three open",i)
    view=s[:i]+"""q.name==='Seat'?'Machine the opposite face. Stock 25.4 mm.':
    q.name==='Foot pad'?'19.05 mm internal doubler on 12.7 mm sole. Fit before closing walls.':
    q.name==='Seat rib'?'14.5 mm open notch. Check fit against the actual spine.':"""+s[j:]

    return view if offset==201 else view.replace('14.5 mm','20.85 mm').replace('Stock bed','Thick walls')

def verify(items):
    assert len(items)==34
    tunnel=p.box(-134,-315,-580,134,700,-424)
    points=sorted((x,y) for x,y,r in items[0].holes if r==13)
    assert len(points)==6
    for a,b in combinations(items,2):
        l,h=a.solid.bounding_box
        m,k=b.solid.bounding_box
        if any(min(v,w)-max(i,j)<.001 for i,v,j,w in zip(l,h,m,k)):continue
        assert (a.solid*b.solid).mass<.01,(a.name,b.name)
    for q in items:
        assert len(q.solid.solids)==1 and (q.solid*tunnel).mass<.01,q.name
        assert abs(q.solid.bounding_box[1].z-p.JOINT)<.001 if q.name=='Seat' else q.solid.bounding_box[1].z<p.JOINT-2
    for pt in points:
        bore=p.rod('z',pt,12.999,-601,-517.3)
        for q in items:assert (q.solid*bore).mass<.01,(pt,q.name)
        for z in (-599,-584):
            face=p.rod('z',pt,45,z,z+1)
            area=sum((q.solid*face).mass for q in items[:7])
            assert math.isclose(area,math.pi*(45**2-13**2),rel_tol=1e-6)
    return np.array(points)

def supports(points,case_name):
    weight,inertia=lev.structure(dict(ms.DESIGN,stock_bed=case_name))
    print('Structural kg',weight[0]/9.81)
    mid=points[:,1]==185
    k=ms.FOOT*(1-(13/45)**2)
    for case,factor,delta,acc in [('Level',1,0,0),('Centre low',1,-5,0),('Corners',0,0,0),('Y+',1,0,1),('Y-',1,0,-1)]:
        f=lev.reactions(points,weight-[0,0,inertia*acc],np.where(mid,k*factor,k),mid*delta)
        print(case, f.round(1),'N, peak nominal MPa',round(f.max()/(math.pi*(45**2-13**2)),3))
    # Simple strip bounds only. Net width deducts full bore. No credit for mineral.
    for name,layers in [('previous',[20]),('bare',[12.7]),('slip',[12.7,19.05]),('bonded',[31.75])]:
        I=(96-26)*sum(t**3 for t in layers)/12
        print(name,'um/kN strip',round(1e6*(144-12.7)**3/(48*210000*I),3))

def main(case_name=CASE):
    out,offset=(OUT,201) if case_name=='padD' else (Path('build/stock-thick'),501)
    shop=p.Shop(joints=True)
    bed.make(shop,case_name)
    items=shop.pieces
    points=verify(items)
    out.mkdir(exist_ok=True,parents=True)
    Compound([q.solid for q in items]).WriteStep(str(out/'Stock-bed.step'))
    pack.viewer(items,offset,out,lambda s:template(s,offset))
    with (out/'parts.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['ID','Name','X centre','Y centre','Z centre','Finished mm','DXF width','DXF height','Mark X','Mark Y','Digit height','Laser circles','Slots','Quote sheet','Quote mm'])
        for n,q in enumerate(items,offset):
            size=[round(max(z)-min(z),4) for z in zip(*q.flat)]
            stock=25.4 if q.name=='Seat' else round(q.t,3)
            sheet={12.7:210,15.875:9,19.05:10,25.4:236}[stock]
            w.writerow([n,q.name,*[round(x,2) for x in q.solid.center],round(q.t,3),*size,*pack.dxf(q,n,out),sheet,stock])
    print('Geometry passed, kg',sum(q.solid.mass for q in items)*7.85e-6)
    supports(points,case_name)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('layout',nargs='?',choices=['padD','padM'],default=CASE)
    main(parser.parse_args().layout)
