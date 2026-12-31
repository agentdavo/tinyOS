# SPDX-License-Identifier: MIT OR Apache-2.0
"""CAD-based mass budget and support reactions. No certified transport weights."""
import csv
import json
from pathlib import Path
from itertools import product
import numpy as np
from netgen.occ import Compound
import mill_structure as ms
import mill_plates as p
import mill_c_table
import mill_trunnion
import mill_rear
from mill_levelling import reactions
from mill_fork_bed import FEET, BEAR
from mill_conveyor_fit import check, overlaps

OUT=Path('build/inset')
DEST=Path('machines')
# kg per item. Replace purchasing allowances with scale data at acceptance.
RESERVE={'Brake and feedback reserve':0.,
         'Servo motor, Y':3.5,'Servo motor, X':3.5,
         'Servo motor, Z':2.3,'Brake of Z':1.,'Gear motor of the conveyor':6.,
         'Block, Z':1.,'Block, X':1.5,'Block, Y':1.5,**mill_c_table.MOTOR_KG,
         'Drive pack':5.,'Chain drive':5.}
# Unmodelled content only. No external coolant tank, pallet or stock.
EXTRA=[('Electrical gear and cooler',55,0,815,-165),
       ('Harnesses and hoses',18,0,290,350),('Pneumatic and hydraulic hardware',22,0,600,-80),
       ('Operator terminal and arm',15,0,-485,175),('Glazing and seals',14,0,-390,220),
       ('Missing hardware, plugs and weld metal',30,0,200,0),
       ('Drive brakes and auxiliaries',12,0,186,-245)]

def moving(q):
    if q.part in ('bridge','carriage','ram','spindle'):return True
    if q.part!='bought':return False
    return q.name.endswith((', X',', Z')) or q.name in ('Brake of Z','Nut, Y','Block, Y','Nut screw, Y')

def geometry(rows):
    base=[q for q in rows if q.part=='base']
    feet=[q for q in rows if q.part=='feet']
    assert len(base)==41 and len(feet)==18
    moving_parts,fixed=check(base)
    for i,a in enumerate(base):
        assert len(a.solid.solids)==1
        for b in base[:i]+fixed+feet:
            assert overlaps(a.solid,b.solid)<.01,(a.name,b.name)
    for s in [-1,1]:
        # 150 x 60 nominal blade, +/-10 in X throughout the approach.
        passage=p.box(s*250-85,-1790,-568.25,s*250+85,650,-490)
        for q in rows:
            assert overlaps(passage,q.solid)<.01,('fork path',q.name)
        for y in BEAR:
            land=p.box(s*250-75,y-60,-490,s*250+75,y+60,-489)
            assert abs(sum(overlaps(land,q.solid) for q in base)-18000)<.01
    from mill_fork_bed import feet as supports
    for h in (-4,0,4):
        stack=supports(h)
        for i,a in enumerate(stack):
            for b in stack[:i]+base+fixed+moving_parts:
                assert overlaps(a.solid,b.solid)<.01,(a.name,b.name,h)
        for x,y in FEET:
            seat=p.rod('z',(x,y),45,-600,-599)
            assert abs(sum(overlaps(seat,q.solid) for q in base)-np.pi*(45**2-13**2))<.01
            # Two thin spanners entering horizontally from the outboard side.
            for lo,hi in [(-656,-648),(-679-h,-667-h)]:
                reach=p.box(*[min(x,x*1.6),y-55,lo,max(x,x*1.6),y+55,hi])
                for q in rows:
                    if q.part!='feet':assert overlaps(reach,q.solid)<.01,('spanner',q.name)
    print('Plate, insertion, conveyor, foot fit and side access checks passed',flush=True)
    cad=DEST/'cad'
    for name,items in [('base',base),('levelling',feet),('conveyor',[q for q in rows if q.part in ('guides','conveyor')])]:
        output=cad/(name+'.step')
        Compound([q.solid for q in items]).WriteStep(str(output))
        output.write_bytes(b'\n'.join(s.rstrip() for s in output.read_bytes().splitlines()) + b'\n')
    (OUT/'production-plates.json').write_text(json.dumps([[q.name,ms.triangles(q.solid)] for q in base]))

def inventory(rows):
    for q in rows:
        xyz=list(q.solid.center)
        kg=q.kg()
        basis='steel volume' if q.kind!='bought' else 'steel envelope estimate'
        if q.name in RESERVE:kg,basis=RESERVE[q.name],'unit mass assumption'
        elif 'rubber' in q.name.lower() or q.part=='cabin seals':
            kg*=1.2/7.85
            basis='elastomer estimate'
        elif q.unit_mass is not None:
            basis='catalogue mass'
        elif q.density==2.7e-6:
            basis='aluminium volume'
        elif q.name=='Synchronous belt':
            kg*=1.4/7.85
            basis='belt estimate'
        elif q.name=='Pan supports':
            kg*=.45
            basis='hollow support allowance'
        yield [q.part,q.name,kg,*xyz,int(moving(q)),basis]
    bare=p.pieces(ms.DESIGN)
    fill=p.filling(ms.DESIGN,[p.welded(bare,g) for g in ('base','walls')])
    for q in fill:yield ['fill','Mineral fill',q.mass*2.35e-6,*q.center,0,'nominal 2350 kg/m3']
    for name,m,x,y,z in EXTRA:yield ['reserve',name,m,x,y,z,0,'additional allowance']
    yield ['tools','Magazine load',60,0,870,300,0,'assumed loaded magazine']

def total(data,park,omit):
    a=np.array([[m,x,y+move*park,z] for g,n,m,x,y,z,move,_ in data if g not in omit])
    return float(a[:,0].sum()),np.average(a[:,1:],axis=0,weights=a[:,0])

def analyse(data):
    ship={'feet','conveyor','tools'}
    summary={}
    for case,y,omit in [('installed',0,set()),('forward',-190,set()),('transport',-190,ship),('neutral',0,ship),('rear',240,ship)]:
        kg,cg=total(data,y,omit)
        summary[case]=dict(kg=round(kg,2),xyz=np.round(cg,2).tolist(),y=y)
        print(case,kg,cg,flush=True)
    kg,cg=total(data,-190,ship)
    summary['centre']=round(cg[1]+570,1)
    summary['shares']=[round(100*(.5+s*cg[0]/500),2) for s in (-1,1)]
    summary['rearGap']=round(BEAR[1]-30-cg[1],1)
    assert BEAR[0]<cg[1]<BEAR[1]-30 and abs(cg[0])<250
    results=[]
    for y,tool,spring in product((-200,0,240),(True,False),('six','corners','middle low')):
        m,c=total(data,y,set() if tool else {'tools'})
        k=ms.FOOT*(1-(13/45)**2)*np.ones(6)
        if spring=='corners':k[[1,4]]=0
        offsets=np.array([0,-10,0]*2) if spring=='middle low' else np.zeros(6)
        f=reactions(np.array(FEET),m*9.81*np.array([1,*c[:2]]),k,offsets)
        results.append([y,tool,spring,*np.round(f,1)])
    summary['maxN']=max(max(a[3:]) for a in results)
    with (DEST/'foot_loads.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['Y','Loaded','Supports',*[f'{x} {y} N' for x,y in FEET]])
        w.writerows(results)
    # Condense the rear package with the other upper components. Keep
    # every kg and its exact longitudinal moment. Symmetric half-model only.
    with (OUT/'production-mass.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['Model','kg','X mm','Y mm','Z mm'])
        for g,n,m,x,y,z,move,_ in data:
            if g in ship:continue
            group='base' if g in ('base','guides') or (g=='fill' and z<0) else 'table' if g in ('cradle','cstage','trunnion') else 'bridge'
            w.writerow([group,m,x,y-190*move,z])
    (OUT/'balance.json').write_text(json.dumps(summary,indent=2))

def run():
    OUT.mkdir(exist_ok=True,parents=True)
    rows=p.pieces(ms.DESIGN,joints=True)+p.bought(ms.DESIGN)+list(mill_trunnion.parts())+list(mill_rear.items())+list(ms.mill_spindle.pieces())
    data=list(inventory(rows))
    analyse(data)
    with (DEST/'mass_budget.csv').open('w',newline='',encoding='utf8') as f:
        w=csv.writer(f)
        w.writerow(['Group','Component','kg','X mm','Y mm','Z mm','Moves with Y','Basis'])
        for g,n,m,x,y,z,v,b in data:w.writerow([g,n,*np.round([m,x,y,z],6),v,b])
    geometry(rows)

if __name__=='__main__':run()
