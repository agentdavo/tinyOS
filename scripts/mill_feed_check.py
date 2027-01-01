# SPDX-License-Identifier: MIT OR Apache-2.0
"""Reversible 1 kN thrust and motor peak screens, fit and expansion. See FEED.md."""
import json
import math
from pathlib import Path
import numpy as np
import mill_plates as p
import mill_nine as n
from mill_structure import DESIGN
from mill_y_end_check import clear


def joint(name,pattern,bolt,lever,axial=False,offset=0,torque=0,force=1000):
    # Force along local u, offset across v. Reaction normal to the face
    # changes sign on reversal. Use the worst unloading of each patch.
    arms=np.asarray(pattern,dtype=float)
    arms-=arms.mean(axis=0)
    count=len(arms)
    shear=np.zeros((count,2))
    if axial:
        opening=np.full(count,force/count)
    else:
        shear[:,0]=force/count
        shear+=force*offset*np.column_stack((-arms[:,1],arms[:,0]))/np.sum(arms**2)
        opening=np.maximum.reduce([abs(arms@np.linalg.solve(arms.T@arms,[force*lever,t]))
                                   for t in (-torque,torque)])
    area,nom={5:(14.2,6200),6:(20.1,9000),8:(36.6,17000),10:(58,27000)}[bolt]
    # Opposite 10 K bolt/grip differences. Fully restrained thermal stress
    # change bounds the additional bolt tension. Ignore interface compliance.
    thermal=area*210000*11.5e-6*10
    low=.8*.9*nom-thermal-opening
    high=1.2*nom+thermal+opening
    demanded=np.linalg.norm(shear,axis=1)/low
    return dict(name=name,bolt=bolt,target=nom,clampN=float(min(low)),
                proofFraction=float(max(high)/(830*area)),muRequired=float(max(demanded)))


def loads():
    rows=[]
    for peak in (False,True):
        # Peak estimates assume 90% efficiency and simultaneous max torque.
        T=4270 if peak else 0
        F=2*math.pi*T*.9/5 if peak else 1000
        Z=2*math.pi*4380*.9/5 if peak else 1000
        ear=n.carrier_bolts(DESIGN['carrier'])
        X=n.X_ANCHORS
        Y=[(y,x) for x,y in p.y_anchors(DESIGN)]
        batch=[joint("Y carrier",ear,10,51,offset=np.mean(ear,0)[1]-378,force=F),
                     joint("Y mount",Y,8,44,torque=T,force=F),
                     joint("X mount",X,8,33,torque=T,force=F),
                     joint("Y flange",range(6),8,0,True,force=F),
                     joint("X flange",n.DIK_ANGLES,6,0,True,force=F),
                     joint("XY cover",range(4),5,0,True,force=F),
                     joint("Z pack",range(3),6,0,True,force=Z)]
        rows.extend(batch)
        for row in batch:
            row['peak']=peak
            row['thrustN']=Z if row['name']=='Z pack' else F
            print(row['name'],round(row['thrustN']),'N',round(row['clampN']),'N min clamp',
                  round(row['proofFraction'],3),'proof',round(row['muRequired'],4),'friction')
            assert row['proofFraction']<1 and row['clampN']>0
            assert row['muRequired']<.15
    return rows


def expansion():
    out={}
    for axis,(a,b) in zip('xyz',[p.nine_thread(DESIGN),p.y_thread(DESIGN),p.Z_THREAD]):
        span=b+p.SEAT[axis]+p.FIXED[axis][1]/2-(a-12.5)
        delta=span*11.5e-6*20
        # 6002 occupies [a-17,a-8] in bore [a-24,a-7].
        assert delta<1
        out[axis]=dict(span=span,um20K=1000*delta,margin=1-delta)
    # Differential elongation of the two Y screws at front/centre/rear.
    # Free yaw before the guide/drive constraints react, no servo correction.
    for travel in (-200,0,240):
        length=p.y_thread(DESIGN)[1]+p.SEAT["y"]+p.FIXED["y"][1]/2-(231+travel)
        error=length*2*11.5e-6
        out[str(travel)]=dict(um2K=1000*error,urad=1e6*error/(2*p.Y_SCREW))
    return out


def fit():
    both=p.bought(DESIGN)
    shop=p.Shop(joints=True)
    n.bridge(shop,DESIGN)
    rear=[q for q in shop.pieces if q.name in ('Mount of the X motor','Cover of the X bearing','Fixed seat pad')]
    assert len(rear)==3
    # Sweep the catalogue inner-ring rib plus 1.5 mm radial clearance
    # across the seat shoulder, independent of the nominal shaft envelope.
    clear(p.rod("x",(204,546),17.25+1.5,151,162),rear[0].solid,"X inner ring")
    mount,cover,pad=[q.solid for q in rear]
    def shaft(radius):
        return p.rod('x',(204,546),radius,162,190)
    assert ((shaft(27.5)-shaft(26))-mount).mass<1e-4
    fixed=[q for q in both if q.name in ('Servo motor, X','Coupling, X','Locknut, X','Fixed bearing of the screw, X','Ballscrew, X')]
    assert len(fixed)==5
    for i,q in enumerate(rear+fixed):
        for other in (rear+fixed)[:i]:
            clear(q.solid,other.solid,(q.name,other.name))
    anchors=[q.solid for q in both if q.name=="Motor anchor, X"]
    assert len(anchors)==4
    for at,screw in zip(n.X_ANCHORS,anchors):
        tool=p.rod("y",at,7,50,174)
        for q in rear+fixed:
            clear(tool,q.solid,("driver before saddle",q.name))
            clear(screw,q.solid,("M8 x 80",q.name))
    # With the fixed support on the bench, the X nut screws have a clear
    # insertion path from +X. Check installed heads against the motor end.
    for screw in anchors:
        clear(p.box(-359,124,423,359,154,716),screw,"saddle to X anchor")
    clear(p.box(217,120,526,247,224,566),mount,"coupling access")
    # Conservative complete translations of the saddle, lower/upper X shoes
    # and new boss. The end positions bound the sweep along X.
    moving=[p.box(-359,124,423,359,154,716),p.box(-241,154,502,113,241,590),
            p.box(-309,154,502,89,237,518),p.box(-309,154,580,89,237,590),
            p.box(-217,154,502,165,168,590)]
    for z,y in n.X_SEATS:
        moving.append(p.box(-368,154,z-36,368,y-4.5,z+36))
    floating=[q for q in shop.pieces if q.name in ("Housing of the left X bearing","Floating seat pad")]
    assert len(floating)==2
    housing=next(q.solid for q in floating if q.name.startswith("Housing"))
    bearing,=[q.solid for q in both if q.name=="Floating bearing of the screw, X"]
    clear(housing,bearing,"X floating bore")
    h0,h1=housing.bounding_box
    b0,b1=bearing.bounding_box
    assert min(b0.x-h0.x,h1.x-b1.x)>0.999
    for shape in moving:
        for q in floating:
            clear(shape,q.solid,("floating X sweep",q.name))
        for q in rear+fixed:
            if q.name!='Ballscrew, X':
                clear(q.solid,shape,("X sweep",q.name))
    s=p.Shop(joints=True)
    p.carriage(s,DESIGN)
    n.saddle(s,True,DESIGN.get("dik"),DESIGN.get("access_boss"))
    parts=[q for q in both if q.name in ('Nut screw, X','Nut, X')]
    assert len(parts)==7
    nut=next(q.solid for q in parts if q.name=="Nut, X")
    left,right=nut.bounding_box
    # Full X travel. Bearing housing starts at 139 and the floating support follows the longer screw.
    start=p.nine_thread(DESIGN)[0]
    assert left.x-165-start>=7.99 and 139-(right.x+165)>=13.99
    assert all(q.solid.bounding_box[1].x<=right.x for q in parts)
    print("X thread reserve and mount gap",left.x-165-start,139-(right.x+165))
    for q in parts:
        for other in floating:
            clear(q.solid.Move((-165,0,0)),other.solid,("X left limit",other.name))
        if q.name=="Nut screw, X":
            ctr=q.solid.center
            tool=p.rod("x",(ctr.y,ctr.z),4,p.x_nut(DESIGN)+11.5,180)
            for other in s.pieces+[t for t in parts if t is not q]:
                clear(tool,other.solid,("X flange tool",other.name))
        for other in rear+fixed:
            if other.name!="Ballscrew, X":
                clear(q.solid.Move((165,0,0)),other.solid,("X nut at limit",other.name))
    for i,q in enumerate(parts):
        for other in s.pieces+parts[:i]:
            clear(q.solid,other.solid,(q.name,other.name))
    b=next(q.solid for q in both if q.name=='Fixed bearing of the screw, Z')
    cut=next(q.solid for q in s.pieces if q.name=='Head for the Z bearing')
    z0=p.Z_THREAD[1]+p.SEAT["z"]
    clear(p.rod("z",(0,p.Z_SCREW),14+1.5,986,z0),cut,"Z inner ring")
    for xy in p.z_anchors():
        clear(p.rod('z',xy,3,z0,z0+25),b,'Z bearing hole')
        clear(p.rod('z',xy,2.5,z0-12,z0),cut,'Z tap')
    print('X bearing, screw, motor, coupling, anchors, moving envelopes, nut and Z mounting pattern passed')


if __name__=='__main__':
    results=dict(joints=loads(),thermal=expansion())
    fit()
    Path("build").mkdir(exist_ok=True)
    Path("build/feed_checks.json").write_text(json.dumps(results,indent=2))
