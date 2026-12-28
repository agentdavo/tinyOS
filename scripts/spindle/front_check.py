# SPDX-License-Identifier: MIT OR Apache-2.0
"""Nominal common-volume, driver, movement and route checks. N mm. Symmetry reductions noted."""
from front_cad import *
import numpy as np
import itertools,sys
states=('milling','locked','released','empty')
tol=1e-5
fail=[]
def bbox(s):
    return np.array([list(a) for a in s.bounding_box])
def overlap(a,b):
    return np.all(np.minimum(a[1],b[1])-np.maximum(a[0],b[0])>1.5e-5)
def test(x,y,a,b):
    v=abs((a*b).mass)
    if v>tol:
        fail.append((x,y,v))
        print('CLASH',x,y,v,flush=True)
    return v

def check():
    checked=set()
    for state in states:
        parts=assembly(state)
        cells=[]
        for key,label,c,k,s in parts:
            assert len(s.solids)==len(s.shells)==1 and s.mass>0,(label,len(s.solids),s.mass)
            box=bbox(s)
            identity=(label,tuple(np.round(box.flatten(),5)),tuple(np.round(list(s.center),5)))
            cells.append((identity,s,box))
        count=0
        for (i,s,x),(j,t,y) in itertools.combinations(cells,2):
            if (i,j) in checked or not overlap(x,y):continue
            checked.add((i,j))
            count+=1
            test(state+' '+i[0],j[0],s,t)
        print(state,len(cells),'solids, new boolean pairs',count,'total',len(checked),'failures',len(fail),flush=True)

def motion():
    # A possible rigid motion. The actual jaw is spring-following. Test the moving interfaces
    # at intermediate points in both directions. An engaged tool leaves only after release.
    tests=0
    for travel in np.linspace(0,p.stroke,25):
        swing=np.interp(travel,[0,2.3,3.5,4.75,5.5],[0,1.15,2,4.50,4.50])
        t=max(0,travel-4.85)
        q=np.interp(swing,[0,2.5,3.5,4.50],[0,.11,.32,.32])
        jaw,camshape,pin,body=gripper(swing,travel,q)
        plug=shift(holder(True),-t)
        for label,other in [('cam',camshape),('tool',plug),('carrier',body),('adjacent',rot(jaw,60))]:
            test('s=%.3f'%travel,label,jaw,other)
            tests+=1
        test('eject',str(travel),plug,camshape)
        a=radians(swing)
        rr=p.px+.45*cos(a)+(21.2-p.pz)*sin(a)
        zz=q+p.pz-.45*sin(a)+(21.2-p.pz)*cos(a)
        test('return',str(travel),jaw,tube(rr+.09,rr+.69,zz-.33,zz+.33))
    for z in np.linspace(.65,21,23):
        plug=shift(holder(True),-z)
        test('withdrawal',str(z),plug,jaw)
        test('cam removal',str(z),plug,camshape)
        test('orientation',str(z),plug,drill((0,iso.pin_end,iso.pin_z),(0,22.8,iso.pin_z),iso.pin_radius))
    # All gripper projections forward of the shortest receiver relief must withdraw
    # through a physical 14.95 mm bore even when an unspecified holder is fitted.
    mask=tube(min(iso.bore_range),14,0,iso.shank+iso.end_tol)
    for key,q in [('folded',jaw),('button',camshape)]:
        test('minimum bore sweep',key,mask,q)
    for x in np.linspace(-p.stroke,p.empty,25):
        turn=np.interp(x,[-5.5,-4.75,-3.5,-2.3,0,.8],[4.5,4.5,2,1.15,0,-.50])
        j,c,*_=gripper(turn,-x,p.k.stop)
        test('overtravel',str(x),j,c)
    # One indexed tooth periodic cell. Translating apart can only increase a flank gap.
    for f in np.linspace(0,1,7):
        s=shift(shoe(),-f*p.travel)
        t=shift(piston(),f*p.lift)
        y=shift(cup(),-f*p.travel)
        test('float','ram',t,y)
        test('float','shoe',s,t)
        test('float','pin',t,cyl(2,20.25-f*p.travel,33.8-f*p.travel,44))
    print('slide 25, extraction 23, empty stop 25, piston 7 positions. failures',len(fail),flush=True)

def access():
    # Swept straight hex extension to socket mouth. Handle remains outside nose.
    a=assembly('milling')
    total=0
    for name,label,c,k,s in a:
        x,y,z=s.center
        if name.startswith('flange_M8'): driver=cyl(3,-35,36.01,x,y)
        elif name=='shoe_M4': driver=cyl(1.62,-30,19.42,x,y)
        elif name=='cap_M4': driver=cyl(1.62,p.end+7.79,150,x,y)
        elif name=='transfer_rear': driver=drill((0,-66.01,39.955),(0,-100,39.955),1.5)
        elif name=='dog_M6':
            sign=1 if x>0 else -1
            driver=drill((sign*73.19,0,39.7),(sign*110,0,39.7),1.7)
        else: continue
        total+=1
        for _,l,_,_,q in a:
            if l!=label and overlap(bbox(driver),bbox(q)):
                test(label+' access',l,driver,q)
    print('drivers',total,'failures',len(fail),flush=True)
    assert total==35
    for z in (p.seat+13.5,p.seat+43.5):
        for sign in (-1,1):
            line=drill((sign*53.1,0,z),(sign*42.5,0,z),.32)
            flow=drill((sign*42.5,0,z),(sign*38.25,0,z+sign*.68),.22)
            for fluid in (line,flow):
                test('oil feed','housing',fluid,shell())
                test('oil feed','spacer',fluid,shift(outer_spacer(),z))
    test('drain','housing',drill((0,-54,p.seat+28.5),(0,-42.5,p.seat+28.5),.5),shell())
    for t in (0,-.125,-.25):
        line=drill((0,-68,39.955),(0,-48.6,39.955),.24)
        test('hydraulic','cup',line,shift(cup(),t))
        test('hydraulic','flange',line,shell())
        for key,_,_,_,q in a:
            if key.startswith('transfer_'):test('hydraulic',key,line,q)
    print('4 oil-air paths, drain and moving transfer. failures',len(fail),flush=True)

if __name__=='__main__':
    for job in sys.argv[1:] or ['check','motion','access']: globals()[job]()
    print('common volume threshold mm3',tol,'failures',len(fail),flush=True)
    if fail: sys.exit(1)
