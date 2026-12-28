# SPDX-License-Identifier: MIT OR Apache-2.0
"""Static clamp bench. Axial dimensions from face in mm. All interfaces are review targets."""
from c31_shape import *
import csv,front_step,front_check
import itertools
from collections import Counter
front_step.dest=out
face=20.4
cell=16.
base=face+cell
rearz=p.end+10
seat=rearz+6
springend=seat+p.b.pack
collar=springend+12
stand=318.
plate=20.
ram=stand+plate
pilot=30.2
pitch=45.5
def ties(s,z,u):
    return s-array(cyl(5.5,z-1,u+1,pitch),4)
@cache
def insert():
    # Separate gauging head to leave the annular cell in the sole axial reaction path.
    q=ring([(8,0),(29.7,0),(30,.3),(30,face),(11.6,face),(11.6,18.4),(8,18.4)])
    return q-cyl(12.6,-1,1)-lobe(.9,18.6,iso.clearance)-drill((0,iso.pin_end,iso.pin_z),(0,31,iso.pin_z),1)
@cache
def barrel():
    # Retain the original clip seats and groove fillet.
    q=shaft()*tube(13,28,base,rearz)
    return ties(q+tube(27.8,54,base,rearz),base,rearz)
def setup(released=False):
    u=5.5 if released else 0
    entries=[]
    def add(label,q,category='steel trial',qty=1):
        for i in range(qty):entries.append((label,category,rot(q,i*360/qty)))
    add('01 gauge head',insert())
    add('02 load cell',tube(15,30,face,base),'25 kN target envelope')
    add('03 dummy shaft',barrel())
    # Pilot with radial cable exit. A front keeper has no axial contact under load.
    guide=tube(pilot,36,-.5,base)+tube(20,36,-4,-.5)
    guide=guide-drill((0,29,28.4),(0,38,28.4),3)
    for i in range(4):
        a=radians(45+90*i)
        x,y=33*cos(a),33*sin(a)
        guide=guide-cyl(1.7,-5,base+1,x,y)-cyl(2.8,-5,0,x,y)
        entries[2]=(entries[2][0],entries[2][1],entries[2][2]-cyl(1.5,base-1,base+9,x,y))
        add('04a keeper screw',cyl(1.5,0,base+8,x,y)+cyl(2.65,-3,0,x,y),'M3 target')
    add('04 keeper',guide)
    add('05 front washer',ties(tube(7.2,54,rearz,seat),rearz,seat))
    add('06 stack guide',tube(15,19,seat,stand))
    add('07 primary discs',tube(7.1,14,seat,springend-u),'35 series x 3 parallel envelope')
    add('08 setting nut',tube(6,13,springend-u,collar-u),'M12 trial')
    add('09 end plate',ties(tube(8,54,stand,ram),stand,ram))
    add('10 tie stud',cyl(5,base-13,ram+13,pitch),'M10 target',4)
    for z in (base-9,ram):
        add('11 tie nut',tube(5,9,z,z+9).Move((pitch,0,0)),'M10 envelope',4)
    # Flanged release actuator and its rear plate bolt circle.
    cylinder=tube(7,34,ram,ram+10)+tube(7,26,ram+10,ram+65)
    for i in range(4):
        a=radians(45+90*i)
        x,y=30*cos(a),30*sin(a)
        cylinder=cylinder-cyl(2.25,ram-1,ram+11,x,y)
        idx=next(i for i,e in enumerate(entries) if e[0]=='09 end plate')
        entries[idx]=(entries[idx][0],entries[idx][1],entries[idx][2]-cyl(2,ram-13,ram+1,x,y))
        add('12a cylinder screw',cyl(2,ram-11,ram+10,x,y)+cyl(3.4,ram+10,ram+14,x,y),'M4 target')
    add('12 release',cylinder,'44/14 oil actuator envelope')
    add('13 pusher',cyl(7,collar+(1 if not released else -u),ram+20),'actuator rod envelope')
    # Longer threaded tail carries the primary spring collar. Keep the M10x1 front.
    add('14 draw rod',shift(ring([(5,82.5),(9.25,82.5),(9.25,87.2),(6.2,87.2),(6.2,98),(6,99),
              (6,collar),(1.5,collar),(1.5,94.5),(5,94.5)]),-u))
    for name,label,c,kind,q in assembly('released' if released else 'milling'):
        if name=='segment':
            if label.endswith('01'):add('15 jaw',shift(jaw().Rotate(pivot,4.5 if released else 0),.32 if released else 0),'grind to crown schedule',6)
        elif name in ('pivot_pin','carrier','cam_M10x1','front_snap','cartridge_spacer','disc_seat','reaction_pack',
                      'tie_nut','tie_stop','empty_stop','rear_snap','garter','orientation_pin_OPEN'):
            add('16 '+name,q,kind)
        elif c=='tool':add('17 C3 holder',q,'replace gauge proxy with verified real holder')
    return entries
def run():
    for i in [0,1]:
        entries=setup(i)
        tag='bench_open' if i else 'bench_clamp'
        with (out/(tag+'.csv')).open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['item','qty','specification','each gross cm3'])
            for name,count in Counter(e[0] for e in entries).items():
                q=next(q for lab,kind,q in entries if name==lab)
                w.writerow([name,count,next(k for lab,k,q in entries if lab==name),round(q.mass/1000,3)])
            for item in ('guard and captive tool cradle','pressure limiter, gauge and dump','cell conditioner and displacement probes','compression fixture and hard stroke stop'):
                w.writerow([item,1,'required before test, interface open',''])
        print('solids',tag,len(entries),flush=True)
        for (name,k,q),(label,j,b) in itertools.combinations(entries,2):
            if not front_check.overlap(front_check.bbox(q),front_check.bbox(b)):continue
            if name.startswith('16 ') and label.startswith('16 '):continue
            if name.startswith('15') and label.startswith(('15','16','17')):continue
            if label.startswith('17') and name.startswith('16'):continue
            front_check.test(name,label,q,b)
        print('additional interference checks',front_check.fail,flush=True)
        assert not front_check.fail
        assert all(len(q.solids)==len(q.shells)==1 for _,_,q in entries)
        labels=[str(i+1)+' '+name for i,(name,_,q) in enumerate(entries)]
        assert front_step.exchange(Compound([q for _,_,q in entries]),out/(tag+'.step'),labels)[-1]
        if not i:
            for name,k,q in entries:
                if name[:2] in ('01','03','04','05','06','08','09','14') and name[2]==' ':
                    assert front_step.exchange(q,out/(name.replace(' ','_')+'.step'),[name])[-1]
if __name__=='__main__':run()
