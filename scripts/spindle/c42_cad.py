# SPDX-License-Identifier: MIT OR Apache-2.0
"""Design study. Not released for manufacture. All dimensions mm, estimates."""
from c42_shape import *
from c4_cad import slider,cage,gauge
import numpy as np
station=14.5
tip=12.12
stroke=tip-8.35
length=210000*pi*1.3**2/6500
endtie=60+length
head=[(7.8,tip),(7.8,12.74),(4.1+1.22*slope,13.28),(4.1-1.16*slope,15.66),(2.385,17.08),(2.385,37),(4.2,42),(4.2,291)]
@cache
def rod():
    return ring([(1.05,tip)]+head+[(1.05,291)])
def poses(s):
    u=-.56*min(1.,s/.50)
    off=min(0.,u+1900/6500+.06)
    return follower(s,off),float(off),float(u)
def follower(s,off):
    # First contact with rod on release. The inward garter follows the cone,
    # relief ramp and cylindrical folding stop with the machine stationary.
    rr=np.array([4.1+.4*slope,4.1-.4*slope,3.89,3.89])
    zz=np.array([14.1,14.9,16.36,24.])
    lo,hi=0.,6.
    for _ in range(35):
        ang=(lo+hi)/2;th=radians(ang)
        x=px+(rr-px)*cos(th)+(zz-pz)*sin(th)
        z=pz+off-(rr-px)*sin(th)+(zz-pz)*cos(th)+s
        # Include both ramp corners between the moving vertices.
        gap=min(np.min(x-np.interp(z,*np.array(head).T[::-1])),
                *(np.interp(v,z,x)-r for r,v in head[3:5] if z.min()<v<z.max()),1.)
        if gap<0:hi=ang
        else:lo=ang
    if s==0 and off==0:ang=0
    return float(ang)
states={'clamped':0.,'half':stroke/2,'released':stroke,'empty':stroke}
def assembly4(state):
    travel=states[state]
    swing,offset,stop=poses(travel)
    parts=[]
    def add(name,q,c,k='estimate',n=1):
        for i in range(n):
            label=name+('_%02d'%(i+1) if n>1 else '')
            part=rot(q,360*i/n)
            assert len(part.solids)==1 and part.mass>0,(name,part.mass,len(part.solids))
            parts.append((name,label,c,k,part))
    env='estimate envelope, selection open'
    if state!='empty':
        add('PSC40_gauge',shift(gauge(),-max(0.,travel-tip+9)),'tool','standard inputs, nominal test gauge')
    add('jaw_blank',shift(jaw(station,.83).Rotate(pivot4,swing),offset),'jaw','estimate before crown grind',6)
    add('coolant_tube',shift(tube(.48,.8,tip-.25,291),-travel),'oil',env)
    add('cam_rod',shift(rod(),-travel),'draw')
    add('heel',shift(slider(),offset),'steel','estimate',6)
    add('pin',drill((px,-4.5,pz+offset),(px,4.5,pz+offset),1.9),'draw',env,6)
    tail=max(stop,offset-1900/6500)
    add('tie',cyl(1.30,60+offset,endtie+5+tail,px)+cyl(2.33,endtie+5+tail,endtie+6.95+tail,px)+cyl(2.15,endtie+offset-1900/6500-1.50,endtie+offset-1900/6500-.06,px),'carrier','estimate',6)
    add('guide_cage',cage(),'carrier')
    for i in range(1,5):
        z=60+length*i/5
        add('steady_'+str(i),tube(8.35,15.95,z-2,z+2)-array(cyl(1.325,z-3,z+3,px),6),'steel')
    angle=radians(swing)
    rg=px+(10.7-px)*cos(angle)-8.6*sin(angle)
    zg=pz-(10.7-px)*sin(angle)-8.6*cos(angle)+offset
    add('garter',tube(rg+.09,rg+.65,zg-.26,zg+.26),'spring',env)
    z=endtie-134
    yoke=ring([(5,134),(15.75,134),(15.75,139),(7,139),(7,174),(5,174)])-array(cyl(1.36,133,140,px),6)
    add('common_yoke',shift(yoke,z+stop),'carrier')
    add('yoke_stop',shift(tube(7.2,15.9,139.32,141)-array(cyl(2.55,139,141.1,px),6),z),'steel')
    add('seat',shift(tube(7.25,15.9,144,147),z),'steel')
    add('common_pack',shift(tube(7.3,15.6,147,170+stop),z),'spring',env)
    add('pack_nut',shift(tube(7,15.8,170+stop,174+stop),z),'steel',env)
    add('draw_pack',tube(4.4,13,276,286-travel),'spring',env)
    add('draw_nut',tube(4.2,13,286-travel,291-travel),'carrier',env)
    add('yoke_release_sleeve',shift(tube(13.3,15.45,z+174,294),stop),'steel',env)
    return parts
def check():
    import front_check as ck
    ck.assembly=assembly4;ck.states=states
    ck.check()
if __name__=='__main__':check()








