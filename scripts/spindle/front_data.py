# SPDX-License-Identifier: MIT OR Apache-2.0
"""3a. Length mm, load N, angle deg, pressure MPa. PSC shank data in psc_profile. Receiver fit OPEN."""
from math import radians, tan, hypot, sin, cos, atan, pi
import b_inputs as b
import inputs as d
import psc_float as k

def value(k,v,unit='mm',src='3a trial geometry, subject to validation',status='estimate'):
    return d.data('3a '+k,v,unit,src,status)

def iso(name,v):
    return value('ISO OPEN '+name,v,'mm','sim_tools.js L24-34,314-323, mill_spindle.py L162-186 or 3a receiver trial','open')

new,retained,lo,hi,cycles,rpm=value('spring, retirement, pull limits, life, speed',
    (4000,.90,10400,16000,200000,15000),'N fraction N N changes rpm','step 3a','requirement')
frictions=value('friction incl excursion',(.06,.08,.10,.14),'ratio','step 3a','requirement')
gauge,dm,e,tip=k.iso.gauge,k.iso.diameter,k.iso.e,k.iso.shank
entry,land,mouth=iso('receiver lead, land, mouth',(1.,18.4,25.2))
iso('permitted opening, torque, fatigue, surface, receiver fit and gauging',None)
J,px,pz,pr,pclear,half,plen=value('jaws, heel pivot x/z, pin radius, radial gap, half width, pin length',
                                (6,8.5,28,1.6,.012,2.7,7.86))
slope,intercept=value('jaw side cutting plane y = m(x-b)',(.575,1.58),'slope mm')
cam,rc,zc,band,rb=value('cam angle, pad r/z/axial width, blend R',(k.cone,*k.cam_center,2.4,.55),'deg mm')
alpha=radians(cam)
ht,hz=k.patch
H=k.beta
closure,zspring=value('return garter load per jaw and axial centre',(12,21.2),'N mm')
open_angle,stroke,empty=value('jaw swing, cam travel and empty stop',(4.5,k.travel,.8),'deg mm')
value('drawbar connection','M10x1 cosmetic','thread','Roehm 287-65 p28, interchange open','catalogue')
value('shaft cavity and retainer grooves',(28,39,42,73.32,75.32,92,94,15.5,.4))
value('bearing preload',('QBC B','DB A'),'class','step 3a','requirement')
value('material E nu density',(d.E,d.nu,d.rho),'MPa ratio t/mm3','phase 2 steel elasticity estimate')
value('Caldie Rc0.2 room 60 HRC',2350,'MPa','Uddeholm Caldie p4','catalogue')
value('Sleipner Rc0.2 room 60 HRC',2350,'MPa','Uddeholm Sleipner compressive table','catalogue')
value('alternating endurance, yield in tension, contact allowables',None,'MPa','material, process and holder qualification','open')
value('tool-by-tool approved speed',None,'rpm','balance, supplier and spin tests','open')
value('shaft groove mesh local OD and support interval',(66,36,47))
value('FE mesh sizes',(.45,.25,.14))
value('gripper load sharing sensitivity',1.25,'ratio')
def cone(z): return rc+(zc-z)*tan(alpha)


# Radial/axial meridian, positive orientation. The root blends are exact circular arcs in OCCT.
def path(groove=False):
    # triples are through-points for a circular arc, then its end. Each label describes incoming edge.
    def arc(cx,cy,r,a,b):
        return tuple((cx+r*cos(radians(t)),cy+r*sin(radians(t))) for t in ((a+b)/2,b))
    if groove:
        return [(14,36),(33,36),((33,47),'fix'),(14,47),(14,42),
                (15.1,42),arc(15.1,41.6,.4,90,0),(15.5,39.4),arc(15.1,39.4,.4,0,-90),
                ((14,39),'stop')]
    A,B=zc-band/2,zc+band/2
    x,z,r=k.jx,k.jz,k.lip
    neck=7.08
    # Load the central band with the estimated line contact width at the high-force corner.
    halfwidth=k.pressure(4253.0,.75,r,ht)[0]
    a,c=[(H+i*halfwidth/r)*180/pi for i in (-1,1)]
    return [(cone(A),A),(7.12,A),(x+r,13.99),(x+r,z),
            arc(x,z,r,0,a),(arc(x,z,r,a,c),'tool'),arc(x,z,r,c,90),
            (7.50,z+r),arc(7.50,z+r+.42,.42,-90,-180),(neck,19.55),
            arc(neck+rb,19.55,rb,180,90),(9.5,20.1),(9.5,20.58),(8.95,20.72),
            ((8.95,21.68),'return'),(9.5,21.82),(9.5,23),(11.35,24.9),(11.35,30.3),
            (10.7,31),(6.0,31),(5.55,30.55),(5.55,24),(3.65,17),(4.11,16),
            (cone(B),B),((cone(A),A),'cam')]

def spans(groove=False):
    profile=path(groove)
    last=profile[0]
    for item in profile[1:]+([profile[0]] if groove else []):
        lab='free'
        via=None
        if isinstance(item[1],str): item,lab=item
        if isinstance(item[0],tuple): via,item=item
        yield last,item,via,lab
        last=item

def forces(mu,spring,spin=0,centroid_z=19,mu_pin=None,mu_holder=None):
    # Project the balanced jaw forces onto the nominal solid for the structural submodels.
    data=(7.5,8.25,.75,13.5)
    if mu==.06 and spring==new:
        data=(7.475,8.225,.75,13.4)
    a=k.solve(data,mu,spring,spin,offset=-1.2 if mu==.06 else 0,
              pivot_mu=mu_pin,flank_mu=mu_holder)
    pull=a[0]/J
    az=a[9]/J
    ax=az/tan(alpha+atan(mu))
    m=mu if mu_holder is None else mu_holder
    radial=pull/tan(radians(a[1])-atan(m))
    return dict(cam=(ax,az),tool=(-radial,-pull),ret=(-closure,0),
                pin=(-(ax-radial-closure+spin),pull-az),pull=a[0])

teeth,ang,rt,rs,depth,lift,travel=value('teeth half angle pitch, shoe radius, depth, lift and yoke float',
      (48,30,35.75,28.5,1.2,1.8,.25),'count deg mm')
rin,rout=value('pressure annulus inner outer radius',(38.6,49))
pmax,pdesign=value('max and required working bound',(12,10),'MPa','user','requirement')
drag,returns,guide_loss=value('seal breakaway, return and guide drag',(1600,1200,400),'N')
mis,rock,radial,play,residual=value('misalignment, guided length, available radial float, guide total tangential play, residual amplitude',
      (5,9,20,20,1.5),'um mm um um um')
value('guide play, spring load, tooth stiffness, seal friction, equalisation limits certified',None,'various','bench','open')
value('load patch centroid error',.10)
value('jaw FE spin centroid and force',(23.58,51.6),'mm N','front_fem nominal','calculated')
value('pin lug half gap, pin support centre',(2.76,3.34))
value('gripper angular and side clearances, drive port',None,'mm','compliance and wear tests','open')
value('pressure decay example leakage and seconds to stop',(1,2),'mL/s s')
value('lock tooth contact pressure and galling limit',None,'MPa','steel supplier + bench','open')

frontkg=value('front cartridge insert',.262333,'kg','3a OCCT volumes incl cam x steel density','calculated')
value('front geometry dimensions and positions','front_cad.py functions, state positions in instances.csv','mm','OCCT design trial, all unqualified PSC dimensions OPEN')
value('modal screening model',(.7,.5,.8,9),'bearing and tool ratios, 1x margin factor, insert gyration radius mm')
value('spring fatigue and S-N curves including coatings',None,'MPa','supplier tests','open')
value('tool runout, required angular accuracy and allowed false brinelling exposure',None,'um deg cycles','owner + SKF','open')

recess=value('front group and nut shift for 3.0 mm housing seat',2.4)
split=value('circlip split chord at installation',9)
seat=46+recess
end=seat+58
value('circlip plier hole radius and coordinates',(.57,12.03,5.93))
value('nozzle outlet staged plus/minus one-sided direction',(.4,.72),'mm')
