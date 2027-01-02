# SPDX-License-Identifier: MIT OR Apache-2.0
"""3a OCCT front module, z from gauge face. Dimensions mm. Receiver OPEN. Shank inputs per psc_profile.
Geometry literals are design estimates. The design register lists the interfaces and stock sizes.
"""
import netgen.occ as o
from netgen.occ import Pnt,Vec,Axis,Axes,Box,Cylinder,Face,Wire,Segment,Compound
from math import cos,sin,radians,pi,tan,atan2,degrees
from functools import lru_cache
import front_data as p
import sys,psc_profile as iso
cache=lru_cache(None)
axis=Axis(Pnt(0,0,0),Vec(0,0,1))
pivot=Axis(Pnt(p.px,0,p.pz),Vec(0,1,0))

def rot(s,q):
    return s.Rotate(axis,q) if q else s
def shift(s,z):
    return s.Move((0,0,z)) if z else s
def cyl(r,a,b,x=0,y=0):
    return Cylinder(Pnt(x,y,a),Vec(0,0,1),r,b-a)
def tube(h,r,a,b):
    return cyl(r,a,b)-cyl(h,a-1,b+1)
def drill(a,b,r):
    v=Vec(*[y-x for x,y in zip(a,b)])
    return Cylinder(Pnt(*a),v,r,sum((y-x)**2 for x,y in zip(a,b))**.5)
def wire(points):
    return Wire([Segment(Pnt(*a),Pnt(*b)) for a,b in zip(points,points[1:]+points[:1])])
def polygon(pts,z,dz):
    return Face(wire([(x,y,z) for x,y in pts])).Extrude(Vec(0,0,dz))
def ring(profile):
    return o.Revolve(Face(wire([(x,0,z) for x,z in profile])),axis,360)
def profile(lines):
    def P(t): return Pnt(t[0],0,t[1])
    return Face(Wire([o.ArcOfCircle(P(a),P(v),P(b)) if v else Segment(P(a),P(b)) for a,b,v,_ in lines]))
def array(s,n,first=0):
    return Compound([rot(s,first+i*360/n) for i in range(n)])
def sector(r,a,b,angle=30):
    h=r*tan(radians(angle))
    return polygon([(0,0),(r,-h),(r,h)],a,b-a)
def split_ring(ri,ro,a,b):
    s=tube(ri,ro,a,b)-Box((0,-p.split/2,a-1),(ro+1,p.split/2,b+1))
    for sign in (-1,1):s=s-cyl(.57,a-1,b+1,12.03,sign*5.93)
    return s

@cache
def segment():
    # Ground circular cone and holder contact, relieved side planes, heel in a straight-sided pocket.
    s=o.Revolve(profile(p.spans()),axis,90).Rotate(axis,-45)
    c=p.intercept+p.k.width/2/p.slope
    side=polygon([(p.intercept,0),(c,-3.15),(13,-3.15),(13,3.15),(c,3.15)],8,26)
    s=s*side
    for sign in (-1,1):
        s=s-Box((-1,2.70 if sign>0 else -6,22),(15,6 if sign>0 else -2.70,32))
    return s-drill((p.px,-5,p.pz),(p.px,5,p.pz),p.pr+p.pclear)

@cache
def carrier():
    # Sector pin ends are mechanically trapped by adjoining sector cheeks.
    s=ring([(4.65,24.5),(13.93,24.5),(13.93,38.5),(7.05,38.5),(7.05,34.15),
            (9.7,34.15),(9.7,32),(4.65,32)])*sector(17,23,39,29.90)
    s=s-Box((4.1,-2.76,23),(p.px+(11.35-p.px)*cos(radians(p.open_angle))+2.30*sin(radians(p.open_angle)),2.76,31.75))
    return s-drill((p.px,-9,p.pz),(p.px,9,p.pz),p.pr)

@cache
def cam():
    a,b=p.zc-p.band/2,p.zc+p.band/2
    return ring([(1.4,10.85),(6.72,10.85),(6.72,11.47),(p.cone(12.4),12.4),
                 (p.cone(15.35),15.35),(2.75,16.2),(2.75,30),(4,32.5),(4,80),
                 (5,80),(5,94),(4.7,94.3),(1.4,94.3)])

lobe,blank=iso.external(sys.modules[__name__])

@cache
def holder(bound=False):
    # Functional gauge only. Internal contact mapping subject to confirmation.
    C,Z,end,z1,E=iso.groove()
    R=iso.groove_R
    B=iso.bore
    def lines(pts): return [(x,y,None,'') for x,y in zip(pts,pts[1:])]
    start=[(0,-16),(1.55,-16),(1.55,-1),(6,-1),(6,1),(6.15,1),(6.15,6),(B,6),
           (B,12.2),(iso.bottom,12.95),(iso.bottom,Z)]
    out=B+1.6*tan(pi/12)
    tail=[(E,z1),(B,15.3),(B,17),(out,18.6),(out+.4*tan(pi/6),19),(8.55,20),(0,20),start[0]]
    seat=(start[-1],tail[0],(C+R*cos(end/2),Z+R*sin(end/2)),'')
    hole=o.Revolve(profile(lines(start)+[seat]+lines(tail)),axis,360)
    if bound:
        # Conservative circular envelope for repeated bore and pin checks. Fill the cross drillings.
        return cyl(12,-15,19)-hole-cyl(iso.r1,iso.shank-iso.end_slot,20,0,iso.h1+iso.r1)
    return blank()-hole-drill((0,-14,iso.cross),(0,14,iso.cross),iso.diam/2)

@cache
def teeth_cut(reverse):
    # Matched planes. A 60 degree included tooth with 0.1 mm axial root relief each side.
    q=pi/(2*p.teeth)
    def layer(x):
        pts=[]
        for z,sign in ((28.8,-1),(28.8,1),(31,1),(31,-1)):
            wid=(x*sin(q)+(z-29.5)*tan(radians(p.ang)))/cos(q)
            pts.append((x,sign*wid,59-z if reverse else z))
        return wire(pts)
    wedge=o.ThruSections([layer(31),layer(39.3)])
    return array(wedge,p.teeth,180/p.teeth if reverse else 0)

@cache
def shaft():
    # One continuous shaft truncated at z114. Root R0.4 uses the same meridian as the FE submodel.
    g=list(p.spans(True))
    a=[(12.6,0),(22.65,0),(23,.35),(23,23.75),(23.25,24),(37.8,24),(38,24.2),
       (38,30.1),(33,30.1),(33,p.seat),(30,p.seat),(30,p.end),(28,p.end),(28,p.end+10),
       (14,p.end+10),(14,94),(15,94),(15,92),(14,92),
       (14,75.32),(15,75.32),(15,73.32),(14,73.32),(14,42)]
    # Receiver machined after revolve.
    a[0]=(8,0)
    end=[(14,39),(14,20.4),(8,20.4),a[0]]
    def lines(pts): return [(x,y,None,'') for x,y in zip(pts,pts[1:])]
    s=o.Revolve(profile(lines(a)+g[4:9]+lines(end)),axis,360)
    s=s-cyl(p.mouth/2,-1,p.entry)-lobe(.90,18.6,iso.clearance)-cyl(11.6,18.4,20.41)
    s=s-drill((0,iso.pin_end,iso.pin_z),(0,24,iso.pin_z),iso.pin_radius)
    return s-teeth_cut(False)

if __name__=='__main__':
    for fn in (segment,cam,carrier,holder,shaft):
        q=fn()
        print(fn.__name__,len(q.solids),q.mass,q.bounding_box,flush=True)

@cache
def piston():
    # Cup bore Ø98, stationary core Ø77.2. Loaded nonrotating seals in the two piston grooves.
    s=ring([(33.6,28.9),(48.74,28.9),(48.94,29.1),(48.94,34.6),(47.9,34.6),
            (47.9,36.3),(48.94,36.3),(48.94,37.45),(48.74,37.65),(p.rin+.26,37.65),
            (p.rin+.06,37.45),(p.rin+.06,36.3),(p.rin+1.1,36.3),(p.rin+1.1,34.6),(p.rin+.06,34.6),
            (p.rin+.06,31.50),(33.6,31.50)])
    s=s-teeth_cut(True)
    s=s-array(cyl(2.01,28,34,44),6)
    return s-array(cyl(2.7,28,30.9,44),6,30)

@cache
def shoe(bore_radius=24):
    # 12 M4 holes and 6 pressed guide pins, alternating return spring pockets.
    s=ring([(bore_radius,19.5),(55.6,19.5),(56,19.9),(56,28.5),(49.25,28.5),(49.25,24),
            (32,24),(bore_radius+1,24),(bore_radius,23.5)])
    s=s-array(cyl(2.2,19,29,52.5)+cyl(3.5,19,23.2,52.5),12,15)
    return s-array(cyl(2,20.25,25,44),6)-array(cyl(2.7,22.4,25,44),6,30)

@cache
def cup():
    s=ring([(49,28.5),(56,28.5),(56,35.75),(56.72,35.75),(56.72,44.8),(56.52,45),(33.6,45),(33.6,33.85),
            (p.rin,33.85),(p.rin,40.6),(49,40.6)])
    s=s-array(cyl(2,28,35.6,52.5),12,15)
    # Moving supply port and two rectangular-ended torque/retention slots.
    # Local sliding feed saddle only. No pressure gallery around the outside diameter.
    s=s-drill((0,-59,40.08),(0,-48,40.08),.4)
    s=s-array(Box((55.36,-2.01,37.70),(58,2.01,41.95)),2)
    return s

@cache
def shell():
    s=Box((-74,-66,36),(74,62,46))+cyl(53,46,p.end)
    s=s-cyl(56.74,35,45.4)-cyl(36.9,44,p.end+1)-cyl(42.5,p.seat,p.end+1)
    for x,y in p.d.screws:
        s=s-cyl(4.5,35,47,x,y)-cyl(6.5,35,40,x,y)
    # Two radial dog screws through flange, oil transfer slot spans the yoke float.
    s=s-array(drill((54,0,39.7),(76,0,39.7),3),2)
    s=s-drill((0,-68,39.955),(0,-55,39.955),2.5)-drill((0,-68,39.955),(0,-60.4,39.955),3)
    # Four separate oil-air feeds, an independent drain at the middle gap.
    for z in (p.seat+13.5,p.seat+43.5):
        s=s-array(drill((41,0,z),(54,0,z),.4),2)
    s=s-drill((0,-54,p.seat+28.5),(0,-41,p.seat+28.5),.65)
    return s-array(cyl(2,p.end-10,p.end+1,47.6),8,22.5)

@cache
def outer_spacer(drain=False):
    s=tube(38.4,42.5,-1,1)
    if drain:
        return s-drill((0,-43,0),(0,-38,0),.65)
    for direction in (-1,1):
        s=s-drill((direction*43,0,-direction*.08),(direction*38,0,direction*.72),.4)
    return s

@cache
def cap():
    return tube(37,53,p.end,p.end+8)-array(cyl(2.2,p.end-1,p.end+9,47.6)+cyl(3.6,p.end+3.8,p.end+9,47.6),8,22.5)

def screw(R,head,h,z,length,hexrad):
    # Thread represented by nominal major cylinder, hex socket by across-corners radius.
    pts=[(hexrad*cos(i*pi/3),hexrad*sin(i*pi/3)) for i in range(6)]
    return (cyl(R,z+h,z+h+length)+cyl(head,z,z+h))-polygon(pts,z-.1,h*.64+.1)

def gripper(swing,slide,q=0):
    jaw=segment().Rotate(pivot,swing)
    pin=drill((p.px,-p.plen/2,p.pz),(p.px,p.plen/2,p.pz),p.pr)
    return shift(jaw,q),shift(cam(),-slide),shift(pin,q),shift(carrier(),q)

# One primary definition per component. Part files are exported at the first installed position.
palette={'shaft':'879CB4','jaw':'E39244','draw':'C96C39','tool':'4B8D99','housing':'B9CAD5',
         'lock':'368E8D','piston':'C5A357','steel':'627588','bearing':'91ACCA','seal':'374965',
         'spring':'B97341','oil':'1470B3','carrier':'876480'}
def assembly(state):
    assert state in ('milling','locked','released','empty')
    on=state=='locked'
    slide,swing={'released':(p.stroke,p.open_angle),'empty':(-p.empty,-.50)}.get(state,(0,0))
    y=0 if on else -p.travel
    lift=0 if on else p.lift
    parts=[]
    def add(name,shape,colour,kind='steel trial',n=1,phase=0):
        for i in range(n):
            label=name+('_%02d'%(i+1) if n>1 else '')
            q=rot(shape,phase+i*360/n)
            col=palette[colour]
            q.name=label
            q.col=tuple(int(col[j:j+2],16)/255 for j in (0,2,4))
            parts.append((name,label,colour,kind,q))
    env='bought envelope'
    add('nose_PSC_OPEN',shaft(),'shaft')
    add('orientation_pin_OPEN',drill((0,iso.pin_end,iso.pin_z),(0,22.8,iso.pin_z),iso.pin_radius),'steel',env)
    if state!='empty': add('PSC_gauge_OPEN',shift(holder(),-.65 if state=='released' else 0),'tool','test envelope')
    offset=p.k.stop if state in ("released","empty") else 0
    j,c,pin,body=gripper(swing,slide,offset)
    add('segment',j,'jaw','Caldie trial',6)
    add('pivot_pin',pin,'steel',env,6)
    add('carrier',body,'carrier','tool steel trial',6)
    add('cam_M10x1',c,'draw')
    add('rod_M10x1',shift(ring([(5,82.5),(9.25,82.5),(9.25,87.2),(6.2,87.2),(6.2,98),
                         (4.2,99),(4.2,p.end+10),(1.5,p.end+10),(1.5,94.5),(5,94.5)]),-slide),'draw')
    add('front_snap',split_ring(12,15.05,39,42),'steel',env)
    add('cartridge_spacer',shift(ring([(5.15,32.15),(9.58,32.15),(9.58,34.15),(6.82,34.15),
                                   (6.82,72.8),(5.15,72.8)]),offset),'carrier')
    add('disc_seat',tube(7,13.9,42,44),'steel')
    add('reaction_pack',tube(7.1,13.7,44,44+p.k.pack+offset),'spring','trial spring envelope')
    tie=tube(6.82,13.9,44+p.k.pack,73)-array(cyl(1.15,70.6,74,10),4)
    add('tie_nut',shift(tie,offset),'carrier')
    add('tie_stop',split_ring(12.2,14.92,73.32,75.32),'steel',env)
    add('empty_stop',tube(6.5,13.9,88,92),'steel')
    add('rear_snap',split_ring(12.2,14.92,92,94),'steel',env)
    # Garter at its tilted section follows the outer seat radius.
    q=radians(swing)
    rr=p.px+(.45*cos(q))+(21.2-p.pz)*sin(q)
    zz=offset+p.pz-.45*sin(q)+(21.2-p.pz)*cos(q)
    add('garter',tube(rr+.09,rr+.69,zz-.33,zz+.33),'spring',env)
    add('shoe',shift(shoe(),y),'lock')
    add('pressure_cup',shift(cup(),y),'lock')
    add('tooth_piston',shift(piston(),lift),'piston')
    # Bought spring-loaded local saddle, contoured against cup. Gland wrench fits from -Y.
    oil=drill((0,-68,39.955),(0,-55,39.955),.65)
    saddle=drill((0,-60.4,39.955),(0,-55,39.955),2.5)-cyl(56.72,36,44)-oil
    gland=drill((0,-66,39.955),(0,-60.4,39.955),3)-oil
    hexagon=[(1.77*cos(i*pi/3),1.77*sin(i*pi/3)) for i in range(6)]
    hx=polygon(hexagon,0,2.5).Rotate(Axis(Pnt(0,0,0),Vec(1,0,0)),-90).Move((0,-66.1,39.955))
    add('transfer_front',saddle,'seal',env)
    add('transfer_rear',gland-hx,'steel','M6 gland envelope')
    add('outer_seal',tube(47.9,49,34.67+lift,36.23+lift),'seal',env)
    add('inner_seal',tube(p.rin,p.rin+1.1,34.67+lift,36.23+lift),'seal',env)
    add('drive_pin',cyl(2,20.25+y,33.8+y,44),'steel',env,6)
    add('return_spring',tube(1.65,2.55,22.4+y,30.9+lift).Move((44,0,0)),'spring',env,6,30)
    add('shoe_M4',screw(2,3.25,3.55,19.65+y,12,1.7).Move((52.5,0,0)),'steel',env,12,15)
    add('front_housing',shell(),'housing')
    dog=(screw(3,3,3,0,13.35,1.75)+cyl(2,16.35,17.7)).Rotate(Axis(Pnt(0,0,0),Vec(0,1,0)),-90)
    add('dog_M6',dog.Move((73.2,0,39.7)),'steel',env,2)
    for i,(x,v) in enumerate(p.d.screws):
        add('flange_M8_'+str(i+1),screw(4,6.35,4,36,26,2.85).Move((x,v,0)),'steel',env)
    for i in range(4):
        z=p.seat+15*i
        add('SKF_71912_QBC_B_'+str(i+1),tube(30,42.5,z,z+13),'bearing',env)
        if i==3: break
        add('inner_spacer_'+str(i+1),tube(30,33,z+13,z+15),'steel')
        add('oil_spacer_'+str(i+1),shift(outer_spacer(i==1),z+14),'steel')
    nut=tube(28,36,p.end,p.end+9)-array(cyl(1.6,p.end+5,p.end+10,32),6)
    add('nut_M56x1_5',nut,'steel')
    add('rear_cap',cap(),'housing')
    bolt=screw(2,3.45,4,0,12,1.72).Rotate(Axis(Pnt(0,0,0),Vec(1,0,0)),180)
    add('cap_M4',bolt.Move((47.6,0,p.end+7.8)),'steel',env,8,22.5)
    return parts
