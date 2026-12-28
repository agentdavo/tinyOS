# SPDX-License-Identifier: MIT OR Apache-2.0
"""Owner-supplied PSC40 working geometry. Fits/clearances are estimates."""
from math import pi,cos,sin,tan,radians
diameter,e,gauge=28.,.9,2.5
shank,flange,arm_station=24.,40.,6.
ball_centre,flat,h1,r1=(46.-5.)/2,34.9/2,11.,4.
bore,bottom=9.,10.
def xy(g,z,allowance=0):
    # Index the supplied curve with a rigid quarter turn. The front of the tool points to -z.
    a=diameter/2-(z-gauge)/40+allowance
    X=a*cos(g)-2*e*cos(2*g)+e*cos(4*g)
    Y=a*sin(g)+2*e*sin(2*g)+e*sin(4*g)
    return -Y,X

def external(o):
    """OCCT interface to the assembly helpers. Four separate gripper tracks, gauge-pin tangent."""
    W=o.Wire
    def lobe(a,b,allowance):
        def section(z):
            pts=[o.Pnt(*xy(i*pi/60,z,allowance),z) for i in range(120)]
            return W([o.o.SplineInterpolation(pts,periodic=True)])
        return o.o.ThruSections([section(a),section(b)])
    def blank():
        R=flange/2
        part=o.ring([(0,-15),(R-.3,-15),(R,-14.7),(R,-.3),(R-.3,0),(0,0)])
        apex=ball_centre-2.5/sin(pi/6)
        v=(flat-apex)*tan(pi/6)
        w=(R+2-apex)*tan(pi/6)
        profile=[(flat,-arm_station-v),(R+2,-arm_station-w),(R+2,-arm_station+w),(flat,-arm_station+v)]
        cut=o.Face(o.wire([(x,-18,z) for x,z in profile])).Extrude(o.Vec(0,36,0))
        part=part-o.array(cut,4,45)
        return (part+lobe(0,shank,0))-o.cyl(r1,shank-end_slot,shank+.5,0,h1+r1)
    return lobe,blank

gauge_ball,station,groove_R,groove_run=1.,17.5,1.,.4
end_slot=4.
def groove(B=bore,G=bottom,R=groove_R,L=station,groove_run=.4):
    # The 30 deg run meets the curved seat at E. The gauge touches the floor and
    # that break when its radius exceeds the meridian radius, not the arc centre.
    from math import sqrt,acos
    C=G-R
    E=B+groove_run*tan(pi/6)
    for _ in range(12):
        E=B+tan(pi/6)*(groove_run+gauge_ball-sqrt(gauge_ball**2-(E-G+gauge_ball)**2))
    end=acos((E-C)/R)
    ball=L+gauge_ball
    tip=ball+sqrt(gauge_ball**2-(E-G+gauge_ball)**2)
    centre=tip-R*sin(end)
    return C,centre,end,tip,E


