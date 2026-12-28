# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC 32 calculation parameters only. No reproduced standard documents.
Individual values supplied by the owner. Feature assignments qualified by the review.
"""
from math import pi,cos,sin,tan,radians
source='ISO 26623-1:2020 size 32, owner supplied'
status='standard'
# External profile. The receiver itself awaits part 2.
diameter,e,gauge=22.,.7,2.5
shank=19.
end_tol=.10
flange=32.
arm_station=6.
ball_centre=(39.-5.)/2
flat=27.9/2
face_start=25.2
h1,r1=9.,4.
# Internal diameters. Radius variables below are calculated.
bore=15./2
bottom=16.5/2
bore_range=(bore-.05/2,bore+.1/2)
bottom_range=(bottom-.05/2,bottom+.05/2)
hollow=6.
hollow_limits=(hollow-.15,hollow+.15)
# Provisional fit and key choices outside the supplied data, status estimate.
clearance=.035
pin_end=9.4
pin_z=17.4
pin_radius=1.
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

# Owner's Detail V. Station dimension references front tangent of the gauge ball.
gauge_ball=1.5/2
station=13.5
groove_R=.75
groove_run=.30
entry_width=2.8
straight=2.
relief_start=3.6
cross,diam=8.,3.6
end_slot=3.35
def groove(B=bore,G=bottom,R=groove_R,L=station):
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
