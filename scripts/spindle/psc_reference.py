# SPDX-License-Identifier: MIT OR Apache-2.0
"""Read local reference and in-house STEP in memory. No supplier exports, data dumps or geometry copies."""
from front_cad import *
from front_step import dest
import numpy as np
from pathlib import Path
from hashlib import sha256
src=Path(__file__).resolve().parents[2]/'docs/3107193.stp'
def sample(s,z):
    cut=s.CrossSection(Axes(Pnt(0,0,z),n=Vec(0,0,1),h=Vec(1,0,0)))
    points=[]
    for e in cut.edges:
        a,b=e.parameter_interval
        points.extend(tuple(e.Value(t))[:2] for t in np.linspace(a,b,6145))
    xy=np.array(points)
    return xy[np.linalg.norm(xy,axis=1)<13]
def compare(s,z,allowance=0.):
    # h(a) is the support function. The analytic parameter is the normal, not the polar point angle.
    a=np.arange(720)*pi/360
    xy=sample(s,z)
    normal=np.array([np.cos(a),np.sin(a)])
    h=np.hstack([np.max(xy@u,axis=0) for u in np.split(normal,24,axis=1)])
    err=h-(11-(z-2.5)/40-.7*np.cos(3*(a-pi/2))+allowance)
    w=h[:360]+h[360:]
    print('z, support +Y/-Y, least/greatest width, min/max normal error um',
          z,*np.round([h[180],h[540],w.min(),w.max(),err.min()*1000,err.max()*1000],5))
    return err
def run():
    for name,allowance in [('nose_PSC_OPEN',iso.clearance),('PSC_gauge_OPEN',0)]:
        q=o.OCCGeometry(str(dest/'parts'/(name+'.step'))).shape
        print('reimport',name)
        for z in (1.1,2.5,11.,14.7):
            delta=compare(q,z,allowance)
            assert max(abs(delta))<.001
    if not src.exists():
        print('external comparison skipped, local STEP absent')
        return
    ref=o.OCCGeometry(str(src)).shape
    print('local STEP sha256, solids, volume',sha256(src.read_bytes()).hexdigest(),len(ref.solids),ref.mass)
    ref=rot(ref,180)
    for z in (1.1,2.5,11.,14.7):
        compare(ref,z)
    for z in (6.1,12.2,13.5,14.25,14.75,15.3,18.9):
        xy=sample(ref,z)
        radius=np.linalg.norm(xy,axis=1)
        print('station, min radius',z,min(radius))
    q=ref.CrossSection(Axes(Pnt(0,0,-6),n=Vec(0,0,1),h=Vec(1,0,0)))
    print('opposed arm flat spacing at z=-6',2*min(np.linalg.norm(tuple(e.Value(sum(e.parameter_interval)/2))[:2]) for e in q.edges))
    # Derive a centred virtual Ø5 ball directly from each pair of straight flanks.
    # For r=m*z+c, centre distance from that line must equal the gauge radius.
    for angle in (45,135,225,315):
        profile=rot(ref,-angle).CrossSection(Axes(Pnt(0,0,0),n=Vec(0,1,0),h=Vec(1,0,0)))
        contacts=[]
        for e in profile.edges:
            a,b=e.parameter_interval
            x,z,_=e.Value(a)
            X,Z,_=e.Value(b)
            if min(x,X)<14 or max(abs(z+6),abs(Z+6))>3 or abs(x-X)<1:continue
            m=(X-x)/(Z-z)
            centre=x+m*(-6-z)+2.5*np.hypot(1,m)
            touchz=-6+m*2.5/np.hypot(1,m)
            assert min(z,Z)<touchz<max(z,Z)
            contacts.append(centre)
        assert len(contacts)==2
        print('arm azimuth, two fitted ball centre radii',angle,np.round(contacts,6))
    print('reference missing internal profile, interference volumes as supplied')
    for name,s in [('open jaw',gripper(p.open_angle,p.stroke,p.k.stop)[0]),('clamped jaw',segment()),
                   ('trial pin',drill((0,iso.pin_end,iso.pin_z),(0,22.8,iso.pin_z),iso.pin_radius)),
                   ('JS pin',drill((0,9.4,16.5),(0,11,16.5),1.0)),
                   ('seated cam',cam()),('receiver',shaft())]:
        print(name,(s*ref).mass,flush=True)
if __name__=='__main__':run()
