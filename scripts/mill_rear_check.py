# SPDX-License-Identifier: MIT OR Apache-2.0
"""Index sweeps for the preferred magazine. Run after sim_rear_tools_test.js."""
from mill_rear import *
from math import radians

def polygon(s):
    x,y,u,v=point(s)
    return [(x+a*u-b*v,y+a*v+b*u) for a,b in outline]

def gap(a,b):
    """Maximum projected separation on either polygon's edge normals."""
    best=-math.inf
    for pts in (a,b):
        for j,(x,y) in enumerate(pts):
            nx,ny=pts[j-1][1]-y,x-pts[j-1][0]
            norm=hypot(nx,ny)
            pa=[nx*u+ny*v for u,v in a]
            pb=[nx*u+ny*v for u,v in b]
            best=max(best,(min(pb)-max(pa))/norm,(min(pa)-max(pb))/norm)
    return best

def verify():
    d=Path("build/rev7")
    tools=json.loads((d/"tool-check.json").read_text())["tools"]
    clearance=100
    pinerr=0
    profile=100
    wall=100
    for k in range(28*128):
        s=k*P/128
        x,y,u,v=point(s)
        clearance=min(clearance,gap(polygon(s),polygon(s+P)))
        for sign in [-1,1]:
            pin=(x-63.35*u-sign*pitch/2*v,y-63.35*v+sign*pitch/2*u)
            pinerr=max(pinerr,dist(pin,path(s+sign*pitch/2,R)))
        if y<740:wall=min(wall,250-abs(x)-40.04)
        # Face mill radial envelope vs the 14 vertical guide posts
        for i in range(14):
            a,b,h,l=point(total*i/14,92)
            r=max(0,abs((a-x)*h+(b-y)*l)-5)
            t=max(0,abs((a-x)*l-(b-y)*h)-9)
            profile=min(profile,hypot(r,t)-40.04)
    assert clearance>5 and pinerr<(6.1-5.08)/2 and profile>5
    rad=max(t['radius'] for t in tools if t)
    # Motion at the two shutters and indexed positions. The shoulder of
    # an empty pot remains above the cutter plane.
    gaps=dict(front_open=hypot(196,51)-152-rad,rear_open=hypot(180,94)-152-rad,
              parked_behind_gate=540-rad-493,runway=144-98-rad,
              magazine_posts=profile,brackets=clearance,guide_fit_radial=.51-pinerr)
    assert min(gaps.values())>0
    # Only the ideal straight and arc layout is checked. A supplier must
    # determine the required bearing and attachment fits and take-up.
    pocket=sum(a.mass for n,a in carrier())*7.85e-6
    chain=1.69*total/1000
    moving=26*4+28*pocket+chain
    case=dict(pocket_kg_equivalent=pocket,chain_kg=chain,moving_kg_screen=moving,
              drive_Nm_example=(.12*9.81+1)*moving*pitch/(2*1000*sin(pi/32)))
    data=dict(index_phases=3584,gaps_mm=gaps,radial_pin_error_mm=pinerr,example=case)
    print(data)
    (d/'magazine-check.json').write_text(json.dumps(data,indent=2))
if __name__=='__main__':verify()
