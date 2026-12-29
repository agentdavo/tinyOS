#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Screen moving heads against the existing 42 mm FE result, at the spindle face.

Fixed outside compliance, component energy ratios for the ram and Z guides.
Guide mass from THK 362E. No tool, speed or installed joint corrections.
"""
from itertools import product
from pathlib import Path
import json
import math
import csv
import numpy as np

import mill_plates as p
import mill_structure as ms


ROOT = Path(__file__).resolve().parents[1]
BASE = ms.BASELINE
SPINDLE = 86.35827412
STEEL = p.STEEL
TRIAL = dict(BASE, z25=True, guide='SPS25LR', upper=785., ramw=82., front_extent=102.,
             ram=10., back=16., nose_plate=30., motor_seat=15., simple_legs=True)
CLEAR = ms.DESIGN


def cases():
    for layout in ('stock', 'long_z', 'z25'):
        # Block positions must retain the entire -44..326 stroke.
        upper = {'stock': [734], 'long_z': [776, 820], 'z25': [772, 785]}[layout]
        widths = [82] if layout == 'z25' else [74, 78, 82]
        for z, w, f, t, back in product(upper, widths, range(78,111,8), [8,10,12], [16,18,20]):
            yield dict(BASE, long_z=layout=='long_z', z25=layout=='z25',
                       upper=z, guide='SPS25LR' if layout=='z25' else 'SPS20LR',
                       ramw=w, front_extent=f, ram=t, back=back, nose_plate=30,
                       motor_seat=15, simple_legs=True)


def weights(d):
    """Box and diaphragms less circular cuts, catalogue rails, blocks and solid spacers."""
    b, _, _, ends, top = p.z_layout(d)
    w, t, back, f = 2*d['ramw'], d['ram'], d['back'], d.get('front_extent',66.)
    a, h = w-2*t, f+62-t-back
    r = p.CARTRIDGE
    def cap(x):
        return r*r*math.acos(x/r) - x*math.sqrt(r*r-x*x) if x < r else 0.
    cut = cap(62-back)
    nose = (a*h - math.pi*r*r + cut + cap(f-t))*(d.get('nose_plate',40)+2*d.get('motor_seat',25))
    head = (a*h-math.pi*30**2)*t
    shell = (w*(f+62)-a*h)*(top-166)-cut*(465-166)-32*2*(top-700)
    shell -= max(0, t-f+53.5)*30*(465-166)
    blocks, rails = (1.5,4.1) if b is p.LY else (1.,3.4)
    ram = STEEL*(shell+nose+head)+2*rails*(ends[1]-ends[0])/1000
    saddle = 4*(blocks + b['W']*b['L1']*(124-62-b['M'])*STEEL)
    return ram, ram+saddle


def section(d):
    """Thin closed cell torsion and exact rectangular shell inertias (unbored)."""
    w, t, b, f = 2*d['ramw'], d['ram'], d['back'], d.get('front_extent',66.)
    h, a, c = f+62, w-2*t, f+62-t-b
    area = w*h-a*c
    offset = (t-b)/2
    cy = (62-f)/2-a*c*offset/area
    ix = (w*h**3-a*c**3)/12 - a*c*offset**2*w*h/area
    iy = (h*w**3-c*a**3)/12
    mid = h-(b+t)/2
    j = 4*((w-t)*mid)**2 / ((w-t)*(1/b+1/t)+2*mid/t)
    return iy, ix, w*(t+b), 2*t*c, cy, j


def energies(d):
    """Unit loads. Distribute each row's springs over its active length.

    Sixteen strips on each of two bearing rows per rail. The rigid rail's
    displacement is affine in Z. Force and moment equilibrium give the strip
    forces. Integrate bending and shear of that statically loaded beam, using
    the same approximation for reference and variants.
    """
    b, x, centers, ends, top = p.z_layout(d)
    assert centers[0]-b['L']/2 >= ends[0]+326 and centers[1]+b['L']/2 <= ends[1]-44
    assert centers[1]-centers[0] > b['L'] and top+326 < p.cabin(d)['top']-2
    n = 16
    pts = [z-120+b['L1']*((i+.5)/n-.5) for z in centers for i in range(n)]
    mean = sum(pts)/len(pts)
    ss = sum((v-mean)**2 for v in pts)
    loads = [1/len(pts)-mean*(v-mean)/ss for v in pts]
    assert abs(sum(loads)-1)<1e-9 and abs(sum(v*r for v,r in zip(pts,loads)))<1e-9
    normal, side = ms.GUIDES[d['guide']][2]
    g = n*sum(r*r for r in loads)/2
    y = 62+b['M1']
    guides = (g/side+(y/x)**2/(4*normal), g/normal)
    iy, ix, ax, ay, cy, j = section(d)
    E, nu = ms.STEEL[:2]
    G = E/(2*(1+nu))
    flex = shear = twist = 0.
    a, moment, force = 46., 46., 1.
    for i,(z,r) in enumerate(zip(pts,loads)):
        L = z-a
        end = moment+L*force
        flex += L*(moment**2+moment*end+end**2)/3
        shear += L*force**2
        # The guide normals balance the eccentric side load by a couple
        # shared equally across the rail contacts.
        twist += L*(cy*force+y*((1-force)-i/len(pts)))**2
        a, moment, force = z, end, force-r
    assert abs(moment)<1e-8 and abs(force)<1e-8
    ram = (flex/(E*iy)+shear/(G*ax)+twist/(G*j), flex/(E*ix)+shear/(G*ay))
    return ram, guides


def reference():
    return json.loads(Path(__file__).with_name('mill_baseline.json').read_text(encoding='utf8'))


def coupled(d, n=16, support=1.):
    """Timoshenko elements with free rail curvature and torsion on guide springs.

    Solve both the support reactions and the elastic beam. Order of each
    node's variables is transverse displacement, bending slope and twist.
    """
    b, x, centers, _, _ = p.z_layout(d)
    points = [166.] + [z+b['L1']*((i+.5)/n-.5) for z in centers for i in range(n)]
    normal, side = ms.GUIDES[d['guide']][2]
    iy, ix, ax, ay, cy, j = section(d)
    E, nu = ms.STEEL[:2]
    G = E/(2*(1+nu))
    result = []
    for i,(inertia,shear,k) in enumerate([(iy,ax,side),(ix,ay,normal)]):
        K = np.zeros((len(points)*3,)*2)
        for row,(a,z) in enumerate(zip(points,points[1:])):
            L = z-a
            at = slice(row*3,row*3+6)
            rot = [0,-1,0,0,1,0]
            twist = [0,0,-1,0,0,1]
            chord = [-1,-L/2,0,1,-L/2,0]
            K[at,at] += (E*inertia*np.outer(rot,rot) + G*j*np.outer(twist,twist))/L
            K[at,at] += np.outer(chord,chord)/(L/(G*shear)+L**3/(12*E*inertia))
        S = np.zeros_like(K)
        direction = [1,0,cy-62-b['M1'] if i==0 else 0]
        pad = k*np.outer(direction,direction)+np.diag([0,0,normal*x*x])
        for r in range(3,len(K),3):
            S[r:r+3,r:r+3] = 2000*support*pad/n
        f = np.zeros(len(K))
        f[:3] = [1,-46,cy if i==0 else 0]
        u = np.linalg.solve(K+S,f)
        work = u@f
        np.testing.assert_allclose(u@(K+S)@u,work,rtol=2e-5)
        result.append([1000*(u@K@u), 1000*(u@S@u)])
    return np.array(result).T


def check(d, support=1.):
    ref = reference()
    base = coupled(BASE)
    test = coupled(d,support=support)
    fine = coupled(d,32,support)
    np.testing.assert_allclose(test.sum(axis=0),fine.sum(axis=0),rtol=.003)
    c = np.array([1/ref['stiffness'][k]+1/SPINDLE for k in 'xy'])
    # Substitution of the change in compliance gives an alternative to
    # scaling each strain energy share independently.
    print('Coupled, absolute change',1/(c+(test-base).sum(axis=0)))
    print('Coupled, energy ratios',screen(d,ref,base,test))


def rail_checks():
    # Standard dimensions from the supplied SPS-LR tables. QZUU per THK
    # 362E table 6. Use L for clearance, not the loaded steel length L1.
    b, _, zc, ends, _ = p.z_layout(TRIAL)
    for name, rail, positions, travel in (
        ('X reference',(-360,360),(-112,112),(-165,165)),
        ('X long',(-380,380),(-112,112),(-165,165)),
        ('Y',p.Y_ENDS,p.Y_BLOCKS,(-200,240)),
        ('Z',ends,zc,(-326,44))):  # Z rail moves, blocks fixed
        length = rail[1]-rail[0]
        count = 1 + (length-2*b['G'])/b['F']
        assert count.is_integer()
        for option, L in (('standard',b['L']), ('QZUU',202.1)):
            margins = (positions[0]+travel[0]-L/2-rail[0],
                       rail[1]-positions[1]-travel[1]-L/2,
                       positions[1]-positions[0]-L)
            if name!='X reference' and option=='standard':
                assert min(margins)>0
            print(name,option,int(count),'holes, end margins and gap mm',*(round(t,2) for t in margins))


def screen(d, ref, origin, now=None):
    k = []
    if now is None:
        now = energies(d)
    for i,axis in enumerate('xy'):
        share = ref['share'][axis]
        factor = 1 + sum(share[name]*(now[j][i]/origin[j][i]-1)
                         for j,name in enumerate(('ram','Z guides, screw')))
        k.append(1/(factor/ref['stiffness'][axis]+1/SPINDLE))
    return k


def run():
    rail_checks()
    ref, origin = reference(), energies(BASE)
    ram, moving = weights(BASE)
    print('Base kg ram + rails, incl blocks and spacers',ram,moving)
    print('Frame target',1/(.05-1/SPINDLE))
    for axis in 'xy':
        q = ref['share'][axis]
        c = 1/ref['stiffness'][axis]
        print(axis, 'fraction of ram + Z compliance to eliminate',
              (c+1/SPINDLE-.05)/(c*(q['ram']+q['Z guides, screw'])))
    trials = []
    for d in cases():
        a, b = weights(d)
        kx, ky = screen(d,ref,origin)
        trials.append((min(kx,ky), kx,ky,a-ram,b-moving,d))
    print(len(trials),'variants')
    out = ROOT/'build'/'head_study'
    out.mkdir(parents=True,exist_ok=True)
    with (out/'screen.csv').open('w',newline='',encoding='utf-8') as f:
        rows = csv.writer(f)
        rows.writerow(['guide','rail_mm','low_mm','high_mm','width_mm','depth_mm','skin_mm','back_mm',
                       'added_Z_kg','added_head_kg','X_N_per_um','Y_N_per_um'])
        for _,kx,ky,a,b,d in sorted(trials,key=lambda v:-v[0]):
            _,_,zs,ends,_ = p.z_layout(d)
            rows.writerow([d['guide'],ends[1]-ends[0],*zs,2*d['ramw'],d['front_extent']+62,d['ram'],d['back'],
                           *[round(v,4) for v in (a,b,kx,ky)]])
    for d in (TRIAL, dict(TRIAL,z25=False,long_z=True,guide='SPS20LR',upper=820.)):
        print('Trial',d['guide'],screen(d,ref,origin),np.subtract(weights(d),weights(BASE)))
        check(d)
    print('SPS25LR at 75% of estimated spring rates')
    check(TRIAL,.75)
    for limit in (0, 5, 10, 25):
        for label in ('stock','long_z','z25'):
            ok = [v for v in trials if v[3]<=limit and v[4]<=limit+5
                  and (v[5]['z25'] if label=='z25' else v[5]['long_z'] if label=='long_z'
                       else not v[5]['z25'] and not v[5]['long_z'])]
            if ok:
                _,kx,ky,a,b,d = max(ok,key=lambda q:q[0])
                print(limit,label, *(round(v,3) for v in (kx,ky,a,b)),
                      {k:d[k] for k in ('upper','ramw','front_extent','ram','back')})


if __name__ == '__main__':
    run()
