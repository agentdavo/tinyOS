# SPDX-License-Identifier: MIT OR Apache-2.0
"""Section envelopes, elastic cylinder screens and preloaded joint demand. N, mm, MPa."""
from math import pi,sqrt,hypot
import numpy as np
import inputs as d
import layout as L
import shaft
import lock
import clamp
import fits


def sections():
    # Conservative axial-force envelope. Do not combine locked bending with rotational cycles.
    rows = np.array(shaft.rows)
    model = shaft.fe(d.tools[1],d.speed_k[1])
    rotating = [(F,l,shaft.stat(model,F,l)[2]) for _,_,F,_,l in d.duty]
    print('SHAFT z, D, b, max rotating moment Nm, nominal bending, Kf cases, torsional shear, '
          'max clamp membrane proxy, spin hoop MPa')
    for z in np.unique([0,*shaft.ends,*rows,*[s[0] for s in d.socket]]):
        M = max(abs(F*(z+l)-R@np.maximum(z-rows,0)) for F,l,R in rotating)
        sides = []
        for y in (z-.001,z+.001):
            if y<0 or y>L.length:
                continue
            _,D,b = L.sections[np.searchsorted(shaft.ends,y)]
            for lim,ID in d.socket:
                if y<lim:
                    b=ID
                    break
            Z = pi*(D**4-b**4)/(32*D)
            sides.append((Z,D,b))
        Z,D,b = min(sides)
        axial = clamp.new*clamp.gain(min(d.mu))/(pi/4*(D*D-b*b))
        hoop = fits.spin(b/2,D/2,b/2,d.rpm)*d.E/(b/2)
        print('%g %g %g %.2f %.2f'%(z,D,b,M/1000,M/Z),np.round(np.array(d.notches)*M/Z,2),
              *np.round([500*d.peak/Z,axial,hoop],2))
    print('rotating cycles in example duty',sum(f*n*60 for f,n,*_ in d.duty)*np.prod(d.cycle[1:]))
    for db in d.variation:
        b = d.socket[-1][1]+db
        Z = pi*(46**4-b**4)/(32*46)
        print('socket diameter, wall, alternating MPa at 20.4 mm for middle Kf',
              b,(46-b)/2,d.notches[1]*max(F*(d.socket[-1][0]+l) for F,l,_ in rotating)/Z)
    for D,b in [(46,25.2),(46,23.4),(66,19)]:
        Z = pi*(D**4-b**4)/(32*D)
        print('locked 200 Nm bending + 44 Nm torsion screen D,b, von Mises MPa',
              D,b,hypot(lock.moment,sqrt(3)*lock.torque/2)/Z)


def joints():
    a5,a8,phi,f5,f8,mu = d.bolt
    xy = np.array(d.screws)
    xy -= xy.mean(axis=0)
    # Elastic bolt group under any bending direction. Include eccentricity of central axial load.
    flex = np.linalg.inv(xy.T@xy)
    ecc = np.linalg.norm(np.mean(d.screws,axis=0))
    for p in (d.working,d.working*d.proof):
        print('PRESSURE MPa',p,'release end N',p*clamp.A)
        for a,b in [(d.release[0]/2,L.cylinder),(d.piston[1],d.shell[1]),(d.piston[1],57.5)]:
            hoop = p*(b*b+a*a)/(b*b-a*a)
            axial = p*a*a/(b*b-a*a)
            vm = sqrt(3)*(axial+p)
            need = a*(sqrt(d.bench/(d.bench-sqrt(3)*p))-1)
            print('radius, t, hoop, closed end VM, t required at trial allowable',
                  a,b-a,hoop,vm,need)
        # Inner wall, external pressure and free inner surface. Compressive hoop.
        a,b = d.shell[0],d.piston[0]
        print('inner sleeve a,b, hoop MPa',a,b,-2*p*b*b/(b*b-a*a))
        F = p*lock.area
        # Sensitivity envelope only. Internal pressure thrust actually closes in the cartridge.
        M = lock.moment if p==d.working else 0
        F5 = F/16+2*M/(16*d.shell[2])
        F8 = F/len(xy)+(M+F*ecc)*np.linalg.norm(xy@flex,axis=1).max()
        for area,initial,peak in [(a5,f5,F5),(a8,f8,F8)]:
            print('area, peak external N, remaining clamp N, tensile MPa',area,peak,
                  initial-(1-phi)*peak,(initial+phi*peak)/area)
        if p==d.working:
            print('flange friction available and conservative demand N',
                  mu*len(xy)*max(0,f8-(1-phi)*F8),
                  d.load+lock.torque/np.linalg.norm(xy,axis=1).min())


def run():
    sections()
    joints()


if __name__ == '__main__':
    run()
