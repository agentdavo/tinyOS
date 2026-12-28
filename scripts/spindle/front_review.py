# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent bounds for 3a interfaces, assembly sweeps and service gate. No controls."""
from front_cad import *
import fits
import itertools
import numpy as np

def run():
    from front_load import area
    for x in (2152.79,2707.88,1399.07,328.48):
        print('zero to peak, R=0 required amplitude, mean MPa',x,x/2,x/2)
    print('15k circumferential velocity m/s',pi*76*p.rpm/60000)
    for name,a,b,rad in [('collar to shoe bore',14,23,24),('shaft to lock',14,33,33.6),
                         ('nut to cap',28,36,37),('inner to outer spacer',30,33,38.4)]:
        rise=fits.spin(a,b,b,p.rpm)+p.d.alpha*30*b
        print(name,'radial growth and clearance mm',rise,rad-b-rise)
        assert rad-b-rise>.5
    dz=75*p.d.alpha*30
    print('axial growth charge, released axial gaps',dz,p.travel-dz,28.9+p.lift-30.1-dz)
    assert p.travel>dz and 28.9+p.lift>30.1+dz
    # Passage cylinders, installed bearing shoulder lies downstream of the clamp.
    for name,limit,envelope in [('cartridge',14,13.93),('cam button through bore',7.475,6.72),
                             ('carrier over neck',4.65,4),('tie sleeve over cam thread',5.15,5),
                             ('nose over shaft',24,23),('piston over seat',33.6,33),
                             ('cup through flange',56.74,56.72),('nut access',37,36),
                             ('yoke opening for shaft shoulder',33.6,33)]:
        assert limit>=envelope
        print('assembly radial margin',name,round(limit-envelope,3))
    for r in (15.05,14.92):
        required=2*pi*(r-13.9)
        print('split closure required vs available mm',required,p.split)
        assert required<p.split
    print('shoe screw nominal force per screw, single pin shear, return preload each',
          area*p.pmax/12,(p.b.overload*p.b.off/44+p.b.overload)/(pi*4),p.returns/6)
    print('continuous and guide slot OD hoop, VM work and proof')
    for pressure in (12,18):
        for R in (56.72,55.36):
            print(R,pressure,pressure*(R*R+49**2)/(R*R-49**2),sqrt3*pressure*R*R/(R*R-49**2))
    # Local transfer avoids pressurising the bolt ligaments.
    # Check full internal pressure at the dog slots.
    print('dog projected bearing single/double MPa',*[(p.b.overload+p.b.overload*p.b.off/55.5)/(N*1.18*4) for N in (1,2)])
    print('working yoke bolt thrust per screw incl. overturning',area*12/12+2*200000/(12*52.5))
    print('clamp load proof indication with 100 N error and 100 N drift budgets',p.lo+200,p.hi-200)
    for R in (15.65,15.70,15.75):
        kern=(R**2+12.6**2)/(4*R)
        print('R kern, transverse and mixed shut, transverse and mixed tip, skive',
           R,kern,70000/kern,p.b.F*((p.b.off+kern)**2+p.b.arm**2)**.5/kern,
           140000/R,p.b.overload*((p.b.off+R)**2+p.b.arm**2)**.5/R,800*130/kern+250)
    print('hot collar growth guard only. Transient and differential effects open.')

sqrt3=3**.5
if __name__=='__main__':run()
