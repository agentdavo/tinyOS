# SPDX-License-Identifier: MIT OR Apache-2.0
"""Calculation only. python -B scripts/spindle/phase2b.py [--inputs]"""
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import sys
from math import pi,hypot
import numpy as np
import b_inputs as b
import b_clamp
import b_rows
import b_beam
import b_lock
import inputs as d
import fits
import shaft as s
import layout as L
import clamp

def drive():
    print('MOTOR peak Nm and drill duty kW at reference rpm',b.peak,b.td*b.duty[1][1]*pi/30000)
    for warm in (False,True):
        for rpm in (0,d.rpm):
            i,p,h = next(fits.cases(warm,rpm))
            print('warm rpm, effective um, p, hoop MPa, torque Nm, ratio',warm,rpm,i,p,h,
                  fits.torque(p,min(d.fric)),fits.torque(p,min(d.fric))/b.peak)
            for bore in (b.bore,b.B):
                print('front ID, fit (um MPa MPa)',bore,fits.interface(bore/2,30,35,d.fit[1],
                      d.thermal[0]-d.thermal[2] if warm else 0,rpm))
    for delta in (-15,-10,0,10):
        i,p,h = next(fits.cases(True,d.rpm,delta))
        print('rotor initial um, effective um, factor',d.fit[0]+delta,i,fits.torque(p,min(d.fric))/b.peak)
    print('draw tube nominal axial MPa draw/open/stall',
          np.round(np.array([b.draw,b.m*clamp.disc(b.s+(b.ht-b.ho)/b.n),clamp.max_force])/
                   (pi/4*(d.rod[0]**2-d.rod[1]**2)),2))
    with b_beam.installed(1):
        rot = [(f,l,s.stat(s.fe(d.tools[0],1-(1-d.speed_k[1])*rpm/d.rpm),f,l)[2])
               for _,rpm,f,a,l in b.duty]
        for z in sorted(set([*s.ends,*s.rows])):
            M = max(abs(f*(z+l)-r@np.maximum(z-np.array(s.rows),0)) for f,l,r in rot)
            Z = min(pi*(D**4-ID**4)/(32*D) for _,D,ID in
                    (L.sections[np.searchsorted(s.ends,x)] for x in (z-.001,z+.001) if x<L.length))
            print('shaft z, bending, Kf=5, shear MPa',z,*np.round([M/Z,max(d.notches)*M/Z,500*b.peak/Z],3))
    # Actual flange transmits cutting moment at centre of mounting thickness.
    xy = np.array(d.screws)
    xy -= xy.mean(axis=0)
    a,phi,p,mu = d.bolt[1],d.bolt[2],d.bolt[4],d.bolt[5]
    demand = b.overload*(b.arm+41)*np.linalg.norm(xy@np.linalg.inv(xy.T@xy),axis=1).max()
    print('M8 separating load, trial MPa, friction N and demand N',demand,(p+phi*demand)/a,
          mu*len(xy)*(p-(1-phi)*demand),b.overload*(1+b.off/np.linalg.norm(xy,axis=1).min()))


def verify():
    assert b.minimum>b.pull*d.wear and b.minimum<b.pull<b.ceiling
    assert b.peak==20 and d.working==12 and d.holder is None
    assert b.s+(b.ht-b.ho)/b.n<clamp.h
    assert b.gap/b_lock.tan(b_lock.angle)<b.stroke
    with b_beam.installed(1):
        u,k,_ = s.stat(s.fe(d.tools[0]))
        assert 1/u[0]>d.limits[0] and k>d.limits[1]
        assert b_rows.forces(1,-b.drill)[1]>0 and b_rows.forces(1,-b.drill,-2)[1]<0
    assert d.ka==d.pair[0]*2*d.hybrid
    print('Numerical regressions OK. Qualification remains open.')


if __name__=='__main__':
    if '--inputs' in sys.argv:
        print('key | value | unit | source | status (legacy values superseded by 2b)')
        for name,row in d.TABLE.items():
            print(name,*row,sep=' | ')
        for item in b_beam.inventory():
            print('Tool',item[:5],item[6],'mm | sim_tools.js solids | estimate')
    else:
        b_clamp.run()
        b_clamp.extremes()
        b_clamp.monitor()
        b_lock.run()
        b_lock.checks()
        b_rows.run()
        b_rows.coupled()
        b_beam.run()
        drive()
        verify()
