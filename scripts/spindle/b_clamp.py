# SPDX-License-Identifier: MIT OR Apache-2.0
"""Unilateral elastic annulus. x in mm, pressure in MPa. No taper credit."""
from math import sqrt, pi
from scipy.integrate import quad
from scipy.optimize import brentq
import b_inputs as b
import numpy as np
import clamp as c
import inputs as d

def contact(P,M,R=b.edge,r=b.ri):
    # M in N.mm. Return contact fraction, peak pressure and opening times bedding modulus.
    A = pi*(R*R-r*r)
    k = (R*R+r*r)/(4*R)
    e = abs(M)/P
    if e>=R:
        raise ValueError('outside support')
    if e<=k:
        return 1,P/A*(1+e/k),0.
    def integral(c,j):
        def strip(x):
            return 2*(sqrt(max(0,R*R-x*x))-sqrt(max(0,r*r-x*x)))*(x-c)**min(1,j)*x**max(0,j-1)
        return quad(strip,c,R,points=[-r,r],epsabs=1e-8)[0]
    cut = brentq(lambda x:integral(x,2)/integral(x,1)-e,-R,R-(R-e)/2)
    slope = P/integral(cut,1)
    return integral(cut,0)/A,slope*(R-cut),slope*(R+cut)


def run():
    print('PULL N, bending Nmm, pressure MPa')
    for R in (b.ro,b.edge):
        k = (R*R+b.ri*b.ri)/(4*R)
        print('R,k,closed,edge-only,closed any direction,edge any direction',
              R,k,b.F*b.arm/k,b.overload*b.arm/R,
              b.F*(b.arm**2+(b.off+k)**2)**.5/k,b.overload*(b.arm**2+(b.off+R)**2)**.5/R)
    for P in (b.overload*b.arm/b.edge*1.01,10400,b.minimum,b.pull,b.ceiling):
        for F in (b.F,b.overload):
            frac,p,g = contact(P,F*b.arm)
            print('pull, F, contact %, peak, gap um',round(P),F,round(frac*100,2),round(p,2),
                  [round(1000*g/u,3) for u in b.foundation])
    assert contact(b.pull,b.F*b.arm)[0]==1
    for w,n,fr,fa,l in b.duty:
        print('example rpm, pull for separating axial N',n,fr*l/b.kern+fa)
    for l,fr,fa in milling_cases():
        print('arm, pull, allowed side N @ floor,13,16',l,fr*l/b.kern+fa,
              [(p-fa)*b.kern/l for p in (b.minimum,b.pull,b.ceiling)])
    print('pack, empty/tool/open deflections, forces, stresses II and III')
    for x in (b.he,b.ht,b.ho):
        s = b.s+(b.ht-x)/b.n
        force = b.m*c.disc(s)
        print(b.pack,s,force,c.stresses(s))
        if x==b.ho:
            release = force*d.allow[0]+d.allow[1]
            print('release N, bar, piston spare and empty gap mm',release,10*release/c.A,
                  c.stroke-c.float_mm-c.gap-b.ht+b.ho,c.gap-b.he+b.ht)
    print('empty pack clearance mm',336-d.spring_z[2]-d.spring_z[1]-d.spring_z[0]-b.pack-(b.he-b.ht))
    print('ratio, worst ideal draw required, ideal retained %, arithmetic upper draw only, inhibit, warning, high')
    g = b.pull/b.draw
    print(g,b.minimum/g,b.minimum/b.pull*100,b.ceiling/g,b.minimum+b.reserve,
          b.minimum+b.reserve+b.drift,b.ceiling-b.reserve)
    print('minimum new setting with 80pct retained and ideal gain',b.minimum/(g*d.wear))

def extremes():
    from scipy.optimize import minimize_scalar
    from math import sin,cos
    for p in (b.minimum,b.pull,b.ceiling):
        def contact_at(theta):
            return contact(p-b.overload*sin(theta),b.overload*(b.arm*cos(theta)+b.off*sin(theta)))
        for j in (1,2):
            a = minimize_scalar(lambda x:-contact_at(x)[j],bounds=(0,pi/2),method='bounded').x
            frac,stress,slope = contact_at(a)
            print('mixed overload P, target index, axial N, contact %, MPa, gap um',round(p),j,
                  round(b.overload*sin(a)),round(frac*100,2),round(stress,2),np.round(1000*slope/np.array(b.foundation),3))
    print('13kN: required pure radial flange mu for shear alone and pure torque lower bound')
    for f in (b.F,b.overload):
        print(f/b.pull,f*b.off/(b.edge*b.pull))
    print('max axial tilt tool motion for full-contact turn, um',
          [1000*b.F*b.arm**2/(K*pi/4*(b.edge**4-b.ri**4)) for K in b.foundation])

def milling_cases():
    stocked = {(p['id'],p['ext']) for p in b.stock if p is not None}
    for kind,case in [('mill',b.duty[0]),('skive',b.duty[2])]:
        for only_stock in (True,False):
            l = max(t[4] for t in b.items if t[2]==kind and t[4]<=b.cap and
                    (not only_stock or (t[0],t[3]) in stocked))
            yield l,case[2],case[3]


def monitor():
    from math import ceil
    low = ceil(b.minimum/50)*50
    print('floor; direct gauge block now; inhibit between checks; warning; upper (both sides drift) N',
          low,low+b.reserve,low+b.reserve+b.drift,low+b.reserve+2*b.drift,b.ceiling-b.reserve-b.drift)
    for eta in (0,.2):
        for beta in (0,.2):
            print('pull fraction diverted, bending fraction carried by taper, transverse closure N',
                  eta,beta,b.F*b.arm*(1-beta)/((1-eta)*b.kern))
    print('max arm mm for 1kN, 22 offset any direction @13kN',
          sqrt((b.pull*b.kern/b.F)**2-(b.off+b.kern)**2))
    print('20 percent loss and another 5 percent in gain',b.pull*d.wear*.95)
