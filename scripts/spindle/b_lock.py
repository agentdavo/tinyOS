# SPDX-License-Identifier: MIT OR Apache-2.0
"""Common 1 and 2 kN tangential cases. N, mm, N.mm, MPa. No friction credit on teeth."""
from math import pi,tan,atan,radians,sqrt,hypot
import numpy as np
from scipy.linalg import solve
from scipy.optimize import brentq
import inputs as d
import b_inputs as b
import shaft as s
import b_beam as beam
import b_rows

r = np.mean(d.radii[0])
n = d.teeth
a = tan(d.half)
R = b.radius
z = 30
kt = n*b.track*1000
tilt = kt*r*r/2
drive = kt*r*r/a**2
kg = b.guide_k*1000*b.guide**2
kb = b.band_k*1000*R**2
kd = b.leaves*d.E*b.breadth*b.thick/b.length*b.guide**2
angle = radians(b.wedge)
w = tan(angle+atan(b.muw))

def ring(force,T,M,error):
    # Track heights moved by a first harmonic in a constrained parallel guide.
    # Solve the two flanks with unilateral contact. Extreme errors aligned with moment.
    cos = np.cos(2*pi*np.arange(n)/n)
    ext = T/r*a
    def sums(u):
        return b.track/2*np.maximum(0,u+(2*M/(n*r*b.track)+error)*cos)
    plus,minus = [sums(brentq(lambda x:sums(x).sum()-(force+sgn*ext)/2,-500,500)) for sgn in (1,-1)]
    axial = plus+minus
    assert abs(axial.sum()-force)<1e-4
    print('height, fully seated, peak axial/tooth, normal/flank, pressure 2/5, resultant Nm',error,
          sum((plus>0)&(minus>0)),round(max(axial)),round(max(plus)*2),
          np.round(max(plus)*2/np.array(d.patch),2),round(axial@cos*r/1000,2))


def loaded(case,f,mismatch=0):
    model = s.fe(d.tools[0])
    nodes,K = model[:2]
    rhs = np.zeros(len(K))
    rhs[:2] = f,-f*b.arm
    j = 2*nodes.index(z)
    kl,km = (b.lateral*1000,tilt) if case=='A' else (0,0)
    K[j,j] += kl
    K[j+1,j+1] += km
    rhs[j] += kl*mismatch/1000
    y = solve(K,rhs,assume_a='pos')
    fr = s.kr*1000*np.array([y[2*nodes.index(q)] for q in s.rows])
    side = kl*(y[j]-mismatch/1000)
    moment = km*y[j+1]
    assert np.allclose([fr.sum()+side,fr@s.rows+side*z+moment],[f,-f*b.arm],atol=1e-4)
    axial = np.repeat([b.pre[1],b.rear_p[0]],2)
    load = [np.r_[np.repeat(axial[:2],2),axial[2:]]]
    if case=='D':
        load = [np.r_[b_rows.forces(1,k*diaphragm_force)[0],axial[2:]] for k in (-1,1)]
    P0 = np.maximum(abs(fr),.5*abs(fr)+d.Y0*np.max(load,axis=0))
    ratio = np.repeat(d.C0,[4,2])/P0
    print(case,'F,misalignment um, face um, slope mrad, rigid tip um, radial rows N, lateral N, Nm, min static ratio',
          f,mismatch,*np.round([y[0]*1000,y[1]*1000,(y[0]-b.arm*y[1])*1000],3),np.round(fr),
          round(side),round(moment/1000,2),round(min(ratio),2))
    return side,moment


ka = b.leaves*d.E*b.breadth*b.thick**3/b.length**3
diaphragm_force = b.area*3.5-d.loss-ka*b.lift

def run():
    print('LOCK mm2 net N, wedge ratio, normal N, travel mm, pressure on land, hoop at ID MPa')
    pc = b.net/w/(2*pi*R*b.width*b.coverage)
    print(b.area,b.net,w,b.net/w,b.gap/tan(angle),pc,2*pc*R**2/(R**2-(b.B/2)**2))
    print('torsional MNm/rad A D B, tilt A MNm/rad',*[x/1e9 for x in
          (1/(1/drive+1/kg),1/(1/drive+1/kd),kb,tilt)])
    print('diaphragm ka N/mm, clamp, axial stress, link buckling pinned N',ka,diaphragm_force,
          3*d.E*b.thick*b.lift/b.length**2,pi*pi*d.E*b.breadth*b.thick**3/(12*b.length**2))
    print('play urad, tip um, guide tilt urad',1000*b.play/b.guide,b.off*b.play/b.guide,1000*b.play/10)
    for p in (d.working,d.working*d.proof):
        print('p, hoop, VM MPa, total thrust',p,p*(b.oc**2+b.dc**2)/(b.oc**2-b.dc**2),
              sqrt(3)*p*b.oc**2/(b.oc**2-b.dc**2),p*b.area)
    with beam.installed(1):
        model = s.fe(d.tools[0])
        j = 2*model[0].index(z)+1
        print('bearing+shaft tilt stiffness at z30 MNm/rad',1/np.linalg.inv(model[1])[j,j]/1e9)
        loaded('A',0,b.runout)
        for f in (b.F,b.overload,b.shock*b.overload):
            for case in ('A','B','D'):
                loaded(case,f)
            if f>b.overload:
                continue
            T,M = f*b.off,f*(b.arm+b.tooth_z[2])
            print('tooth screen Ft, M Nmm, separation N, min bar A alone, shoe alone, D min bar, link force N',
                  T/r,M,T/r*a,(2*M/r+T/r*a+d.loss)/b.area*10,
                  (2*M/b.shoe+d.loss)/b.area*10,(T/r*a+d.loss+ka*b.lift)/b.area*10,T/b.guide/b.leaves)
            for err in (0,2,5):
                ring(b.net,T,M,err)
            ring(diaphragm_force,T,0,0)
            print('torque Nm, friction required, capacity Nm and bar',T/1000,T*w/(R*b.net),
                  [(round(mu*R*b.net/w/1000,2),round(10*(T*w/(mu*R)+d.loss)/b.area,2)) for mu in b.grip])
            J = pi*(46**4-b.B**4)/32
            print('offset twist um A D B incl shaft, tool flex um',*[round(1000*b.off*T*(1/k+24/(d.G*J)),3)
                  for k in (1/(1/drive+1/kg),1/(1/drive+1/kd),kb)],
                  1000*f*(b.arm**3/(3*d.E*pi*b.tool_d**4/64)+b.arm/(d.G*d.shear*pi*b.tool_d**2/4)))
            print('nominal von Mises at z24',hypot(f*(b.arm+24),sqrt(3)*T/2)/(J/46))

def checks():
    working = b.area*b.operating/10-d.loss
    print('selected supply bar, net axial and normal N, torque Nm, minimum friction',b.operating,working,working/w,
          [round(mu*R*working/w/1000,2) for mu in b.grip],b.overload*b.off*w/(R*working))
    print('M8 radial clearance to cylinders, inner radius, ligament to old hole at same angle',
          min(hypot(*v) for v in d.screws)-6.5-b.pr-b.oc/2,b.pr-b.oc/2,d.shell[2]-2.7-b.pr-b.oc/2)
    print('D lift residual row forces N and axial motion linear um')
    with beam.installed(1):
        for k in (-1,1):
            print(b_rows.forces(1,diaphragm_force*k)[0],diaphragm_force/s.stat(s.fe(d.tools[0]))[1])
    # A opposing contact ring as a stiffness sensitivity. Force at moment split, both contacts shut.
    m = b.overload*(b.arm+b.tooth_z[2])
    for share in (0,.5,1):
        print('A tooth moment fraction, required bar',share,10*(d.loss+max(
              2*m*share/r+b.overload*b.off/r*a,2*m*(1-share)/b.shoe))/b.area)
    print('B band runout: fully imposed offset, required centring reaction N')
    with beam.installed(1):
        nodes,K,*_ = s.fe(d.tools[0])
        j = 2*nodes.index(z)
        print(b.runout*.001/np.linalg.inv(K)[j,j])
    # Smooth pressure chamber end ideal clamped disk, bending at rim.
    print('end plate MPa work and test',*[.75*p*(b.dc/2/4)**2 for p in (d.working,d.working*d.proof)])
