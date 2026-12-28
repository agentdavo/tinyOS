# SPDX-License-Identifier: MIT OR Apache-2.0
"""Run from repo root with python -B scripts/spindle/checks.py. No file output."""
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import math
import numpy as np
import inputs as d
import lock
import clamp
import layout as L
import shaft
import bearings
import fits
import strength
import thermal


def mass():
    # Delta from old model. Unitemised equipment retained at old envelope masses.
    def tube(D,b,l):
        return math.pi*(D*D-b*b)*l*d.rho*1000/4

    def steel(parts):
        return sum(tube(D,b,l) for l,D,b in parts)

    motor = d.literal(d.S,'MOTOR')
    rotor_od = (32*motor['inertia']/(math.pi*7850*.15)+.044**4)**.25*1000
    motor_proxy = tube(95,85,157)+tube(85,rotor_od+1,157)+tube(rotor_od,44,145)
    bearing_delta = sum(n*(m-tube(D,b,w)) for n,m,(b,D,w) in zip((4,2),d.row_mass,d.bearing))
    pack_delta = shaft.md-tube(clamp.D,clamp.di,84*1.4)+tube(28,14.4,d.spring_z[0]-L.step-26)
    spacer_delta = d.fill*sum(tube(D,b,n*d.spacer) for n,(b,D,_) in zip((3,1),d.bearing))
    body_delta = (tube(106,85,L.end+L.nut-107)+tube(106,95,L.r0-L.flange-L.end-L.nut-168)
                  +tube(106,62,L.r1+4-L.r0-28)+tube(55,40,L.sleeve-22))
    # Upper bound before openings on the replacement lantern (includes solid rear support annulus).
    zbase = d.face+L.r1+4
    cage = (tube(104,88,L.zstep-zbase)+tube(2*L.neck,2*L.bore,L.z0+L.lantern-L.zstep-8)
            +tube(2*L.neck,2*L.cylinder,8))
    actuator = (tube(2*L.cylinder,clamp.od,28)-tube(52,40,28)+tube(clamp.od,clamp.inner,12)
                -tube(40,12,12)+tube(L.claw_od,L.claw_id,16)-tube(52,40.4,16))
    fixed = (d.old_mass-motor_proxy+bearing_delta+steel(L.sections)-steel(d.shaft)
             +pack_delta+spacer_delta+body_delta+cage-1.08+actuator)
    print('MASS delta ledger kg: motor removed, bearing, shaft, pack, spacers, housing, cage, actuator',
          -motor_proxy,bearing_delta,steel(L.sections)-steel(d.shaft),pack_delta,spacer_delta,
          body_delta,cage-1.08,actuator)
    print('indicative with typical tool kg for motor scope cases',fixed+np.array(d.motor_cases))


def verify():
    # Guard against turning sensitivity cases into specifications.
    assert d.holder is None and d.working==12
    assert np.allclose(lock.net,lock.uniform(d.kt[1]).sum())
    results = lock.contact(d.kt[1],50)
    assert np.allclose(results[0],lock.uniform(d.kt[1],50))
    assert (results[-1]==2*d.teeth).all()
    assert all(lock.contact(k,0,force=lock.gross)[2][0]<d.teeth for k in d.kt)
    assert clamp.s_open<clamp.h and clamp.opening<=clamp.max_force
    assert clamp.warn>clamp.trip and clamp.stroke>=clamp.gap+clamp.float_mm+clamp.travel
    # Round thresholds up to 0.1 bar. Equality must inhibit at the lower threshold.
    warning_bar, block_bar = (math.ceil(10*p)/10 for p in (clamp.warn,clamp.trip))
    lower = (block_bar*clamp.A/10-d.bias)*clamp.gain(max(d.mu))
    assert lower>=d.pull
    print('conditional warning and block bar, guaranteed by assumed bound only N',
          warning_bar,block_bar,lower)
    assert clamp.new*d.wear*clamp.gain(max(d.mu))>=d.pull
    assert clamp.new*d.wear*clamp.gain(max(d.mu),d.flank-2)<d.pull
    assert min(L.gaps.values())>0 and L.step<d.spring_z[0]
    assert L.claw_id>clamp.od and L.r1+L.sleeve<=L.length-4
    assert d.spacer>=d.jet[0]+2*d.jet[1]
    assert np.isclose(fits.spin(10,10,10,d.rpm),d.rho*(2*math.pi*d.rpm/60)**2*10**3/d.E)
    assert fits.interface(10,20,25,-5,0,0)[1]==0
    u,ka,_ = shaft.stat(shaft.fe(d.tools[1]))
    # Independent axial spring ladder, reducing toward the face from the last row.
    k = 0.
    for lo,hi in reversed(list(zip(shaft.points,shaft.points[1:]))):
        if hi in L.front:
            k += d.ka/len(L.front)
        if k:
            k = 1/(1/k+1000*(hi-lo)/shaft.fields((hi+lo)/2)[4])
    assert np.isclose(k,ka,rtol=1e-8)
    print('axial ladder and FE, N/um',k,ka)
    for k,limit in zip([1/u[0],ka],d.limits):
        print('stiffness N/um and additional compliance budget um/kN',k,1000*(1/limit-1/k))
    assert min(1/u[0]-d.limits[0],ka-d.limits[1])>0
    assert all(len(v)==4 and v[1] and v[2] and v[3] for v in d.TABLE.values())
    print('Numerical consistency checks passed. Design qualification remains OPEN.')


if __name__ == '__main__':
    for study in (lock,clamp,L,shaft,bearings,fits,strength,thermal):
        study.run()
    mass()
    verify()
