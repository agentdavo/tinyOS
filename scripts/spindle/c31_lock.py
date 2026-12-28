# SPDX-License-Identifier: MIT OR Apache-2.0
"""Unilateral 48-pair lock and annular face. Loads N, lengths mm, deflections um."""
from c31_shape import p,out
import numpy as np, json
from scipy.optimize import brentq
from math import hypot,sqrt,pi
A=pi*(p.rout**2-p.rin**2)
drag=p.drag+p.returns+p.guide_loss
# Axial stiffness per pair. Flank forces stored as axial components.
n=48
t=2*pi*np.arange(n)/n
angles=np.repeat(t,2)
sg=np.tile([-1,1],n)
c,s=np.cos(angles),np.sin(angles)
H=np.array([np.ones(96),c,s,sg,c*sg,s*sg]).T
def press(M,K,e):
    d=np.linalg.solve(H.T@H,M/(K/2)+H.T@e)
    for _ in range(40):
        y=H@d-e
        q=K/2*np.maximum(y,0)
        R=M-H.T@q
        if np.max(abs(R))<1e-5:break
        J=H[y>0]
        d+=np.linalg.solve(J.T@J,R/(K/2))
    assert max(abs(H.T@q-M))<1e-4
    return np.sum(np.all(q.reshape(n,2)>1e-6,axis=1)),2*q.max(),d
def lock():
    # Separate upper bounds cover every load direction and load share.
    M=2000*hypot(100,22)+98000
    S=2000
    torsion=44000
    diff=(2*S+torsion/p.rt)/sqrt(3)
    print('area and max moment',A,M)
    # p0 is the unrestricted all-active zero-error solution. The nonnegative equilibrium
    # is a Euclidean projection. Its change in norm cannot exceed norm(K*error/2).
    # To lose 13 pairs, one side of each must change by at least p0 on 13 distinct teeth.
    # The nearest, next nearest, ... angular distances are >= 0, pi/n, 2pi/n, ...
    def bound(bar):
        lo=A*bar/10-drag-2000
        hi=A*bar/10+2000
        minimum=(lo-diff-2*M/p.rt*np.cos(np.arange(13)*pi/n))/96
        limit=np.linalg.norm(np.maximum(0,minimum))*2/sqrt(96)
        return lo,hi,minimum[0],limit
    budget=30.
    for bar in (90,95,98,100):
        print('bar, lower upper load, min p0, allowable K*sigma',bar,*bound(bar))
    minimum=brentq(lambda pressure:bound(pressure)[3]-budget,75,110)
    print('75% pressure threshold',minimum)
    lo,hi,_,_=bound(100)
    fluct=sqrt(96)*budget/2
    peak=2*((hi+diff+2*M/p.rt)/96+fluct)
    print('force bound, trial effective 4 mm2, peak factor 2, shoes eccentricity, kern, tipping radii',
           peak,peak/4,peak/2,M/lo,(25**2+32**2)/(4*32),32)
    for K in (20,100,300):
        # adverse errors in um, both flanks together or opposing. 5 um rigid tilt free.
        for amp in (1.5,budget/K):
            worst=48;maximum=0
            for phase in np.arange(12)*pi/(6*n):
                for m in np.linspace(0,2*pi,24,endpoint=False):
                    v=np.array([lo,M/p.rt*np.cos(m),M/p.rt*np.sin(m),torsion/(sqrt(3)*p.rt),
                                S*np.cos(m)/sqrt(3),S*np.sin(m)/sqrt(3)])
                    for h in (np.cos(2*(angles-phase)),np.cos(7*(angles-phase))*sg,
                              np.sign(np.cos(24*(angles-phase)+.01)),np.sign(np.cos(9*(angles-phase)+.01))*sg):
                        a,b,_=press(v,K,5*c+amp*h)
                        worst=min(a,worst);maximum=max(b,maximum)
            print('K, error, minimum pairs, max N',K,amp,worst,round(maximum,2))
    # Rigid tilt correction at opposed shoe on 48 equivalent, push-only contacts.
    # Bracket external overturning separately from the initial alignment.
    print('nominal alignment study')
    for K in (100,300):
        for tilt in (5.,5*p.rs/p.rt):
            d=brentq(lambda v: K*np.maximum(0,v+tilt*np.cos(t)).sum()-lo,-100,100)
            moment=p.rs*K*np.maximum(0,d+tilt*np.cos(t))@np.cos(t)
            print('K tilt initial torque Nm, residual at drag um',K,tilt,moment/1000,98000*2/(48*K*p.rs))
    # Guide demand for error, loaded shoe and loaded piston. Include pressure-redistribution bound.
    for bar in (98,100):
        load=bound(bar)[0]
        # M causes partial opening. Integrate push-only 48 discrete shoe sectors.
        def offset(a):
            f=np.maximum(0,np.cos(t)+a)
            return p.rs*np.dot(f,np.cos(t))/sum(f)
        a=brentq(lambda u:offset(u)-M/load,-.99,10)
        shoetilt=load/(100*np.maximum(0,np.cos(t)+a).sum())
        R=p.rt
        # tilting demand with the softest tooth pair, allowing projection error
        tooth=2*M/(R*n*20)+2*fluct/(np.sqrt(n)*20)+1.5
        tilt=(5+tooth)/R+shoetilt/p.rs
        print('bar shoe sectors tilt_um, total mrad, radial guide charge um, residual hot gaps um',
              bar,np.sum(a+np.cos(t)>0),shoetilt,tilt,9*tilt,
              *[gap-1000*p.d.alpha*40*radius-10-span*tilt for gap,radius,span in
                [(80,56.72,9),(50,44,9),(60,49,6)]])
    print('required hot allowance treated as additional clearance, pilot check at manifold')
    print('oil hold example mL, leakage budget ml/min for 2s from 100 to 98 bar',
          10,10*.2/1500*60/2)
def face():
    # Uniform elastic foundation, compressed area only. Exact polar-sector integrals by Gauss radii.
    r,w=np.polynomial.legendre.leggauss(128)
    share=json.loads((out/'sharing.json').read_text())
    lowest=int(share['0minP'][0])
    for outer in (15.65,15.75):
        rr=12.6+(r+1)*(outer-12.6)/2
        ww=w*rr*(outer-12.6)/2
        def response(a):
            theta=np.arccos(np.clip(-a/rr,-1,1))
            area=2*ww@theta
            first=2*ww@(rr*np.sin(theta))
            second=ww@(rr**2*(theta+np.sin(theta)*np.cos(theta)))
            return area/(2*pi*sum(ww)),(second+a*first)/(first+a*area),first+a*area
        a90=brentq(lambda a:response(a)[0]-.90,0,outer)
        e90=response(a90)[1]
        print('outer, 90% eccentricity, permissible unbalance at 10400 and calculated minimum Nmm',
              outer,e90,*[P*e90-1000*hypot(70,22+e90) for P in [10400,lowest]])
        for P in [10400,lowest]:
            for mismatch in (0,1,3,10,20):
                mt=share[str(mismatch)+'moment'][10] if mismatch!=3 else 3*share['1moment'][10]
                ecc=brentq(lambda e:P*e-1000*hypot(70,22+e)-mt,0,15)
                a=brentq(lambda a:response(a)[1]-ecc,-outer+.1,outer*10)
                f,_,D=response(a)
                print('P, um, e, % closed, pressure upper',P,mismatch,*np.round([ecc,100*f,P*(outer+a)/D],3))
if __name__=='__main__':
    lock()
    face()
