# SPDX-License-Identifier: MIT OR Apache-2.0
"""Recheck crown on exported STEP, endurance demand, face waviness sensitivity and rig."""
from c31_grind import *
from math import hypot
import numpy as np
from scipy.optimize import root
def measure():
    s=o.OCCGeometry(str(out/'jaw_ground.step')).shape
    f=next(f for f in s.faces if 6.2<f.mass<6.4 and 14.5<f.center[2]<14.9)
    errors=[]
    for i in range(125):
        for j in range(501):
            x,y,z=f.surf.Value(.12+i*.006,j/500)
            if abs(y)>wan/2:continue
            errors.append((p.k.lip-.0004-relief(y)-hypot(hypot(x,y)-p.k.jx,z-p.k.jz))*1000)
    print('STEP crown deviation um',min(errors),max(errors),len(errors))
    assert max(abs(np.array(errors)))<1
def fatigue():
    # Reference specimens only. Source links in the engineering review.
    end,ultimate,yield_t=1030.,2500.,1900.
    print('R0 Goodman peak, unfactored MPa',2/(1/end+1/ultimate))
    for a in [2110.,1214.327,1240.681,1547.562,1894.746,2906.102]:
        print('peak, mean=amplitude, Goodman usage, required fully reversed at N, Rp usage',
              np.round([a,a/2,a/2*(1/end+1/ultimate),a/(2-a/ultimate),a/yield_t],3))
    for P,area in [(2987,1.8805),(3422,2.2043),(4267,2.8354)]:
        print('p0, example hardness ratios, shear depth scale mm',P,P/6404,P/6835,.78*area/2/7)
def faceform():
    # Independent 3D quadrature on the annulus, no taper reaction. Rigid-body axial tilt.
    u=np.arange(720)*np.pi/360
    r=np.sqrt(12.6**2+(np.arange(48)[:,None]+.5)*(15.65**2-12.6**2)/48)
    X=np.array([np.ones((48,720)),r*np.cos(u),r*np.sin(u)]).reshape(3,-1).T
    da=pi*(15.65**2-12.6**2)/len(X)
    for K in [10000,50000]:
        for P,m in [(10400,0),(10400,1266),(11023,1266)]:
            worst=1.
            for wav in (0,.003):
                for phase in np.arange(8)*np.pi/4:
                    e=np.tile(.5*wav*np.cos(2*u+phase),48)
                    theta=np.arctan((22+7.45)/70)
                    F=np.array([P-1000*np.sin(theta),m+70000*np.cos(theta)+22000*np.sin(theta),0])
                    def fun(d):
                        return X.T@np.maximum(0,X@d-e)*da*K-F
                    a=np.linalg.solve(X.T@X*da*K,F)
                    for _ in range(20):
                        active=X[X@a>e]
                        a-=np.linalg.solve(active.T@active*da*K,fun(a))
                        if max(abs(fun(a)))<1e-4:break
                    assert max(abs(fun(a)))<1e-3
                    worst=min(worst,np.mean(X@a>e))
                print('K pull unbalance_Nmm PV_mm min closed %',K,P,m,wav,round(100*worst,3))
def rig():
    A=pi*(44**2-14**2)/4
    print('release area, nominal bar, blocked load, gross stress per tie',A,8648.23*10/A,
          12*A,12*A/(4*pi*5**2))
    print('trial sector load range at 16kN and 1586Nmm unbalance on R22.5',
          [(16000+i*2*1586/22.5)/3 for i in (-1,1)])
if __name__=='__main__':
    measure();fatigue();faceform();rig()
