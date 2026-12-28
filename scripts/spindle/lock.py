# SPDX-License-Identifier: MIT OR Apache-2.0
"""Bridge equilibrium in N, mm, um. Compression only. Bearings carry all inner axial force."""
import numpy as np
from scipy.optimize import least_squares
import inputs as d

r = np.mean(d.radii, axis=1)
moment = d.load*d.reach
torque = d.load*d.offset
separation = torque*np.tan(d.half)/r
tilt = 2*moment/r
need = tilt + separation
area = np.pi*(d.piston[1]**2-d.piston[0]**2)
gross = d.working*area
net = gross-d.loss
c = np.cos(2*np.pi*np.arange(d.teeth)/d.teeth)
# Two equally preloaded opposed tandems. Hertz surrogate matched to tangent at zero.
delta = 3*d.pre[0]/(d.ka/2)


def reaction(u, nonlinear):
    if not nonlinear:
        return d.ka*u
    return 2*d.pre[0]*((1+u/delta)**1.5-max(0,1-u/delta)**1.5)


def uniform(k, height=0, force=net):
    # Shaft teeth proud by height um. Track stiffnesses K in N/um.
    K = d.teeth*k
    f = np.clip((force + K*height)/(2+K/d.ka), 0, force)
    return np.array([f, force-f])


def contact(k, height, high=0, nonlinear=False, force=net):
    """Prescribe full moment and torque across each track. Allow lift and redistribution.
    Track inclination DOFs measured at mean radius. Positive local error at inner high-load tooth.
    """
    def calc(x):
        z, u, ai, ao, ti, to = x
        close = np.array([[z-u+height],[z]]) + np.outer([ai,ao], c)
        close[0,0] += high
        twist = np.array([[ti],[to]])
        return k/2*np.maximum(0, np.stack([close+twist,close-twist]))

    def residual(x):
        flanks = calc(x)
        q = flanks.sum(axis=0)
        return np.r_[q.sum()-force, q[0].sum()-reaction(x[1],nonlinear),
                     q@c-tilt/2, (flanks[0]-flanks[1]).sum(axis=1)-separation]
    f = uniform(k,height,force)
    K = k*d.teeth
    start = np.r_[f[1]/K, f[0]/d.ka, tilt/K, separation/K]
    # Start in contact even if the unloaded shaft track would sit below the bridge.
    start[0] = max(start[0],start[1]-height+1)
    sol = least_squares(residual,start,bounds=([-np.inf,0]+[-np.inf]*4,np.inf),
                        xtol=1e-12,gtol=1e-10,ftol=1e-12,max_nfev=500)
    if np.max(abs(residual(sol.x))) > 1e-4:
        raise ArithmeticError('No equilibrium at prescribed moment')
    flanks = calc(sol.x)
    q = flanks.sum(axis=0)
    return (q.sum(axis=1),sol.x[1],(q>0).sum(axis=1),q.max(axis=1),
            flanks.max(axis=(0,2))/np.sin(d.half),sol.x[2:4]*1000/r,
            (flanks>0).sum(axis=(0,2)))


def run():
    print('LOCK  area mm2, gross/net N, T/M Nmm',area,gross,net,torque,moment)
    print('inner/outer tangential, separation, tilt, min N',torque/r,separation,tilt,need)
    print('minimum full-contact movement um, min pressure bar',need[0]/d.ka,
          (need.sum()+d.loss)*10/area)
    for k in d.kt:
        K = k*d.teeth
        band = ((2+K/d.ka)*np.array([need[0],net-need[1]])-net)/K
        print('k, no-cut split, permissible proud band um, torsional stiffness Nm/rad',
              k,uniform(k),band,1/np.sum(np.tan(d.half)**2/(K*r**2)))
    print('k, proud/local um, Hertz?, Fi/Fo N, u um, teeth, peak axial/tooth N, '
          'peak normal/flank N, tilt urad, flanks, axial-only C0/P0 each loaded row')
    for k in d.kt:
        cases = [(0,0,False)]
        if k==d.kt[1]:
            cases = [(h,0,False) for h in d.err]+[(50,5,False),(50,10,False),(0,0,True),(50,0,True)]
        for h,local,nl in cases:
            result = contact(k,h,local,nl)
            print(k,h,local,nl,*[np.round(v,2) for v in result],
                  round(d.C0[0]/(d.Y0*result[0][0]/2),2))
    full = contact(d.kt[1],0,force=gross)
    print('no losses, nominal height, Fi/Fo N, engaged teeth',full[0],full[2])
    print('no-cut zero-offset maximum inner stiffness for full contact N/um per tooth',
          d.ka*(gross/need[0]-2)/d.teeth)
    print('inner/outer peak flank MPa over trial areas at zero height')
    for k in d.kt:
        print(k, np.outer(contact(k,0)[4],1/np.array(d.patch)))
    print('single guided ring with equal opposed counterforce, required N, '
          'net ratio, residual u at 5% imbalance um',need[0],net/need[0],.05*net/d.ka)


if __name__ == '__main__':
    run()
