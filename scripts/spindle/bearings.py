# SPDX-License-Identifier: MIT OR Apache-2.0
"""Conditional single-row ball bearing basic rating life via ISO 281 form in SKF.
No credit for life adjustment. Direction of external axial force can be reversed.
"""
import numpy as np
from scipy.optimize import brentq
import inputs as d
import shaft


def preload(i,closure=0):
    p = d.pre[i]
    approach = 3*p/(d.pair[i]*d.hybrid)  # um per row
    return p*max(0,1+closure/approach)**1.5


def opposed(force,closure=0):
    # opposed tandem pairs, per row. Closure is effective approach in each direction.
    def residual(x):
        return 2*(preload(0,closure+x)-preload(0,closure-x))-force
    x = brentq(residual,-200,200)
    return x,np.repeat([preload(0,closure+x),preload(0,closure-x),preload(1,closure)],2)


def life(factor=1,closure=0,verbose=False):
    damage = np.zeros((2,6))
    ratings = np.repeat(d.C,[4,2])
    static = np.repeat(d.C0,[4,2])
    assert np.isclose(sum(case[0] for case in d.duty),1)
    for fraction,speed,radial,axial,arm in d.duty:
        # Linear speed interpolation to the middle stiffness sensitivity case.
        k = 1-(1-d.speed_k[1])*speed/d.rpm
        u,_,R = shaft.stat(shaft.fe(d.tools[1],k),factor*radial,arm)
        R = abs(R)
        for i,sign in enumerate((1,-1)):
            move,Fa = opposed(sign*axial*factor,closure)
            assert abs(2*(Fa[0]-Fa[2])-sign*axial*factor)<1e-5
            P = np.where(Fa<=d.e*R,R,d.X*R+d.Y*Fa)
            P0 = np.maximum(R,.5*R+d.Y0*Fa)
            damage[i] += fraction*60*speed/1e6*(P/ratings)**3
            if verbose and i==0:
                print('rpm, face um, row Fr/Fa/P N, min static ratio',speed,round(u[0],2),
                      np.round(R),np.round(Fa),np.round(P),round(min(static/P0),2))
    return np.divide(1,damage,out=np.full_like(damage,np.inf),where=damage>0)


def run():
    print('BEARINGS speeds rpm',d.speed[0]*d.speed[1],d.speed[2]*d.speed[3])
    for x in d.contact:
        print('effective closure um, row preloads N',x,preload(0,x),preload(1,x))
    print('nominal front lift N',2*2**1.5*d.pre[0])
    for f in (1,1.5,2):
        print('load multiplier, L10h both directions',f,np.round(life(f,verbose=f==1)))
    for x in d.contact:
        print('closure um, lowest L10h',x,round(life(closure=x).min()))
    print('installed preload, actual duty and adjusted life OPEN')


if __name__ == '__main__':
    run()
