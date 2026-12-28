# SPDX-License-Identifier: MIT OR Apache-2.0
"""Pitch-radius trade. Fixed FE influence, recompute arc position and equilibrium for each radius."""
import c4_share as c
from c4_test import grid
from c4_contact import contact
import numpy as np
def run():
    rows=np.array(list(grid()))[::5]
    for r in [.80,.81,.82,.83,.84,.85,.87]:
        c.r=r
        c.jx=9+(1-r)*np.cos(np.deg2rad(44))
        c.jz=18.5+(1-r)*np.sin(np.deg2rad(44))
        d=c.solve(rows)
        m=(rows[:,0]<=.10)&(d['end']<=90).all(1)&(d['err']<1e-6)
        ok=m&(d['b']<d['end']).all(1)
        print(r,'centre beyond, denominator',sum(m&~ok),sum(m),'normal, centred pressure, half span, R.9/1')
        for R in [.9,1]:
            n=ok&(rows[:,6]==R)
            N=d['normal'][n].max()
            res=contact(N,R,.78,1.35,9.6,w=7.4,r=r,n=40)
            print(np.round([R,N,res[0],res[-1]],4),flush=True)
    # Mid-size, coaxial radial runout of both surfaces, all six pivots subject to own errors.
    c.r=.83;c.jx=9+.17*np.cos(np.deg2rad(44));c.jz=18.5+.17*np.sin(np.deg2rad(44))
    a=np.array(list(c.product([.06,.10,.14],[0,1],[.95,1],[9],[10],[17.5],[.9,.95,1],[.3,.4,.5],[2,3],[0],[0],[0],[1,7,21,42])))
    d=c.solve(a)
    for mu in [.06,.10,.14]:
        m=a[:,0]==mu
        print(mu,'mid-size beyond',sum((d['b'][m]>d['end'][m]).any(1)),sum(m))
        idx=np.argmax(np.where(m[:,None],d['b']-d['end'],-999))
        i,j=np.unravel_index(idx,d['b'].shape)
        print(a[i],j,d['b'][i,j],d['end'][i,j],d['P'][i])
if __name__=='__main__':run()
