# SPDX-License-Identifier: MIT OR Apache-2.0
"""4a.5 only. Crown depth in micrometres, fixed narrow meridian. Reuse 4a.4 equilibrium."""
import numpy as np
import c44_profile as prior
import c44_contact as contact
import c44_batch as batch
from c44_population import chosen as narrow
from scipy.interpolate import CubicSpline
out=prior.out.parent/'4a5'
out.mkdir(exist_ok=True,parents=True)
knots=np.array([26.,37.,48.,57.,65.,75.])
a0=-38*.96/np.log(.04)
base=np.r_[np.repeat(a0,6),38-a0,.96]
def crown(p,g,v):
    # Flat slope at ends, constant extension outside the knot interval.
    a=CubicSpline(knots,p[:6],bc_type='clamped')(np.clip(g,knots[0],knots[-1]))
    b,k=p[6:]
    return a*v*v+b*(-np.log1p(-k*v*v)-k*v*v)/(-np.log1p(-k)-k)
def relief(p,g,v):
    return prior.relief(narrow,g,np.zeros_like(v))+.001*crown(p,g,v)
# The two prior engines import the gap routine by value. Bind both to the same new surface.
batch.out=out
batch.relief=contact.surface=relief
contact.profile=base
Sweep=batch.Sweep
def select(p):
    contact.profile=p
    return np.asarray(p)
targets=[22572,21210,20743,18554]
guards=[19301,21416,21215,19679,21216,21407]
if __name__=='__main__':
    t=Sweep()
    v,j=t.run([base],targets+guards)
    print(j[0,:,:,5].max(1))
