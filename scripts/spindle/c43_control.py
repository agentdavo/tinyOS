# SPDX-License-Identifier: MIT OR Apache-2.0
"""Suppress antisymmetric lip flexure to isolate its effect at otherwise equal settings."""
from c43_run import *
def controls(tag,n,m):
    a=getfe(tag)
    k,l=int(a['k']),int(a['l'])
    D=a['D']
    rev=np.r_[np.arange(2*k*l).reshape(-1,l)[:,::-1].ravel(),np.arange(2*k*l,2*k*l+4)]
    D=(D+D[rev])/2
    a['D']=(D+D[:,rev])/2
    np.savez(out/('basis'+tag+'_even.npz'),**a)
    run(tag+'_even',n,m)
if __name__=='__main__':controls(coarse,32,88)
