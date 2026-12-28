# SPDX-License-Identifier: MIT OR Apache-2.0
"""High-resolution pressure and stress. Fixed volume compliance, changed surface gap."""
import c44_contact as c
import c44_run as r
import c44_direct as direct
from c44_profile import out
import numpy as np

def detail(target,params,model,ids,n=32,m=88,own=10):
    folder=out/target
    folder.mkdir(exist_ok=True)
    np.savetxt(folder/'profile.txt',np.atleast_2d(params),fmt='%.10g')
    c.profile=params
    r.out=direct.out=folder
    for i in ids:
        print(target,i,flush=True)
        r.run(r.coarse,n,m,(i,),own)
        direct.direct(model,r.coarse,n,m,i,own)
def trials():
    a=np.loadtxt(out/'search27.csv',delimiter=',',skiprows=1)
    model=direct.Full(.52)
    for j in [0,1,2]:
        detail('trial'+str(j),a[j,:8],model,[20743,18554])
if __name__=='__main__':trials()
