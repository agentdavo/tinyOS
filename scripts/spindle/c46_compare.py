# SPDX-License-Identifier: MIT OR Apache-2.0
"""Conservative cell-overlap projection. Never average the peaks used for acceptance."""
from c46_profile import *
from itertools import combinations
import csv
def project(n,k):
    u=np.linspace(0,1,n+1)
    v=np.linspace(0,1,k+1)
    M=np.maximum(0,np.minimum(v[1:,None],u[None,1:])-np.maximum(v[:-1,None],u[None,:-1]))*n
    assert np.max(abs(M.sum(0)-1))<1e-10
    return M
def compare():
    f={}
    for tag in ('coarse','mid','fine','deep'):
        for path in (out/tag).glob('22572_10_*.npz'):
            a=dict(np.load(path));n=int(a['n']);m=int(a['m'])
            f[tag,n,m]=a['f'].reshape(6,n,m)
    with open(out/'changes.csv','w',newline='') as file:
        wr=csv.writer(file)
        wr.writerow(['from','to','all_L1_percent','worst_jaw_L1_percent','J2_L1_percent','max_normal_change_N'])
        for (k,x),(l,y) in combinations(sorted(f.items(),key=lambda t:(t[0][1],['coarse','mid','fine','deep'].index(t[0][0]))),2):
            if k[0]!=l[0] and k[1:]!=l[1:]:continue
            z=project(l[1],k[1])@y@project(l[2],k[2]).T
            d=np.abs(z-x).sum((1,2));ref=z.sum((1,2))
            wr.writerow(['_'.join(map(str,k)),'_'.join(map(str,l)),100*d.sum()/ref.sum(),
                          max(100*d/ref),100*d[1]/ref[1],max(abs(ref-x.sum((1,2))))])
if __name__=='__main__':compare()
