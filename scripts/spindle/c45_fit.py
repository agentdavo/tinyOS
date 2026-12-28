# SPDX-License-Identifier: MIT OR Apache-2.0
"""Refine candidate curvatures in the region around the low-angle hot spot."""
from c45_search import *
def fit():
    rng=np.random.default_rng(452)
    p=rng.uniform([0,0,2.5,6.4,7,7,19,.95],[.9,1.3,6.8,10,12,14,38,.999],(620,8))
    p[:,4]=p[:,3]+rng.uniform(-.6,2.3,len(p))
    p[:,5]=p[:,4]+rng.uniform(-2,3,len(p))
    p=np.round(p,3)
    p=p[CubicSpline(knots,p[:,:6],axis=1,bc_type='clamped')(np.linspace(26,75,200)).min(1)>=0]
    s=Sweep(30,32,threads=6)
    vv,j=s.run(p,[22572])
    score1=j[0:,:, :,5].max((1,2))+.1*j[:,:,:,8].max((1,2))
    score1[vv[:,0,0]<=0]=1e6
    p=p[np.argsort(score1)[:50]]
    rows=targets+guards[:3]
    a=score(s,p,rows,2)
    a[:,8]=np.max(a[:,9:13]-[55,-95,-40,0],1)+.35*a[:,9]+.12*a[:,9:16].max(1)+a[:,16:23].max(1)+.06*a[:,23:30].max(1)
    a=save(a,rows,'opt')
    save(score(Sweep(44,36,6),a[:8,:8],targets+guards,3),targets+guards,'opt2')
if __name__=='__main__':fit()
