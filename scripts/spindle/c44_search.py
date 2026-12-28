# SPDX-License-Identifier: MIT OR Apache-2.0
from c44_batch import *
def search():
    ids=[20743,18554,19301,15780,2043,7642,19679,19302]
    gen=np.random.default_rng(4044)
    pars=np.column_stack([gen.choice(p,1800) for p in ([0,.5,1,1.5,2,2.5,3,3.5],[40,43,46,49],[9,12,15,18],
                          [4,5,6,7,8,10,12,14],[55,57,59,61,63],[18,21,24,27,30],[18,22,26,30,34,38],[.96,.985,.995,.999])])
    pars=np.vstack([base,[1,44,11,6,60,22,26,.985],pars])
    for n,m in [(18,14),(27,24)]:
        test=Sweep(n,m)
        v,j=test.run(pars,ids)
        peak=j[:,:,:,5].max(2);edge=j[:,:,:,6:9].max((2,3))
        gap=j[:,:,:,9].min(2)
        metric=np.max(peak[:,:4],1)+np.max(peak,1)*.18+edge[:,:4].max(1)*3+np.maximum(.065-gap[:,0],0)*4800
        metric[(v[:,:,0]<=0).any(1)]=1e6
        rank=np.argsort(metric)
        a=np.column_stack([pars,metric,peak,edge,gap])[rank]
        np.savetxt(out/f'search{n}.csv',a,delimiter=',',fmt='%.9g',header='amplitude,centre,sigma,drop,start,span,crown,shape,score,'+','.join(f'{k}_{i}' for k in ['peak','edge','gap'] for i in ids),comments='')
        print(n,np.round(a[:5,:13],3),flush=True)
        pars=pars[rank[:100]]
if __name__=='__main__':search()
