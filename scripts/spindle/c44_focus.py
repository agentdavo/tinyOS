# SPDX-License-Identifier: MIT OR Apache-2.0
"""Second search, separating the open-edge constraint from the finite lateral grid."""
from c44_batch import *
from itertools import product
def focus():
    pars=np.array(list(product([1.5,2.5,3.5,4.5],[43.,46.],[10.,13.,16.],[6.,9.,12.],[57.,60.,63.],[27.,31.],[22.,27.,32.],[.985,.998])))
    ids=[20743,18554,19301]
    for n,m in [(18,14),(25,26)]:
        test=Sweep(n,m)
        v,j=test.run(pars,ids)
        peak=j[:,:,:,5].max(2);edge=j[:,:,:,6:8].max((2,3))
        gap=j[:,:,:,9].min(2)
        score=peak.max(1)+.23*peak[:,1]+edge.max(1)*3+np.maximum(.075-gap[:,0],0)*6000
        score[(v[:,:,0]<=0).any(1)]=1e6
        rank=np.argsort(score)
        a=np.column_stack([pars,score,peak,edge,gap,j[:,:,:,8].max(2)])[rank]
        np.savetxt(out/f'focus{n}.csv',a,delimiter=',',fmt='%.9g',header='amplitude,centre,sigma,drop,start,span,crown,shape,score,'+','.join(f'{k}_{i}' for k in ['peak','arc','gap','side'] for i in ids),comments='')
        print(n,np.round(a[:3,:12],3),flush=True)
        pars=pars[rank[:90]]
if __name__=='__main__':focus()
