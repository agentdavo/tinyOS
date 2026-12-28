# SPDX-License-Identifier: MIT OR Apache-2.0
from c45 import *
def score(sweep,pp,ids,stage):
    vv,j=sweep.run(pp,ids)
    peak=j[:,:,:,5].max(2)
    ends=j[:,:,:,6:8].max((2,3))
    side=j[:,:,:,8].max(2)
    gap=j[:,:,:,9].min(2)
    loss=peak[:,:4].max(1)+.22*peak[:,:4].mean(1)+.28*peak.max(1)
    loss+=1.5*ends.max(1)+4000*np.maximum(0,.058-gap[:,2])
    if stage>=2:loss+=.22*side.max(1)
    loss[(vv[:,:,0]<=0).any(1)]=1e7
    z=np.column_stack([pp,loss,peak,ends,side,gap])
    return z
def save(a,ids,name):
    a=a[np.argsort(a[:,8])]
    np.savetxt(out/f'{name}.csv',a,delimiter=',',fmt='%.10g',comments='',header='a26,a37,a48,a57,a65,a75,b,k,loss,'+','.join(f'{k}_{i}' for k in ['peak','arc','side','gap'] for i in ids))
    print(name,np.round(a[:3,:13],3),flush=True)
    return a
def search():
    rng=np.random.default_rng(450)
    pp=np.array([rng.uniform(a,b,2400) for a,b in [(0,10),(0,11),(3,14),(4,15),(4,16),(7,17),(16,38),(.95,.999)]]).T
    pp=np.round(pp,3)
    pp=pp[CubicSpline(knots,pp[:,:6],axis=1,bc_type='clamped')(np.linspace(26,75,60)).min(1)>=0]
    pp=np.vstack([base,pp])
    for stage,(n,m,num,ids) in enumerate([(18,14,130,targets),(23,22,30,targets+guards[:3]),(30,32,8,targets+guards),(44,36,1,targets+guards)]):
        sweep=Sweep(n,m,threads=9)
        a=save(score(sweep,pp,ids,stage),ids,f'search{stage}')
        pp=np.vstack([base,a[:num,:8]])
if __name__=='__main__':search()
