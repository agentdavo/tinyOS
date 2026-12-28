# SPDX-License-Identifier: MIT OR Apache-2.0
"""Hold-out investigation. Check sensitivity of the selected profile to low-angle loading."""
from c44_population import chosen,Sweep,out,np
def guard():
    ids=[20743,18554,22572,21416,19679,19301]
    rng=np.random.default_rng(40442)
    params=np.array([rng.choice(p,1400) for p in ([1.5,2,2.5,3,4,5,6],[32,35,37,39,41,43],
            [10,12,14,16,18,20],[6,7,8,10],[59,60,61,62],[25,27,28],[24,28,32,36,38],[.94,.96,.985,.99])]).T
    for n,m,count in [(18,14,90),(27,24,15),(44,36,1)]:
        params=np.vstack([chosen,params])
        v,j=Sweep(n,m,threads=4).run(params,ids)
        p=j[:,:,:,5].max(2);e=j[:,:,:,6:8].max((2,3));s=j[:,:,:,8].max(2);g=j[:,:,:,9].min(2)
        loss=p.max(1)+.1*p.mean(1)+e.max(1)+np.maximum(.055-g.min(1),0)*4000
        if m>=24:loss+=.1*s.max(1)
        loss[(v[:,:,0]<=0).any(1)]=1e6
        order=np.argsort(loss)
        data=np.column_stack([params,loss,p,e,s,g])
        np.savetxt(out/f'guard{n}.csv',data[order],delimiter=',',fmt='%.8g',comments='',header='amp,centre,sigma,drop,start,span,crown,shape,loss,'+','.join(f'{k}_{i}' for k in ['peak','end','side','gap'] for i in ids))
        print(n,'original and best',data[[0,order[0]],:15].round(2),flush=True)
        params=params[order[:count]]
if __name__=='__main__':guard()
