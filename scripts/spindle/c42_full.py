# SPDX-License-Identifier: MIT OR Apache-2.0
from c42_solve import *
def evaluate(z,r,k,p,d,h=.94,err=10,save=None):
    q,fr=cases()
    if save:
        m=q[:,2]==.95
        v=q[m].copy();v[:,2]=.90
        q=np.vstack([q,v]);fr=np.vstack([fr,fr[m]])
    a=batch(q,fr,mesh(z,.83,h),z,r=r,pack=p,draw=d,stiff=k*1000,error=err*.001)
    if save:np.savez(out/(save+'.npz'),rows=q,fr=fr,**a)
    for mu in [.1,.14]:
        b=(q[:,0]>.1)==(mu>.1)
        for life in ([1.,.95,.9] if save else [0]):
            m=b&(q[:,2]==life if life else True)
            span=a['zc'][m]-z-a['v'][m]
            load=a['P'][m].sum(1)
            ang=a['end'][m]-a['b'][m]
            vals=[*map(float,[z,r,k,p,d,h,err,mu,life]),load.min(),load.max(),a['normal'][m].max(),ang.min(),(ang.min(1)<=0).sum(),a['b'][m].min(),a['b'][m].max(),a['T'][m].max(),a['pin'][m].max(),a['Ma'][m].max(),a['M'][m].max(),np.linalg.norm(a['x'][m],axis=1).max(),span.min()-.4,span.max()+.4,a['v'][m].min(),a['v'][m].max(),a['err'][m].max(),a['local'][m].max()]
            print(*vals,sep=',',flush=True)
if __name__=='__main__':
    print('z,r,k,pack,draw,h,own,mu,life,minpull,maxpull,N,angleMargin,centresOut,bMin,bMax,T,pin,Ma,M,float,front,rear,vmin,vmax,err,local')
    for z,k in [(14.5,6.5),(14,5),(15,5),(13.5,5),(15.5,5),(16,5),(14.5,5),(14.5,8)]:
        evaluate(z,.83,k,11700,2300)

