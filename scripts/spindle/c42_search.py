# SPDX-License-Identifier: MIT OR Apache-2.0
from c42_solve import *
def screen():
    q,f=cases()
    i=np.flatnonzero((q[:,0]<=.10)&(q[:,0]!=.08))
    m=np.random.default_rng(42).choice(i,104,replace=False)
    ix=np.r_[m,[0,24,3150,3199,6400,9599,18554,19679,18397,20743]]
    ix=ix[q[ix,0]<=.10]
    np.savetxt(out/'screen_ids.txt',ix,fmt='%d')
    with open(out/'search.csv','w') as file:
        print('z,r,draw,pack,k,minpull,maxN,minangle,upper_margin_deg,min_arc_mm,pressure_proxy,maxT,camRear,camFront,err',file=file)
        for z in np.arange(13.5,16.1,.5):
            fe=mesh(z)
            pars=np.array(list(product([.83,.84,.85,.86],[2000,2150,2300],[11700,11850,12000],[5.,6.5,8.])))
            for par in np.array_split(pars,6):
                r,d,p,k=np.repeat(par,len(ix),axis=0).T[:,:,None]
                ii=np.tile(ix,len(par))
                v=solve(q[ii],fe,z,r,p,d,k*1000,frictions=f[ii].T[:,:,None])
                beta=v['b'];R=q[ii,6,None]
                hi=v['end']-beta
                arc=R*np.sin(np.deg2rad(np.minimum(beta,hi)))
                w=np.sqrt(4*v['normal']/7.4/(np.pi*115385*(1/r-1/R)))
                for j,u in enumerate(par):
                    a=slice(j*len(ix),(j+1)*len(ix))
                    c=v['zc'][a]-v['v'][a]-z
                    print(z,*u,v['P'][a].sum(1).min(),v['normal'][a].max(),beta[a].min(),hi[a].min(),(arc-w)[a].min(),(2*v['normal'][a]/(7.4*np.pi*w[a])).max(),v['T'][a].max(),c.max()+.4,c.min()-.4,max(v['err'][a]),sep=',',file=file)
if __name__=='__main__':screen()



