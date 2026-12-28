# SPDX-License-Identifier: MIT OR Apache-2.0
"""Run the two requested seats first. All contact fields saved without geometry."""
from c43_contact import *
from time import perf_counter
import csv
coarse='0.76_9_24_1'
fine='0.52_13_34_1'
def original():
    with (out/'original.csv').open('w',newline='') as file:
        w=csv.writer(file)
        w.writerow('case jaw own_um n P_N normal_N peak_MPa area_mm2 upper_MPa lower_MPa side_MPa halfwidth_mm centroid_mm residual_nm upper_gap_mm lower_gap_mm'.split())
        for name,err in [('fine',10),('tight',5)]:
            d=data(name)
            for i,j in [(19301,0),(20743,2)]:
                for n in [48,72]:
                    p=patch(d,i,j,c=.032,n=n)
                    w.writerow([i,j+1,err,n,d['P'][i,j],d['normal'][i,j],*p])
                    print(i,j+1,n,'old peak and upper',p[0],p[2],flush=True)
                y,s,q,bound=patch(d,i,j,c=.032,n=72,field=True)
                np.savez(out/f'original_{i}_{err}.npz',y=y,s=s,q=q,bound=bound,beta=d['b'][i,j])
def run(tag,n,m,ids=(19301,20743),own=10,rod=552):
    fe=getfe(tag)
    d=data('fine' if own==10 else 'tight')
    prefix=f'{tag}_{n}_{m}_{own}_{rod}'
    for i in ids:
        start=perf_counter()
        jaws,state,hist=coupled(d,i,fe,n,m,own*.001,rod)
        print(i,tag,n,m,own,'iterations',len(hist),'last',hist[-1],'elapsed',perf_counter()-start,flush=True)
        result=[]
        for j,g in enumerate(jaws):
            active=g.active;mask=g.allowed.reshape(n,m)
            topcell=mask&~np.roll(mask,-1,axis=0);topcell[-1]=mask[-1]
            floor=mask&~np.roll(mask,1,axis=0);floor[0]=mask[0]
            p=g.f.reshape(n,m)/g.area
            roll=g.dr*g.c+g.dz*g.s
            tilt=np.interp(g.b0,g.g,(roll.reshape(n,m)[:,-1]-roll.reshape(n,m)[:,0]))/(g.dv*(m-1))
            q,th,B=g.y
            T=1900+6500*(state[18]-q-g.own)
            g.up=topcell.ravel()
            result.append([j+1,g.f@g.P,g.f@g.H,g.f.sum(),B,T,q,np.rad2deg(th),p.max(),active.sum()*g.area,
                p[topcell].max(),p[floor].max(),p[:,[0,-1]].max(),g.f@g.lat/g.f.sum(),tilt*1000,
                np.rad2deg(g.f@g.b/g.f.sum()),np.min((g.end-g.b)[active])*g.R,
                np.min(g.b[active])*g.R,d['P'][i,j],d['normal'][i,j]])
        name=f'{i}_{prefix}'
        keys='f b gap allowed active up lat dr dz ca hx hz load end'
        np.savez_compressed(out/(name+'.npz'),case=i,tag=tag,state=state,mu=g.mu,n=n,m=m,area=g.area,
                du=g.du,dv=[v.dv for v in jaws],hist=hist,own=own,results=result,
                **{k:np.stack([getattr(v,k) for v in jaws]) for k in keys.split()})
        np.savetxt(out/(name+'.csv'),result,delimiter=',',fmt='%.10g',comments='',header=
              'jaw,P_N,H_N,normal_N,cam_N,tie_N,q_mm,theta_deg,peak_MPa,area_mm2,upper_MPa,lower_MPa,side_MPa,centroid_mm,roll_mrad,beta_deg,last_arc_mm,first_arc_mm,old_P_N,old_normal_N')
        print(np.round(np.array(result)[:,[0,1,8,10,12,13,14]],3),flush=True)
if __name__=='__main__':original()

