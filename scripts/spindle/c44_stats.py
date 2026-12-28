# SPDX-License-Identifier: MIT OR Apache-2.0
"""Population diagnostics and per-jaw / load trace. All original case IDs retained."""
import csv
import numpy as np
from c44_profile import out
def stats(own, n=21,m=20):
    d=np.load(out/f'all_{n}_{m}_{own}.npz')
    q,v,j=d['rows'],d['v'],d['j']
    ok=(v[:,0]>0)&np.isfinite(j).all((1,2))
    ids=np.arange(len(q))
    mu=q[:,[0,15,16,17]].max(1)
    band=mu<=.1
    p=j[:,:,0];pull=p.sum(1)
    peak=j[:,:,5].max(1);edge=j[:,:,6].max(1);lower=j[:,:,7].max(1);side=j[:,:,8].max(1)
    cam=np.linalg.norm(v[:,4:6],axis=1)*1000
    # Equal moment arms assumed as in an annulus estimate. Compare with 4a.2.
    eccentric=np.abs(p@np.exp(1j*np.arange(6)*np.pi/3))*9.7
    force=((pull-4000)*9.3555-eccentric)/70
    gap=j[:,:,9].min(1)*1000
    # A sufficient geometric subset with B,G,L inside limits even with local variation.
    b,g,l=q[:,3:6].T
    inside=(np.abs(b-9.0125)+.025*(q[:,14]>0)<=.0375001)&(np.abs(g-10)+.025*(q[:,13]>0)<=.0250001)&(np.abs(l-17.5)+.015*(q[:,8]>0)<=.1000001)
    # Global loaded-end angle <=90 on the entire circumference by independent extrema.
    e=b-.025*(q[:,14]>0);gg=g+.025*(q[:,13]>0)
    for k in range(15):e=b-.025*(q[:,14]>0)+(q[:,7]+1-np.sqrt(1-(e-gg+1)**2))/np.sqrt(3.)
    inside &= (e>=gg-q[:,6])
    print('spread',own,'not solved',sum(~ok),ids[~ok][:15],'u max',v[ok,2].max(),'max resid',v[ok,1].max(),'penetration',j[ok,:,15].max(),flush=True)
    header='case,converged,size_subset,mu_max,speed_ratio,life,pull_N,peak_MPa,open_MPa,floor_MPa,side_MPa,centre_um,cam_um,face_N_at70,J1_N,J2_N,J3_N,J4_N,J5_N,J6_N'
    np.savetxt(out/f'cases{own}.csv',np.column_stack([ids,ok,inside,mu,q[:,1:3],pull,peak,edge,lower,side,gap,cam,np.where(q[:,1]==0,force,np.nan),p]),delimiter=',',header=header,comments='',fmt='%.9g')
    with (out/f'summary{own}.csv').open('w',newline='') as stream:
        w=csv.writer(stream)
        w.writerow('set,total,solved,over2770,open,floor,side,below12400,peak,peak_id,open_max,open_id,pmin,pmin_id,pmax,jmin,jmax,cam_max,face70_min'.split(','))
        for code,A in [('all',ids>=0),('bounded',inside)]:
            for kind,B in [('working',band),('challenge',~band)]:
                for life in [1.,.95,.9]:
                    a=A&B&(q[:,2]==life);b0=a&ok;k=ids[b0]
                    if not len(k):continue
                    z=[code+'_'+kind+'_'+str(life),sum(a),len(k),sum(peak[k]>2770),sum(edge[k]>0),sum(lower[k]>0),sum(side[k]>0),sum(pull[k]<12400),
                        peak[k].max(),k[peak[k].argmax()],edge[k].max(),k[edge[k].argmax()],pull[k].min(),k[pull[k].argmin()],pull[k].max(),p[k].min(),p[k].max(),cam[k].max(),force[b0&(q[:,1]==0)].min()]
                    w.writerow([z[0],*['%.7g'%x for x in z[1:]]])
        for name,a in [('working',band),('bounded',inside&band),('challenge',~band)]:
            k=ids[ok&a&(q[:,2]>=.95)]
            for metric,b0 in [('peak',peak),('open',edge),('side',side)]:
                u=k[np.argsort(-b0[k])[:6]]
                print(name,metric,u,b0[u].round(1),flush=True)
    for i in (20743,18554,19301):
        print(i,np.round([pull[i],peak[i],edge[i],side[i],gap[i]],2))
if __name__=='__main__':
    for own in (10,5):
        if (out/f'all_21_20_{own}.npz').exists():stats(own)
