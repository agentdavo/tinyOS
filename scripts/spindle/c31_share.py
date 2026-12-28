# SPDX-License-Identifier: MIT OR Apache-2.0
"""Linearised common travel about each equilibrium. Physical units N, mm, µm."""
import json, csv
from itertools import product
import numpy as np
from c31_shape import out,p
import psc_float as k
def cases(m=7,exc=False):
    data=k.grid(m)
    B,G,R,L=data
    C,Z,end=k.geometry(data)
    values=[]
    u=(.14,) if exc else (.06,.1)
    for c,pin,g,F,spin,offset,life in product(u,u,u,(3600,4000),(0,55.142),(-1.2,1.2),(.90,1)):
        a=k.solve(data,c,F,spin,offset=offset,pivot_mu=pin,flank_mu=g,stack_factor=life)
        P,deg,q,slide,turn,N,_,_,_,Fs,Fc,err=a
        b=np.radians(deg)
        # Work-conjugate force mode per unit axial jaw pull.
        v=Fs/P
        slope=1/np.tan(b-np.arctan(g))
        h=.0001
        rate=life*k.npair*(k.disc(k.s0-(q-h)/k.ns)-k.disc(k.s0-(q+h)/k.ns))/(2*h*1000)
        rate+=F*(k.clamp.disc(.21302319057+(slide+h)/35)-k.clamp.disc(.21302319057+(slide-h)/35))/(2*h*1000*k.clamp.disc(.21302319057))
        values.append(np.broadcast_arrays(P,b,N*6/P,B,G,R,L,end,C+R*np.cos(b),spin,
                      v/np.tan(np.radians(k.cone)+np.arctan(c)),v,-slope,-1.,rate,q,turn,slide))
    return np.hstack(values)
def sharing(K,gap,P,rate):
    # Positive gap denotes a late jaw. Active-set elimination is exact for parallel linear springs.
    k6=np.broadcast_to(K[:,None],gap.shape)
    for _ in range(6):
        y=(P+np.sum(k6*gap,axis=1))/(rate+k6.sum(axis=1))
        if np.all((y[:,None]>=gap)|(k6==0)):break
        k6=np.where(y[:,None]>=gap,k6,0.)
    loads=k6*np.maximum(0,y[:,None]-gap)
    assert np.max(abs(P-rate*y-loads.sum(axis=1)))<1e-6
    return loads,y
def evaluate(data,delta,c_extra=0,runout=False):
    P,b,n,B,G,R,L,end,x,spin,*_=data
    vec=data[10:14].T
    mat=np.array(json.loads((out/'compliance.json').read_text())['compliance'])
    K=1/(1000*np.sum((vec@mat)*vec,axis=1)+c_extra)
    rate=data[14]
    phase=np.cos(np.arange(6)*np.pi/3)
    gap=np.zeros_like(P[:,None]*phase)
    if runout:gap+=(15+25/np.tan(b))[:,None]*phase
    # All 64 vertices for six exchangeable branches reduce to seven multiplicities.
    # The furthest load centroid occurs for contiguous active groups.
    low,high,top,ratio,minjaw,least=1e10,0,0,0,1e10,6
    extrema=[];moment=0;ecc=0;edge=1
    for i in range(7):
        z=gap.copy()
        if 0<i<6:
            z[:,:i]+=delta
            z-=z.mean(axis=1)[:,None]
        loads,y=sharing(K,z,P,rate)
        total=loads.sum(axis=1)
        peak=loads.max(axis=1)
        force=n*peak
        factor=6*peak/total
        moment0=x*abs(loads@np.exp(1j*np.arange(6)*np.pi/3))
        # Line half-width only screens proximity to a meridian edge.
        half=np.sqrt(4*force*k.lip*R/(R-k.lip)/(np.pi*k.Estar*2*x*np.arcsin(6.70/(2*x))))
        margin=R*np.minimum(b,end-b)-half
        for label,score in [('minP',-total),('maxP',total),('normal',force),('maxratio',factor),
                            ('front',peak),('edge',-margin),('moment',moment0),('ecc',moment0/total)]:
            j=score.argmax()
            extrema.append((label,score[j],np.r_[total[j],loads[j],force[j],K[j],y[j],moment0[j],data[:,j]]))
        low=min(low,min(total));high=max(high,max(total));top=max(top,max(force))
        ratio=max(ratio,max(factor));minjaw=min(minjaw,loads.min());least=min(least,np.count_nonzero(loads,axis=1).min())
        moment=max(moment,max(moment0));ecc=max(ecc,max(moment0/total));edge=min(edge,min(margin))
    print('spread,local extra compliance,runout, k range, P range, Nmax, peak/mean, min jaw, engaged, Mmax, eccentricity, edge',
       delta,c_extra,runout,np.round([K.min(),K.max(),low,high,top,ratio,minjaw,least,moment,ecc,edge],5),flush=True)
    return {label:max([e for e in extrema if e[0]==label],key=lambda e:e[1])[2] for label in sorted(set(e[0] for e in extrema))}
if __name__=='__main__':
    d=cases()
    store={}
    for spread in (0,1,10,20):
        res=evaluate(d,spread)
        for label,row in res.items():
            if label in ('normal','minP','moment'):print(label,np.round(row[:11],3))
            store[str(spread)+label]=row.tolist()
    for tag,data,extra,runout in [('run',cases(4),0,True),('extra',d,.01,False),('abuse',cases(4,True),0,False)]:
        for label,row in evaluate(data,20,extra,runout).items():store[tag+label]=row.tolist()
    (out/'sharing.json').write_text(json.dumps(store,indent=1))
    with (out/'sharing.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('case pull_N J1 J2 J3 J4 J5 J6 peak_normal_N K_N_um closure_um moment_Nmm P0_N beta_rad normal_ratio B G R L end_rad pitch spin cam_r cam_z tool_r tool_z rate_N_um q_mm swing_deg travel_mm'.split())
        for name,row in store.items():w.writerow([name,*row])
