# SPDX-License-Identifier: MIT OR Apache-2.0
"""Cam load line and independent pack sensitivity. Reduced, common test set."""
from c41_stress import *
def run():
    q=matrix()
    sel=np.unique(np.r_[np.arange(0,len(q),31),443,8443,2043,3643,16953,14677,16673,15793,20460,19679,20067])
    sample=q[sel]
    for k in ['rock','rib']:
        for z,x in [(18,4.10),(18.25,4.10),(18.5,4.10),(19,4.10),(18,4.35),(18.5,4.35),(19.,4.35),(18.2,4.6),(18.1,4.75),(18.3,4.15)]:
            fe=model(k,z,x,.12)
            np.savez(out/f'{k}_probe.npz',**fe)
            d=solve(sample,k,'probe')
            v=classify(sample,d)&(sample[:,0]<=.10)
            f=d['F'][v].reshape(-1,7)
            mx,j,l=bound(fe['sigma'],f)
            print('station',k,z,x,round(mx,1),np.round(fe['coord'][l],3),'P max',round(d['P'][v].max()),'normal',round(d['normal'][v].max()),'exit',sum((d['b']>d['end']).any(1)),flush=True)
        for trial in [dict(pack=12100*.95,wear=1.),dict(draw=3640*.95),dict(pack=12100*.90,draw=3640*.90),dict(stiff=12000),dict(stiff=25000),dict(fixed=True)]+([dict(drag=0),dict(reset=2),dict(reset=-2)] if k=='rock' else [dict(seat=.5),dict(seat=1.5)]):
            rows=sample.copy();rows[:,2]=1
            d=solve(rows,k,**trial);v=classify(rows,d)
            print('variant',k,trial,'count',sum(v),'bad eq',sum(d['err']>=1e-6),'pull min/max, peak jaw, N, max stop',np.round([d['P'][v].sum(1).min(),d['P'][v].sum(1).max(),d['P'][v].max(),d['normal'][v].max(),d['stop'][v].max()],2),flush=True)
if __name__=='__main__':run()
