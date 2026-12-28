# SPDX-License-Identifier: MIT OR Apache-2.0
"""Assemble reproducible jobs. All 4a.5 flagged IDs are retained in the index."""
from c46_profile import *
import json,csv
def groups():
    d=np.load(old/'all_21_20_10.npz')['rows']
    flagged=np.loadtxt(old/'confirm.csv',delimiter=',',skiprows=1)
    mapping=[];jobs=[]
    n,m=30,72
    for own in (10,5):
        ids=flagged[flagged[:,0]==own,1].astype(int)
        bins={}
        for i in ids:
            assert d[i,6]==1.
            # When R=1 the two identical square roots in cz cancel exactly.
            key=tuple(np.delete(d[i],7))
            bins.setdefault(key,[]).append(int(i))
        for ids0 in bins.values():
            leader=22572 if 22572 in ids0 else min(ids0)
            for i in ids0:mapping.append([own,i,leader])
        # Warm start from a like angular pattern. Correction is updated with actual 3D loads.
        reps=sorted({r[2] for r in mapping if r[0]==own},key=lambda i:(i!=22572,d[i,12],-d[i,1],-d[i,2]))
        for i in reps:
            if i==22572 and own==10:continue
            base='mid/22572_10_30_72.npz'
            if jobs:
                similar=min(jobs,key=lambda a: (d[a[0],12]!=d[i,12],a[1]!=own,d[a[0],1]!=d[i,1],d[a[0],2]!=d[i,2]))
                if d[similar[0],12]==d[i,12]:base=f'lobes/{similar[0]}_{similar[1]}_30_72.npz'
            jobs.append([i,own,n,m,base,False])
    np.savetxt(out/'index.csv',mapping,fmt='%d',delimiter=',',header='spread,case,leader',comments='')
    return jobs
def build():
    plans={
        'fine':[{'folder':'fine','rows':[[22572,10,44,120,'old',True],[22572,10,36,88,'fine/22572_10_44_120.npz',False],[22572,10,54,144,'fine/22572_10_44_120.npz',False]]}],
        'mid':[{'folder':'mid','rows':[[22572,10,36,88,'old',False],[22572,10,44,120,'old',False],[22572,10,30,72,'mid/22572_10_36_88.npz',False]]},
               {'folder':'lobes','rows':groups()}],
        'coarse':[{'folder':'coarse','rows':[[22572,10,36,88,'repeat',False],[22572,10,44,120,'coarse/22572_10_36_88.npz',False]]}]}
    for key,jobs in plans.items():
        for seq,payload in enumerate(jobs):
            f=out/f'{key}_{seq}.json'
            if not f.exists():f.write_text(json.dumps(payload))
    print(len(plans['mid'][1]['rows'])+1,'distinct unclipped equilibria',flush=True)
if __name__=='__main__':build()
