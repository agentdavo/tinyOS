# SPDX-License-Identifier: MIT OR Apache-2.0
"""Re-solve both jaw spreads for every inherited row, smooth and with imposed waviness."""
from c47 import *
import c44_stats as stats
import c44_verify as verify
import time
def sweep(s,tag,pr):
    folder=out/tag
    folder.mkdir(exist_ok=True)
    bind(pr)
    for own in (10,5):
        t=time.monotonic()
        rows=s.rows
        dest=folder/f'all_21_20_{own}.npz'
        if dest.exists():
            assert np.array_equal(np.load(dest)['profile'],pr)
        else:
            # Exactly duplicate rows, including all four frictions, get a single solution.
            # The initial seed has to match too.
            keys=np.c_[rows,s.seeds.reshape(len(rows),-1)]
            _,ids,inv=np.unique(keys,axis=0,return_index=True,return_inverse=True)
            vs=[];js=[]
            for start in range(0,len(ids),2000):
                chunk=ids[start:start+2000]
                v,j=s.run([pr],chunk,own=own)
                vs.append(v[0]);js.append(j[0])
                print(tag,own,start,len(ids),round(time.monotonic()-t,1),flush=True)
            v=np.concatenate(vs)[inv.ravel()];j=np.concatenate(js)[inv.ravel()]
            np.savez_compressed(dest,rows=rows,v=v,j=j,profile=pr,own=own)
        stats.out=folder
        stats.stats(own)
    verify.verify(folder)
if __name__=='__main__':
    import sys
    p=np.loadtxt(out/'selected.txt')
    s=batch.Sweep(21,20,threads=8)
    for tag in sys.argv[1:]:
        sweep(s,tag,p if tag=='nominal' else np.r_[p[:6],.10,float(tag[4:])])
