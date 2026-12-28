# SPDX-License-Identifier: MIT OR Apache-2.0
"""4a.4 full coupled sweeps. Row ID = zero-based index of the 4a.2 fine matrix."""
from c44_batch import Sweep,out,np,time
chosen=(2.5,43.,9.,7.,61.,27.,38.,.96)
def population(n=21,m=20,threads=10):
    sweep=Sweep(n,m,threads)
    for own in (10,5):
        st=time.perf_counter()
        rows=sweep.rows
        vs=[];js=[]
        for start in range(0,len(rows),2000):
            ids=np.arange(start,min(start+2000,len(rows)))
            v,j=sweep.run([chosen],ids,own=own)
            vs.append(v[0]);js.append(j[0])
            print(own,start,len(ids),round(time.perf_counter()-st,1),sum(v[0,:,0]<=0),flush=True)
        v=np.concatenate(vs);j=np.concatenate(js)
        np.savez_compressed(out/f'all_{n}_{m}_{own}.npz',rows=rows,v=v,j=j,profile=chosen,own=own)
        print(own,'done',np.unique(v[:,0],return_counts=True),flush=True)
if __name__=='__main__':population()
