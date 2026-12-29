# SPDX-License-Identifier: MIT OR Apache-2.0
"""Confirm the bounded operating flags at higher resolution, and the entire 4a.6 outstanding list."""
from c47 import *
import sys
def recheck(tags):
    s=batch.Sweep(27,32,threads=8)
    prev=np.loadtxt(orig.out/'index.csv',delimiter=',',skiprows=1,dtype=int)
    for tag in tags:
        root=out/tag
        for own in [10,5]:
            d=np.loadtxt(root/f'cases{own}.csv',delimiter=',',skiprows=1)
            pr=np.load(root/f'all_21_20_{own}.npz')['profile']
            ids0=prev[prev[:,0]==own,1]
            use=(d[:,2]>0)&(d[:,3]<=.10)&(d[:,5]>=.95)
            flagged=use&((d[:,7]>2770)|(d[:,8:11].max(1)>0))
            ids=np.unique(np.r_[np.flatnonzero(flagged),ids0,targets,guards])
            result=[]
            for start in range(0,len(ids),500):
                z=ids[start:start+500]
                v,j=s.run([pr],z,own)
                x=j[0,:,:,5:9].max(1)
                result.append(np.column_stack([z,v[0,:,0],flagged[z],np.isin(z,ids0),*d[z,7:11].T,*x.T,j[0,:,:,9].min(1)]))
                print(tag,own,start,len(ids),flush=True)
            a=np.vstack(result)
            assert np.min(a[:,1])>0
            np.savetxt(root/f'flags{own}.csv',a,delimiter=',',comments='',fmt='%.10g',
                header='id,iterations,flag,previous,p1,open1,floor1,side1,p2,open2,floor2,side2,gap2')
            print('RESULT',tag,own,len(a),sum(flagged),sum(a[:,8]>2770),(a[:,9:12]>0).sum(0),
                  np.max(a[:,8]),a[a[:,8].argmax(),0],a[a[:,3]==1,8].max(),flush=True)
if __name__=='__main__':recheck(sys.argv[1:])
