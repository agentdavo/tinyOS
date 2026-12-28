# SPDX-License-Identifier: MIT OR Apache-2.0
"""Repeat 4a.5 flags on the capped shoulder and verify the actual row list."""
from c46_profile import *
def run():
    import c45_sweep as screen
    screen.out=out
    np.savetxt(out/'refined.txt',p)
    screen.Sweep=lambda n,m,threads:batch.Sweep(n,m,threads=3)
    screen.refine()
    a=np.loadtxt(old/'confirm.csv',delimiter=',',skiprows=1)
    s=batch.Sweep(44,36,threads=3)
    rows=[]
    for own in [10,5]:
        x=np.loadtxt(out/f'flags{own}.csv',delimiter=',',skiprows=1)
        ids=x[(x[:,6]>2770)|(x[:,7:10].max(1)>0),0].astype(int)
        assert set(ids)==set(a[a[:,0]==own,1].astype(int))
        v,j=s.run([p],ids,own)
        assert min(v[0,:,0])>0
        for i,r,q in zip(ids,j[0],v[0]):
            rows.append([own,i,*r[:,5:9].max(0),*q[:2]])
    np.savetxt(out/'confirm.csv',rows,delimiter=',',header='own,case,peak,open,floor,side,iterations,residual',comments='')
    print(len(rows),np.array(rows).max(0))
if __name__=='__main__':run()
