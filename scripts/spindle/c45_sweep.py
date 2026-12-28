# SPDX-License-Identifier: MIT OR Apache-2.0
"""Identical row order, stop and materials to 4a.4. No filtering before solving."""
from c45 import *
import c44_population as population
import c44_check as compare
import c44_stats as stats
import c44_verify as verify

def matrix():
    p=select(np.loadtxt(out/'refined.txt'))
    population.chosen=p
    population.out=out
    population.population(threads=9)
    stats.out=out
    for own in (10,5):
        stats.stats(own)
    verify.verify(out)
    compare.chosen=p
    compare.out=out
    compare.check()
def refine():
    p=select(np.loadtxt(out/'refined.txt'))
    s=Sweep(27,32,threads=7)
    for own in (10,5):
        a=np.loadtxt(out/f'cases{own}.csv',delimiter=',',skiprows=1)
        assert (a[:,1]==1).all()
        scope=(a[:,2]>0)&(a[:,3]<=.1)&(a[:,5]>=.95)
        flag=scope&((a[:,7]>2770)|(a[:,8:11].max(1)>0))
        ids=np.unique(np.r_[np.flatnonzero(flag),targets,guards])
        v,j=s.run([p],ids,own)
        r=j[0,:,:,5:9].max(1)
        z=np.column_stack([ids,v[0,:,0],a[ids,7:11],r,flag[ids]])
        np.savetxt(out/f'flags{own}.csv',z,delimiter=',',header='case,iterations,peak1,upper1,lower1,side1,peak2,upper2,lower2,side2,flagged',comments='',fmt='%.9g')
        print(own,len(z),sum(z[:,1]<=0),sum(r[:,0]>2770),(r[:,1:]>0).sum(0),r[:,0].max(),ids[r[:,0].argmax()],flush=True)
if __name__=='__main__':matrix();refine()
