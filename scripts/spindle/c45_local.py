# SPDX-License-Identifier: MIT OR Apache-2.0
from c45_search import *
def local():
    rng=np.random.default_rng(451)
    p=rng.uniform([0,.1,3,5,6,8,19,.956],[3,4,8,11,13,15,36,.998],(1400,8))
    p[:,0:2]*=np.array([[.7,.8]])
    p[:,4:6]=p[:,3:4]+rng.uniform(-1,3,(len(p),2))
    p=np.round(p,3)
    p=p[CubicSpline(knots,p[:,:6],axis=1,bc_type='clamped')(np.linspace(26,75,101)).min(1)>=0]
    s=Sweep(23,22,8)
    a=score(s,p,targets,1)
    a[:,8]=np.max(a[:,9:13]-[100,0,0,0],1)+.1*a[:,9:13].mean(1)+a[:,13:17].max(1)+.04*a[:,17:21].max(1)
    a=save(a,targets,'local')
    p=a[:55,:8]
    s=Sweep(30,32,8)
    a=score(s,p,targets+guards,2)
    a[:,8]=np.max(a[:,9:13]-[100,0,0,0],1)+.22*a[:,9:19].max(1)+a[:,19:29].max(1)+.1*a[:,29:39].max(1)
    a=save(a,targets+guards,'local2')
    save(score(Sweep(44,36,8),a[:8,:8],targets+guards,3),targets+guards,'dense')
if __name__=='__main__':local()
