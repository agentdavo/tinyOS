# SPDX-License-Identifier: MIT OR Apache-2.0
"""Numerical test matrix for 4a. All loads N, arm mm, error phases radians."""
from c4_share import *
from scipy.optimize import brentq
def grid():
    a=list(product([.06,.08,.10,.14],[0,1],[1,.95],[8.975,9.05],[9.975,10.025],[17.4,17.6],[.9,1],[.3,.5]))
    for i,x in enumerate(a):
        yield (*x,0,0,0,0,i%62+1)
        for j in (1,2,3):
            for k,(b,c) in enumerate(product(np.arange(4)*np.pi/2,[0,np.pi])):
                yield (*x,j,0,b,c,(1,21,7,42,30,15,5,31)[k])
    for mu,j,m in product([.06,.08,.10,.14],range(4),range(1,63)):
        yield (mu,0,1,9,10,17.5,.95,.4,j,0,0,0,m)
    gen=np.random.default_rng(4026)
    for _ in range(3600):
        x=a[gen.integers(len(a))]
        yield (*x,gen.integers(1,4),*gen.uniform(0,2*np.pi,3),gen.integers(1,63))
def face(M):
    rr,w=np.polynomial.legendre.leggauss(120)
    R=15.8+(rr+1)*1.925
    w=w*R
    def geom(a):
        alpha=np.arccos(np.clip(-a/R,-1,1))
        A=2*w@alpha;B=2*w@(R*np.sin(alpha));C=w@(R**2*(alpha+np.sin(alpha)*np.cos(alpha)))
        return (C+a*B)/(B+a*A),A/(2*np.pi*w.sum())
    e=geom(brentq(lambda a:geom(a)[1]-.9,0,19.65))[0]
    print('e90',e,'M',M)
    for L in (50,60,70):
        e1=brentq(lambda x:10000*x-1000*np.hypot(L,27+x)-M,0,19.65)
        ar=geom(brentq(lambda a:geom(a)[0]-e1,-19.64,200))[1]
        print(L,'F90 closed1000, Ftip, Ftip12k', (10000*e-M)/np.hypot(L,27+e),ar,(10000*19.65-M)/np.hypot(L,27+19.65),(12000*19.65-M)/np.hypot(L,27+19.65))
def run():
    q=np.array(list(grid()))
    for fixed in (False,True):
        groups=[solve(rows,fixed) for rows in np.array_split(q,16)]
        d={key:np.concatenate([z[key] for z in groups]) for key in groups[0]}
        assert np.max(d['err'])<1e-6
        valid=(d['end']>=d['b']).all(1)&(d['end']<=90).all(1)
        print(fixed,len(q),valid.sum(),d['err'].max(),flush=True)
        for mu in (.06,.08,.10,.14):
            for lob in range(4):
                s=(q[:,0]==mu)&(q[:,8]==lob)
                v=s&valid
                def pair(x):return x[v].min(),x[v].max()
                print(mu,lob,sum(s),sum(v),np.round([*pair(d['P'].sum(1)),*pair(d['P']),*pair(d['b']),1000*np.linalg.norm(d['x'][v],axis=1).max(),d['normal'][v].max(),d['M'][v].max()],3))
        if fixed:continue
        np.savez(out/'seating.npz',q4=q,valid=valid,**d)
        for k,v in d.items():print(k,round(v[valid].min(),5),round(v[valid].max(),5))
        for lob in range(4):
            s=(q[:,8]==lob)&valid&(q[:,0]<=.10)
            i=np.argmax(s*d['P'].max(1))
            print('max',lob,i,np.round(q[i],5),np.round(d['P'][i],1),np.round(d['b'][i],1),np.round(d['x'][i]*1000,1))
        print('M static',d['M'][valid&(q[:,1]==0)].max())
        face(d['M'][valid&(q[:,1]==0)].max())
        rows=q.copy();rows[:,2]=.90
        print('90pct',min(solve(rows[:2048])['P'].sum(1)))
if __name__=='__main__':run()
