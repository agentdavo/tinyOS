# SPDX-License-Identifier: MIT OR Apache-2.0
"""Probe the original tolerance matrix plus independent harmonics at admissible mean sizes."""
from c41_solve import *
def matrix():
    rows=np.array(list(grid()))
    a=np.column_stack([rows,rows[:,8],rows[:,8]])
    cases=[]
    for i,(mu,speed,life,R,h,l,m) in enumerate(product([.06,.08,.1,.14],[0,1],[1,.95],[.9,.95,1.],[.3,.4,.5],[1,2,3],[1,7,21,42])):
        cases.append((mu,speed,life,9.,10.,17.5,R,h,l,0.,0.,0.,m,l,l))
    # Separate orders on groove depth and bore, including one surface true.
    gen=np.random.default_rng(41140)
    for mu,speed,life,al,gl,bl in product([.06,.08,.1,.14],[0,1],[1,.95],range(4),range(4),range(4)):
        for k in range(3):
            cases.append((mu,speed,life,gen.choice([9.,9.025]),10.,gen.choice([17.415,17.5,17.585]),
                gen.choice([.9,.95,1.]),gen.choice([.3,.4,.5]),al,*gen.uniform(0,2*np.pi,3),gen.integers(1,63),gl,bl))
    return np.vstack([a,cases])
def classify(q,d):
    return (d['err']<1.e-6)&(d['local']<1)&(d['b']>0).all(1)&(d['P']>0).all(1)&(d['end']<=90).all(1)&(d['b']<d['end']).all(1)
def show(q,d):
    valid=classify(q,d)
    print('max err, local, unconverged',d['err'].max(),d['local'].max(),sum(d['err']>=1e-6))
    for mu in [.06,.08,.10,.14]:
        m=q[:,0]==mu;ok=valid&m
        def ext(x):return [x[ok].min(),x[ok].max()]
        print(mu,sum(m),sum(ok),sum(m&(d['b']>=d['end']).any(1)),sum(m&(d['end']>90).any(1)),np.round([*ext(d['P'].sum(1)),*ext(d['P']),*ext(d['b']),*ext(d['gam']),np.linalg.norm(d['x'][ok],axis=1).max()*1000,d['normal'][ok].max(),d['T'][ok].max(),d['Ma'][ok].max(),*ext(d['v']),d['stop'][ok].max()],4),flush=True)
def run(style,name,q,**kw):
    blocks=[]
    for sub in np.array_split(q,1+len(q)//1450):
        d=solve(sub,style,**kw)
        blocks.append(d)
    d={k:np.concatenate([b[k] for b in blocks]) for k in blocks[0]}
    print(name,len(q),flush=True)
    show(q,d)
    np.savez(out/(name+'.npz'),rows=q,valid=classify(q,d),**d)
if __name__=='__main__':
    q=matrix()
    for style in ['rock','rib']:
        run(style,style,q)
    for style in ['rock','rib']:
        run(style,style+'_control',q[:17392],station='old')

