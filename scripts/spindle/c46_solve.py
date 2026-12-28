# SPDX-License-Identifier: MIT OR Apache-2.0
"""Contact iteration with direct volume feedback. No geometry files.
Cache contact starts only. Each accepted field has a fresh FE residual check.
"""
from c46_profile import *
from c44_contact import Jaw,linear,U,slope
from scipy.ndimage import map_coordinates
from functools import lru_cache
import time
@lru_cache(None)
def data(own):
    d=contact.data('fine' if own==10 else 'tight')
    return {k:d[k] for k in ['rows','fr','P','b','F','fx','fz']}
basis=contact.getfe('0.76_9_24_1')
def init(case,own,n,m):
    return [Jaw(data(own),case,j,basis,n,m,own*.001) for j in range(6)]
def resize(arr,n,m,N,M):
    if (n,m)==(N,M):return arr.copy()
    x,y=np.meshgrid((np.arange(n)+.5)*N/n-.5,(np.arange(m)+.5)*M/m-.5,indexing='ij')
    return map_coordinates(arr.reshape(N,M),[x,y],order=1,mode='nearest').ravel()
def seed(jaws,a):
    N,M=int(a['n']),int(a['m'])
    for i,g in enumerate(jaws):
        def interp(x):return resize(x,g.n,g.m,N,M)
        g.geometry(interp(a['dr'][i]),interp(a['dz'][i]))
        g.active=g.allowed&(interp(a['f'][i])>1.e-5)
        x,y=a['corr'][i,:-2].reshape(2,-1)
        g.corr=np.r_[interp(x),interp(y),a['corr'][i,-2:]]
def equilibrate(js,row):
    # Solve the active set with lagged normals, then refresh actual normals and pin directions.
    for outer in range(20):
        for it in range(35):
            state,changes=linear(js,row,552)
            if not changes:break
        assert not changes
        gap=angle=pin=0.;bad=0
        for g in js:
            oldb=g.b
            pin=max(pin,np.linalg.norm(g.oldpin-[g.pinx,g.pinz]))
            g.oldpin=np.array([g.pinx,g.pinz])
            g.geometry(g.dr,g.dz)
            bad+=np.count_nonzero(g.active&~g.allowed)
            angle=max(angle,np.max(abs(g.b[g.active]-oldb[g.active])))
            true=g.free-g.dr*g.c-g.dz*g.s+g.holder(g.f)
            gap=max(gap,-true[g.allowed].min(),np.max(abs(true[g.active])))
            g.active&=g.allowed
        if angle<4e-6 and not bad and pin<.02 and gap<1e-7:break
    assert outer<19 and state[18]<.32
    return state,[angle,pin,gap]
def feedback(full,js,stress):
    # The same local force map on identical jaws has the same displacement.
    out0=[];lookup={};st=[]
    for g in js:
        load=np.r_[g.hx*g.f,g.hz*g.f,g.load[-4:]]
        key=np.round(load,7).tobytes()
        if key not in lookup:
            corr=full.evaluate(g)
            lookup[key]=(corr,full.stress() if stress else [])
        a,b=lookup[key]
        out0.append(a);st.append(b)
    return np.array(out0),np.array(st)
def save(full,file,js,i,own,state,hist,st):
    n,m=js[0].n,js[0].m
    args={k:np.stack([getattr(g,k) for g in js]) for k in 'f b end allowed lat dr dz corr'.split()}
    np.savez_compressed(file,case=i,n=n,m=m,own=own,ne=full.mesh.ne,state=state,
        hist=hist,dv=[g.dv for g in js],stress=st,**args)
def solve(full,folder,i,own,n,m,start,stress=False,tol=1.6e-6):
    path=folder/f'{i}_{own}_{n}_{m}.npz'
    if path.exists():return path
    js=init(i,own,n,m)
    t=time.monotonic()
    if start is not None:
        with np.load(start) as prior0:seed(js,prior0)
    hist=[];res=[];fields=[]
    for it in range(18):
        state,bal=equilibrate(js,data(own)['rows'][i])
        Y,st=feedback(full,js,False)
        d=Y-np.stack([g.corr for g in js])
        err=0.
        for g,v in zip(js,d):
            x,z=v[:-2].reshape(2,-1)
            normal=x*g.c+z*g.s
            # Check also the contacts that might enter on a direct update.
            true=g.free-g.dr*g.c-g.dz*g.s+g.holder(g.f)-normal
            err=max(err,np.max(abs(normal[g.active])),-true[g.allowed].min(),abs(v[-2]+slope*v[-1]))
        peak=max(g.f.max()/g.area for g in js)
        hist.append([it,err,peak,*bal])
        print(path.name,it,round(err*1e6,3),round(peak,2),round(time.monotonic()-t,2),flush=True)
        if err<tol:
            if stress:_,st=feedback(full,js,True)
            save(full,path,js,i,own,state,hist,st)
            return path
        res=(res+[d.ravel()])[-5:]
        fields=(fields+[Y.ravel()])[-5:]
        r=np.array(res); gram=r@r.T
        weights=np.linalg.solve(gram+np.eye(len(r))*1e-11*gram.trace(),np.ones(len(r)))
        mix=(weights/weights.sum())@(np.array(fields)-.25*r)
        for g,c in zip(js,mix.reshape(6,-1)):g.corr=c
    raise ValueError(('FE residual',path,hist[-1]))
def run(full,folder,rows,original=False):
    path=out/folder;path.mkdir(exist_ok=True)
    bind()
    if original:contact.surface=prior.relief
    for row in rows:
        i,own,n,m,initial,stress,*opts=row
        if initial=='old':
            start=next((old/'refined').glob(f'direct_{i}_*.npz'))
        elif initial=='repeat':
            start=next((old/'repeat').glob(f'direct_{i}_*.npz'))
        else:start=out/initial if initial else None
        solve(full,path,i,own,n,m,start,stress,*opts)

