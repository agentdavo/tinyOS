# SPDX-License-Identifier: MIT OR Apache-2.0
"""Envelope of max principal tension across the full grid with convex upper bounds."""
import numpy as np
from itertools import product
from c31_shape import out
from c31_share import cases
import json
def recover():
    d=cases()
    P,rate=d[0],d[14]
    V=d[10:14].T
    C=np.array(json.loads((out/'compliance.json').read_text())['compliance'])
    K=1/(1000*np.sum(V*(V@C),axis=1))
    a=np.load(out/'influence.npz')
    S,D=a['S'],a['D']
    x,y,z=a['coords']
    r=np.hypot(x,y)
    def val(f,ix):
        Q=np.einsum('i,ijk->jk',f,S[:,ix,:])
        T=Q[:,[0,3,4,3,1,5,4,5,2]].reshape(-1,3,3)
        return np.linalg.eigvalsh(T)[:,-1],1000*np.linalg.norm(np.einsum('i,ijk->jk',f,D[:,ix,:]),axis=1)
    masks=[r>=0,(r>7)&(z>17.8)&(z<20.12),(r>7)&(z>14.88)&(z<16.1),r>=0]
    for delta in (0,1,10,20):
        for spin in [0,1]:
            take=(d[9]>0)==spin
            avg=K*P/(rate+6*K)
            # For each direction, both loading endpoints bound all intermediate jaw shares by convexity.
            F=np.vstack([V[take]*(avg+sign*5/6*delta*K)[take,None] for sign in ((-1,1) if delta else (1,))])
            origin=F.mean(0)
            basis=np.linalg.eigh(np.cov(F.T))[1][:,::-1]
            W=(F-origin)@basis
            def full(u):return np.r_[origin+basis@u,-12,spin]
            best=np.zeros(4);upper=best.copy();pos=np.zeros(4,dtype=int)
            corners=np.array(list(product([False,True],repeat=4)))
            def visit(A,I,depth):
                low=A.min(0);high=A.max(0)
                def update(u,keep):
                    nonlocal I
                    q,v=val(full(u),I)
                    for j,mask in enumerate(masks):
                        vals=np.where(mask[I],v if j==3 else q,-1.)
                        if keep is None:
                            k=vals.argmax()
                            if vals[k]>best[j]:best[j]=vals[k];pos[j]=I[k]
                        else:
                            keep|=(vals>best[j]+.5)
                for dim in range(2):
                    update(A[A[:,dim].argmax()],None)
                    update(A[A[:,dim].argmin()],None)
                if len(A)<19 or depth>17:
                    for u in A:update(u,None)
                    return
                keep=np.zeros(len(I),bool)
                for u in np.where(corners,high,low):update(u,keep)
                I=I[keep]
                if not len(I):return
                j=np.argmax((high-low)*np.array([1,2,5,5]))
                split=A[:,j]<(low[j]+high[j])/2
                visit(A[split],I,depth+1)
                visit(A[~split],I,depth+1)
            visit(W,np.arange(len(x)),0)
            print('spread, spin, all rear front MPa, umax, r z',delta,spin,np.round([*best,r[pos[0]],z[pos[0]]],3),flush=True)
if __name__=='__main__':recover()
