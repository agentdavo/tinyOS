# SPDX-License-Identifier: MIT OR Apache-2.0
"""Entire segment, maximum principal tensile stress. Linear FE screening only."""
from c32_share import *
from c31_contact import contact
from itertools import product
def fe(name):
    z=np.load(root/name/'influence.npz')
    T=z['S'].transpose(1,0,2)
    x,y,ax=z['coords']
    return T,np.hypot(x,y),ax
def principal(T,f):
    s=np.einsum('...ij,i->...j',T,f)
    return np.linalg.eigvalsh(s[:,[0,3,4,3,1,5,4,5,2]].reshape(-1,3,3))[:,-1]
def bound(T,d,P):
    # Eigenvalue convexity on a rotated load box. Evaluate global maxima, pruning only certified losers.
    V=d[10:14].T*P[:,None]
    spin=d[9]>0
    best=0.;row=0;pos=0
    for rot in (0,1):
        ids=np.where(spin==rot)[0]
        orig=V[ids].mean(0)
        basis=np.linalg.eigh(np.cov(V[ids].T))[1][:,::-1]
        W=(V[ids]-orig)@basis
        def visit(W,idx,I):
            nonlocal best,row,pos
            Q=T[I]
            lo=W.min(0);hi=W.max(0)
            small=len(idx)<25
            for j in (range(len(idx)) if small else [W[:,0].argmin(),W[:,0].argmax(),W[:,1].argmin(),W[:,1].argmax()]):
                y=principal(Q,np.r_[V[idx[j]],-12.,rot])
                if max(y)>best:
                    best=np.max(y);row=idx[j];pos=I[y.argmax()]
            if small:return
            keep=np.zeros(len(I),bool)
            for v in product(*zip(lo,hi)):
                keep|=principal(Q,np.r_[orig+basis@v,-12.,rot])>best+.5
            if not keep.any():return
            j=np.argmax((hi-lo)*[1,2,4,4])
            m=W[:,j]<(lo[j]+hi[j])/2
            for mask in (m,~m):
                if any(mask):visit(W[mask],idx[mask],I[keep])
        visit(W,ids,np.arange(len(T)))
    return best,row,pos
def fatigue():
    ka=1.58*2500**(-.085)
    kb=min(1,1.189*14.16**(-.097))
    se=ka*kb*1030
    print('ka kb Se Smax trial peen -200 MPa',ka,kb,se,2/(1/se+1/2500),2*1.08/(1/se+1/2500))
    print('axial seat allowable',2/(1/(ka*.70*1030)+1/2500))
    return se
def run():
    d=cases()
    se=fatigue()
    for name in ('fine','small','compound','base'):
        T,r,z=fe(name)
        K=stiffness(d,100,name)
        mean=d[0]/(6+d[14]/K)
        print(name,'pull',6*min(mean),6*max(mean),flush=True)
        # Perfect first harmonic compensation. Maximum across binary patterns is 2/3 spread.
        # A pure harmonic at phase pi can coincide with that maximum.
        for u in ([0,10] if name!='base' else [0,5,10,20]):
            for amp in ([0,15] if name=='base' and u else [0]):
                for cap in ([16000,12500,11500] if u==10 and name in ('base','compound') else [16000]):
                    L=np.minimum(cap/6,mean)+K*(2*u/3+amp)
                    assert np.min(np.minimum(cap/6,mean)-K*(2*u/3+amp))>0
                    peak,j,q=bound(T,d,L)
                    print(name,'own, A, cap, S1, Goodman, r z, id, maxJ, required seat peak load',
                        u,amp,cap,*np.round([peak,.5*peak*(1/se+1/2500),r[q],z[q],j,max(L),max(L*(1-d[11]))],3),flush=True)
        if name!='base':continue
        ids=np.unique([K.argmin(),K.argmax(),mean.argmin(),mean.argmax(),drift(d).argmax(),
                (mean*d[2]).argmax(),(K*(15+25*drift(d))).argmax()])
        for mode in [(1,1),(1,-1),(2,1),(3,1),(2,2),(3,3),(2,-2),(3,-3)]:
            B=[];worst=None;maxN=0
            for j in ids:
                a=d[:,j]
                L,V,m=solve(a,error(a,10,mode),law(a,'existing',.09))
                t,ix=np.unravel_index(L.argmax(),L.shape)
                f=L[t,ix]
                peak=principal(T,np.r_[a[10:14]*f,-12.,float(a[9]>0)]).max()
                if worst is None or peak>worst[0]:worst=(peak,j,t//144+1,t%144,L[t])
                if f*a[2]>maxN:maxN=f*a[2];spec=a
                B.append([f*(1-a[11]),L.min(),(L>1e-3).sum(1).min(),f,V[:,3].max(),m.max()*a[8]])
            print('witness',mode,worst[:4],np.round(worst[4],1),'seat minJ active maxJ cam M',
                np.round(np.where([0,1,1,0,0,0],np.min(B,0),np.max(B,0)),3))
            contact(maxN,spec[5],spec[1],spec[7],spec[8],n=48)
if __name__=='__main__':run()
