# SPDX-License-Identifier: MIT OR Apache-2.0
from c42_solve import *
def principal(T,f):
    s=np.einsum('...ij,i->...j',T,f)
    return np.linalg.eigvalsh(s[:,[0,3,4,3,1,5,4,5,2]].reshape(-1,3,3))[:,-1]
def bound(T,F):
    # Eigenvalue convexity on a rotated load box. Evaluate global maxima, pruning only certified losers.
    V=F[:,:4]
    spin=F[:,5]>0
    best=0.;row=0;pos=0
    for rot in (0,1):
        ids=np.where(spin==rot)[0]
        if not len(ids):continue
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

def regions(fe,z):
    x,y,h=fe['coords'];r=np.hypot(x,y)
    d=np.hypot(x-px,h-pz)
    contact=((abs(h-z)<.75)&(r<4.55))|((r>9.2)&(h>18.38)&(h<19.55))|(d<2.25)
    return {'outside':~contact,'neck':(h>=19.53)&(h<23.55)&(r>6),
        'rear':(h>=23.55)&(h<26.25)&(r>6),'inner':(h>z+1.86)&(r<=6),
        'toe':(h<19.53)&(r<8.45)&((h<=z+1.86)|(r>6)),'lip':(h<19.53)&(r>=8.45),'pin':d<3.3,'all':r>0}
def peak(fe,z,d,i,key):
    keep=regions(fe,z)[key]
    val,j,pos=bound(fe['S'][:,keep].transpose(1,0,2),d['F'][i].reshape(-1,6))
    return [val,np.flatnonzero(i)[j//6],j%6+1,*fe['coords'][:,keep][:,pos]]
def stations():
    q,fr=cases();q=q[:17392];fr=fr[:len(q)]
    with open(out/'station.csv','w') as f:
        print('z,mu_max,zone,MPa,row,jaw,x,y,zmm',file=f)
        for z in range(14,20):
            fe=mesh(z)
            d=batch(q,fr,fe,z)
            print(z,max(d['err']),flush=True)
            for mu in [.1,.14]:
                for k in ('outside','all'):
                    print(z,mu,k,*peak(fe,z,d,q[:,0]<=mu,k),sep=',',file=f,flush=True)
def report():
    with open(out/'stress.csv','w') as f:
        print('file,mu,zone,MPa,row,jaw,x,y,zmm',file=f)
        for h,name in [(.76,'coarse'),(.52,'fine'),(.52,'tight')]:
            fe=mesh(14.5,.83,h)
            d=dict(np.load(out/(name+'.npz')))
            for mu in (.1,.14):
                m=((d['rows'][:,0]>.1)==(mu>.1))&(d['rows'][:,2]>=.95)
                for k in regions(fe,14.5):
                    print(name,mu,k,*peak(fe,14.5,d,m,k),sep=',',file=f,flush=True)
if __name__=='__main__':stations();report()



