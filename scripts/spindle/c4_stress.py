# SPDX-License-Identifier: MIT OR Apache-2.0
from c4_share import *
from c4_contact import contact
from itertools import product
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
    kb=min(1,1.189*16.32**(-.097))
    se=ka*kb*1030
    print('ka kb Se Smax trial peen -200 MPa',ka,kb,se,2/(1/se+1/2500),2*1.08/(1/se+1/2500))
    print('axial seat allowable',2/(1/(ka*.70*1030)+1/2500))
    return se
def run():
    d=np.load(out/'seating.npz');rows=d['q4'];valid=d['valid']
    fatigue()
    f=d['F'][valid].reshape(-1,6)
    Y=np.zeros((14,len(f)));Y[9]=f[:,5];Y[10:14]=f[:,:4].T
    edge=np.deg2rad(d['end']-d['b'])
    T=data['S'].transpose(1,0,2)
    x,y,z=data['coords']
    for zone,m in [('all',z>0),('front',(z<21)&(z>19)&(np.hypot(x,y)>7)),('back',(z>23)&(z<27))]:
        peak,row,id1=bound(T[m],Y,np.ones(len(f)))
        i=np.where(valid)[0][row//6];j=row%6
        print(zone,peak,i,j,data['coords'][:,m][:,id1],rows[i],f[row],d['P'][i],d['b'][i],flush=True)
    for R in [.9,.95,1]:
        select=valid&(rows[:,6]==R)
        for score in (d['normal'],-edge,np.where(edge<.16,d['normal'],0)):
            i,j=np.unravel_index(np.argmax(np.where(select[:,None],score,-1e9)),score.shape)
            args=d['normal'][i,j],R,np.deg2rad(d['b'][i,j]),np.deg2rad(d['end'][i,j]),d['fx'][i,j]
            print(i,j,rows[i],np.round(args,5),np.round(contact(*args,r=r,n=48),4),flush=True)
    T1=d['T'][valid].max();pin=d['pin'][valid].max()
    A=np.pi*1.3**2
    W=A*74*7.85e-9*(500*np.pi)**2*11.65
    b=W*74/8*32/np.pi/2.6**3
    print('tie k,N,axial,bend,total,1.3 local',kt/1000,W,T1/A,b,T1/A+b,1.3*(T1/A+b))
    print('pin double shear, bending, cheeks bearing, heel average MPa',pin/(2*np.pi*1.9**2),pin*7.8/4*32/np.pi/3.8**3,pin/(2*1.39*3.8),d['N'][valid].max()/21/9)
if __name__=='__main__':run()
