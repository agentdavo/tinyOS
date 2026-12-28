# SPDX-License-Identifier: MIT OR Apache-2.0
"""Stress envelope using convex principal stress over boxes in load coordinates."""
from c41_matrix import *
def principal(T,f):
    x,y,s=(T@f).T
    return .5*(x+y+np.hypot(x-y,2*s))
def bound(T,loads):
    best=-1e9;ans=None
    def trial(P,ids,I):
        nonlocal best,ans
        for row in ids:
            v=principal(P[I],loads[row])
            i=np.argmax(v)
            if v[i]>best:best=float(v[i]);ans=(row,I[i])
    for spin in (0,1):
        ids=np.where(loads[:,6]==spin)[0];F=loads[ids,:5]
        center=F.mean(0)
        basis=np.linalg.eigh(np.cov(F.T))[1][:,::-1]
        W=(F-center)@basis
        def visit(w,j,loc):
            if len(j)<28:return trial(T,j,loc)
            ends=np.unique([*w.argmax(0),*w.argmin(0)])
            trial(T,j[ends],loc)
            lo=w.min(0);hi=w.max(0);left=np.zeros(len(loc),bool);Q=T[loc]
            for b in product(*zip(lo,hi)):
                left|=principal(Q,np.r_[center+basis@b,-12.,spin])>best+.3
            if not left.any():return
            k=np.argmax((hi-lo)*np.abs(Q[left,:,:5]@basis).max((0,1)))
            m=w[:,k]<(hi[k]+lo[k])/2
            if m.all() or not m.any():return trial(T,j,loc[left])
            for f in (m,~m):visit(w[f],j[f],loc[left])
        visit(W,ids,np.arange(len(T)))
    return best,*ans
def analyze(name,model,scope='common'):
    d=dict(np.load(out/(name+'.npz')))
    q=d['rows'];sel=d['valid']
    if scope=='common':sel=sel&(np.arange(len(q))<17392)&(q[:,0]<=.1)
    if scope=='mid':sel=sel&(np.arange(len(q))>=17392)&(q[:,0]<=.1)
    f=d['F'][sel].reshape(-1,7)
    m=np.load(out/(model+'.npz'))
    T=m['sigma'];x,z=m['coord'].T
    print(name,model,scope,sel.sum(),flush=True)
    for k,mask in [('all',z>0),('neck',(z>=19.5)&(z<23.55)&(x>6.6)),('back',(z>=23.55)&(z<26.2)&(x>7.3)),('pin',z>33)]:
        best,j,i=bound(T[mask],f)
        l=np.where(sel)[0][j//6]
        print(k,round(best,2),l,j%6+1,np.round(m['coord'][mask][i],3),q[l,0],flush=True)
    if scope=='common':return
    n=d['support'][sel];mom=d['Mpad'][sel];sh=d['shear'][sel]
    if name=='rib':
        sigplus=(n+abs(mom)/br)/(2*thick*bw)
        sigminus=(n-abs(mom)/br)/(2*thick*bw)
        tau=abs(sh)/(2*thick*bw)
        bend=3*height*abs(sh)/(2*bw*thick**2)
        print('rib compression, min, shear, bend, max tension, VM',np.round([sigplus.max(),sigminus.min(),tau.max(),bend.max(),np.max(bend-sigminus),np.max(np.hypot(sigplus+bend,np.sqrt(3)*tau))],1))
    else:
        ecc=abs(mom/n)
        print('rock seat offset, tangent mrad, avg projected pressure',ecc.max(),np.max(abs(d['gam'][sel]))*np.pi/.18,n.max()/(bw*1.8))
    print('guide N; T; supported tie stress; pin MPa; cam avg MPa',d['N'][sel].max(),d['T'][sel].max(),1.3*(d['T'][sel].max()/(np.pi*1.3**2)+119),d['pin'][sel].max()*7.8/4*32/np.pi/3.8**3,np.hypot(f[:,0],f[:,1]).max()/(1.1*2*.574*(float(m['xc'])-1.6)))
if __name__=='__main__':
    for k in ('rock','rib'):
        analyze(k+'_control',k+'_old')
        analyze(k,k+'_new')
        analyze(k,k+'_fine')
        analyze(k,k+'_fine','mid')
        analyze(k,k+'_fine','all')

