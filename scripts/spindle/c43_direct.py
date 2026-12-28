# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check and correct the contact surface reduction with full finite-element solves."""
import c43_fe as fe
from c43_run import *
import ngsolve as ng
from c42_stress import regions
from numpy.polynomial.legendre import leggauss

def transfer(m,V,n,m0):
    # Area-average each cell over the 3D finite element surface. Same rows for forces and gaps.
    sample=fe.surface(m,V)
    nodes,weights=leggauss(3)
    A=B=C=0
    for x,w in zip(nodes,weights):
        for y,v in zip(nodes,weights):
            g=np.repeat((np.arange(n)+.5+.5*x)*np.pi/2/n,m0)
            u=np.tile((np.arange(m0)+.5+.5*y)*2/m0-1,n)
            rb=jx+.83*np.cos(g)
            phi=u*np.arcsin(width(rb)/(2*rb))
            M=sample((g-fe.lo)/(fe.top-fe.lo),u)*(w*v*.25)
            A=A+M.multiply(np.cos(phi)[:,None]);B=B+M.multiply(np.sin(phi)[:,None]);C=C+M
    Z=sp.csr_matrix(C.shape)
    return sp.bmat([[A,B,Z],[Z,Z,C]],format='csr')

class Full:
    def __init__(self,h,local=None):
        self.mesh,self.V,self.inv,self.sig,self.base=fe.make(h,local=local)
        self.u=ng.GridFunction(self.V)
        self.rhs=self.u.vec.CreateVector()
        self.pt=self.mesh.MapToAllElements(ng.IntegrationRule(ng.ET.TET,2),ng.VOL)
        self.coords=ng.CF((ng.x,ng.y,ng.z))(self.pt).T
        self.reg=regions({'coords':self.coords},14.5)
        self.h=h
        self.local=local
        self.label=f'{h:g}' if local is None else f'{h:g}lip{local:g}'
        self.maps={}
    def evaluate(self,g):
        key=(g.n,g.m)
        if key not in self.maps:
            self.maps[key]=transfer(self.mesh,self.V,*key)
        Q=self.maps[key]
        self.rhs.FV().NumPy()[:]=Q.T@np.r_[-g.hx*g.f,-g.hz*g.f]+self.base@g.load[-4:]
        self.u.vec.data=self.inv*self.rhs
        disp=self.u.vec.FV().NumPy()
        x,z,dc=g.displ(g.f,g.y[2])
        return np.r_[Q@disp,self.base[:,:2].T@disp]-np.r_[x,z,dc[:2]]
    def stress(self):
        x=np.linalg.eigvalsh(self.sig(self.u)(self.pt).reshape(-1,3,3))[:,-1]
        return [*[np.max(x[b]) for b in self.reg.values()],*self.coords[:,x.argmax()]]

def direct(full,tag,n,m,i,own=10,maxit=18):
    """Use the spline Schur matrix only as preconditioner for the direct residual."""
    start=perf_counter()
    d=data('fine' if own==10 else 'tight')
    a=dict(np.load(out/f'{i}_{tag}_{n}_{m}_{own}_552.npz'))
    row=d['rows'][i];basis=getfe(tag)
    jaws=[Jaw(d,i,j,basis,n,m,own*.001) for j in range(6)]
    for j,g in enumerate(jaws):
        g.geometry(a['dr'][j],a['dz'][j]);g.active=a['active'][j]
        g.f=a['f'][j];g.y=a['results'][j,[5,6,4]];g.y[1]=np.deg2rad(g.y[1])
        g.displ(g.f,g.y[2])
        g.oldpin=np.array([g.f@g.H+12-114.15*g.spin-g.y[2],g.f@g.P-g.mc*g.y[2]])
    state=a['state']
    name=f'direct_{i}_{full.label}_{n}_{m}_{own}'
    trace=[];history=[];targets=[]
    for it in range(maxit):
        target=[];err=[];stress=[]
        for g in jaws:
            a0=full.evaluate(g)
            target.append(a0)
            delta=a0-g.corr
            cr,cz=delta[:-2].reshape(2,-1)
            err.append([np.max(abs((cr*g.c+cz*g.s)[g.active])),abs(delta[-2]+slope*delta[-1])])
        # Balance the primal residual, the active set and the local Coulomb force directions.
        hist=[it,*np.max(err,axis=0),max(v.f.max()/v.area for v in jaws)]
        if it:
            hist.extend([cnt,db,gap,bad,pinerr])
        else:hist.extend([0,0,0,0,0])
        trace.append(hist)
        print(name, np.round(hist,9),round(perf_counter()-start,2),flush=True)
        if (it and max(hist[1:3])<.000002 and db<.00001 and gap<.000002 and not bad and pinerr<.05) or it+1==maxit:
            for g in jaws:
                full.evaluate(g)
                stress.append(full.stress())
            break
        delta=np.array(target)-np.stack([g.corr for g in jaws])
        history=(history+[delta.ravel()])[-5:]
        targets=(targets+[np.array(target).ravel()])[-5:]
        # Anderson mixing on the exact-minus-reduced influence correction
        r=np.array(history)
        gram=r@r.T
        weights=np.linalg.solve(gram+np.eye(len(r))*1e-11*gram.trace(),np.ones(len(r)))
        mix=(weights/weights.sum())@(np.array(targets)-.25*r)
        for g,c in zip(jaws,mix.reshape(6,-1)):g.corr=c
        for inner in range(20):
            state,cnt=linear(jaws,row,552)
            if cnt==0:break
        assert not cnt
        gap=db=bad=pinerr=0
        for g in jaws:
            b=g.b
            active=g.active
            pinerr=max(pinerr,np.linalg.norm(g.oldpin-[g.pinx,g.pinz]))
            g.oldpin=np.array([g.pinx,g.pinz])
            g.geometry(g.dr,g.dz)
            db=max(db,np.max(abs(b[active]-g.b[active])))
            bad+=np.count_nonzero(active&~g.allowed)
            true=g.free-g.dr*g.c-g.dz*g.s+g.holder(g.f)
            gap=max(gap,-true[g.allowed].min(),np.max(abs(true[active])))
            g.active&=g.allowed
    results=[]
    for j,g in enumerate(jaws):
        mask=g.allowed.reshape(n,m)
        upper=mask&~np.roll(mask,-1,axis=0);upper[-1]=mask[-1]
        lower=mask&~np.roll(mask,1,axis=0);lower[0]=mask[0]
        p=g.f.reshape(n,m)/g.area
        q,th,B=g.y
        roll=g.dr*g.c+g.dz*g.s
        tilt=np.interp(g.b0,g.g,roll.reshape(n,m)[:,-1]-roll.reshape(n,m)[:,0])/(g.dv*(m-1))
        results.append([j+1,g.f@g.P,g.f@g.H,g.f.sum(),B,1900+6500*(state[18]-q-g.own),q,np.rad2deg(th),
                  p.max(),g.active.sum()*g.area,p[upper].max(),p[lower].max(),p[:,[0,-1]].max(),
                  g.f@g.lat/g.f.sum(),tilt*1000,np.rad2deg(g.f@g.b/g.f.sum()),np.sum(g.f[upper.ravel()]),
                  np.sum(g.f[((g.end-g.b)*g.R<.05)]),*stress[j]])
    np.savetxt(out/(name+'.csv'),results,delimiter=',',fmt='%.10g',comments='',header=
        'jaw,P_N,H_N,normal_N,cam_N,tie_N,q_mm,theta_deg,peak_MPa,area_mm2,upper_MPa,lower_MPa,side_MPa,centroid_mm,roll_mrad,beta_deg,upper_N,within50um_N,outside,neck,rear,inner,toe,lip,pin,all,x,y,z')
    np.savez_compressed(out/(name+'.npz'),case=i,h=full.h,ne=full.mesh.ne,state=state,n=n,m=m,mu=g.mu,own=own,dv=[g.dv for g in jaws],
          results=results,hist=trace,**{k:np.stack([getattr(v,k) for v in jaws]) for k in 'f b end allowed lat dr dz corr'.split()})
    print(name,'peak, upper, centroid, stress',np.round(np.array(results)[:,[8,10,13,25]],2),flush=True)
if __name__=='__main__':
    model=Full(.76)
    for i in (19301,20743):direct(model,coarse,32,88,i)



