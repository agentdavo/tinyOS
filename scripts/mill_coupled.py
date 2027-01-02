# SPDX-License-Identifier: MIT OR Apache-2.0
"""Non-overlapping H8 / tetrahedral solver. All lengths mm, forces N, time s."""
import os
for var in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):
    os.environ[var]="4"
import argparse
import json
from pathlib import Path
import numpy as np
from scipy import sparse as sp
from scipy.sparse.linalg import LinearOperator, eigsh
from mill_voxel_prepare import stiffness

ROOT=Path("build/coupled")
E=210000.
RHO=7.85e-9


def brick(shape,h):
    # Node IDs run in X first, displacements interleaved. Consistent H8 mass.
    nx,ny,nz=np.array(shape)+1
    pos=np.indices((nz,ny,nx))[::-1].reshape(3,-1).T
    cell=np.flatnonzero((pos<shape).all(1))
    corners=np.array([[i&1,(i>>1)&1,i>>2] for i in range(8)])
    nodes=cell[:,None]+corners@[1,nx,nx*ny]
    mask=np.zeros(len(pos),np.uint32)
    for a in range(8):
        mask[nodes[:,a]]|=1<<a
    i=np.repeat(nodes,8,axis=1).ravel()
    j=np.tile(nodes,(1,8)).ravel()
    def assemble(values):
        return sp.csr_matrix((np.tile(values.ravel(),len(cell)),(i,j)),shape=(len(pos),)*2)
    k=stiffness(E,.3)*h/2
    K=sp.bmat([[assemble(k[:,a,:,b]) for b in range(3)] for a in range(3)],format="csr")
    order=np.arange(len(pos)*3).reshape(3,-1).T.ravel()
    K=K[order][:,order]
    K.eliminate_zeros()
    masses=RHO*h**3*np.prod(np.where(corners[:,None]==corners[None],1/3,1/6),axis=2)
    M=sp.kron(assemble(masses),sp.eye(3),format="csr")
    np.testing.assert_allclose(M.sum(),3*len(cell)*RHO*h**3)
    return pos*h,mask,K,M


def trace(xyz,faces,points,lo,hi,free):
    # Only cut faces are tied. Evaluate outer linear triangles at each H8 node.
    valid=((xyz>=lo-1e-6)&(xyz<=hi+1e-6)).all(1)
    faces=faces[valid[faces].all(1)]
    fixed={}
    for side in range(6):
        a=side//2
        value=(lo,hi)[side%2][a]
        tri=faces[(abs(xyz[faces,a]-value)<1e-6).all(1)]
        if side in free:
            if len(tri):
                raise ValueError("Exposed side touches outer mesh")
            continue
        nodes=np.flatnonzero(abs(points[:,a]-value)<1e-6)
        dim=[j for j in range(3) if j!=a]
        area=0.
        for t in tri:
            verts=xyz[t][:,dim]
            jac=verts[1:]-verts[0]
            area+=abs(np.linalg.det(jac))/2
            uv=(points[nodes][:,dim]-verts[0])@np.linalg.inv(jac)
            bary=np.column_stack((1-uv.sum(1),uv))
            for n,b in zip(nodes[bary.min(1)>-1e-7],bary[bary.min(1)>-1e-7]):
                fixed[n]={k:q for k,q in zip(t,b) if q>1e-8}
        np.testing.assert_allclose(area,np.prod((hi-lo)[dim]),rtol=1e-7)
        assert set(nodes)<=fixed.keys()
    bound=np.array(sorted(fixed))
    idx=np.unique([i for row in fixed.values() for i in row])
    P=np.zeros((len(bound),len(idx)))
    for j,n in enumerate(bound):
        for k,q in fixed[n].items():
            P[j,np.searchsorted(idx,k)]=q
    np.testing.assert_allclose(P.sum(1),1,atol=1e-7)
    np.testing.assert_allclose(P@xyz[idx],points[bound],atol=1e-6)
    return bound,idx,sp.kron(P,sp.eye(3),format='csr')


def triplets(i):
    return (i[:,None]*3+np.arange(3)).ravel()


def require_export(root):
    if (root/'export.pending').exists():
        raise RuntimeError(f"Finish or rerun parent export for {root} before preparing or solving")


def prepare(root,h):
    require_export(root)
    mesh=np.load(root/'mesh.npz')
    xyz,faces=mesh['xyz'],mesh['faces']
    jobs=[]
    for j,(name,lo,hi,free) in enumerate(json.loads((root/'ports.json').read_text())):
        lo,hi=np.array(lo),np.array(hi)
        shape=((hi-lo)//h).astype(int)
        assert np.all(shape*h==hi-lo)
        p,mask,K,M=brick(shape,h)
        b,idx,P=trace(xyz,faces,p+lo,lo,hi,free)
        d=idx[:,None]+len(xyz)*np.arange(3)
        inner=np.setdiff1d(np.arange(len(p)),b)
        i,r=triplets(inner),triplets(b)
        A=K[i][:,i]
        B=K[i][:,r]@P
        D=P.T@K[r][:,r]@P
        W=sp.hstack((sp.eye(len(p)*3,format='csr')[:,r]@P,sp.eye(len(p)*3,format='csr')[:,i]),format='csr')
        mass=W.T@M@W
        dest=root/f'{h}mm-{j}'
        dest.mkdir(exist_ok=True)
        for file,mat in [('A',A),('B',B),('D',D),('M',mass)]:
            sp.save_npz(dest/(file+'.npz'),mat.tocsr(),compressed=False)
        np.savez(dest/'index.npz',d=d.ravel(),points=p[inner]+lo,edge=xyz[idx])
        # Normalize to the dimensionless stencil used by voxel_gpu.js.
        rhs=-B.T.toarray()/(E*h)
        (dest/'extension.bin').unlink(missing_ok=True)
        with (dest/'in.bin').open('wb') as f:
            np.array([*(shape+1),len(inner),len(d.ravel())],'<u4').tofile(f)
            np.column_stack((inner,mask[inner])).astype('<u4').tofile(f)
            rhs.astype('<f8').tofile(f)
        jobs.append(dest.name)
        print(dest,name,len(inner)*3,"internal DOFs",P.shape[1],"interface DOFs",flush=True)
    (root/f'jobs{h}.json').write_text(json.dumps(jobs))


def factor(mat):
    """FP64 direct inverse for a symmetric positive definite block."""
    import ngsolve as ng
    t=sp.tril(mat,format="coo")
    # NGSolve sparsecholesky reads the lower triangle.
    a=ng.la.SparseMatrixdouble.CreateFromCOO(t.row.astype(np.int32),t.col.astype(np.int32),
                                              t.data,*t.shape)
    inv=a.Inverse(inverse="sparsecholesky")
    b=a.CreateColVector()
    y=b.CreateVector()
    def apply(x):
        b.FV().NumPy()[:]=x.ravel()
        y.data=inv*b
        return y.FV().NumPy().copy()
    return apply


def rigid(points,origin):
    return np.column_stack([np.tile(np.eye(3),(len(points),1))]+
                           [np.cross(a,points-origin).ravel() for a in np.eye(3)])


class Patch:
    def __init__(self,dest,scale=1.):
        ids=np.load(dest/'index.npz')
        self.d=ids['d']
        self.M=sp.load_npz(dest/'M.npz')
        self.A,self.B,self.D=[sp.load_npz(dest/(s+'.npz'))*scale for s in 'ABD']
        A,B,D=self.A,self.B,self.D
        H=np.fromfile(dest/'extension.bin','<f8').reshape(B.shape[::-1]).T.copy()
        # Remove round-off on the rigid trace subspace before condensation.
        origin=ids['edge'].mean(0)
        R=rigid(ids['edge'],origin)
        T=rigid(ids['points'],origin)
        np.testing.assert_allclose(H@R,T,atol=1e-6)
        H+=(T-H@R)@np.linalg.pinv(R)
        err=A@H+B.toarray()
        self.residual=float(np.linalg.norm(err)/sp.linalg.norm(B))
        assert self.residual<2e-9,self.residual
        # Galerkin condensation is symmetric and second order in extension error.
        S=D.toarray()+B.T@H+H.T@err
        self.S=(S+S.T)*.5
        self.H=H
        # Bound each rigid residual relative to matrix and mode scale.
        assert np.max(np.linalg.norm(self.S@R,axis=0) /
                      (np.linalg.norm(self.S)*np.linalg.norm(R,axis=0)))<1e-12
        w=np.linalg.eigvalsh(self.S)
        assert w[0]>-1e-5 and np.max(abs(w[:6]))<1e-5
        self.K=sp.bmat([[D,B.T],[B,A]],format="csr")


def embed(mat,ids,n):
    mat=sp.coo_matrix(mat)
    return sp.csr_matrix((mat.data,(ids[mat.row],ids[mat.col])),shape=(n,n))


def response(w,p,z,static):
    hz=np.sqrt(w)/(2*np.pi)
    f=np.linspace(0,np.floor(.8*hz[-1]),40001)
    f=np.unique(np.r_[f,hz[hz<=f[-1]]])
    q=f[:,None]/hz
    gain=1/(1-q*q+2j*z*q)-1
    flex=static.diagonal()+gain@(p**2/w[:,None])
    j=np.argmax(abs(flex),axis=0)
    return dict(hz=hz.tolist(),damping=z.tolist(),participation=p.tolist(),
                limit=float(f[-1]),peak=f[j].tolist(),dynamic=(.001/abs(flex[j,np.arange(3)])).tolist())


def check_trace(root,jobs):
    # A stale trace can have a tiny residual while tying the voxel patches to
    # unrelated nodes after a remesh. Check all three global DOF components.
    require_export(root)
    xyz=np.load(root/'mesh.npz')['xyz']
    for job in jobs:
        with np.load(root/job/'index.npz') as ids:
            d=ids['d'].reshape(-1,3)
            idx=d[:,0]
            if (np.any(idx<0) or np.any(idx>=len(xyz))
                    or not np.array_equal(d,idx[:,None]+len(xyz)*np.arange(3))
                    or not np.array_equal(xyz[idx],ids['edge'])):
                raise ValueError(f"Mesh changed for {root/job}. Repeat prepare and WebGPU extension.")


def carrier_trial():
    # Use the least favourable matched-mesh ratio. Scaling the whole drive by
    # this ratio would also stiffen the shaft, nut and fixed bearing in error.
    from mill_structure import FEED_REFERENCE as DESIGN, screw_stiffness
    rows=json.loads(Path("build/carrier_results.json").read_text())
    samples={(r["variant"],r["h"]):r for r in rows}
    ratios=[]
    for pitch in (2,2.5):
        old,new=(samples[v,pitch] for v in ("deep","spread36"))
        if not (0<=max(old["residual"],new["residual"])<3e-5 and 0<new["um"]<old["um"]):
            raise ValueError("Require converged carrier comparisons at both pitches")
        ratios.append(new["um"]/old["um"])
    base=DESIGN["ear_um"]
    ear=base*max(ratios)
    rest=1000/screw_stiffness(DESIGN["screw"],"y",24)
    return dict(ratios=ratios,baseline=base,trial=ear,other=rest,
                scale=(rest+base)/(rest+ear),extraKg=2*(new["kg"]-old["kg"]))


def solve(root,h,trial,check):
    jobs=json.loads((root/f'jobs{h}.json').read_text())
    check_trace(root,jobs)
    parts=[Patch(root/s,2. if trial=='local' else 1.) for s in jobs]
    print("WebGPU worst Kii H + Kib",max(p.residual for p in parts),flush=True)
    parent=np.load(root/'mesh.npz')['F']
    nc=len(parent)
    n=nc+sum(p.A.shape[0] for p in parts)
    F=np.zeros((n,3))
    F[:nc]=parent
    read=lambda key:sp.load_npz(root/(key+'.npz'))
    K0,M0,L0=map(read,['K','M','loss'])
    if any(op.shape!=(nc,nc) for op in (K0,M0,L0)):
        raise ValueError(f"Inconsistent parent matrices for {root}. Repeat parent export.")
    keys=['x','y','z','c']
    changes={k:read(k) for k in keys}
    if trial=='yrtc':
        if not (root/"radial.npz").exists():
            raise FileNotFoundError(f"Re-export {root.name} with mill_coupled_parent.py for the split C layer")
        from mill_nose import factors
        axial,radial=factors()
        change=changes['c']*(axial-1)+read('radial')*(radial-axial)
        K0+=change
        L0+=.03*change
        changes['c']+=change
    if trial in ('supports','drives','bearing','carrier'):
        if trial=='carrier':
            carrier=carrier_trial()
            scales=dict(x=1.,y=carrier['scale'],z=1.,c=1.)
        elif trial=='bearing':
            scales=dict(x=1.,y=1.,z=1.,c=4.)
        elif trial=='drives':
            from mill_fork_targets import drive_trial
            scales=drive_trial()
        else:
            scales=dict.fromkeys(keys,2.)
        for key in keys:
            if scales[key]==1.: continue
            change=changes[key]*(scales[key]-1)
            K0+=change
            L0+=.03*change
            changes[key]+=change
    # Independent uncondensed operators are also used to check all residuals.
    def pad(mat):
        return sp.block_diag((mat,sp.csr_matrix((n-nc,n-nc))),format="csr")
    K,M,L=map(pad,(K0,M0,L0))
    start=nc
    for a in parts:
        a.i=slice(start,start+a.A.shape[0])
        a.idx=np.r_[a.d,np.arange(start,a.i.stop)]
        start=a.i.stop
        K0+=embed(a.S,a.d,nc)
        kp=embed(a.K,a.idx,n)
        K+=kp
        L+=.002*kp
        M+=embed(a.M,a.idx,n)
    print("Outer factor",nc,"total DOFs",n,flush=True)
    back=factor(K0)
    def inverse(f):
        # Full block LDL inverse. Restrict interior forces by H^T, solve the
        # entire outer level and prolong. Include the fixed-interface response
        # to inertia each iteration, so local modes and mass remain in play.
        g=f[:nc].copy()
        x=np.empty(n)
        for a in parts:
            g[a.d]+=a.H.T@f[a.i]
        x[:nc]=back(g)
        for a in parts:
            x[a.i]=a.H@x[a.d]
            if f[a.i].any():
                x[a.i]+=a.apply(f[a.i])
        return x
    U=np.column_stack([inverse(f) for f in F.T])
    static=U.T@F
    np.testing.assert_allclose(static,static.T,atol=1e-12)
    residual=lambda lhs,rhs:np.linalg.norm(lhs-rhs,axis=0)/np.linalg.norm(rhs,axis=0)
    staterr=max(residual(K@U,F))
    print("Static residual",staterr,1e-3/static.diagonal(),flush=True)
    assert staterr<1e-5
    from mill_pack import shaft_rate
    shaft=shaft_rate(root.name)
    total=1/(static.diagonal()*1000+1/np.array([shaft["side"]]*2+[shaft["along"]]))
    work=lambda a,b:np.sum(b*(a@b),axis=0)*1e6
    row=dict(state=root.name,shaft=shaft,pitch=h,case=trial,dofs=n,outer=nc,
             cells=sum(int(np.prod(np.subtract(hi,lo)//h)) for _,lo,hi,_ in json.loads((root/'ports.json').read_text())),
             compliance=static.tolist(),withShaft=total.tolist(),frame=(.001/static.diagonal()).tolist(),
             residual=float(staterr),extensionResidual=max(a.residual for a in parts),
             regions=[work(a.K,U[a.idx]).tolist() for a in parts],
             sensitivity={k:work(changes[k],U[:nc]).tolist() for k in keys})
    if trial=="carrier":
        row['carrier']=carrier
    if root.name=="pair" and trial=="current":
        # Hold the mesh, inserts and material laws fixed. Revert only the
        # axial X spring. Use the current factor as a defect corrector.
        from mill_structure import DEEP, PAIR as DESIGN, x_path
        old=sum(x_path(DEEP).values())
        new=sum(x_path(DESIGN).values())
        delta=changes["x"]*(new/old-1)
        reference=U[:,:2].copy()
        for _ in range(16):
            rhs=F[:,:2].copy()
            rhs[:nc]-=delta@reference[:nc]
            err=max(residual(K@reference,rhs))
            if err<1e-7:
                break
            reference=np.column_stack([inverse(f) for f in rhs.T])
        else:
            raise RuntimeError("X drive comparison did not converge")
        before=np.diag(reference.T@F[:,:2])*1e6
        saved=before-static.diagonal()[:2]*1e6
        assert saved[0]>0 and saved[1]>-1e-6
        row["xComparison"]=dict(oldUm=old,newUm=new,residual=float(err),
                                savedUm=saved.tolist(),oldFrame=(1000/before).tolist())
        print("X spring comparison",row["xComparison"],flush=True)
    output=root/f"{trial}{h}.json"
    if check:
        direct=factor(K)
        X=np.column_stack([direct(f) for f in F.T])
        row['directError']=float(max(residual(U,X)))
        print("Independent direct solve",row['directError'],flush=True)
        assert row['directError']<1e-6
    if trial=='local':
        output.write_text(json.dumps(row,indent=2))
        return
    for a in parts:
        a.apply=factor(a.A)
    # Exercise transfer of an interior load even in the absence of external
    # loads on the patches. No fixed-interface modal truncation.
    f=np.zeros(n)
    f[nc+1]=1
    y=inverse(f)
    row['returnResidual']=float(np.linalg.norm(K@y-f))
    assert row['returnResidual']<1e-5 and np.linalg.norm(y[:nc])>0
    w,phi=eigsh(K,k=36,M=M,sigma=0,OPinv=LinearOperator(K.shape,matvec=inverse,dtype=float),
                tol=1e-8,v0=np.random.default_rng(3).normal(size=n))
    assert min(w)>0
    Mp=M@phi
    np.testing.assert_allclose(phi.T@Mp,np.eye(len(w)),atol=1e-6)
    modalerr=float(max(residual(K@phi,Mp*w)))
    print("Modal residual",modalerr,flush=True)
    assert modalerr<1e-4
    z=np.sum(phi*(L@phi),axis=0)/w
    assert np.all((z>0)&(z<.031))
    p=phi.T@F
    assert np.linalg.eigvalsh(static-(p.T/w)@p).min()>-1e-10
    row.update(response(w,p,z,static),modalResidual=modalerr)
    print(row['hz'][:3],row['peak'],row['dynamic'],flush=True)
    output.write_text(json.dumps(row,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=['prepare','solve'])
    parser.add_argument('pose',choices=['mounted','free','nose','compact','feed','lateral','precision','deep','pair','neck','span'])
    parser.add_argument('h',type=int,choices=[4,2])
    parser.add_argument('--trial',choices=['current','supports','local','drives','bearing','yrtc','carrier'],default='current')
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    if args.trial!='current' and (args.pose=='free' or args.h!=2):
        parser.error('Support comparisons use the 2 mm indexed case')
    if args.trial=='carrier' and args.pose!='mounted':
        parser.error('The carrier trial requires the indexed production parent')
    if args.stage=='prepare':
        prepare(ROOT/args.pose,args.h)
    else:
        import ngsolve as ng
        ng.SetNumThreads(5)
        with ng.TaskManager():
            solve(ROOT/args.pose,args.h,args.trial,args.check)
