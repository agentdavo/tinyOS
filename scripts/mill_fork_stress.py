# SPDX-License-Identifier: MIT OR Apache-2.0
"""Symmetric H8 screen of welded pad500 steel. No rated capacity or lift approval."""
import csv
import ctypes as ct
import json
import os
from pathlib import Path
import sys
import numpy as np
from scipy.sparse import coo_matrix, triu
from mill_snap_voxel import CORNERS, matrices
from mill_front_lift import MOVING, FACE
from mill_fork_bed import BEAR as Y
OUT=Path('build/inset')
DENSITY=7.85e-6
X=250
SOLE=-470

def raster(h):
    # Vertical rays through actual plate triangles. A sub-micron nudge
    # avoids exact diagonal/edge hits. No supports on the six foot bosses.
    origin=np.array([0,-330,-730])
    layout=np.zeros((420//h,1030//h,650//h),np.int16)
    names=['air']
    for name,(vertices,tri) in json.loads((OUT/'production-plates.json').read_text()):
        if name=='Fork':continue
        if name not in names:names.append(name)
        v=(np.array(vertices)*.01-origin)/h-.5
        v-=np.array([.000013,.000019,.000023])
        if v[:,0].max()<0:continue
        grid=np.zeros_like(layout,dtype=np.int8)
        for a,b,c in v[tri]:
            u=b-a
            w=c-a
            det=u[0]*w[1]-u[1]*w[0]
            if abs(det)<1e-10:continue
            i,j=np.maximum(0,np.ceil(np.minimum(np.minimum(a,b),c)[:2]).astype(int))
            k,l=np.floor(np.maximum(np.maximum(a,b),c)[:2]).astype(int)+1
            if k<=i or l<=j:continue
            x,y=np.mgrid[i:k,j:l]
            r=((x-a[0])*w[1]-(y-a[1])*w[0])/det
            s=((y-a[1])*u[0]-(x-a[0])*u[1])/det
            ok=(r>=0)&(s>=0)&(r+s<=1)
            z=np.ceil(a[2]+r[ok]*u[2]+s[ok]*w[2]).astype(int)
            grid[x[ok],y[ok],z]^=1
        mask=grid.cumsum(axis=2)%2==1
        assert not mask[:,:,-1].any(),name
        layout[mask]=names.index(name)
    cells=np.argwhere(layout>0)
    tags=layout[tuple(cells.T)]
    return cells,origin,tags,names

def factor(K):
    # Intel MKL LP64 positive-definite direct solver. Keep factor across RHS.
    folder=Path('build/lift-solvers/Library/bin').resolve()
    if folder.exists():
        os.environ['PATH']=str(folder)+os.pathsep+os.environ['PATH']
        handle=os.add_dll_directory(str(folder))
        lib=ct.CDLL(str(next(folder.glob('mkl_rt*.dll'))))
    else:
        lib=ct.CDLL(os.environ.get('MKL_RT','libmkl_rt.so.2'))
    lib.MKL_Set_Num_Threads(ct.c_int(8))
    pt=np.zeros(64,np.int64)
    ip=np.zeros(64,np.int32)
    ip[0]=1;ip[1]=2;ip[7]=2;ip[34]=1
    A=triu(K,format='csr')
    A.sort_indices()
    n=A.shape[0]
    assert A.indptr.dtype==np.int32 and A.indices.dtype==np.int32
    def solve(b,phase):
        # The DLL search path must remain active through factorization.
        if folder.exists():assert handle is not None
        x=np.zeros_like(b)
        err=ct.c_int(0)
        def I(i):return ct.byref(ct.c_int(i))
        def ptr(a):return ct.c_void_p(a.ctypes.data)
        lib.pardiso(ptr(pt),I(1),I(1),I(2),I(phase),I(n),ptr(A.data),ptr(A.indptr),
                    ptr(A.indices),None,I(1),ptr(ip),I(0),ptr(b),ptr(x),ct.byref(err))
        if err.value:raise RuntimeError(('pardiso',err.value))
        return x
    return solve

def system(cells,origin,h):
    shape=cells.max(0)+2
    ix=np.ravel_multi_index((cells[:,None,:]+CORNERS).transpose(2,0,1),shape)
    flat,ids=np.unique(ix,return_inverse=True)
    pts=np.stack(np.unravel_index(flat,shape),axis=1)*h+origin
    ids=ids.reshape(-1,8)
    dofs=(3*ids[:,:,None]+np.arange(3)).reshape(-1,24).astype(np.int32)
    k,S=matrices(np.full(3,h))
    nd=3*len(pts)
    K=None
    for start in range(0,len(cells),16000):
        d=dofs[start:start+16000]
        A=coo_matrix((np.tile(k.ravel(),len(d)),(np.repeat(d,24,axis=1).ravel(),
                     np.tile(d,(1,24)).ravel())),shape=(nd,nd)).tocsr()
        K=A if K is None else K+A
    return pts,ids,dofs,K,S

def weights():
    with (OUT/'production-mass.csv').open() as f:
        return [(n,float(m),float(y),float(z)) for n,m,x,y,z in list(csv.reader(f))[1:]]

def loads(pts,ids,case,ledger):
    x,y,z=pts.T
    rows=ledger.copy()
    f=np.zeros(len(pts))
    def distribute(mask,kg,cy):
        # Fit a gravity density to match the CAD mass and Y moment.
        u=y[mask]
        assert len(u)>1 and u.var()>0
        assert u.min()<cy<u.max()
        # Positive exponential weighting even when the head is near the front.
        v=(u-cy)/np.ptp(u)
        rate=0.
        for _ in range(15):
            scale=np.exp(rate*v)
            rate-=(scale@v)/(scale@(v*v))
        assert abs(np.average(u,weights=scale)-cy)<1e-8
        f[mask]-=kg*9.81*.5*scale/scale.sum()
    def group(entries,mask):
        kg=sum(m for n,m,u,v in entries)
        distribute(mask,kg,sum(u*m for n,m,u,v in entries)/kg)
    upper=[r for r in rows if r[0] in MOVING|{'wallL','wallR','railL','railR'} or
           (r[0]=='filling' and r[3]>0)]
    table=[r for r in rows if r[0] in ('table','cradle')]
    # Condense upper assembly onto the side-wall seat, table onto forward seat.
    group(upper,(z==z.max())&(x>245))
    group([r for r in table if r[2]<=100],(z==z.max())&(x>245)&(abs(y)<=60))
    # The overhung A drives load the outer skins through their shelves.
    group([r for r in table if r[2]>100],(x==x.max())&(abs(y-186)<70)&(z>=-500)&(z<=-345))
    lower=[r for r in rows if r not in upper+table]
    # Distribute base and lower fill weight by tributary steel volume.
    a=ids.ravel()
    cy=sum(m*u for n,m,u,v in lower if n in ('base','filling'))/sum(m for n,m,u,v in lower if n in ('base','filling'))
    mass=sum(m for n,m,u,v in lower if n in ('base','filling'))
    u=y[a]
    scale=1+(cy-u.mean())*(u-u.mean())/u.var()
    assert scale.min()>0
    f-=np.bincount(a,weights=scale,minlength=len(pts))*mass*9.81*.5/scale.sum()
    # Hypothetical fixed rear equipment. Sensitivity only.
    if case=='payload':
        rows.append(('extra',750,800,0))
        # Equivalent force plus couple on the last two regions of seat.
        for u,m in ((600,1250),(300,-500)):
            distribute((z==z.max())&(x>245)&(abs(y-u)<=40),m,u)
    kg=sum(r[1] for r in rows)
    cg=sum(r[1]*r[2] for r in rows)/kg
    assert abs(f.sum()+kg*9.81/2)<1e-6 and abs(f@y-f.sum()*cg)<1e-5
    # Prescribed upward pressure. No fixed fork faces or friction restraint.
    width,length,shift,offset=(150,120,0,0) if case=='flat' else (60,40,30,-30)
    centers=np.array(Y)+offset
    split=(cg-centers[0])/(centers[1]-centers[0])
    assert 0<split<1
    forces=np.array([1-split,split])*kg*9.81/2
    h=int(np.diff(np.unique(x)).min())
    for pos,R in zip(centers,forces):
        # Integrate uniform patch pressure against surface shape functions.
        def hat(d,span):
            a,b=-span/2-d,span/2-d
            def F(q):
                return (np.maximum(q+h,0)**2-2*np.maximum(q,0)**2+np.maximum(q-h,0)**2)/(2*h)
            return F(b)-F(a)
        load=hat(x-X-shift,width)*hat(y-pos,length)*(z==-490)
        assert np.isclose(load.sum(),width*length)
        f+=R*load/load.sum()
    assert abs(f.sum())<1e-6 and abs(f@y)<1e-5
    rhs=np.zeros_like(pts,dtype=float)
    rhs[:,2]=f
    print(case,round(kg,2),'kg',round(cg-FACE,2),'mm, reactions per tine N',forces)
    return rhs.ravel(),forces

def vm(stress):
    a,b,c,d,e,g=stress.T
    return np.sqrt(.5*((a-b)**2+(b-c)**2+(c-a)**2)+3*(d*d+e*e+g*g))

def solve(h):
    assert h in (5,10)
    t=20
    ledger=weights()
    cells,origin,tags,names=raster(h)
    centers=(cells+.5)*h+origin
    print(h,t,len(cells),'voxels',round(len(cells)*h**3*DENSITY*2,2),'kg voxel steel')
    pts,ids,dofs,K,S=system(cells,origin,h)
    x,y,z=pts.T
    fixed=np.zeros_like(pts,bool)
    fixed[x==0,0]=True
    # Pin only the remaining three rigid modes. Balanced loads imply zero reactions.
    for j,pos in enumerate(Y):
        i=np.argmin((x-X)**2+(y-pos)**2+(z-SOLE+t)**2)
        fixed[i,2]=True
        if j==0:fixed[i,1]=True
    free=~fixed.ravel()
    print('factoring',free.sum(),flush=True)
    inv=factor(K[free][:,free])
    report=[]
    for j,case in enumerate(('flat','partial','payload')):
        rhs,R=loads(pts,ids,case,ledger)
        u=np.zeros(len(rhs))
        u[free]=inv(rhs[free],13 if j==0 else 33)
        # Normal tractions on the symmetry plane balance the opposite half.
        error=(K@u-rhs).reshape(-1,3)
        error[x==0,0]=0
        residual=np.linalg.norm(error)/np.linalg.norm(rhs)
        assert residual<1e-6,residual
        stress=vm(u[dofs]@S.T)
        print(case,'residual',residual,'max MPa',stress.max(),'at',centers[stress.argmax()])
        for n in names:
            m=tags==names.index(n)
            if not m.any():continue
            peak=np.argmax(stress*m)
            row=[case,n,m.sum(),np.percentile(stress[m],99),stress[peak],*centers[peak]]
            report.append(row)
            if n in ('Pocket roof','Inner skin','Outer bearer'):print(n,np.round(row[3:],3))
        np.savez_compressed(OUT/f'field-{h}-{t}-{case}.npz',centers=centers,tags=tags,names=names,
                            stress=stress,points=pts,disp=u.reshape(-1,3),forces=R)
    inv(np.zeros(free.sum()),-1)
    with (OUT/f'stress-{h}-{t}.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['Case','Part','Voxels half model','p99 MPa','Peak MPa','X','Y','Z'])
        w.writerows(report)


def study(h,t,ledger):
    cells=np.indices((180//h,120//h,t//h)).reshape(3,-1).T
    pts,ids,dofs,K,S=system(cells,np.array([-90,-60,0]),h)
    x,y,z=pts.T
    free=np.repeat(abs(x)!=90,3)
    inv=factor(K[free][:,free])
    entries=ledger
    mass=sum(r[1] for r in entries)
    cy=sum(r[1]*r[2] for r in entries)/mass
    rows=[]
    for i,(name,w,l,cx,dy,extra,share,scale) in enumerate([
            ('flat',150,120,0,0,0,.5,1),
            ('partial',60,40,30,-30,0,.5,1),
            ('payload',60,40,30,-30,750,.5,1),
            ('centre',40,40,0,0,0,.5,1),
            ('sensitivity',40,40,0,0,750,.7,1.5)]):
        # Y moment about the front strip, then share on the more heavily loaded fork.
        force=9.81*share*scale*(mass*(cy-Y[0]-dy)+extra*(800-Y[0]-dy))/(Y[1]-Y[0])
        def width(a,b):return np.clip((b+h)/2-abs(a),0,h)
        patch=width(x-cx,w)*width(y-dy,l)*(z==0)
        assert abs(patch.sum()-w*l)<1e-6
        rhs=np.zeros_like(pts,float)
        rhs[:,2]=patch*force/patch.sum()
        rhs=rhs.ravel()
        u=np.zeros_like(rhs)
        u[free]=inv(rhs[free],13 if not i else 33)
        err=K@u-rhs
        assert np.linalg.norm(err[free])<1e-6*np.linalg.norm(rhs)
        assert abs(err[2::3].sum()+force)<1e-5
        stress=vm(u[dofs]@S.T)
        rows.append([h,t,name,force,np.percentile(stress,99),stress.max(),u[2::3].max()])
        print(*rows[-1],flush=True)
    inv(np.zeros(free.sum()),-1)
    return rows


if __name__=='__main__':
    with (OUT/'land.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['Cell mm','Strip mm','Case','Reaction N','p99 MPa','Peak MPa','Max up mm'])
        w.writerows(study(2,20,weights()))
    h = int(sys.argv[1])
    solve(h)
    if h == 5:
        for src,dest in [('land','fork_land'),('stress-5-20','fork_stress')]:
            Path('machines',dest+'.csv').write_text((OUT/(src+'.csv')).read_text(),newline='\n')
