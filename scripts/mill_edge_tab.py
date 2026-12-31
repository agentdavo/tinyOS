# SPDX-License-Identifier: MIT OR Apache-2.0
"""Single-slit edge tab, sacrificial fit coupons only. Millimetres."""
from pathlib import Path
import numpy as np
import json
import csv
from itertools import combinations
from mill_snap_profile import arc

OUT=Path("build/edge-tab")
T=12.7
SLOTS=[22.9,22.7,22.0]
def upper():
    a=[(0,10.5)]
    for x in [1.6,5.9,10.2]:
        a.extend([(x+.15,10.5),(x,11.5),(x+.4,11.5),(x+3.6,10.5)])
    return a+[(16,8),(16,4),(15,3),(-5,3)]+arc(-5,0,3,90,180,32)

def profile():
    a=upper()
    return [(x,-z) for x,z in a]+a[-2::-1]

def blank():
    return [(-48,-34),(0,-34)]+profile()+[(0,34),(-48,34)]

def test(h):
    """Symmetric loads across actual crest flats. Estimate the limit of elasticity only."""
    import ngsolve as ng
    from netgen.geom2d import SplineGeometry
    path=blank()
    geo=SplineGeometry()
    pts=[geo.AppendPoint(float(x),float(z)) for x,z in path]
    for i,(x,z) in enumerate(path):
        j=(i+1)%len(path)
        x1,z1=path[j]
        name='fixed' if x==x1==-48 else 'free'
        if abs(z)==11.5 and z==z1:
            name=('t' if z>0 else 'b')+str(int(x//4))
        geo.Append(['line',pts[i],pts[j]],bc=name)
    mesh=ng.Mesh(geo.GenerateMesh(maxh=h))
    V=ng.VectorH1(mesh,order=2,dirichlet='fixed')
    u,v=V.TnT()
    eps=lambda w:ng.Sym(ng.Grad(w))
    def stress(w):
        e=eps(w)
        return 210000/1.3*(e+.3/.7*ng.Trace(e)*ng.Id(2))
    a=ng.BilinearForm(V,symmetric=True)
    a+=T*ng.InnerProduct(stress(u),eps(v))*ng.dx
    a.Assemble()
    inv=a.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')
    forces=[]
    for i in range(3):
        f=ng.LinearForm(V)
        f+=-v[1]/.4*ng.ds(f't{i}')
        f+= v[1]/.4*ng.ds(f'b{i}')
        f.Assemble()
        forces.append(f)
    g=ng.GridFunction(V)
    C=np.empty((3,3))
    for i,f in enumerate(forces):
        g.vec.data=inv*f.vec
        C[i]=[ng.InnerProduct(g.vec,q.vec) for q in forces]
    # Total closure of opposed tips. A contact can push only.
    assert np.allclose(C,C.T)
    for state,first in [('first entering tooth',2),('fully seated',0)]:
        candidates=[]
        for n in range(1,4):
            for ids in combinations(range(first,3),n):
                p=np.zeros(3)
                p[list(ids)]=np.linalg.solve(C[np.ix_(ids,ids)],np.ones(n))
                if min(p)>=0 and min((C@p)[first:])>=1-1e-6:candidates.append(p)
        assert len(candidates)==1
        p=candidates[0]
        load=forces[0].vec.CreateVector()
        load[:]=0
        for q,f in zip(p,forces):load.data+=q*f.vec
        g.vec.data=inv*load
        s=stress(g)
        vm=ng.sqrt(s[0,0]**2+s[1,1]**2-s[0,0]*s[1,1]+3*s[0,1]**2)
        root=max(float(vm(mesh(-5+3.12*np.cos(t),3.12*np.sin(t))))
                 for t in np.linspace(np.pi/2,1.5*np.pi,161))
        # Hypothetical 345 MPa screening level. Not an indentation/yield model.
        mean=max(p)/(.4*T)
        row=[h,state,*p,root,mean,345/root,345/mean]
        print(row)
        yield row

def export():
    import mill_plates as plate
    import mill_base_pack as pack
    from netgen.occ import Compound
    shop=plate.Shop()
    shop.plate('test','Edge tab',T,'y',-T/2,blank())
    tab=shop.pieces[0].solid
    for height in SLOTS:
        r=height/2
        shop.plate('test','Wall',T,'x',0,[(-32,-34),(32,-34),(32,34),(-32,34)],
                   windows=[[(-7.25,-r),(7.25,-r),(7.25,r),(-7.25,r)]])
    for i,q in enumerate(shop.pieces,811):
        q.slots=q.windows
        assert len(q.solid.solids)==1
        pack.dxf(q,i,OUT,(-30,16,10) if i==811 else (-12,16,10))
        if i!=811:
            assert (tab*q.solid).mass>0
            Compound([tab,q.solid.Move((20,0,0))]).WriteStep(str(OUT/f'811-{i}-open.step'))

def viewer():
    s=Path(__file__).with_suffix('.html').read_text(encoding='utf8')
    (OUT/'Edge.html').write_text(s.replace('__FLAT__',json.dumps(blank())),encoding='utf8')

if __name__=='__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    export()
    with (OUT/'screen.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['mesh mm','state','rear N/mm','middle N/mm','leading N/mm','root MPa/mm',
                    'crest mean MPa/mm','closure at root reference mm','closure at crest reference mm'])
        for h in (1,.5,.3):w.writerows(test(h))
    viewer()
