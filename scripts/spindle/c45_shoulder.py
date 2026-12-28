# SPDX-License-Identifier: MIT OR Apache-2.0
"""Test whether moving additional relief toward the sides helps at low angles."""
from c45_search import *
def extended(p,g,v):
    h=np.clip((g-35)/18,0,1)
    w=h**3*(10-15*h+6*h*h)
    k=p[7]
    u=k*abs(v)**p[8]
    low=p[9]*(-np.log1p(-u)-u)/(-np.log1p(-k)-k)
    return relief(p[:8],g,v)+.001*(1-w)*(low-crown(p[:8],g,v)+p[10]*v*v)
def shoulder():
    batch.relief=extended
    rng=np.random.default_rng(4503)
    p=np.loadtxt(out/'refined.txt')
    ps=np.column_stack([np.tile(p,(180,1)),rng.uniform(2,4,180),rng.uniform(23,49,180),rng.uniform(0,3,180)])
    ps[:,7]=rng.choice([.94,.975,.99,.995],len(ps))
    s=Sweep(30,32,threads=3)
    v,j=s.run(ps,[22572])
    x=j[:,:, :,5].max((1,2))+.3*j[:,:,:,8].max((1,2))
    x[v[:,0,0]<=0]=1e7
    ps=ps[np.argsort(x)[:10]]
    v,j=Sweep(44,36,threads=3).run(ps,targets)
    peak=j[:,:,:,5].max(2);edge=j[:,:,:,6:9].max(2)
    a=np.column_stack([ps,peak,edge.max(2),v[:,:,0]])
    np.savetxt(out/'shoulder.csv',a,delimiter=',',fmt='%.9g',comments='',header='a26,a37,a48,a57,a65,a75,b,k,q,low_b,low_a,'+','.join(f'{t}_{i}' for t in ['peak','edge','iterations'] for i in targets))
    print(a[:,[7,8,9,10,11,12,13,14,15]].round(2))
if __name__=='__main__':shoulder()
