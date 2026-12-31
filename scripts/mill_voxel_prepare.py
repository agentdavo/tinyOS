# SPDX-License-Identifier: MIT OR Apache-2.0
"""Input for the offline tiled H8 submodel. Run after mill_assembly.py mounted free."""
import json
import sys
from pathlib import Path
import numpy as np

def stiffness(E,nu):
    # 2 mm cubes map identically from the parent [-1,1]^3.
    signs=np.array([[2*((a>>j)&1)-1 for j in range(3)] for a in range(8)])
    mu=E/(2*(1+nu))
    lam=E*nu/((1+nu)*(1-2*nu))
    K=np.zeros((8,3,8,3))
    for r in signs/np.sqrt(3):
        G=np.array([signs[:,i]*np.prod(1+signs[:,[j,k]]*r[[j,k]],axis=1)/8
                    for i,j,k in [(0,1,2),(1,0,2),(2,0,1)]]).T
        K+=lam*np.einsum("ai,bj->aibj",G,G)+mu*(np.einsum("aj,bi->aibj",G,G)+np.einsum("ab,ij->aibj",G@G.T,np.eye(3)))
    m=K.reshape(24,24)
    assert np.max(np.abs(m-m.T))<1e-8 and np.sum(np.linalg.eigvalsh(m)<1e-6)==6
    # 1 mm/mm uniaxial extension with free lateral contraction
    v=(signs*[1,-nu,-nu]).ravel()
    assert abs(v@m@v-8*E)<1e-6
    return K

def prepare(case):
    a=np.load('build/assembly_'+case+'.npz')
    p,t=a['xyz'],a['tets']
    u=a['fields'][:3].transpose(1,0,2)*1000 # mm under each 1 kN
    if case.endswith("warm"):u=u/1000 # fields already contain mm for the complete temperature step
    names,tags=np.unique(a['tags'],return_inverse=True)
    # The tiled kernel identifies faces and seams by these domain indices.
    expected = ["A journals", "C bearing", "Spindle joint", "X slides", "Y slides", "Z slides",
                "base", "bridge", "carriage", "cradle", "lower", "ram", "spindle", "table", "upper", "walls", "zmotor"]
    if names.tolist()!=expected:
        raise ValueError("Check domain ordering in mill_voxel_full.cpp before preparing this mesh")
    mat=[0 if any(s in name for s in ['slides','bearing','journals','joint']) else
         2 if name in ('lower','upper') else 3 if name=='zmotor' else 1 for name in names]
    x=p[t]
    b=np.linalg.inv(x[:,1:]-x[:,:1])
    grad=b@(u[t[:,1:]]-u[t[:,:1]]).reshape(len(t),3,9)
    path=Path('build/v2_'+case)
    with path.with_suffix('.bin').open('wb') as f:
        np.array([len(t),len(names),*mat],'<i4').tofile(f)
        for E,nu in [(210000,.30),(42500,.22),(70000,.30)]:
            stiffness(E,nu).astype('<f8').tofile(f)
        tags.astype('<i4').tofile(f)
        np.column_stack([x.reshape(len(t),12),b.reshape(-1,9),u[t[:,0]].reshape(-1,9),grad.reshape(-1,27)]).astype('<f8').tofile(f)
    info={'names':names.tolist(),'mat':mat,'volumes':np.bincount(tags.ravel(),1/abs(np.linalg.det(b))/6).tolist()}
    path.with_suffix('.json').write_text(json.dumps(info))
    print(case,len(t),sum(info['volumes'])/8,'expected cells',flush=True)

if __name__=='__main__':
    for key in sys.argv[1:] or ['mounted','free']:
        prepare(key)
