# SPDX-License-Identifier: MIT OR Apache-2.0
"""Analytic and direct-system checks of the two-way constraint."""
import numpy as np
from mill_coupled import brick, trace, rigid, triplets, E, RHO


def check(h):
    # Exact 8 mm steel cube. x ends tied to two macro triangles per face.
    shape=np.full(3,8//h)
    xyz,_,K,M=brick(shape,h)
    corners=np.indices((2,2,2))[::-1].reshape(3,-1).T*8
    faces=np.array([[0,2,6],[0,6,4],[1,3,5],[3,5,7]])
    b,idx,P=trace(corners,faces,xyz,np.zeros(3),shape*h,[2,3,4,5])
    r=triplets(b)
    i=np.setdiff1d(np.arange(K.shape[0]),r)
    A=K[i][:,i].toarray()
    B=(K[i][:,r]@P).toarray()
    D=(P.T@K[r][:,r]@P).toarray()
    H=np.linalg.solve(A,-B)
    S=D+B.T@H
    np.testing.assert_allclose(S, S.T,atol=1e-8)
    R=rigid(corners[idx],np.zeros(3))
    np.testing.assert_allclose(S@R,0,atol=1e-7)
    np.testing.assert_allclose(P@R,rigid(xyz[b],np.zeros(3)),atol=1e-8)
    # Prescribed axial extension with free Poisson contraction.
    U=(corners[idx]*[1,-.3,-.3]).ravel()
    np.testing.assert_allclose(U@S@U,E*8**3)
    np.testing.assert_allclose(H@U,(xyz*[1,-.3,-.3]).ravel()[i],atol=1e-10)
    np.testing.assert_allclose(M.sum(),3*RHO*8**3)
    # Random forces on both levels with compliant supports. Check force,
    # moment and displacement recovery against a single dense solve.
    V=np.eye(len(U))*5000
    f=np.random.default_rng(7).normal(size=len(i)+len(U))
    g=f[len(U):]
    u=np.linalg.solve(S+V,f[:len(U)]+H.T@g)
    v=H@u+np.linalg.solve(A,g)
    direct=np.linalg.solve(np.block([[D+V,B.T],[B,A]]),f)
    np.testing.assert_allclose(np.r_[u,v],direct,atol=1e-13)
    np.testing.assert_allclose(R.T@(V@u-f[:len(U)]),rigid(xyz,np.zeros(3))[i].T@g,atol=1e-9)


def test_stale_ports():
    from pathlib import Path
    from tempfile import TemporaryDirectory
    from mill_coupled import check_trace
    with TemporaryDirectory() as tmp:
        root=Path(tmp)
        xyz=np.eye(3)
        np.savez(root/"mesh.npz",xyz=xyz)
        np.savez(root/"index.npz",edge=xyz[:1],d=[0,3,6])
        check_trace(root,["."])
        for d in ([0,4,6],[1,4,7],[0,4,8]):
            np.savez(root/"index.npz",edge=xyz[:1],d=d)
            with np.testing.assert_raises(ValueError):
                check_trace(root,["."])
        (root/"export.pending").touch()
        with np.testing.assert_raises(RuntimeError):
            check_trace(root,["."])


if __name__=="__main__":
    test_stale_ports()
    for pitch in (4,2):
        check(pitch)
    print("H8 mass, affine patch, six rigid modes, force/moment and coupled solution passed")
