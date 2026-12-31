# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check 120 mm torque transfer independently on asymmetric end faces."""
import numpy as np
import ngsolve as ng
from netgen.occ import OCCGeometry
from mill_coupled_parent import balanced_load
from mill_plates import poly


def test_load():
    # Skewed quadrilateral gives both centroid offset and a product of inertia.
    body = poly([(-15,-12),(27,-5),(18,20),(-10,10)],"z",0,120)
    for f in body.faces:
        if abs(f.center.z)<1e-6:
            f.name="face"
        if abs(f.center.z-120)<1e-6:
            f.name="nose"
    mesh=ng.Mesh(OCCGeometry(body).GenerateMesh(maxh=10))
    space=ng.VectorH1(mesh,order=1)
    xyz=np.array([tuple(n.point) for n in mesh.vertices])

    def form(expr):
        result=ng.LinearForm(space)
        result+=expr
        return result.Assemble().vec

    load=balanced_load(mesh,space,form,space.TestFunction(),xyz)
    forces=load.reshape(3,3,-1).transpose(0,2,1)
    moment=np.cross([0.,0.,120.],np.eye(3))
    for z,sign in ((120,1),(0,-1)):
        keep=np.isclose(xyz[:,2],z)
        np.testing.assert_allclose(forces[:,keep].sum(1),sign*np.eye(3),atol=1e-10)
        np.testing.assert_allclose(np.cross(xyz[keep],forces[:,keep]).sum(1),sign*moment,atol=1e-9)


if __name__=="__main__":
    test_load()
    print("Balanced 120 mm forces and moments on skew faces")
