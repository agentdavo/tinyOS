# SPDX-License-Identifier: MIT OR Apache-2.0
"""Local radial flexibility of the A wheel support. mm, N. Bonded upper bound."""
import math
import ngsolve as ng
from netgen.occ import OCCGeometry
import mill_trunnion as tr
from mill_a_drive import E, G, LOAD, journal


def bridge():
    names = ("Belt backplate", "Wheel bearing cup", "Bearing bridge pad", "Backplate stand-off")
    pieces = [q.solid for q in tr.parts() if q.name in names and q.solid.center.x > 0]
    assert len(pieces) == 5
    part = sum(pieces[1:], pieces[0])
    assert len(part.solids) == 1
    for f in part.faces:
        lo, hi = f.bounding_box
        if max(abs(lo.x-388),abs(hi.x-388)) < .001:
            f.name = "pad"
        if abs(lo.x-416)<.001 and abs(hi.x-437)<.001 and abs(hi.y-45)<.001:
            f.name = "cup"
            f.maxh = 5
    return part


def solve(part, h):
    mesh = ng.Mesh(OCCGeometry(part).GenerateMesh(maxh=h))
    area = lambda tag: ng.Integrate(ng.CoefficientFunction(1)*ng.ds(tag),mesh)
    assert abs(area("pad") - (20*34 + 2*32*44)) < .1
    assert abs(area("cup") / (2*math.pi*45*21)-1) < .02
    space = ng.VectorH1(mesh,order=2,dirichlet="pad")
    u,v = space.TnT()
    strain = lambda f: ng.Sym(ng.Grad(f))
    a = ng.BilinearForm(space,symmetric=True)
    a += (2*G*ng.InnerProduct(strain(u),strain(v)) + E*.3/(1.3*.4)*ng.div(u)*ng.div(v))*ng.dx
    # Apply cosine pressure on the loaded half toward the pinion.
    direction = ng.CoefficientFunction((0,tr.motor[0]/tr.C,-270/tr.C))
    normal = -ng.specialcf.normal(3)
    dot = direction*normal
    weight = ng.IfPos(dot,dot,0)*ng.IfPos(436-ng.x,1,0)*ng.IfPos(ng.x-418,1,0)
    force = weight*normal*LOAD/ng.Integrate(dot*weight*ng.ds("cup"),mesh)
    f = ng.LinearForm(space)
    f += force*v*ng.ds("cup")
    a.Assemble()
    f.Assemble()
    displacement = a.mat.Inverse(space.FreeDofs(),inverse="sparsecholesky")*f.vec
    k = LOAD**2/(1000*ng.InnerProduct(f.vec,displacement))
    print(h,space.ndof,"cup N/um",round(k,2),flush=True)
    for bearing in (150,300):
        total = 1/(1/k+1/bearing)
        print("with bearing",bearing,"combined",round(total,2),"L/R um",
              [round(float(journal(left,468,total)[0]),2) for left in (True,False)],flush=True)


if __name__ == "__main__":
    ng.SetNumThreads(2)
    model = bridge()
    with ng.TaskManager():
        for size in (16,10):
            solve(model,size)
