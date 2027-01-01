# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare Y motor ends. Local four-patch and bonded wall boundary conditions."""
import argparse
import math
import json
from pathlib import Path
import mill_structure as ms
import mill_plates as p
import ngsolve as ng
from netgen.occ import OCCGeometry


def trial(d, h, local):
    shop = p.Shop(joints=local)
    p.walls(shop, d)
    comp = [q for q in shop.pieces if q.solid.center.x > 0]
    x,z=p.Y_SCREW,p.Y_HIGH
    end=p.y_thread(d)[1]
    seat,face=end+p.SEAT["y"],end+p.MOTOR["y"]
    outboard=d.get("y_outboard",False)
    mount=next(q.solid for q in comp if q.name=="Mount of the Y motor")
    kg=mount.mass*p.STEEL
    if local:
        # Thin annular steel pads under the four holes isolate the seating
        # pattern. Hold their bottoms. Keep the actual drilled mount.
        w=mount
        for at in p.y_anchors(d):
            w+=p.rod("z",at,9,p.TOP-1,p.TOP)-p.rod("z",at,4.5,p.TOP-2,p.TOP+1)
        w=w.UnifySameDomain()
        base=p.TOP-1
    else:
        w=p.welded(comp,"walls")
        base=ms.JOINT
    assert len(w.solids)==1
    print("Local" if local else "Bonded",outboard,h,round(kg,3),"kg",flush=True)
    for f in w.faces:
        if abs(f.center.z-base)<.001:
            f.name="base"
        if abs(f.center.y-seat)<.001 and abs(f.center.x-x)<.01 and abs(f.center.z-z)<.01:
            f.name="apply"
            f.maxh=4
        if abs(f.center.y-face)<.001 and f.bounding_box[1].z>z:
            f.name="motor"
    mesh=ng.Mesh(OCCGeometry(w).GenerateMesh(maxh=h,grading=.45))
    mesh.Curve(2)
    ds=ng.ds("apply")
    area=ng.Integrate(ng.CF(1)*ds,mesh)
    assert abs(area-math.pi*(p.FIXED["y"][0]**2-(19 if outboard=='rib' else 17)**2))<10,area
    assert ng.Integrate(ng.CF(1)*ng.ds("base"),mesh)>600
    V=ng.VectorH1(mesh,order=2,dirichlet="base")
    u,v=V.TnT()
    mu=210000/2.6
    lam=2*mu*.3/.4
    a=ng.BilinearForm(V,symmetric=True)
    a+=(2*mu*ng.InnerProduct(ng.Sym(ng.Grad(u)),ng.Sym(ng.Grad(v)))+lam*ng.div(u)*ng.div(v))*ng.dx
    a.Assemble()
    inv=a.mat.Inverse(V.FreeDofs(),inverse="sparsecholesky")
    # Zero net force and one N mm about the shaft at the servo face.
    motor=ng.ds("motor")
    # The bonded pad may merge with the motor face below the flange.
    mask=ng.IfPos(ng.z-p.TOP,1,0)
    am=ng.Integrate(mask*motor,mesh)
    assert am>3000
    X,Z=[q-ng.Integrate(q*mask*motor,mesh)/am for q in (ng.x,ng.z)]
    polar=ng.Integrate((X*X+Z*Z)*mask*motor,mesh)
    loads=[v[i]/area*ds for i in range(3)]+[(Z*v[0]-X*v[2])/polar*mask*motor]
    out=[]
    for i,load in enumerate(loads):
        f=ng.LinearForm(V)
        f+=load
        f.Assemble()
        answer=f.vec.CreateVector()
        answer.data=inv*f.vec
        out.append(float(ng.InnerProduct(answer,f.vec))*(1e9 if i==3 else 1e6))
    assert min(out)>0
    print("xyz um/kN, torsion urad/Nm",out,flush=True)
    return dict(outboard=outboard,local=local,h=h,kg=kg,xyz=out,ndof=V.ndof)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local",action="store_true")
    parser.add_argument("--rib",action="store_true",help="Run just the reinforced lug trial")
    args=parser.parse_args()
    ng.SetNumThreads(3)
    rows=[]
    Path("build").mkdir(exist_ok=True)
    with ng.TaskManager():
        for h in ((10,6) if args.local else (34,21)):
            for flag in (('rib',) if args.rib else (False,True)):
                rows.append(trial(dict(ms.DESIGN,y_outboard=flag),h,args.local))
    Path("build/y_"+("lug" if args.local else "wall")+("_rib" if args.rib else "")+".json").write_text(json.dumps(rows,indent=2))
