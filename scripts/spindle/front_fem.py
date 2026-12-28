# SPDX-License-Identifier: MIT OR Apache-2.0
"""Quadratic NGSolve elasticity. Radial/axial section, N, mm, MPa. No stress clipping."""
from math import pi,hypot,sqrt,sin,cos,radians,atan2
import numpy as np
import ngsolve as ng
from netgen.geom2d import SplineGeometry
from netgen.meshing import MeshPoint
import front_data as p

ng.SetNumThreads(1)
def mesh(groove,h):
    g=SplineGeometry()
    points={}
    def point(q):
        k=tuple(round(v,8) for v in q)
        if k not in points: points[k]=g.AppendPoint(*q)
        return points[k]
    for a,b,via,lab in p.spans(groove):
        if via:
            # netgen rational quadratic control at intersection of tangents
            z=np.array(via)
            chord=(np.array(a)+b)/2
            ratio=np.linalg.norm(z-chord)/np.linalg.norm(np.array(a)-chord)
            ctrl=chord+(z-chord)*2/(1-ratio**2)
            g.Append(['spline3',point(a),point(ctrl),point(b)],bc=lab,maxh=h*.45)
        else:
            g.Append(['line',point(a),point(b)],bc=lab)
    if not groove: g.AddCircle((p.px,p.pz),p.pr+p.pclear,leftdomain=0,rightdomain=1,bc='pin',maxh=.55*h)
    return ng.Mesh(g.GenerateMesh(maxh=h)).Curve(3)

def run_case(groove,h):
    m=mesh(groove,h)
    x,y=ng.x,ng.y
    V=ng.VectorH1(m,order=2,dirichlet='fix' if groove else 'pin')
    u,v=V.TnT()
    E,nu=p.d.E,p.d.nu
    mu=E/(2*(1+nu))
    lam=E*nu/((1+nu)*(1-2*nu)) if groove else E*nu/(1-nu**2)
    def strain(w):
        a=ng.Sym(ng.Grad(w))
        return a,w[0]/x if groove else 0
    def stress(w):
        e,hoop=strain(w)
        c=lam*(ng.Trace(e)+hoop)
        return 2*mu*e+c*ng.Id(2),2*mu*hoop+c if groove else 0
    half=ng.IfPos(22-y,3.15,p.half)
    width=2*pi*x if groove else 2*ng.IfPos(p.slope*(x-p.intercept)-half,half,p.slope*(x-p.intercept))
    q,r=stress(u)
    e,t=strain(v)
    K=ng.BilinearForm(V,symmetric=True)
    K+=width*(ng.InnerProduct(q,e)+r*t)*ng.dx
    K.Assemble()
    inv=K.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')
    rho=p.d.rho
    mass=ng.Integrate(width*rho,m)
    wt=width*rho*(p.rpm*pi/30)**2*x
    spin=ng.Integrate(wt,m)
    cz=ng.Integrate(wt*y,m)/spin
    if not groove:
        print('jaw g spin N z',mass*1e6,spin,cz)
    def solve(factor,sp):
        P=p.forces(.06,p.new,spin*sp,cz)
        uout=ng.GridFunction(V)
        rhs=ng.LinearForm(V)
        if groove:
            # Stop transmits forward force into the z39 shoulder. Relieved edge over fillet.
            loads={'stop':(0,-10111)}
        else:
            loads={'tool':P['tool'],'cam':P['cam'],'return':P['ret']}
        for name,force in loads.items():
            area=ng.Integrate(width,m,definedon=m.Boundaries(name))
            if h==.14 and factor==1: print(name,'area mm2 mean MPa',area,hypot(*force)/area)
            rhs+=factor*width*ng.InnerProduct(ng.CF(force),v)/area*ng.ds(name)
        rhs+=sp*wt*v[0]*ng.dx
        rhs.Assemble()
        uout.vec.data=inv*rhs.vec
        q,r=stress(uout)
        vm=ng.sqrt(q[0,0]**2+q[1,1]**2+r*r-q[0,0]*q[1,1]-r*ng.Trace(q)+3*q[0,1]**2)
        # All element integration points. Report the global peak and finite regions separately.
        rule=ng.IntegrationRule(ng.ET.TRIG,4)
        pts=m.MapToAllElements(rule,ng.VOL)
        arr=ng.CF((x,y,vm,ng.Norm(uout)*1000)).__call__(pts)
        X,Y,S,U=arr.T
        mask=(X>14.96)&(Y<39.65)&(Y>38.84) if groove else (X>7.02)&(Y>14.93)&(Y<15.90)
        print('groove' if groove else 'jaw',h,m.ne,'load x, spin, peak MPa, r,z, root MPa, max um',
              factor,sp,*np.round([S.max(),X[S.argmax()],Y[S.argmax()],S[mask].max(),U.max()],3))
        return spin,cz
    if h==.14: solve(1.25,1)
    return solve(1,0)

if __name__=='__main__':
    for g in (False,True):
        for h in (.45,.25,.14):
            spin,z=run_case(g,h)

