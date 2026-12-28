# SPDX-License-Identifier: MIT OR Apache-2.0
"""Per-row axial contact and shaft compression, basic rating life and heat sensitivities."""
from math import pi
import numpy as np
from scipy.optimize import brentq,root
import inputs as d
import b_inputs as b
import b_beam as beam
import shaft as s
import layout as L

def forces(i,force,closure=0):
    p = b.pre[i]
    h = 3*p/(b.stiff[i]*d.hybrid)
    signs = np.array([1,1,-1,-1])
    # Increment from an installed equal preload, supports fixed axially.
    spans = sorted(set(L.front+[b.L]))
    comp = np.zeros(3)
    for x,y in zip(spans,spans[1:]):
        comp[np.searchsorted(L.front,(x+y)/2)-1] += 1000*(y-x)/s.fields((x+y)/2)[4]
    def q(u):
        return p*np.maximum(0,1+(closure+signs*u)/h)**1.5
    def fun(u):
        # compression positive, absolute displacements in micrometres
        axial = -np.diff(u)/comp
        return signs*(q(u)-q(0))+np.diff(np.r_[force,axial,0])
    sol = root(fun,np.zeros(4))
    assert max(abs(fun(sol.x)))<1e-4
    return q(sol.x),min(h+closure+signs*sol.x)

def life(i,j,closure=0):
    damage = np.zeros((2,6))
    for w,rpm,f,a,l in b.duty:
        scale = 1-(1-d.speed_k[1])*rpm/d.rpm
        R = abs(s.stat(s.fe(d.tools[0],scale),f,l)[2])
        for row,sgn in zip(damage,(1,-1)):
            fa = np.r_[forces(i,sgn*a,closure)[0],np.repeat(b.rear_p[j],2)]
            P = np.where(fa<=d.e*R,R,d.X*R+d.Y*fa)
            row += w*60*rpm/1e6*(P/np.repeat(d.C,[4,2]))**3
    return np.min(1/damage,axis=0)


def run():
    for i,j in ((0,0),(1,0),(2,0),(1,1),(1,2)):
        with beam.installed(i):
            s.kr[4:] *= b.rear_k[j]/b.rear_k[0]
            p,r = b.pre[i],b.rear_p[j]
            print('ROWS', 'ABC'[i],'ABC'[j], 'rpm guides', d.speed[0]*b.speed[i],d.speed[2]*b.rear_v[j])
            for x in d.contact if j==0 else [0]:
                lift = [brentq(lambda f:forces(i,f*k,x)[1],0,12000) for k in (1,-1)]
                print('closure um, lifts N, drill row N +/-',x,np.round(lift),
                      *[np.round(forces(i,k*b.drill,x)[0]) for k in (1,-1)])
            print('basic per-row h',np.round(life(i,j)))
            for scale in d.speed_k:
                u,k,R = s.stat(s.fe(d.tools[0],scale))
                print('tangent scale, face N/um',scale,round(1/u[0],2),round(k,2))
            # Phase 2 gross drag plus load-dependent delta relative to A/A.
            delta = np.array([p-b.pre[0],r-b.rear_p[0]])*d.Y*b.mu_ref/2*np.array([60,40])/1000
            W = (np.array(d.cool[2:])+delta)*np.array([4,2])*2*pi*d.rpm/60
            print('drag W, total W, L/min',np.round(W),round(d.motor_loss+W.sum()),
                  round((d.motor_loss+W.sum())*60/(d.water[0]*d.water[2]),2))
            if (i,j)==(1,0):
                print('approach loss to lift at drill N', [brentq(lambda x:forces(i,k*b.drill,x)[1],-3,0) for k in (1,-1)])
                print('drill Fr per row @6000',s.stat(s.fe(d.tools[0],.94),100,80)[2])
                print('life vs closure',[(x,round(min(life(i,j,x)))) for x in d.contact])

def coupled():
    # Uniform circumferential quadrature, not a guessed ball count. Normal approach expressed axially.
    # No moment arms inside a row, angular misalignment, clearance dynamics or thermal feedback.
    from math import tan,radians
    with beam.installed(1):
        nodes,K,_,_,A = s.fe(d.tools[0])
        ix = np.array([nodes.index(z) for z in L.front])
        jj = 2*ix
        C = np.linalg.inv(K)
        H = np.linalg.inv(A)
        cos = np.cos(2*pi*np.arange(128)/128)/tan(radians(d.angle))
        sense = np.array([1,1,-1,-1])
        h,p = 3*b.pre[1]/(b.stiff[1]*d.hybrid),b.pre[1]
        ka = 1.5*p/h
        for f,l,fa in [(100,80,b.drill),(100,80,-b.drill),(b.F,b.arm,0),
                       (b.overload,b.arm,0),(b.shock*b.overload,b.arm,0)]:
            force = np.zeros(len(K))
            force[:2] = f,-f*l
            def result(x,ret=False):
                u,v = x[:4],x[4:]
                q = p*np.maximum(0,1+(sense*u+(cos[:,None]*v))/h)**1.5
                axial = sense*(q.mean(0)-p)
                radial = (q*cos[:,None]).mean(0)
                du = H[:,0]*fa+H[:,ix]@(ka*u-axial)
                y = C@force+C[:,jj]@(s.kr[:4]*v-radial)
                if ret:
                    return q.mean(0),radial,y
                return x-1000*np.r_[du[ix],y[jj]]
            sol = root(result,np.zeros(8))
            assert max(abs(result(sol.x)))<1e-5
            fa_i,fr,y = result(sol.x,True)
            rear = s.kr[4:]*1000*np.array([y[2*nodes.index(z)] for z in L.rear])
            assert abs(sum(fr)+sum(rear)-f)<.01 and abs(sense@fa_i-fa)<.01
            normal = np.r_[fa_i,d.pre[1],d.pre[1]]
            radial = abs(np.r_[fr,rear])
            P0 = np.maximum(radial,.5*radial+d.Y0*normal)
            print('coupled F Fa, front axial, all Fr, tip um, static ratio',
                  f,fa,np.round(fa_i,1),np.round(np.r_[fr,rear],1),round(1000*(y[0]-l*y[1]),2),
                  round(min(np.repeat(d.C0,[4,2])/P0),2))
