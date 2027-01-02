# SPDX-License-Identifier: MIT OR Apache-2.0
"""Opposed lock A. Units N, mm, um. PSC 40 collar and matched piston."""
import numpy as np

from math import pi,sqrt,hypot
from c31_lock import H,sg,c,s,angles,p,A,drag,press,out
from c31_shape import o
import b_beam as beam,shaft as sh
from scipy.linalg import solve
def flank():
    from c4_cad import shaft4
    f=next(f for f in shaft4().faces if 12.51<f.mass<12.52 and 0<f.center[1]<2 and f.center[0]>33)
    from c4_cad import piston
    g=next(g for g in piston().faces if 8.58<g.mass<8.59 and 0<g.center[1]<2 and g.center[0]>33)
    q=list((f*g).faces)
    assert len(q)==1
    print('flanks, common, centre',f.mass,g.mass,q[0].mass,q[0].center)
    return q[0].mass,hypot(*list(q[0].center)[:2])
def shaft(neck=52):
    # New shaft with retained bearing locations. Condense static bending to face and lock.
    beam.L.start=p.seat;beam.L.end=p.end
    beam.L.front[:]=[p.seat+6.5+15*i for i in range(4)]
    sh.rows[:4]=beam.L.front
    beam.new=[(24,neck,28),(6.1,76,32),(18.3,66,32),(58,60,32),(10,56,32),
              (2.6,44,32),(3,44,34),(164-p.recess-5.6,44,32),*beam.new[-2:]]
    print("shaft sections",beam.new)
    with beam.installed(1):
        # Rotating hardware lumped into occupied bands. Rear envelope is a sensitivity.
        sh.bands=[sh.bands[0],(18,100,.220,22.),(100,178,.200,20.),(178,310,.46,46.)]
        sh.points=sorted(set(sh.points+[29.5,18,100,178,310]))
        nodes,K,*_=sh.fe(p.d.tools[0],1,3)
        j=nodes.index(29.5)*2
        J=[0,1,j,j+1]
        C=solve(K,np.eye(len(K))[:,J],assume_a='pos')[J]*1000
        for tool in [(0,0,0,0),(.65,28,.00036,.00015),(1.5,65,.003,.0004)]:
            for scaleK in (1,.75):
                m=sh.fe(tool,scaleK,3)
                y,ka,_=sh.stat(m)
                print(tool,scaleK,'kr ka Hz rpm1x 2x',1/y[0],ka,beam.crossing(m[1:4],0)/30,beam.crossing(m[1:4],-2)*2,beam.crossing(m[1:4],-1))
        return C
def run():
    area,R=flank()
    C=shaft()
    tip=np.array([1.,-60,0,0])
    print('bearing only N/um at face and tip',1/C[0,0],1/(tip@C@tip))
    M=2000*hypot(89.5,27)+98000
    D=2*M/R+(4000+54000/R)/sqrt(3)
    norm=1.5*sqrt(96)
    P=np.eye(96)-H@np.linalg.solve(H.T@H,H.T)
    def scale(v):return norm*v/np.linalg.norm(v)
    errors=[scale(P@v) for v in [np.cos(2*angles),np.sign(np.cos(24*angles)),sg*np.sin(5*angles),
                   -np.eye(96)[0],-np.repeat(np.eye(48)[0],2),np.sign(np.sin(3*angles+.1))*sg]]
    errors.extend([scale(P@u) for u in np.random.default_rng(32).normal(size=(40,96))])
    errors=[e for e in errors if max(abs(e))<=5]
    from scipy.optimize import brentq
    for j in (0,1,3,16):
        def spike(x):return scale(P@(np.cos(2*angles)-x*np.eye(96)[j]))
        errors.append(spike(brentq(lambda x:np.max(abs(spike(x)))-5,0,9)))
    print('errors',len(errors),max(np.max(abs(e)) for e in errors),'area piston, losses',A,drag)
    # physical displacement vector (z, tilt_x, tilt_y, twist, y, -x). First coordinate axial um.
    G=H*np.array([1,R,R,sqrt(3)*R,sqrt(3),sqrt(3)])
    def compliance(mask,K):
        B=G[mask]
        # sign convention: slope x gives axial displacement -x*slope, physical y from tangential cos.
        J=np.linalg.inv((B.T@B)*(K/2))
        # flexibilities at z29.5 [x,dx/dz,y,dy/dz,twist], eliminate free axial piston stroke.
        J=J[np.ix_([5,1,4,2,3],[5,1,4,2,3])]*np.outer([-1,-1,1,-1,1],[-1,-1,1,-1,1])
        tipC=tip@C@tip
        Y=tip@C[:,2:]
        W=np.kron(np.eye(2),C[2:,2:])
        J[:4,:4]+=W
        A=np.zeros((5,3));A[:2,0]=Y;A[2:4,1]=Y;A[4,2]=1
        # rigid support after guide take-up, torsional load acts through the teeth only.
        y=np.linalg.solve(J[:4,:4],A[:4])
        Q=np.diag([tipC,tipC,J[4,4]])-A[:4].T@y
        Q[2,2]-=J[4,:4]@np.linalg.solve(J[:4,:4],J[:4,4])
        Q[2,:2]=Q[:2,2]=J[4,:4]@y[:,:2]
        T=np.array([[1,0],[0,1],[0,27]])
        return 1/np.linalg.eigvalsh(T.T@Q@T)[::-1]
    for bar in (98,100):
        lo=A*bar/10-drag-2000;hi=A*bar/10+2000
        print('bar, eccentricity, nominal flank reserve N, frictionless gross climb torque Nm',bar,M/lo,(lo-D)/96,(lo-2*M/R-4000/sqrt(3))*R*sqrt(3)/1000)
        for K in (20,50,100,150,200,250,300):
            counts=[];peaks=[];stiff=[];sl=[];seen=set()
            for load in (lo,hi):
                for phi in np.arange(24)*pi/12:
                    for sign in (1,-1):
                        v=np.array([load,M/R*np.cos(phi),M/R*np.sin(phi),sign*54000/(R*sqrt(3)),
                                 -2000*np.sin(phi)/sqrt(3),2000*np.cos(phi)/sqrt(3)])
                        for j,e in enumerate(errors):
                            count,peak,d=press(v,K,e+5*c)
                            mask=H@d>e+5*c+1e-9
                            counts.append(count)
                            peaks.append((peak/area,j,load,phi,sign))
                            key=mask.tobytes()
                            if key not in seen:
                                seen.add(key)
                                assert np.linalg.matrix_rank(G[mask])==6
                                stiff.append(compliance(mask,K))
                            sl.append(abs(d[3]/sqrt(3)))
            # nonexpansive projection upper bound in axial force. Flank normal = axial / sin30.
            upper=2*((hi+D)/96+K*norm/2)/area
            print('K, min both, peak MPa / case, patch75, bound100, tip stiffness range, max elastic pitch shift um',
                K,min(counts),np.round(max(peaks),3),round(max(peaks)[0]/.75,2),round(upper,2),np.round([np.min(stiff),np.max(stiff),max(sl)],3),flush=True)
    print('3 arcsec at pitch um',R*1000*pi/216000,'lost motion um',27e3*(.10/44+.04/55.5))
if __name__=='__main__':run()






