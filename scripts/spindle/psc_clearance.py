# SPDX-License-Identifier: MIT OR Apache-2.0
"""Tolerance interference screen in the jaw centre plane. Units N and mm."""
import psc_float as k
import numpy as np
from itertools import product
import front_data as p
def run():
    # Angular range and spring ageing corners including maximum and minimum cam moment arm.
    data=k.grid(3)
    lim=[np.inf]*6
    camerr=0.
    for mu,pmu,hmu,F,w,offset,life in product((.06,.1),(.06,.1),(.06,.1),(3600,4000),(0,65),(-1.2,1.2),(.9,1)):
        sol=k.solve(data,mu,F,w,offset=offset,pivot_mu=pmu,flank_mu=hmu,stack_factor=life)
        B,G,R,L=data
        C,Z,end=k.geometry(data)
        q,s,a=sol[2],sol[3],np.radians(sol[4])
        def turn(x,z):
            return (p.px+(x-p.px)*np.cos(a)+(z-p.pz)*np.sin(a),
                    p.pz-(x-p.px)*np.sin(a)+(z-p.pz)*np.cos(a)+q)
        # The most intrusive entry uses the latest start of the 45 degree flank.
        # The shortest l15 and the two inner lead angles can only enlarge the exit.
        for angle in np.linspace(0,np.pi/2,65):
            x,z=turn(k.jx+k.lip*np.cos(angle),k.jz+k.lip*np.sin(angle))
            r=np.minimum(G,B+z-(L+1.5-2.65))
            r=np.where(z<Z,r,C+np.sqrt(np.maximum(0,R*R-(z-Z)**2)))
            r=np.where(z<Z+R*np.sin(end),r,B+np.maximum(0,L+1.8-z)*np.tan(np.pi/6))
            lim[0]=min(lim[0],min(r-x))
        # Leading straight, neck fillet, shank and button margins.
        for u in np.linspace(0,1,41):
            x,z=turn(7.12+(k.jx+k.lip-7.12)*u,12.9+1.09*u)
            lim[1]=min(lim[1],min(np.minimum(G,B+np.maximum(0,z-(L+1.5-2.65)))-x))
            x,z=turn(7.50-.42*np.sin(np.pi/2*u),k.jz+k.lip+.42*(1-np.cos(np.pi/2*u)))
            lim[2]=min(lim[2],min(B+np.maximum(0,L+1.8-z)*np.tan(np.pi/6)-x))
        lim[3]=min(lim[3],min(B-turn(7.08,19.55)[0]))
        lim[4]=min(lim[4],min(k.nose-s-6.15))
        lim[5]=min(lim[5],min(p.empty+s))
        for t in (12.9,15.3):
            x,z=turn(p.cone(t),t)
            camerr=max(camerr,max(p.cone(z+s)-x))
    print('min nominal meridian gap, entry, fillet, neck, seated head axial, empty separation',lim)
    print('taper mismatch extending cone through both pad ends mm',camerr)
    print('latest rear lead station, shortest holder',13.6+1.5+3.6,18.9)
    print('maximum possible approach stroke',k.travel+p.empty,'available',9.5-1.5-1.)
    # Loaded end has a 15 degree step in the browser mesh.
    print('nominal meridian sag at mid chord mm',.75*(1-np.cos(np.pi/24)))
    print('60/58 HRC references MPa',k.Hjaw,k.Hholder)
    print('1.25 and three jaws only MPa',2836.193*np.sqrt(1.25),2836.193*np.sqrt(2))
    print('restrained pin bending, sensor threshold and spring fatigue require tests')
if __name__=='__main__':run()
