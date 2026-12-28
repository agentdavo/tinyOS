# SPDX-License-Identifier: MIT OR Apache-2.0
"""Prestressed stepped draw rod, lateral DOF y mm, rotation y' rad. PSC 40 trial geometry."""
import numpy as np
from math import pi
from c31_shape import p
from functools import lru_cache
from scipy.linalg import eigh
@lru_cache(None)
def rod(fix=78,F=3400,rpm=0):
    # Piecewise cones, gripper rod installed. Rear support assumptions are scenarios.
    z=np.array([18,20,24,37,42,300])
    R=np.array([4.1,3.854,2.35,2.35,4.2,4.2])
    t=sorted(set([i for i in z if i<fix]+list(np.linspace(z[0],fix,92))+[fix]))
    n=len(t)*2
    K,M=np.zeros((2,n,n))
    for i,(a,b) in enumerate(zip(t,t[1:])):
        L=b-a
        x=(a+b)/2
        r=np.interp(x,z,R)
        ri=1.2
        S=pi*(r*r-ri*ri)
        I=S*(r*r+ri*ri)/4
        j=slice(i*2,i*2+4)
        # Timoshenko interval and conservative geometric stiffness from tension
        B=np.array([0.,-1,0,1])
        V=np.array([1.,L/2,-1,L/2])
        T=np.array([1.,0,-1,0])
        K[j,j]+=p.d.E*I/L*np.outer(B,B)+np.outer(V,V)/(L/(.85*p.d.G*S)+L**3/(12*p.d.E*I))+F/L*np.outer(T,T)
        M[j,j]+=np.kron([[2,1],[1,2]],np.diag([S,I]))*L*p.d.rho/6
    M[0,0]+=pi*(7.8**2-1.2**2)*1.4*p.d.rho
    K=K[:-2,:-2];M=M[:-2,:-2]
    # Unit force and moment. Condense displacements to um and mrad.
    w=rpm*pi/30
    Y=np.linalg.solve(K-w*w*M,np.eye(n-2,2))*1000
    hz=eigh(K,M,subset_by_index=(0,0),eigvals_only=True)[0]**.5/(2*pi)
    return Y[:2],Y,np.array(t[:-1]),M,hz
if __name__=='__main__':
    for fix in (78,110,155):
        for rpm in (0,15000):
            C,Y,z,M,hz=rod(fix,3400,rpm)
            a=np.array([1.,-4.1*.21])
            y=Y@a
            print(fix,rpm,'Hz, N/um, coupled N/um, 50um N, mrad, gmm U',
                  np.round([hz,1/C[0,0],1/(a@C@a),50/y[0],50*y[1]/y[0],1000*np.sum((M@y)[::2])*50/y[0]],5))
            print('profile/50um',np.round(np.interp([16,32,44,72.8,88,127],z,y[::2])*50/y[0],2))





