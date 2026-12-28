# SPDX-License-Identifier: MIT OR Apache-2.0
"""Small-motion stability of a freed, spinning carrier, and a 48 common-height lock witness."""
import numpy as np
from c32_share import cases,stiffness,pack,rod
from c31_lock import A,H,press
from math import pi,sqrt,hypot
def run():
    # Axis variables r (rear um), t (mrad). Static rigid mass proxy at measured centroids, from detail.
    d=cases()
    d=d[:,d[9]>0]
    a,b,g=d[10],d[11],-d[12]-d[10]
    h=8.5*(1-b)+45*g
    # Soft cam at 15k under 4 kN, Schur complement using the jaw first harmonic.
    C=rod(127,4000,15000)[0]
    V=np.c_[a,-4.3*b]
    kt=pack(d)[1]*10.4**2/2
    kh=1/(1/(3*stiffness(d))+np.sum((V@C)*V,axis=1))
    masses=[(37.551,32.303),(2.977,28),(13.766,71.037),(22.272,50.538),(.182,21.2),(18.671,22.719)]
    for m in (0,85):
        W=np.zeros((2,2))
        for mass,z in masses+[(m,56.55)]:
            u=[1,73-z]
            W+=mass*1e-9*(500*pi)**2*np.outer(u,u)
        print('centrifugal subtraction',m,W)
        for kp in (0,1):
            k11=1+kh*g*g-W[0,0]+kp
            k12=kh*g*h-W[0,1]+45*kp
            k22=kt+kh*h*h-W[1,1]+45**2*kp
            reduced=k22-k12**2/k11
            print('front spring N/um, minimum rear, tilt tangent range, negative cases',kp,min(k11),min(reduced),max(reduced),sum(reduced<=0))
    # Single axial height error shared by both flanks, residual RMS after rigid correction.
    R=hypot(35.7803,1.17132)
    w=np.repeat(-np.eye(48)[0],2)
    w-=H@np.linalg.solve(H.T@H,H.T@w)
    w*=sqrt(96)*1.5/np.linalg.norm(w)
    v=np.array([10*A+2000,(2000*hypot(99.5,22)+98000)/R,0,44000/(sqrt(3)*R),0,2000/sqrt(3)])
    for K in [20,100,200,300]:
        count,peak,_=press(v,K,w)
        print('common error',min(w),np.std(w),K,count,peak/6.09691435)
if __name__=='__main__':run()
