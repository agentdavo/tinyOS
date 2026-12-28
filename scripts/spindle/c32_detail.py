# SPDX-License-Identifier: MIT OR Apache-2.0
"""Feasibility checks, calibration and adverse fits. All geometry trials, no exports."""
from c32_stress import *
from c31_shape import o,out
def proof():
    d=cases()
    cent=np.all(np.isclose(d[3:7],np.array([7.5125,8.25,.75,13.5])[:,None]),axis=0)
    assert cent.sum()==128
    dc=d[:,cent];T,r,z=fe('base')
    for h in (0,2,3):
        for u in [5,10,20]:
            best=0
            for j,a in enumerate(dc.T):
                amp=15+(25/np.tan(a[1]) if h else 0)
                # Symmetric two- and three-lobed witness has exactly zero first harmonic.
                # At pi phase, two opposite jaws lead on the second harmonic.
                order=h or 2
                e=-amp*np.cos(order*theta)
                e-=u*(e<0)
                L,V,m=solve(a,e[None,:],law(a,'existing',.09))
                if max(L[0])>best:best=max(L[0]);rec=(a,L[0],e)
            a,l,e=rec
            f=np.r_[a[10:14]*best,-12,float(a[9]>0)]
            S=principal(T,f).max()
            print('centre',h,u,'error, loads, peak MPa, seat N, normal N, beta',np.round(e,2),np.round(l,2),
                  np.round([S,best*(1-a[11]),best*a[2],np.degrees(a[1])],2))
            if u==10:
                contact(best*a[2],a[5],a[1],a[7],a[8],n=48)
                for ks in (100,25,10,5,2):
                    K=stiffness(a,ks)
                    L,V,m=solve(a,e[None,:],law(a,'existing',.09),ks)
                    f=np.r_[a[10:14]*max(L[0]),-12,float(a[9]>0)]
                    print('seat K, axial min, stress max',ks,round(min(d[0]/(1+d[14]/(6*stiffness(d,ks)))),2),
                          round(principal(T,f).max(),1))
    K=stiffness(d)
    # Guaranteed range of the first harmonic even when d2 and d3 have independent phases.
    for u in (5,10,20):
        harmon=15+25*drift(d)+u*2/3
        print('upper tilt matched, adverse, cam shift incl independently phased diameters',
            u,max((15+25/np.tan(d[1])+u*2/3)/d[8]),max(harmon/d[8]),max(harmon/d[10]))
    print('matched tilt without own, axial alone',np.array([np.min((15+25/np.tan(d[1]))/d[8]),
        np.max((15+25/np.tan(d[1]))/d[8]),15/max(d[8]),15/min(d[8])]))
    # Grounding at a common axial displacement: load bias from a single seat shim
    a=dc[:,0]
    for t in (5,10,20):
        L,V,m=solve(a,patterns[:1]*t*(1-a[11]),law(a,'existing',.09))
        print('shim on pivot',t,'equivalent',t*(1-a[11]),'first pattern',L,V)
    print('cam ratio b',min(d[11]),max(d[11]))
    lo=1-d[11]
    print('pivot projected radial',np.max(abs(d[12]+d[10])))
    # Approximate recentering work due to contact, restoring spring and imbalance forces.
    print('clamp positions: axial and shift',np.min(d[15]),np.max(d[15]))
def guides():
    # Mass centroids measured from installed geometry. Use the pack envelope as a sensitivity.
    parts=out.parent/'3a/parts'
    def mass(file,n=1):
        s=o.OCCGeometry(str(file)).shape
        return s.mass*.00785*n,s.center[2]
    items=[mass(parts/(key+'.step'),qty) for key,qty in [('carrier',6),('pivot_pin',6),('tie_nut',1),
         ('cartridge_spacer',1),('garter',1)]]+[mass(out/'jaw_ground.step',6)]
    print('moving mass g,z',items)
    for label,zf,f,r in [('existing',24.5,70,100),('wide',24.5,150,150),('short',26,70,300)]:
        L=73-zf
        for a,b in [(f,-r),(f,r)]:
            # Tilt in mrad including opposing hard contacts at extreme settings.
            t=(a-b)/L
            def y(z):return a-(z-zf)*t
            U=sum(m*y(z) for m,z in items)/1000
            couple=sum(m*y(z)*(z-28) for m,z in items)/1000
            U2=U+85*y(56.55)/1000
            print(label,'front rear tilt offsets at 15 30 44 69 stop reserve, U, N, couple gmm2, U incl pack',
                np.round([a,b,t,y(15),y(30),y(44),y(69),320-129-13.9*abs(t),U,U*(pi*500)**2*1e-6,couple,U2],3))
        print('2 mu e/L and full possible guide friction N under 10090 N',2*.1*8.5/L,2*.1*8.5/L*10090)
    # Bending with offset. Servo/dynamic response and rear boundary remain open.
    for F in (3600,4000):
        C,Y,z,M,hz=rod(127,F,15000)
        B=np.array([1,-p.rc*.29/1.35])
        y=Y@B
        print('cam shifted 60 um, radial N, slope, U gmm, whirl, hot room at ID10.3 vs OD8',
              60/y[0],60*y[1]/y[0],1000*np.sum((M@y)[::2])*60/y[0],hz,
              1150-300-60)
def seat():
    # sector in annular tension link. Stress recovery based on section centroid including curvature.
    r,R=5.2,6.8
    t=np.radians(47)/2
    A=t*(R**2-r**2)
    x=2*np.sin(t)*(R**3-r**3)/(3*A)
    I=(t+np.sin(2*t)/2)*(R**4-r**4)/4-A*x*x
    c=max(R-x,x-r*np.cos(t))
    print('slot A, centroid, I, c, length, min slot',A,x,I,c,A*2.1,2*r*np.sin(pi/6-t))
    for e in (.05,8.5-x):
        for F in (1643,1906,2507,3567):
            S=2*(F/A+F*e*c/I)
            print('e, seat N stress MPa Goodman, moment Nmm and guide friction N',np.round([e,F,S,S/949.219,F*(8.5-x),.2*F*(8.5-x)/8],2))
def rough():
    height=pi*1.6/2
    for L in (100,250,500):
        Pc=pi*k.Estar*height/L/1000
        print('pitch, P*, trial friction delta, peaks',L,Pc,.25*4*height/L,
            [2*np.sqrt(Pc*q) if Pc>=q else q+Pc for q in [3.12,3.4,3.94]])
    print('normal peak flattening and axial settle um',height*np.array([.25,.75]),height*np.array([.25,.75])/np.sin(np.radians([52,34])))
    for mu in (.06,.08,.10,.14):
        a=k.solve((7.5125,8.25,.75,13.5),.08,4000,0,flank_mu=mu,pivot_mu=.08)
        print('holder mu, P, angle, N',mu,a[[0,1,5]])
if __name__=='__main__':
    guides();seat();rough();proof()
