# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check implied general tolerance on l14. All overrides local, no geometry exports."""
from c32_share import *
from c31_shape import blend,front
from c31_contact import contact
def sweep():
    iso=k.iso
    g=np.arange(720)*pi/360
    x,y=np.array([iso.xy(t,2.5) for t in g]).T
    v=np.array([11*np.cos(g)-1.4*np.cos(2*g)+.7*np.cos(4*g),
                11*np.sin(g)+1.4*np.sin(2*g)+.7*np.sin(4*g)])
    assert abs(v-np.array([y,-x])).max()<1e-10
    print('PSC min max radius',min(np.hypot(x,y)),max(np.hypot(x,y)))
    save=iso.groove_run
    try:
        for run in (.20,.30,.40):
            iso.groove_run=run
            d=cases()
            K=stiffness(d);P=d[0]/(6+d[14]/K)
            a=d[1]
            print('l14, deg, min exit margin deg, k, total range, max cam requirement, independent tilt',
                run,np.round([np.degrees(min(a)),np.degrees(max(a)),np.degrees(min(d[7]-a)),min(K),max(K),
                6*min(P),6*max(P),max((15+25*drift(d)+20/3)/d[10]),max((15+25*drift(d)+20/3)/d[8])],4))
            N=(P+K*20/3)*d[2]
            hw=np.sqrt(4*N*k.lip*d[5]/(d[5]-k.lip)/(pi*k.Estar*2*d[8]*np.arcsin(6.7/(2*d[8]))))
            i=(d[5]*(d[7]-a)-hw).argmin()
            contact(N[i],d[5,i],a[i],d[7,i],d[8,i],n=48)
            d=cases(3)
            B,G,R,L=d[3:7];C,Z,end=k.geometry((B,G,R,L))
            t=np.radians(d[16]);q=d[15]
            def gap(x,z):
                dx=x-p.px;dz=z-p.pz
                X=p.px+dx*np.cos(t)+dz*np.sin(t)
                u=p.pz-dx*np.sin(t)+dz*np.cos(t)+q
                radius=np.where(u>Z+R*np.sin(end),B+np.maximum(L+1.5+run-u,0)*np.tan(pi/6),
                                 C+np.sqrt(np.maximum(0,R**2-(u-Z)**2)))
                return min(radius-X)
            def arc(x,z,r,lo,hi):
                return min(gap(x+r*np.cos(w),z+r*np.sin(w)) for w in np.radians(np.linspace(lo,hi,161)))
            for Rf in (.52,front):
                x,z,aa=blend(Rf)
                print('front',Rf,'rigid clearance um',arc(x,z,Rf,aa-180,-180)*1000)
            a,b=.50,.76
            x=k.jx+(k.lip+a)*np.cos(np.radians(aa))
            z=k.jz+(k.lip+a)*np.sin(np.radians(aa))
            ang=-np.arccos((7.08+b-x)/(a-b))
            print('compound rigid clearance um',1000*min(arc(x,z,a,aa-180,np.degrees(ang)),
                arc(x+(a-b)*np.cos(ang),z+(a-b)*np.sin(ang),b,np.degrees(ang),-180)))
    finally:iso.groove_run=save
if __name__=='__main__':sweep()
