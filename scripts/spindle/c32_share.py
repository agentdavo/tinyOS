# SPDX-License-Identifier: MIT OR Apache-2.0
"""3a.2 linearized six jaws. Force [N], error [um], tilt [mrad]."""
import json,csv
import numpy as np
from numpy import pi
from scipy.optimize import brentq
from c31_share import cases,k,p
from c32_rod import rod
from c32_fe import root
theta=np.arange(6)*pi/3
E=np.stack((np.cos(theta),np.sin(theta)),1)
patterns=((np.arange(1,63)[:,None]>>np.arange(6))&1).astype(float)
assert len(np.unique(patterns,axis=0))==62
def material(name='base'):
    return np.array(json.loads((root/name/'compliance.json').read_text())['compliance'])
def stiffness(d,seat=100,name='base'):
    v=d[10:14].T
    comp=np.sum((v@material(name))*v,axis=-1)*1000
    return 1/(comp+(1-d[11])**2/seat)
def face(M,pull=10400):
    r,w=np.polynomial.legendre.leggauss(96)
    r=12.6+(r+1)*1.525
    w=w*r
    def geom(a):
        A=np.arccos(np.clip(-a/r,-1,1))
        ar=2*w@A;first=2*w@(r*np.sin(A))
        second=w@(r**2*(A+np.sin(A)*np.cos(A)))
        return (second+a*first)/(first+a*ar),ar/(2*pi*sum(w))*100
    f=lambda e:e*pull-1000*np.hypot(70,22+e)-M
    if f(15.64)<=0:return 0
    e=brentq(f,0,15.64)
    return geom(brentq(lambda q:geom(q)[0]-e,-15.649,100))[1]
def pack(d):
    q=k.s0-d[15]/4
    Fc=d[0]*(1-d[11])
    rate=Fc*(k.disc(q+.00001)-k.disc(q-.00001))/(.00002*k.disc(q)*4000)
    return Fc,rate
def drift(d):
    # Differential of gauge-ball-located centre. Sum opposing radial TIR signs.
    a=d[3:7];h=1.e-5
    dz=(k.geometry(a+np.array([0,h,0,0]).reshape((4,)+(1,)*(a.ndim-1)))[1]-k.geometry(a)[1])/h
    return 1/np.tan(d[1])+2*np.abs(dz)
def error(d,spread,mode):
    # Continuous circumferential amplitudes, 30 deg relative phase grid.
    a=np.arange(12)[:,None]*pi/6
    u=patterns*spread
    if mode=='own':return u
    z,r=mode
    axial=15*np.cos(z*theta+a)
    # Radial errors in phase for rigid eccentricity. Opposed d2 and d3 sensitivity separately.
    gain=1/np.tan(d[1]) if r>0 else drift(d)
    radial=25*gain*np.cos(abs(r)*theta+a)
    return (u[:,None,None,:]+axial[None,:,None,:]+radial[None,None,:,:]).reshape(-1,6)
def law(d,guide,friction,cam='free',fix=127):
    # Isotropic restoring laws. Resultants are collinear with the force first harmonic.
    # rear displacement r at 73, t gives pin offset r+45*t. +t moves the pin axially at +x.
    a,b,s=d[10],d[11],-d[12]
    Fc,rate=pack(d)
    rload=10.4
    kt=rate*rload**2/2
    Mt=Fc*friction*rload*2/pi
    # Design alternatives: hard limits at two end planes. Extra centring is a trial elastic pilot.
    zf,F,R,kr={'existing':(24.5,70,100,1.),'wide':(24.5,150,150,1.),
               'short':(26,70,300,1.)}[guide]
    L=73-zf
    # Soft-thresholded solution for min(kt*t²/2+Mt*abs(t)+kr*r²/2+Fr*abs(r)-H*(h*t+g*r)).
    # If front stop active, eliminate t and solve 1-D convex derivative by bisection.
    g=s-a;h=(1-b)*p.px+45*g
    Fr=Fc*(.08 if friction else 0)
    H=np.unique(np.r_[0,np.geomspace(1e-5,40000,4200)])
    def soft(x,a):return np.sign(x)*np.maximum(0,np.abs(x)-a)
    t=soft(h*H,Mt)/kt
    r=np.clip(soft(g*H,Fr)/kr,-R,R)
    hit=abs(r+L*t)>F
    edge=np.sign((r+L*t)[hit])*F
    lo,hi=-R+0*edge,R+0*edge
    for _ in range(42):
        y=(hi+lo)/2;w=(edge-y)/L
        grad=kr*y+Fr*np.sign(y)-g*H[hit]-(kt*w+Mt*np.sign(w)-h*H[hit])/L
        lo,hi=np.where(grad<0,y,lo),np.where(grad<0,hi,y)
    r[hit]=(hi+lo)/2;t[hit]=(edge-r[hit])/L
    assert max(abs(r+L*t))<=F+1e-6
    C,Y,Z,M,hz=rod(fix,round(d[0]*b/100)*100,15000 if d[9] else 0)
    B=np.array([a,-b*p.rc])
    # Side friction and axial wedge friction are separate scenarios, no simultaneous full cone slip.
    demand=np.maximum(H-({'free':0,'stick':1e7,'drag':.06*d[0]*2/pi}[cam]),0)
    v,slope=(C@B)[:,None]*demand
    # Proposed 0.15 mm travel stop, geometrical room must be checked separately.
    f=np.minimum(1,150/np.maximum(v,1e-15));v*=f;slope*=f
    x=h*t+g*r+a*v-b*p.rc*slope
    assert min(np.diff(x))>-1.e-7
    return H,np.maximum.accumulate(x),t,r+45*t,r,v,slope
def solve(d,gaps,lawdata,seat=100):
    K=stiffness(d,seat)
    H,x,*motion=lawdata
    # Bilateral solve followed by unilateral elimination via slack iteration. q includes pack rates.
    G=gaps-gaps.mean(axis=1)[:,None]
    def closed(z):
        q=(d[0]+K*z.sum(1))/(6*K+d[14])
        w=z@E/3
        mag=np.linalg.norm(w,axis=1)
        m=np.interp(mag,x+H/(3*K),H)
        move=w*(1-m/(3*K*np.maximum(mag,1e-13)))[:,None]
        return q[:,None]+move@E.T,q,m
    z=G.copy()
    for i in range(350):
        approach,q,m=closed(z)
        z2=np.minimum(G,approach)
        if np.max(abs(z2-z))<1e-7:break
        z=z2
    P=K*np.maximum(0,approach-G)
    assert max(abs(P.sum(1)+d[14]*q-d[0]))<.002
    assert max(abs(np.linalg.norm(P@E,axis=1)-m))<.002
    return P,np.stack([np.interp(m,H,t) for t in motion],1),m
def summary(d,P,V,m):
    F=m.max()
    return [P.sum(1).min(),P.min(),P.max(),(P.max(1)*6/P.sum(1)).max(),(P>1e-3).sum(1).min(),
            *np.max(abs(V),axis=0),F*d[8]/1000,face(F*d[8])]
def run():
    d=cases()
    kk=stiffness(d);P=d[0]/(6+d[14]/kk)
    Fc,rate=pack(d)
    print('K Kpack Fc pull tiltK tilt breakaway delta radial coefficient',flush=True)
    for v in [kk,rate,Fc,6*P,rate*10.4**2/2,2/pi*.09*Fc*10.4,drift(d),1/np.tan(d[1])]:
        print(np.min(v),np.max(v))
    print('reaction stack and main stack +/-9 and 6% separate sensitivity')
    for l in [-1,1]:
        print(l,*[f(6*P*(1+l*(.09*(1-d[11])+.06*d[11]))) for f in (min,max)])
    ids={'soft':kk.argmin(),'stiff':kk.argmax(),'low':P.argmin(),'high':P.argmax(),
         'ecc':drift(d).argmax(),'normal':(P*d[2]).argmax(),'form':(kk*(15+25*drift(d))).argmax()}
    modes=['own',(1,1),(1,-1),(2,1),(3,1),(2,2),(3,3),(2,-2),(3,-3)]
    rows=[]
    with (root/'patterns.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('corner spread_um mode mask J1 J2 J3 J4 J5 J6 tilt_mrad pin_um tie_um cam_um camSlope_mrad'.split())
        for name,j in ids.items():
            a=d[:,j]
            print(name,j,np.round(a,5))
            for guide,fr,cam in [('existing',0,'free'),('existing',.09,'free'),('existing',.09,'drag'),
                    ('existing',0,'stick'),('wide',0,'stick'),('short',0,'stick'),('wide',.09,'drag'),('short',.09,'drag')]:
                b=law(a,guide,fr,cam)
                for u in (5,10,20):
                    for mode in modes:
                        if (guide!='existing' or cam!='free') and (u!=10 or mode not in ['own',(1,-1)]):continue
                        e=error(a,u,mode)
                        L,V,m=solve(a,e,b)
                        rows.append([name,guide,fr,cam,u,str(mode),*summary(a,L,V,m)])
                        if (guide,fr,cam)==('existing',.09,'free'):
                            for j0 in range(62):
                                ix=np.arange(len(L)).reshape(62,-1)[j0]
                                l=ix[L[ix].max(1).argmax()]
                                w.writerow([name,u,str(mode),j0+1,*L[l],*V[l]])
    with (root/'sweep.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('corner guide packF cam spread mode total low high ratio engaged tilt pin tie camShift camSlope axialNm area'.split());w.writerows(rows)
    for key in dict.fromkeys(tuple(i[1:6]) for i in rows):
        data=np.array([r[6:] for r in rows if tuple(r[1:6])==key])
        print(*key,np.round(np.where([1,1,0,0,1,0,0,0,0,0,0,1],data.min(0),data.max(0)),3))
if __name__=='__main__':run()
