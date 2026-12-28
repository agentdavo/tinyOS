# SPDX-License-Identifier: MIT OR Apache-2.0
"""Axial reaction spring behind the rocker cartridge. Coordinates in mm. Force in N."""
from psc_pressure import *
import clamp
from scipy.optimize import brentq
from math import log
ns,npair=4,4
OD,ID,t,h=27.4,14.2,1.5,.65
def disc(s):
    b=pi*((OD+ID)/(OD-ID)-2/log(OD/ID))/(OD-ID)**2
    return 4*206000*t*b*s*(t*t+(h-s)*(h-.5*s))/(1-.30**2)
target=9450.
cone=brentq(lambda alpha: force(beta,radians(alpha),patch,4000,.08,0)[0]-4000-target,6,13)
s0=brentq(lambda s:npair*disc(s)-target,0,h)
pack=ns*(npair*t+h-s0)
stop=.32

def geometry(data):
    B,G,R,L=data
    C=G-R
    E=B+iso.groove_run*tan(pi/6)
    for _ in range(12):
        E=B+tan(pi/6)*(iso.groove_run+iso.gauge_ball-np.sqrt(iso.gauge_ball**2-(E-G+iso.gauge_ball)**2))
    Z=L+iso.gauge_ball+np.sqrt(iso.gauge_ball**2-(E-G+iso.gauge_ball)**2)-np.sqrt(R**2-(E-C)**2)
    return C,Z,np.arccos((E-C)/R)
def solve(data,mu,spring,spin,angle=cone,offset=0.,pivot_mu=None,flank_mu=None,stack_factor=1.):
    B,G,R,L=data
    C,Z,stopangle=geometry(data)
    xp,zp=pivot
    dx,dz=jx-xp,jz-zp
    cx,cz=cam_center
    cz+=offset
    cx-=offset*tan(radians(angle))
    pmu=pivot_mu if pivot_mu!=None else mu
    hmu=flank_mu if flank_mu!=None else mu
    a=tan(radians(angle))
    low,high=atan(hmu)+.001,stopangle
    for _ in range(30):
        b=(low+high)/2
        sb,cb=np.sin(b),np.cos(b)
        # Circular internal tangency gives radial position. Rotation about pin gives required axial travel.
        jt=C+(R-lip)*cb
        swing=np.arcsin((xp-jt)/hypot(dx,dz))-atan((xp-jx)/(zp-jz))
        ct,st=np.cos(swing),np.sin(swing)
        shift=Z+(R-lip)*sb-(zp-dx*st+dz*ct)
        xcam=xp+(cx-xp)*ct+(cz-zp)*st
        zcam=zp-(cx-xp)*st+(cz-zp)*ct
        slide=(cx-xcam)/a+cz-zcam-shift
        Fs=spring*clamp.disc(.21302319057+slide/35)/clamp.disc(.21302319057)
        Fc=stack_factor*npair*disc(s0-shift/ns)
        want=Fs+Fc
        P=want/n
        x=C+R*cb
        z=Z+R*sb-shift
        slope=1/np.tan(b-atan(hmu))
        axial=Fs/n
        radial=axial/tan(radians(angle)+atan(mu))
        reaction=np.hypot(radial-P*slope-12+spin,axial-P)
        M=radial*(zp-zcam)-axial*(xp-xcam)-12*(zp-21.2)+spin*(zp-22)-pmu*1.6*reaction
        err=M-P*((zp-z)*slope+x-xp)
        low=np.where(err<0,b,low)
        high=np.where(err>=0,b,high)
    N=P/(sb-hmu*cb)
    length=2*x*np.arcsin(width/(2*x))
    r=lip*R/(R-lip)
    hw=np.sqrt(4*N*r/(pi*Estar*length))
    peak=2*N/(pi*hw*length)
    edge=R*np.minimum(b,stopangle-b)-hw
    return np.array([want,np.degrees(b),shift,slide,np.degrees(swing),N,2*hw*length,peak,edge,Fs,Fc,err])

def grid(m):
    return np.array(np.meshgrid(*[np.linspace(u,v,m) for u,v in
         (iso.bore_range,iso.bottom_range,(.65,.75),(13.4,13.6))])).reshape(4,-1)
def envelope():
    print('cone',cone,'deg, pack length',pack,'compressed at stop',npair*disc(s0-stop/ns))
    for m,extra,u in [(2,0.,(.06,.10)),(7,0.,(.06,.1)),(7,0.,(.14,)),(4,.03,(.06,.10))]:
        data=grid(m)
        data[3]+=np.sign(data[3]-13.5)*extra
        if extra:data[1]+=np.sign(data[1]-8.25)*.025
        a=[]
        for c,p,g,F,spin,offset,life in product(u,u,u,(3600,4000),(0,65),(-1.2,1.2),(.90,1)):
            q=solve(data,c,F,spin,offset=offset,pivot_mu=p,flank_mu=g,stack_factor=life)
            a.append(q)
        comb=np.hstack(a)
        print('samples,extra,u',comb.shape[1],extra,u)
        print('P beta shift slide swing N area peak edge Fs Fc err')
        print(np.round(comb.min(1),4),np.round(comb.max(1),4))
        print('max normal',np.round(comb[:,comb[5].argmax()],3))
        print('max peak',np.round(comb[:,comb[7].argmax()],3))
def run():
    envelope()
    print('disc s, pack, at stop',s0,pack,npair*disc(s0-stop/ns))
    print('P beta shift slide swing N area peak edge Fs Fc error')
    nominal=np.array((7.5,8.25,.75,13.5))
    for u in (.06,.08,.1,.14):
        print(u,np.round(solve(nominal,u,4000,0),4))
    for m in (2,11):
        data=grid(m)
        for u,F,spin in ((.1,3600,0),(.06,4000,65),(.14,3600,0)):
            a=solve(data,u,F,spin)
            print(m,u,F,np.round(a.min(1),4),np.round(a.max(1),4))
if __name__=='__main__':run()
