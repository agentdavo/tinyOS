# SPDX-License-Identifier: MIT OR Apache-2.0
"""Elastic open-ended equal-steel annuli. Diametral fits in um. No roughness allowance."""
from math import pi
import inputs as d
import layout as L


def spin(a,b,r,rpm):
    # free radial expansion mm from hoop and radial stresses at r
    v = d.nu
    k = d.rho*(2*pi*rpm/60)**2*(3+v)/8
    return k*r/d.E*((1-v)*(a*a+b*b)+(1+v)*(a*b/r)**2-(1-v*v)/(3+v)*r*r)


def interface(a,b,c,initial,dt,rpm):
    # shaft bore radius a, common radius b, hub outer radius c, dt = shaft minus hub K
    effective = initial + 2000*(d.alpha*b*dt+spin(a,b,b,rpm)-spin(b,c,b,rpm))
    shaft = (b*b+a*a)/(b*b-a*a)-d.nu
    hub = (c*c+b*b)/(c*c-b*b)+d.nu
    pressure = max(effective,0)*d.E/(2000*b*(shaft+hub))
    hoop = pressure*(hub-d.nu)+spin(b,c,b,rpm)*d.E/b
    return effective,pressure,hoop


def cases(warm,speed,extra=0):
    s,r,b,h = d.thermal if warm else (0,0,0,0)
    for a,R,c,interference,dt in [(14.25,d.rotor[0]/2,d.rguess[0]/2,d.fit[0]+extra,s-r),
                                   (8,30,30+d.thickness[0],d.fit[1],s-b),
                                   (14.25,20,20+d.thickness[1],d.fit[2],s-b)]:
        yield interface(a,R,c,interference,dt,speed)


def torque(p,mu):
    radius = d.rotor[0]/2
    return 2*pi*mu*p*radius**2*d.rguess[1]/1000


def run():
    for warm in (False,True):
        for speed in (0,d.rpm):
            fits = list(cases(warm,speed))
            p = fits[0][1]
            print('FITS warm, rpm, rotor/front/rear (um, MPa, hoop MPa)',warm,speed,
                  [tuple(round(v,3) for v in row) for row in fits],
                  'Nm and peak factors',[(round(torque(p,m),2),round(torque(p,m)/d.peak,2)) for m in d.fric])
    for offset in (-15,-10,0,10):
        i,p,_ = next(cases(True,d.rpm,offset))
        print('initial, effective um, minimum torque factor',d.fit[0]+offset,i,torque(p,min(d.fric))/d.peak)
    print('ideal differential K for line-to-line assembly, no handling clearance',
          [i/(1000*D*d.alpha) for i,D in zip(d.fit,(d.rotor[0],60,40))])
    print('warm rear slide diametral clearance um assuming carrier follows ring',
          d.fit[3]-1000*(d.thermal[2]-d.thermal[3])*d.alpha*L.b[1])


if __name__ == '__main__':
    run()
