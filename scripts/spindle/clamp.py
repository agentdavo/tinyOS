# SPDX-License-Identifier: MIT OR Apache-2.0
"""Quasistatic force, spring travel and conditional monitoring. Units mm, N, MPa."""
from math import log, pi, radians, atan, sin, cos, tan
import inputs as d

D, di, t, h = d.disc
E, nu = d.disc_material
n, m, s = d.stack
od, inner, gap, float_mm, stroke = d.release
A = pi*(od**2-inner**2)/4
max_force = A*d.working
travel = d.bar['tool']
s_open = s+travel/n
s_empty = s-(d.bar['release']-travel)/n
height = n*(m*t+h-s)


def disc(x):
    b = pi*((D+di)/(D-di)-2/log(D/di))/(D-di)**2
    return 4*E*t*b*x*(t*t+(h-x)*(h-.5*x))/(1-nu**2)


def gain(mu, angle=d.flank):
    return tan(radians(angle)-atan(mu))/tan(radians(d.cone)+atan(mu))


new = m*disc(s)
needed = d.pull/gain(max(d.mu))
opening = m*disc(s_open)*d.allow[0]+d.allow[1]
trip = (needed+d.bias)/A*10
warn = (max(needed,new*d.warning)+d.bias)/A*10


def stresses(x):
    # Unflattened-edge model. Keep same K1 normalization as disc(x).
    a = D/di
    k2 = 6*((a-1)/log(a)-1)/(pi*log(a))
    k3 = 3*(a-1)/(pi*log(a))
    f = disc(x)/(t*(t*t+(h-x)*(h-.5*x)))
    return f*(k3*t-k2*(h-x/2)), f*(k3*t-(k2-2*k3)*(h-x/2))/a


def run():
    print('disc tensile II and III MPa, empty/tool/open',*[stresses(x) for x in (s_empty,s,s_open)])
    print('CLAMP custom n,m,height, s empty/tool/open',n,m,height,s_empty,s,s_open)
    print('spring forces empty/tool/open N',*(m*disc(x) for x in (s_empty,s,s_open)))
    print('max oil force, opening N, area mm2, minimum bar, stroke reserve mm',
          max_force,opening,A,10*opening/A,stroke-gap-float_mm-travel)
    print('new ideal onset, warning, block bar, minimum fraction',new/A*10,warn,trip,needed/new)
    print('historical custom gripper only, 10 degree cone, 45 degree flank, 80 percent, 12 kN floor, upper N',
          needed/d.wear*gain(min(d.mu)))
    segments, ac, af, width, thick, arm = d.grip
    for u in d.mu:
        a,b = radians(d.cone), radians(d.flank)
        normal = new/(sin(a)+u*cos(a))
        radial = normal*(cos(a)-u*sin(a))
        face = radial/(cos(b)+u*sin(b))
        pull = face*(sin(b)-u*cos(b))
        assert abs(pull-new*gain(u)) < 1e-7
        print('mu, new/worn N, cone and flank mean MPa, segment root bending MPa',
              u,pull,pull*d.wear,normal/segments/ac,face/segments/af,
              6*face*arm/(segments*width*thick**2))
    for angle in (d.flank-2,d.flank,d.flank+2):
        print('assumed flank deg, min/max pull N',angle,new*d.wear*gain(max(d.mu),angle),
              new*gain(min(d.mu),angle))
    print('drawbar nominal tensile and full piston compressive MPa',
          *[f/(pi/4*(d.rod[0]**2-d.rod[1]**2)) for f in (new,max_force)])
    print('cycles required, per disc N empty/tool/open, s/h range',
          d.cycle[0]*d.cycle[1]*d.cycle[2],disc(s_empty),disc(s),disc(s_open),s_empty/h,s_open/h)
    fb,ft,hc,ho,hm = d.bought
    print('bought H deltas, nominal gain, 80% proportional N, minimum retention if linear',
          hc-ho,hm-ho,ft/fb,d.wear*ft,d.pull/ft)
    print('maximum holder pull and spring life OPEN')


if __name__ == '__main__':
    run()
