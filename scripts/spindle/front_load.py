# SPDX-License-Identifier: MIT OR Apache-2.0
"""Force and pressure checks before OCCT. Positive z goes into the spindle."""
from math import pi,tan,cos,sin,radians,hypot,sqrt,atan
import front_data as p
import clamp

area=pi*(p.rout**2-p.rin**2)
loss=p.drag+p.returns+p.guide_loss
def lock():
    beta=radians(p.ang)
    print('annular area',area,'loss N',loss,'minimum diam OD at 100bar')
    for F in (p.b.F,p.b.overload):
        M=F*(p.b.arm+30)
        T=F*p.b.off
        extra=(2*F+T/p.rt)*tan(beta)
        for k in p.d.kt:
            for err in (p.residual,p.mis):
                mismatch=k*p.teeth*err
                # Worst full moment on either contact, adverse guide tilt and slope. Add the
                # centring and torque term even on the shoe bound to avoid credit for sharing.
                N=max(2*M/p.rs,2*M/p.rt)+mismatch+extra+loss
                print(F,k,err,'N, required bar, OD',round(N),round(10*N/area,2),
                      round(2*sqrt(p.rin**2+N/(p.pdesign*pi)),3))
                if k==100 and err==p.residual: assert N<=area*p.pdesign
        print('play urad, at offset um, required float um to follow tilt, available radial um',
              p.play/44*1000,p.play/44*22,p.rock*p.mis/p.rt,p.radial)
        for P in (p.pdesign,p.pmax):
            net=P*area-loss
            # Per-tooth full-seat check, worst side. One pair of flanks, slope 60 degrees to face.
            q=(net+2*M/p.rt)/p.teeth+100*p.residual
            flank=(q+extra/p.teeth)/(2*sin(beta))
            print('bar, net N, peak pair axial / flank N, mean 2 or 5mm2 MPa, shoe pressure MPa',
                  P*10,round(net),round(q),round(flank),flank/2,flank/5,(net+2*M/p.rs)/(pi*(32**2-25**2)))
            print('max residual at k100 um', (net-extra-2*M/p.rs)/p.teeth/100)
    for pressure in (12,18):
        print('pressure, smooth OD hoop and VM, inner hoop MPa',pressure,
              pressure*(56**2+49**2)/(56**2-49**2),sqrt(3)*pressure*56**2/(56**2-49**2),
              -2*pressure*p.rin**2/(p.rin**2-33.6**2))
    moment=(p.drag+p.guide_loss)*p.rout
    need=loss+extra+2*(M+moment)/p.rs
    print('free float bound Nm, pressure bar, allowable residual @ k=300 um',moment/1000,10*need/area,
          2*moment/(p.rs*300*p.teeth))
    # A separate form error can coexist with friction opposing a tilt. Do not count one error twice.
    radial=2*(p.b.arm+30)/p.rs+(2+p.b.off/p.rt)*tan(beta)
    axial=1+2*p.b.off/p.rs
    for side in (radial,hypot(radial,axial)):
        for defect in (0,100*1.5,300*1.5,100*5):
            demand=loss+side*p.b.overload+2*moment/p.rs+defect*p.teeth
            print('direction coefficient, N per tooth, bar and min OD at 100',round(side,4),defect,
                  round(10*demand/area,2),round(2*sqrt(p.rin**2+demand/(pi*10)),3))
    print('full swept oil mL',area*(p.lift+p.travel)/1000)
    print('guide dowel shear, six equal and one, worst lateral+torque MPa',
          *[(2000+44000/44)/(n*pi*2**2) for n in (6,1)])

def grip():
    for mu in p.frictions:
        for F in (p.new,p.new*p.retained):
            f=p.forces(mu,F,61,21.99)
            print('friction, F, rest/spin pull, pin reaction and pin bending MPa',
                  mu,F,p.forces(mu,F)['pull'],f['pull'],hypot(*f['pin']),
                  hypot(*f['pin'])/2*(3.34-p.half/2)*32/(pi*(2*p.pr)**3))
    k=p.k
    ratio=k.OD/k.ID
    L=k.log(ratio)
    k2=6*((ratio-1)/L-1)/(pi*L)
    k3=3*(ratio-1)/(pi*L)
    for q in (-.148,0,.32):
        z=k.s0-q/k.ns
        t,h=k.t,k.h
        f=k.disc(z)/(t*(t*t+(h-z)*(h-.5*z)))
        print('tie stack q, force, edge MPa',q,k.npair*k.disc(z),f*(k3*t-k2*(h-z/2)),f*(k3*t-(k2-2*k3)*(h-z/2))/ratio)
    for x in (0,p.stroke,-p.empty):
        s=p.b.s+x/p.b.n
        print('cam travel, spring N, edge II/III MPa', x,3*clamp.disc(s),clamp.stresses(s))
    opening=3*clamp.disc(p.b.s+p.stroke/p.b.n)*1.15+1000
    print('release N and bar before additional wedge friction',opening,10*opening/clamp.A)
    print('drawbar minimum tube stress MPa',*[F/(pi*(2.75**2-1.4**2)) for F in (p.new,opening,clamp.max_force)])

if __name__=='__main__':
    grip()
    lock()
