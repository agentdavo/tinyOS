# SPDX-License-Identifier: MIT OR Apache-2.0
"""One-dimensional stack and radial clearances. No ram material removed."""
import math
import inputs as d
import clamp

zstep, neck, bore, cylinder, claw_id, claw_od = d.neck
ymin, ymax, cut, damper, hole = d.ram
extension, lantern, union, union_len, ur = d.tail
nut, gap, aft, flange, sleeve = d.layout
f, b = d.bearing
start = d.front[0]-f[2]/2
front = [d.front[0]+i*(f[2]+d.spacer) for i in range(4)]
end = front[-1]+f[2]/2
motor = end+nut+gap
motor_end = motor+d.stator[0]
r0 = motor_end+aft+flange
rear = [r0+b[2]/2+i*(b[2]+d.spacer) for i in range(2)]
r1 = rear[-1]+b[2]/2
length = r1+sleeve+extension
# Length, OD, ID. The 44 mm seat covers the stator. Move the bore shoulder with the nut.
step = end+nut+1
sections = [*d.shaft[:3],(end-start,60,16),(step-end,56,16),
            (r0-8-step,44,28.5),(8,42,28.5),(length-r0,40,28.5)]
assert abs(sum(s[0] for s in sections)-length)<1e-8
z0 = d.face+length
gaps = {'front':-ymin-neck,'back':ymax-neck,'step':cut-zstep,
        'damper':damper-z0-lantern,'union':hole-ur,'cylinder':bore-cylinder,
        'claw over piston':(claw_id-d.release[0])/2,
        'stack to plug empty':length-d.spring_z[2]-d.spring_z[0]-clamp.height-d.spring_z[1]
                               -d.bar['release']+clamp.travel}


def run():
    print('LAYOUT machine Z shaft end, lantern end, union start/end', z0,z0+lantern,
          z0+union,z0+union+union_len,'clearances mm',gaps)
    print('radial lantern wall, cylinder wall',neck-bore,cylinder-d.release[0]/2)
    print('front centres',front,'nut',end,end+nut,'motor',motor,motor_end,
          'rear centres',rear,'sleeve',r1,r1+sleeve,'shaft length',length)
    print('spacer minimum for assumed feed bore and lands',d.jet[0]+2*d.jet[1])
    print('shaft',sections,'spring seat length',d.spring_z[0]-step)
    print('encoder centre machine Z',d.face+r1+sleeve/2,
          'rotor annulus kg and diametric bore difference',math.pi/4*(d.rguess[0]**2-
          d.rotor[0]**2)*d.rguess[1]*d.rho*1e3,d.stator[2]-d.rguess[0])


if __name__ == '__main__':
    run()
