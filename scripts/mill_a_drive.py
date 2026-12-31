# SPDX-License-Identifier: MIT OR Apache-2.0
"""A drive design checks. Run after mill_balance.py. N, mm, MPa unless noted."""
import csv
import math
from pathlib import Path

import numpy as np

E = 210000.
G = E / 2.6
LOAD = 1200.
SUPPORT = 427


def journal(left, wheel, stiffness, gap=0., load=LOAD, shoulder=65):
    """Timoshenko beam, rigid cradle slope at main bearing, radial spring at cup.
    Gap in microns includes projected seat error. Positive = lost motion.
    Negative values force the shaft against the load. One plane only.
    """
    root, end, bore = (305, 316, 40) if left else (316, 338, 0)
    nodes = [root, end, end+32, 418, SUPPORT, wheel]
    K = np.zeros((12, 12))
    for i, diameter in enumerate((80, 67.5, shoulder, 55, 55)):
        length = nodes[i+1] - nodes[i]
        area = math.pi/4*(diameter**2-bore**2)
        ei = E*math.pi/64*(diameter**4-bore**4)
        phi = 12*ei/(.8*G*area*length**2)
        a, b = 6*length, length**2
        block = slice(2*i, 2*i+4)
        K[block, block] += ei/(length**3*(1+phi))*np.array([
            [12,a,-12,a], [a,(4+phi)*b,-a,(2-phi)*b],
            [-12,-a,12,-a], [a,(2-phi)*b,-a,(4+phi)*b]])
    # Unit force solutions at cup and wheel. Condense cup DOF for contact.
    h = np.linalg.inv(K[2:, 2:])*1000
    reaction = max(0., (load*h[6,8]-gap)*stiffness/(1+stiffness*h[6,6]))
    tip = h[8,8]*load - h[8,6]*reaction
    root_moment = (load*(wheel-root)-reaction*(SUPPORT-root))/1000
    moment = max(abs(load*(wheel-x)-reaction*(SUPPORT-x)) for x in nodes[(2 if shoulder==55 else 3):5])
    stress = moment*32*55/(math.pi*(55**4-bore**4))
    return tip, reaction, root_moment, stress


def torsion(left):
    """Series stiffness in N m/rad, excluding hub, mounting and belt tooth compliance."""
    def rate(od, bore, length):
        return G * math.pi * (od**4-bore**4) / (32000 * length)
    end, bore = (316, 40) if left else (338, 0)
    # Journal from flange shoulder at 270 to wheel. Use thread root diameter.
    shaft = 1/sum(1/rate(d, bore, l) for d,l in (
        (90,24), (80,end-294), (67.5,32), (65,418-end-32), (55,50)))
    pinion = rate(25,0,468-404.5) * 36
    radius = 432/math.pi
    belt = 2 * 3e6 * radius**2 / (307 * 1000)
    control = 1e4 * 36
    drive = 1/sum(1/k for k in (shaft,pinion,belt,control))
    return shaft, pinion, drive


def inertia():
    # CAD rings. Diameter mm to radius m, steel unless stated.
    def ring(d, bore, length, density=7850):
        r, b = d/2000, bore/2000
        return density*length/1000*math.pi*(r**4-b**4)/2
    pinion = (.0014 + ring(25,0,159) + ring(110.98,94,29) +
              ring(94,25,9) + ring(2*(72/math.pi-2.2),25,54))
    od = 2*432/math.pi
    wheel = ring(od-4.4,55,54,2700)-ring(od-28,96,42,2700)
    return 2*(36*pinion+wheel)


if __name__ == "__main__":
    with Path("machines/mass_budget.csv").open(encoding="utf8") as f:
        rows = [(float(m),float(y),float(z)-25) for g,n,m,x,y,z,*_ in csv.reader(f)
                if g in ("cradle","cstage")]
    gravity = .00981*math.hypot(sum(m*y for m,y,z in rows),sum(m*z for m,y,z in rows))
    print("CAD gravity Nm",gravity,"added inertia kg m²",inertia())
    assert 0 < gravity <= 71
    for left in (True,False):
        print("Journal, reflected pinion, drive kNm/rad",*[round(k/1000,2) for k in torsion(left)])
        print("Left" if left else "Right", "wheel, N/µm, gap µm, tip µm, cup N, root Nm, Ø55 bending MPa")
        for wheel,k,gap in [(448,0,0),(468,0,0),(468,50,0),(468,150,0),
                            (468,300,0),(468,150,5),(468,150,10),(468,150,-10)]:
            result = journal(left,wheel,k,gap,shoulder=55 if wheel==448 else 65)
            print(wheel,k,gap,*[round(v,2) for v in result])
        assert journal(left,468,150)[0] < journal(left,468,0)[0]
        assert journal(left,468,300)[0] < journal(left,448,0,shoulder=55)[0]
        assert journal(left,468,150,30)[1] == 0
        assert abs(journal(left,468,0)[2]-LOAD*(468-(305 if left else 316))/1000)<1e-6
    # Simply supported Ø25 between centres, midspan pinion. Overhung rotor at 416.
    span = 77.
    ei = E*math.pi*25**4/64
    print("Pinion bending µm",1000*LOAD*span**3/(48*ei),
          "rotor tilt displacement µm",1000*(429.5-416)*LOAD*span**2/(16*ei))
    print("Jacket bulk rise K at 470W, 2 L/min",470*60/(4180*2))
