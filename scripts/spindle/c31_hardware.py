# SPDX-License-Identifier: MIT OR Apache-2.0
"""Hot running clearances for A. Export changed parts in installed coordinates."""
from c31_shape import *
import front_step
def run():
    front_step.dest=out
    # enlarge shell pilot and re-bore the six guide seats only. Relieve floating dog end travel.
    house=shell()-cyl(56.80,35,45.4)
    ringp=piston()-array(cyl(2.05,28,34,44),6)
    yc=cup()-array(Box((55.36,-2.02,37.45),(58,2.02,42.2)),2)
    for name,s in [('pilot_housing',house),('piston',ringp),('cup',yc)]:
        assert len(s.solids)==len(s.shells)==1
        assert front_step.exchange(s,out/(name+'.step'),[name])[-1]
    # Check motion at yoke boundaries and hydraulic transfer. All edits remove stock.
    for travel in (0,-.125,-.25):
        q=shift(yc,travel)
        path=drill((0,-68,39.955),(0,-48.6,39.955),.24)
        assert (q*path).mass<1e-6 and (q*house).mass<1e-6
if __name__=='__main__':run()
