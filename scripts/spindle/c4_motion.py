# SPDX-License-Identifier: MIT OR Apache-2.0
"""Representative rigid travel including folded transfer and the minimum wall limit."""
from c4_cad import *
import numpy as np
def run():
    print('angle stroke, cam/holder/adjacent/guide/heel/pass mm3')
    for step in np.linspace(0,7.4,17):
        a=np.interp(step,[0,1.5,3.6,5.1,6.65,7.4],[0,.46,1.38,2.75,4.35,4.35])
        off=np.interp(a,[0,2,4.35],[0,.12,.45])
        j=shift(jaw().Rotate(pivot4,a),off)
        h=shift(gauge(True),-max(0,step-6.75))
        print(round(a,3),round(step,3),np.round([(j*t).mass for t in [shift(cam4(),-step),h,rot(j,60),cage(),shift(slider(),off),tube(8.95,13,7,25)]],6),flush=True)
    for B in (8.975,9.05):
        for G in (9.975,10.025):
            for R in (.9,1):
                C,Z,b,_,_=iso4.groove(B,G,R,17.5,.3)
                for ang in (.58,.78,min(1.08,b)):
                    dx=C+(R-lip)*cos(ang)-jx
                    dz=Z+(R-lip)*sin(ang)-jz
                    s=jaw().Move((dx,0,dz))
                    print('min l14',B,G,R,ang,(s*gauge(True,B,G,R,17.5,.3)).mass,flush=True)
if __name__=='__main__':run()
