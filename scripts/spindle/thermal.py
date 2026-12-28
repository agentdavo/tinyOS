# SPDX-License-Identifier: MIT OR Apache-2.0
"""Motor and bearing heat budget, water, oil, carrier and sealing air."""
from math import pi
import inputs as d
import shaft
import layout as L


def run():
    power,etas,front,rear = d.cool
    cp,rho,rise,flow = d.water
    omega = 2*pi*d.rpm/60
    bearing = omega*(4*front+2*rear)
    print('HEAT front/rear W',omega*4*front,omega*2*rear)
    total = d.motor_loss+bearing
    print('Siemens endpoint + estimated rows, W, L/min, K at reference',total,
          60*total/(rho*cp*rise),60*total/(cp*flow*rho))
    for efficiency in etas:
        Q = power*(1/efficiency-1)+bearing
        print('efficiency, W to water, L/min, K at reference flow',efficiency,Q,
              60*Q/(rho*cp*rise),60*Q/(cp*flow*rho))
    print('oil per row mm3/h, total ml/h', [d.oil*x for x in shaft.pitch],
          d.oil*(4*shaft.pitch[0]+2*shaft.pitch[1])/1000)
    D,g,v = d.purge
    print('transport Nl/min, seal local L/min', [6*x/60 for x in d.air],pi*D*g*v*.06)
    shaft_k,_,_,house_k = d.thermal
    anchor = sum(L.front)/len(L.front)
    span = sum(L.rear)/len(L.rear)-anchor
    print('growth um shaft toward tool, face relative flange, differential to rear',
          1000*d.alpha*anchor*shaft_k,
          1000*d.alpha*(anchor*shaft_k-(anchor-L.start)*house_k),
          1000*d.alpha*span*(shaft_k-house_k))


if __name__ == '__main__':
    run()
