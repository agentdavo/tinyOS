# SPDX-License-Identifier: MIT OR Apache-2.0
import c4_lock as lock
import b_rows as rows
import numpy as np
import csv
from c4_shape import out
def run():
    lock.shaft()
    s=lock.sh
    with lock.beam.installed(1):
        rows.b.L=73.32
        print('basic life h / row',rows.life(1,0),rows.b.duty)
        for approach in (0,-2):
            print('approach um',approach,[(rows.brentq(lambda f:rows.forces(1,f*k,approach)[1],0,8000),min(rows.forces(1,1600*k,approach)[0])) for k in (1,-1)])
        s.bands=[s.bands[0],(18,100,.220,22.),(100,178,.200,20.),(178,310,.46,46.)]
        s.points=sorted(set(s.points+[29.5,18,100,178,310]))
        print('reference',s.d.tools[1],lock.beam.crossing(s.fe(s.d.tools[1])[1:4],-2)*2)
    with (out/'instances.csv').open() as f:
        vols=[float(row['volume_mm3']) for row in csv.DictReader(f) if row['state']=='milling' and row['label']!='PSC40_gauge']
        print('kg steel equivalent',sum(vols)*7.85e-6)
if __name__=='__main__':run()
