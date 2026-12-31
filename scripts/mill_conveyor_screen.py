# SPDX-License-Identifier: MIT OR Apache-2.0
"""Vertical single-mode sensitivity only. No measured mount data."""
import csv
import math
from pathlib import Path

def write(out):
    pitch_hz=2.5/60/.040
    with (out/'isolation.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['assumed equivalent sag mm','assumed damping ratio','natural Hz','isolation above Hz',
                    'excitation Hz','force ratio'])
        for sag in [.25,.5,1]:
            fn=math.sqrt(9810/sag)/(2*math.pi)
            for damping in [.05,.15]:
                for frequency in [pitch_hz,10,fn,20,30,50,100,200]:
                    r=frequency/fn
                    a=(2*damping*r)**2
                    ratio=math.sqrt((1+a)/((1-r*r)**2+a))
                    assert (ratio<1)==(frequency>fn*math.sqrt(2))
                    w.writerow([sag,damping,fn,fn*math.sqrt(2),frequency,ratio])
    with (out/'wheel-loads.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['assumed mass carried by bed kg','effective load wheels','N per effective wheel',
                    'N/mm per wheel for 0.5 mm static sag'])
        for mass in [50,100,150,200]:
            for wheels in [12,8,6,4]:
                load=mass*9.81/wheels
                w.writerow([mass,wheels,load,load/.5])

if __name__=='__main__':write(Path('build/snap-bed'))
