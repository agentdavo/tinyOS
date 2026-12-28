# SPDX-License-Identifier: MIT OR Apache-2.0
"""Static shimming matrix and three-station plane recovery. Inputs are zero-corrected µm."""
from pathlib import Path
from math import sqrt
import numpy as np
import csv
out=Path(__file__).resolve().parents[2]/'build/spindle/3a2'
carrier_R=20.  # external witness target radius, trial mm
face_R=16.
def plane(r,u):
    a,b,c=u
    return np.array([(a+b+c)/3,(2*a-b-c)/(3*r),(b-c)/(sqrt(3)*r)])
def read(path):
    # Never replace acquired measurements. Input columns are signed displacements from a master.
    with Path(path).open() as f:
        for row in csv.DictReader(f):
            def data(tag):return [float(row[tag+str(i)+'_um']) for i in (0,120,240)]
            print(row['case'],'carrier q, slopes and face mean, slopes',plane(carrier_R,data('C')),
                  plane(face_R,data('F')),'face gaps',data('F'))
def run():
    out.mkdir(exist_ok=True,parents=True)
    with (out/'bench_matrix.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('case pin foil_um actual_um index_deg cycle load_N pull_N C0_um C120_um C240_um F0_um F120_um F240_um J1_N J2_N J3_N J4_N J5_N J6_N'.split())
        for i in range(6):
            for j,t in enumerate([0,5,10,20,0]):
                w.writerow([f'J{i+1}-{j}',i+1,t]+['']*17)
    for r in (carrier_R,face_R):
        theta=np.arange(3)*2*np.pi/3
        v=17+r*(.4*np.cos(theta)-.3*np.sin(theta))
        assert np.allclose(plane(r,v),[17,.4,-.3])
        print('trial 0.1 um independent noise, mrad per axis',np.sqrt(2/3)*.1/r)
    print('one witness max excursion around mean for 8.22 mrad',carrier_R*8.22)
if __name__=='__main__':run()
