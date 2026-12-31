# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent upper-jaw H8 screen of the slit. First crest carries the load."""
import csv
import numpy as np
from matplotlib.path import Path as Polygon
from mill_edge_tab import OUT,T,blank
from mill_snap_voxel import flexure

def run(h):
    size=np.array([h,h,T/2/round(T/2/h)])
    origin=np.array([-24.,0.,0.])
    ij=np.indices((round(40/h),round(24/h))).reshape(2,-1).T
    cells=ij[Polygon(blank()).contains_points(origin[:2]+(ij+.5)*h)]
    def fix(pts,mask):
        mask[pts[:,0]==-24]=True
        mask[pts[:,1]==0,1]=True
    def load(pts):
        x,z,_=pts.T
        a=abs(x-1.8)<=h*.51
        return a & (z==max(z[a]))
    pts,cent,u,vm,scale,tip=flexure(cells,size,origin,load,fix)
    # Half thickness & half closure cancel. Exclude crest contact and supports.
    x,z,_=cent.T
    root=(x<-4)&(x>-12)&(z<6)
    stress=vm[root].max()/2
    print('root, MPa per mm, reference closure',stress,345/stress,flush=True)
    return h,scale,stress,345/stress

if __name__=='__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    with (OUT/'slit.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['pitch mm','normal per total closure N/mm','root max MPa/mm','closure at 345 MPa mm'])
        for h in [1,.8,.625]:
            w.writerow(run(h))
            f.flush()
