# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check axial and transverse equilibrium from saved outputs, without the contact solver."""
from c44_profile import out,np
import csv
def verify(folder):
    with (folder/'residuals.csv').open('w',newline='') as stream:
        w=csv.writer(stream)
        w.writerow('own,rows,max_mm,max_u_mm,pack_N,draw_N,transverse_N,ties_N,min_cam_N,min_tie_N,min_normal_N'.split(','))
        for own in (10,5):
            a=np.load(folder/f'all_21_20_{own}.npz')
            q,v,j=a['rows'],a['v'],a['j']
            assert np.all(v[:,0]>0) and np.isfinite(j).all() and np.isfinite(v).all()
            P,H,T,B,N=j.transpose(2,0,1)[:5]
            u,dc,x,y=v[:,2:].T
            spin=q[:,1:2];life=q[:,2]
            F=B*np.tan(np.deg2rad(7)+np.arctan(q[:,15:16]))
            pin=H+12-114.15*spin-B
            pack=T.sum(1)+1750*u-11700*life
            cam=F.sum(1)+270*dc-2300*life
            xy=B@np.exp(1j*np.arange(6)*np.pi/3)+(552-10*spin[:,0])*(x+1j*y)
            ties=P-F+q[:,17:18]*(1+4/21)*abs(pin-349*spin)-T
            errs=[np.max(abs(z)) for z in (pack,cam,xy,ties)]
            line=[own,len(q),v[:,1].max(),u.max(),*errs,B.min(),T.min(),N.min()]
            w.writerow(line)
            print(folder.name,line)
            assert max(errs)<.05 and u.max()<.32 and min(B.min(),T.min(),N.min())>0
if __name__=='__main__':
    verify(out)
    if (out/'wide/all_21_20_5.npz').exists():verify(out/'wide')
