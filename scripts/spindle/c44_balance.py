# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check equilibrium independently of the block elimination. No CAD writes."""
from c44_contact import *
import c44_contact as cc
import csv
def check():
    d=data('fine')
    with open(out/'equilibrium.csv','w',newline='') as file:
        w=csv.writer(file)
        w.writerow('file iterations sum_P_N max_MPa lastrow_MPa end_load_N last50um_N max_tension_MPa force_error_N moment_error_Nmm transfer_nm gap_nm'.split())
        for path in sorted(out.glob('*/direct_*.npz')):
            cc.profile=np.loadtxt(path.parent/'profile.txt')
            a=dict(np.load(path))
            case=int(a['case']);row=d['rows'][case]
            r=a['results'];u,v,xx,yy=a['state'][18:]
            P,H,B,T=r[:,1],r[:,2],r[:,4],r[:,5]
            mu,spin,life=row[:3]
            mc,mp,mg=d['fr'][case]
            A=B*np.tan(np.arctan(mc)+np.deg2rad(7))
            pinx=H+12-114.15*spin-B
            pinz=P-A
            err=np.r_[T.sum()+1750*u-11700*life,A.sum()+270*v-2300*life,
                B@U+(552-10*spin)*np.array([xx,yy]),
                pinz+mg*(1+4/21)*abs(pinx-349*spin)-T]
            moment=[]
            for j in range(6):
                g=Jaw(d,case,j,getfe('0.76_9_24_1'),int(a['n']),int(a['m']),float(a['own'])*.001)
                g.geometry(a['dr'][j],a['dz'][j])
                f=a['f'][j]
                moment.append(f@((pz-g.z)*g.H+(g.x-px)*g.P)+12*8.6-114.15*spin*7.26534446
                              +1.9*mp*np.hypot(pinx[j],pinz[j])-B[j]*(pz-14.5+(4.1-px)*g.mc))
                assert min(f)>=-1e-8 and not (f[~g.allowed]>1e-7).any()
                assert abs(g.P@f-P[j])<1e-6
            hist=a['hist'][-1]
            eq=np.max(abs(err));torque=np.max(np.abs(moment))
            w.writerow([path.parent.name+"/"+path.stem,len(a['hist']),sum(P),max(r[:,8]),max(r[:,10]),r[:,16].sum(),r[:,17].sum(),max(r[:,25]),eq,torque,hist[1]*1e6,hist[6]*1e6])
            assert hist[1]<2e-6 and hist[2]<2e-6 and hist[6]<2e-6 and hist[7]==0,(path,hist)
            assert eq<.05 and torque<1 and u<.32,(path,eq,torque)
    print('Equilibrium and contact residuals checked')
if __name__=='__main__':check()
