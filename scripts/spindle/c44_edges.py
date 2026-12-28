# SPDX-License-Identifier: MIT OR Apache-2.0
"""Recheck all five in-band bounded edge flags and pressure extremes on denser grid."""
from c44_population import chosen,Sweep,out,np
from c44_profile import base
def edges():
    ids=np.array([20743,18554,19301,22572,21416,21215,21182,20841,6847,1667,19679,7508,21978,21504,16031])
    test=Sweep(44,36,threads=2)
    rows=[]
    for own in (10,5):
        v,j=test.run([base,chosen],ids,own)
        for k in range(2):
            for i,a,b in zip(ids,v[k],j[k]):
                rows.append([own,k,i,a[0],a[1],b[:,0].sum(),*b[:,5:9].max(0),b[:,9].min()*1000,b[:,10].sum(),b[:,11].sum()])
    np.savetxt(out/'edges.csv',rows,delimiter=',',comments='',fmt='%.9g',
          header='own,revision,case,iterations,error,pull_N,peak_MPa,open_MPa,floor_MPa,side_MPa,centre_um,open_N,last50_N')
if __name__=='__main__':edges()
