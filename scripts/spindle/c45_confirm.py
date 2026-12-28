# SPDX-License-Identifier: MIT OR Apache-2.0
"""Retain every bounded working pressure exceedance from the second grid, including ties."""
from c45 import *
def confirm():
    p=select(np.loadtxt(out/'refined.txt'))
    s=Sweep(44,36,threads=5)
    results=[]
    for own in (10,5):
        f=np.loadtxt(out/f'flags{own}.csv',delimiter=',',skiprows=1)
        ids=f[f[:,6]>2770,0].astype(int)
        v,j=s.run([p],ids,own)
        peaks=j[0,:,:,5:9].max(1)
        assert (v[:,:,0]>0).all()
        for i,r,x in zip(ids,peaks,v[0]):
            results.append([own,i,*r,x[0],x[1]])
        print(own,len(ids),(peaks[:,0]>2770).sum(),peaks.max(0),ids[peaks[:,0].argmax()])
    np.savetxt(out/'confirm.csv',results,delimiter=',',fmt='%.10g',comments='',header='own,case,peak,open,floor,side,iterations,residual')
if __name__=='__main__':confirm()
