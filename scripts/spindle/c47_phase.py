# SPDX-License-Identifier: MIT OR Apache-2.0
"""Condensed phase search and cellwise first-harmonic estimate from direct fields."""
from c47 import *
from c44_contact import jx,width
import csv
period=np.degrees(.30/.83)
def sweep():
    p=np.loadtxt(out/'selected.txt')
    s=batch.Sweep(44,36,threads=7)
    ids=targets+guards
    phases=period*np.arange(24)/24
    rows=[]
    for label,q in [('old',base),('new',p)]:
        pp=[q]+[np.r_[q[:6],.10,h] for h in phases]
        v,j=s.run(pp,ids)
        assert v[:,:,0].min()>0
        for l,i in enumerate(ids):
            r=j[:,l]
            for k,pr in enumerate(pp):
                rows.append([label,i,*pr[-2:],*r[k,:,5:9].max(0),1000*r[k,:,9].min(),sum(r[k,:,0])])
            peak=r[:,:,5].max(1)
            print(label,i,peak[0],peak[1:].max(),phases[peak[1:].argmax()],r[:,:,6:9].max(),flush=True)
    with open(out/'phases.csv','w',newline='') as file:
        w=csv.writer(file)
        w.writerow('design case amplitude crest_deg peak open floor side open_um pull'.split())
        w.writerows(rows)
def envelope(i,labels,n=44,m=120):
    # Fit each pressure cell independently. Use only as a locator for fresh FE checks.
    X=[];Y=[]
    for tag in labels:
        w,h=np.loadtxt(out/tag/'profile.txt')[-2:]
        a=np.load(out/tag/f'{i}_10_{n}_{m}.npz')
        X.append([1,w*10*np.cos(2*np.pi*h/period),w*10*np.sin(2*np.pi*h/period)])
        Y.append((a['f']/a['dv'][:,None]/(.83*np.pi/2/n)).ravel())
    C=np.linalg.lstsq(X,Y,rcond=None)[0]
    hi=C[0]+np.hypot(C[1],C[2])
    index=hi.argmax()
    loc=np.unravel_index(index,(6,n,m))
    phase=np.arctan2(C[2,index],C[1,index])/(2*np.pi)*period%period
    E=np.array(Y)-np.array(X)@C
    return [i,hi.max(),phase,loc[0]+1,(loc[1]+.5)*90/n,loc[2],abs(E[:,hi>2400]).max()]
if __name__=='__main__':sweep()
