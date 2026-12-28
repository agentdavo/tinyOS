# SPDX-License-Identifier: MIT OR Apache-2.0
"""Recover stress tensor and fatigue demand throughout the jaw for load-sharing extrema."""
import numpy as np,json
from c31_contact import contact
from c31_shape import out
from scipy.stats import binned_statistic_2d
import matplotlib.pyplot as plt
def check():
    res=json.loads((out/'sharing.json').read_text())
    inf=np.load(out/'influence.npz')
    S,D=inf['S'],inf['D']
    x,y,z=inf['coords']
    r=np.hypot(x,y)
    fig,ax=plt.subplots(2,1,figsize=(10,6.2))
    for i,tag in enumerate(['0','1','10','20','run']):
        peaks=[]
        for key,vals in res.items():
            if not key.rstrip("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz")==tag and not (tag=="run" and key.startswith("run")):continue
            for j in [1+np.argmax(vals[1:7]),1+np.argmin(vals[1:7])]:
                f=np.r_[np.array(vals[21:25])*vals[j],-12,vals[20]/55.142]
                # Also check the loaded, non-rotating state for the zero-to-peak clamp cycle.
                for speed in sorted({0,f[-1]}):
                    f[-1]=speed
                    tensor=np.einsum('i,ijk->jk',f,S)[:,[0,3,4,3,1,5,4,5,2]].reshape(-1,3,3)
                    tens=np.linalg.eigvalsh(tensor)[:,-1]
                    mag=np.linalg.norm(np.einsum('i,ijk->jk',f,D),axis=1)*1000
                    loc=tens.argmax()
                    peaks.append((max(tens),key,speed,max(tens[(z>17.8)&(z<20.1)&(r>7)]),max(tens[(z>14.88)&(z<16)&(r>7)]),max(mag),r[loc],z[loc]))
                    if key=='20normal' and speed and j==1+np.argmax(vals[1:7]):
                        for aa,A,title in zip(ax,[tens,mag],['Maximum principal tension (MPa)','Displacement magnitude (µm)']):
                            B,a,b,_=binned_statistic_2d(z,x,A,statistic='max',bins=(100,38))
                            im=aa.pcolormesh(a,b,B.T,cmap='inferno',vmin=0)
                            fig.colorbar(im,ax=aa)
                            aa.set(title=title,aspect='equal',ylabel='Radial x (mm)')
        for label,cases in [('rest',[a for a in peaks if not a[2]]),('all',peaks)]:
            q=max(cases)
            print(tag,label,'S1 case, r z, rear front and U',q[1],np.round([q[0],q[6],q[7],*[max(a[m] for a in cases) for m in (3,4,5)]],3),flush=True)
    ax[1].set_xlabel('Axial z (mm)')
    fig.suptitle('20 µm spread    /    Highest normal force case    /    15,000 rpm')
    fig.tight_layout()
    fig.savefig(out/'tension.png',dpi=150)
    for key in ['0normal','1normal','10normal','20normal','20edge','abuseedge','runnormal']:
        a=res[key]
        print(key,flush=True)
        args=(a[7],a[16],a[12],a[18],a[19])
        if key=='20normal':
            for n in (40,80):
                contact(*args,w=6.3,relief=0,n=n)
                contact(*args,n=n)
        else:contact(*args,n=48)
if __name__=='__main__':check()
