# SPDX-License-Identifier: MIT OR Apache-2.0
"""Pressure results and lateral removal curves. No model exports."""
from c45 import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
def plot():
    p=np.loadtxt(out/'refined.txt')
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig,ax=plt.subplots(1,2,figsize=(11,4.6),layout='constrained')
    x=np.linspace(0,90,400)
    for u,color in zip([.5,.75,.9,1],['#147057','#087ca6','#8255ad','#e67a25']):
        ax[0].plot(x,crown(p,x,u),c=color,lw=2,label=f'{100*u:g}%')
    ax[0].set(xlabel='Angle around blank (degrees)',ylabel='Lateral removal (µm)',xlim=(0,90),ylim=(0,45))
    ax[0].legend(ncol=2,frameon=False,loc='upper left')
    ax[0].set_title('Fraction of half-width from centre',loc='left')
    t=np.linspace(0,.95,500)
    ax[1].plot(t,crown(base,31,t),c='#405163',ls='--',label='4a.4 narrow')
    for g,color in zip([31,52,64],['#147057','#087ca6','#8255ad']):
        ax[1].plot(t,crown(p,g,t),c=color,lw=2,label=f'{g}°')
    ax[1].set(xlabel='Fraction of half-width from centre',ylabel='Lateral removal (µm)',xlim=(0,.95),ylim=(0,24))
    ax[1].legend(frameon=False)
    ax[1].set_title('Sections through the working region',loc='left')
    for b in ax:b.grid(axis='y',color='#dfe6e7',lw=.7)
    fig.suptitle('PSC 40    /    Estimated crown depth relative to the fixed narrow meridian',fontsize=14)
    fig.savefig(out/'crown.png',dpi=155)
    plt.close(fig)
    fig,ax=plt.subplots(2,2,figsize=(10.5,7),layout='constrained',sharex=True,sharey=True)
    q=np.load(out/'all_21_20_10.npz')['rows']
    for b,i in zip(ax.ravel(),targets):
        a=np.load(next((out/'refined').glob(f'direct_{i}_*.npz')))
        r=a['results'];j=r[:,8].argmax()
        n,m=int(a['n']),int(a['m'])
        zz=a['f'][j].reshape(n,m)/(.83*np.pi/2/n*a['dv'][j])
        y=(a['end'][j]-a['b'][j]).reshape(n,m)*q[i,6]
        xx=a['lat'][j].reshape(n,m)
        b.set_facecolor('#f1f5f7')
        im=b.pcolormesh(xx,y,np.ma.masked_less_equal(zz,.01),shading='nearest',cmap='magma',norm=Normalize(0,3100))
        if zz.max()>2770:b.contour(xx,y,zz,[2770],colors=['#0982af'],linewidths=1.4)
        b.axhline(0,ls='--',lw=1.4,c='#168476')
        b.set(xlim=(-4.2,4.2),ylim=(-.05,1.16))
        b.set_title(f'Case {i}    /    Jaw {j+1}    /    {zz.max():,.0f} MPa',loc='left',fontsize=11)
    for b in ax[:,0]:b.set_ylabel('From open arc end (mm)')
    for b in ax[-1,:]:b.set_xlabel('Across lip (mm)')
    fig.colorbar(im,ax=ax,label='Calculated pressure (MPa)',shrink=.8)
    fig.suptitle('PSC 40    /    Peak jaw per case    •    Dashed line at open arc end    •    Limit 2,770 MPa',fontsize=13)
    fig.savefig(out/'pressure.png',dpi=160)
if __name__=='__main__':plot()
