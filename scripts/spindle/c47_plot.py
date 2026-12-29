# SPDX-License-Identifier: MIT OR Apache-2.0
"""Numerical comparison only."""
from c47 import *
from c47_phase import period
import csv
from matplotlib import use
use('Agg')
from matplotlib import pyplot as plt
def run():
    rows=list(csv.DictReader((out/'direct.csv').open()))
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
        'axes.spines.right':False,'axes.edgecolor':'#94a6af','text.color':'#172f44',
        'axes.labelcolor':'#29485c','xtick.color':'#29485c','ytick.color':'#29485c'})
    fig,axs=plt.subplots(1,3,figsize=(14.4,4.9))
    fig.subplots_adjust(left=.058,right=.979,top=.76,bottom=.245,wspace=.255)
    fig.text(.058,.91,'PSC 40    /    Effect of 0.10 µm waviness at 0.30 mm wavelength',fontsize=18,fontweight='bold')
    old='#a4563d';blue='#31579d';green='#008270'
    for ax in axs:ax.grid(axis='y',c='#e6ecf2');ax.set_axisbelow(True)
    ax=axs[0]
    ax.set_title('Added normal relief',loc='left',fontweight='bold')
    q=np.loadtxt(out/'selected.txt')
    g=np.linspace(0,90,361)
    for v,col,label in [(0,blue,'Centre'),(.7,green,'70% of half-width'),(1,old,'Side')]:
        delta=1000*(surface(q,g,v)-surface(base,g,v))
        ax.plot(g,delta,c=col,label=label,lw=2)
    ax.set_xlim(0,90);ax.set_xlabel('Blank angle  /  degrees')
    ax.set_ylabel('Change from 4a.6  /  µm');ax.legend(frameon=False,fontsize=8)
    def profile(ax,path,label,col,styles='-'):
        a=dict(np.load(path));n,m=int(a['n']),int(a['m'])
        z=a['f'].reshape(6,n,m)/(.83*np.pi/2/n*a['dv'][:,None,None])
        y=z.max((0,2))
        ax.plot((np.arange(n)+.5)*90/n,y,styles,c=col,lw=2,label=label)
    ax=axs[1]
    ax.set_title('22572  ·  Same original crest',loc='left',fontweight='bold')
    for a in axs[1:]:a.axhline(2770,c='#b62742',ls='--',lw=1.3)
    fn='22572_10_44_120.npz'
    profile(ax,orig.out/'ripple100'/fn,'4a.6',old)
    profile(ax,out/'crest0'/fn,'4a.7',green)
    ax.set_ylim(0,3070);ax.set_xlim(15,71);ax.set_ylabel('Maximum across jaws and width  /  MPa')
    ax.set_xlabel('Blank angle  /  degrees');ax.legend(loc='lower center',ncol=2,frameon=False)
    ax=axs[2]
    ax.set_title('Direct 3D phase checks',loc='left',fontweight='bold')
    ax.set_ylim(2250,2820)
    for i,c in [(22572,blue),(18554,green)]:
        a=[r for r in rows if int(r['case'])==i and float(r['amplitude'])>0]
        for tag,m in [('crest','o'),('hot','D')]:
            z=[r for r in a if r['source'].startswith(tag)]
            ax.scatter([float(r['crest'])%period for r in z],[float(r['peak']) for r in z],
                   color=c,marker=m,s=55,label=str(i) if tag=='crest' else None,edgecolors='white',linewidths=.8)
    ax.set_xlim(-.6,period+.6);ax.set_ylabel('Peak  /  MPa')
    ax.set_xlabel('Crest angle modulo one period  /  degrees')
    ax.legend(frameon=False,ncol=2,loc='lower left')
    fig.text(.058,.045,'Calculated   •   Dashed line = estimated 2,770 MPa limit.    Circles = quarter-period trials.    Diamonds = direct repeats at the predicted worst phase.',fontsize=10)
    fig.savefig(out/'pressure.png',dpi=140)
if __name__=='__main__':run()
