# SPDX-License-Identifier: MIT OR Apache-2.0
"""Calculation results only."""
from c46_profile import *
from matplotlib import use
use('Agg')
from matplotlib import pyplot as plt
import csv
def plot():
    with open(out/'direct.csv') as f:records=list(csv.DictReader(f))
    with open(out/'holders.csv') as f:holders=list(csv.DictReader(f))
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                     'axes.spines.right':False,'axes.edgecolor':'#90a4ae','axes.labelcolor':'#314656',
                     'text.color':'#16364a','xtick.color':'#314656','ytick.color':'#314656'})
    fig,axes=plt.subplots(1,3,figsize=(14.8,4.8))
    fig.subplots_adjust(top=.76,left=.065,right=.978,wspace=.28,bottom=.24)
    fig.text(.065,.91,'PSC 40    /    Direct contact and crown relief',fontsize=19,fontweight='bold')
    a,b,c=axes
    for ax in axes:ax.grid(axis='y',c='#e8eef3');ax.set_axisbelow(True)
    col=['#9e604a','#365792','#008476']
    for ax in [a,b]:
        ax.axhline(2770,color='#b52945',ls='--',lw=1.4)
    a.set_title('22572  ·  Peak pressure',loc='left',fontweight='bold')
    for h,label,color in zip(['coarse','mid','fine'],['0.130','0.085','0.065'],col):
        xy=sorted([(int(d['n']),float(d['peak'])) for d in records if d['source']==h and int(d['case'])==22572])
        if xy:
            x,y=np.array(xy).T
            a.plot(x,y,'o-',color=color,label=label,lw=2)
    a.set_xticks([30,36,44,54],['30×72','36×88','44×120','54×144'])
    a.set_ylim(2640,max(2840,a.get_ylim()[1]+10))
    a.set_xlabel('Contact grid');a.set_ylabel('Peak pressure  /  MPa')
    a.legend(loc='lower center',ncol=3,fontsize=8,frameon=False,columnspacing=1)
    b.set_title('Three-lobed cases  ·  30 × 72',loc='left',fontweight='bold')
    for own,color in zip([10,5],col[1:]):
        y=sorted({int(r['leader']):float(r['peak']) for r in holders if int(r['spread'])==own}.values(),reverse=True)
        b.plot(np.arange(len(y))+1,y,'o-',ms=4,label=f'{own} µm',color=color)
    b.set_ylim(b.get_ylim()[0]-12,max(2790,b.get_ylim()[1]))
    b.set_xticks([1,5,10,15,19]);b.set_ylabel('Peak pressure  /  MPa')
    b.legend(frameon=False,ncol=2,loc='upper right',fontsize=9)
    b.set_xlabel('Rank within each jaw spread')
    c.set_title('Shoulder  ·  Shared removal term',loc='left',fontweight='bold')
    v=np.linspace(.94,1,401)
    c.plot(v*100,removal(v)-change(v),color=col[0],label='4a.5',lw=2)
    c.plot(v*100,removal(v),color=col[2],label='4a.6',lw=2)
    c.axvline(96.2,color='#758393',ls=':')
    c.legend(frameon=False,loc='upper left')
    c.set_xlabel('Half-width  /  %');c.set_ylabel('Depth  /  µm')
    fig.text(.065,.055,'Calculated   •   Dashed line = estimated 2,770 MPa limit.    Left legend = local lip size in mm.    Centre = distinct equilibria, sorted separately.',fontsize=10)
    fig.savefig(out/'convergence.png',dpi=145)
if __name__=='__main__':plot()
