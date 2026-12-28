# SPDX-License-Identifier: MIT OR Apache-2.0
"""Calculated force and patch diagnostics only. No CAD."""
from c41_contact import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
def run():
    fig=plt.figure(figsize=(11.2,6.4),facecolor='#fafaf7')
    ink='#183248'
    fig.text(.065,.92,'PSC 40    /    When the cam stays centred',color=ink,fontsize=20,weight='bold')
    fig.text(.065,.865,'Calculated case 18554     •     Three lobes in phase     •     Nominal mean diameters     •     Friction 0.10     •     15,000 rpm',color=ink,fontsize=10)
    ax=fig.add_axes([.08,.22,.37,.51])
    ax.set_title('Axial pull by jaw (kN)',loc='left',fontweight='bold',color=ink,pad=16)
    ax.spines[['top','right','left']].set_visible(False)
    ax.set_axisbelow(True);ax.grid(axis='y',color='#e5e9eb')
    ax.set_xticks(np.arange(1,7));ax.set_xlabel('Jaw number')
    ax.set_ylim(0,3.6)
    ax.tick_params(length=0,pad=7)
    i,j=18554,1
    for l,(k,col,title) in enumerate([('rock','#126c73','Rocker'),('rib','#cb6837','Ribbed')]):
        d=dict(np.load(out/(k+'.npz')))
        row=d['rows'][i]
        ax.bar(np.arange(1,7)+(l-.5)*.38,d['P'][i]/1000,width=.35,color=col,label=title)
        args=(d['normal'][i,j],row[6],np.deg2rad(d['b'][i,j]),np.deg2rad(d['end'][i,j]),d['fx'][i,j])
        x,y,p,m=contact(*args,case=(row,j),field=True,n=60)
        print(k,args,'pressure',p.max(),'sum',d['P'][i].sum(),flush=True)
        a=fig.add_axes([.545,.546-.323*l,.38,.19])
        a.set_title('%s    /    Jaw 2    /    %.0f MPa peak'%(title,p.max()),loc='left',color=col,fontweight='bold',fontsize=11)
        image=a.pcolormesh(x,y,np.ma.masked_where(~m,p),cmap='viridis',vmin=0,vmax=3200,shading='auto')
        a.set_ylim(-.41,.41);a.set_yticks([-.3,0,.3]);a.set_ylabel('mm')
        a.set_facecolor('#d8d9d5')
        if p.max()>2770:a.contour(x,y,p,[2770],colors='white',linewidths=1.4)
        a.xaxis.set_major_locator(MultipleLocator(1))
        if l:a.set_xlabel('Distance across the lip (mm)')
    ax.legend(loc='lower center',bbox_to_anchor=(.5,-.32),ncol=2,frameon=False)
    c=fig.add_axes([.94,.223,.011,.513]);fig.colorbar(image,cax=c,ticks=[0,1000,2000,3000])
    c.tick_params(labelsize=8)
    fig.text(.065,.03,'White contour = 2,770 MPa estimated limit. Vertical scale enlarged. Calculated pressures are elastic screening values.',color=ink,fontsize=9)
    fig.savefig(out/'loads.png',dpi=130);plt.close(fig)
if __name__=='__main__':run()
