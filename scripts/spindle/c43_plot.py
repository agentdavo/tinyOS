# SPDX-License-Identifier: MIT OR Apache-2.0
"""Calculated pressure maps. No geometry exports."""
from c43_contact import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.cm import ScalarMappable
def plot(label='0.52lip0.085'):
    cmap=LinearSegmentedColormap.from_list('pressure',['#edf5f5','#75bbbd','#157e94','#163959','#cf632b','#9a1928'])
    ink='#142e43'
    fig,ax=plt.subplots(2,2,figsize=(12.8,7.6))
    fig.subplots_adjust(left=.08,right=.96,top=.796,bottom=.215,hspace=.49,wspace=.12)
    fig.text(.045,.93,'PSC 40    /    How the jaw shares pressure across the lip',fontsize=19,weight='bold',color=ink)
    fig.text(.045,.881,'Calculated contact pressure on the two original witness jaws     •     New packs, at rest, 10 µm jaw spread',fontsize=11,color=ink)
    for row,(i,j) in enumerate([(19301,0),(20743,2)]):
        old=np.load(out/f'original_{i}_10.npz')
        new=np.load(out/f'direct_{i}_{label}_44_120_10.npz')
        for col in (0,1):
            a=ax[row,col]
            if not col:
                y=old['y']
                deg=old['beta']+np.rad2deg(np.arcsin(old['s']/.83))
                p=old['q'];support=old['bound']
                centre=(p*y).sum()/p.sum()
            else:
                n,m=int(new['n']),int(new['m'])
                deg=(np.arange(n)+.5)*90/n
                y=(np.arange(m)+.5-m/2)*new['dv'][j]
                p=new['f'][j].reshape(n,m)/(.83*np.pi/2/n*new['dv'][j])
                support=new['allowed'][j].reshape(n,m)
                centre=new['results'][j,13]
            a.set_facecolor('#edf5f5')
            a.pcolormesh(y,deg,np.ma.masked_where(~support,p),cmap=cmap,shading='nearest',vmin=0,vmax=3400)
            if row:
                h=deg[0]+(support.sum(0)-.5)*(deg[1]-deg[0])
                # Upper boundary computed from last admissible row, even with an inactive lower edge.
                h=deg[len(deg)-1-np.argmax(support[::-1],axis=0)]+.5*(deg[1]-deg[0])
                a.fill_between(y,h,110,color='#dae0e4',step='mid')
                a.step(y,h,where='mid',lw=1.1,color='#b03c24')
            a.axvline(centre,ls='--',lw=1,color='#101e29')
            a.set(xlim=(-4,4),ylim=(5,80) if not row else (23,93))
            a.tick_params(labelsize=9,colors=ink)
            if not col:a.set_ylabel('Lip angle (°)',fontsize=10)
            if row:a.set_xlabel('Lateral arc position (mm)',fontsize=10)
            for spine in a.spines.values():spine.set_color('#afbdc3')
            a.set_title(('4a.2   •   ' if not col else '4a.3   •   ')+f'{i}, jaw {j+1}',loc='left',fontsize=11,color=ink,weight='bold',pad=9)
            a.set_title(f'{p.max():,.0f} MPa',loc='right',color=ink,fontsize=11,pad=9)
    cb=fig.colorbar(ScalarMappable(plt.Normalize(0,3400),cmap),cax=fig.add_axes([.08,.105,.4,.018]),orientation='horizontal',ticks=[0,1000,2000,2770,3400])
    cb.ax.tick_params(labelsize=9)
    cb.outline.set_visible(False)
    fig.text(.52,.109,'Dashed line = load centroid     •     Red line = open edge',color=ink,fontsize=10)
    fig.text(.08,.035,'Pressure (MPa)     /     Estimated ceiling 2,770 MPa',color=ink,fontsize=10)
    fig.text(.96,.035,'Design study. Not released for manufacture.',color='#983d22',fontsize=10,ha='right')
    fig.savefig(out/'comparison.png',dpi=145)
    plt.close(fig)
if __name__=='__main__':plot()
