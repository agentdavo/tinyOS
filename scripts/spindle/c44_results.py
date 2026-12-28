# SPDX-License-Identifier: MIT OR Apache-2.0
"""Direct-solve diagnostics and contact pressure maps. Uses no CAD outputs."""
from c44_profile import out,source,np
import csv
def assess():
    files=[]
    for folder in (source,out/'trial0',out/'trial1',out/'trial2',out/'fine0',out/'audit',out/'wide'):
        for path in sorted(folder.glob('direct_*.npz')):
            if folder==source and 'lip0.085_44_120_10' not in path.name:continue
            files.append(path)
    with (out/'checks.csv').open('w',newline='') as stream:
        w=csv.writer(stream)
        w.writerow('folder,case,own,tets,n,m,converged,peak,jaw,upper,floor,side,edge_N,last50_N,centre_clear_um,pull_N,cam_um,tension_MPa,jaw_stress,iter,residual_um'.split(','))
        rows=np.load(out/'all_21_20_10.npz')['rows']
        for path in files:
            a=np.load(path)
            i=int(a['case']);r=a['results'];h=a['hist'][-1]
            clear=np.min((a['end']-a['b'])[a['f']>1.e-6])*rows[i,6]*1000
            done=bool(h[0] and max(h[1:3])<2e-6 and h[5]<1e-5 and h[6]<2e-6 and h[7]==0 and h[8]<.05)
            z=[path.parent.name,i,int(a['own']),int(a['ne']),int(a['n']),int(a['m']),int(done),r[:,8].max(),1+r[:,8].argmax(),
               *r[:,10:13].max(0),*r[:,16:18].sum(0),clear,r[:,1].sum(),np.linalg.norm(a['state'][-2:])*1000,
               r[:,25].max(),1+r[:,25].argmax(),h[0],max(h[1:3])*1000]
            w.writerow([z[0],*['%.8g'%x for x in z[1:]]])
def plot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import Normalize
    from matplotlib.ticker import MaxNLocator
    fig,ax=plt.subplots(2,3,figsize=(14,6.7),layout='constrained',sharex=True,sharey=True)
    for row,(case,jaw,R) in enumerate([(20743,3,.9),(18554,2,1)]):
        for col,folder in enumerate([source,out/'fine0',out/'wide']):
            a=np.load(next(folder.glob(f'direct_{case}_*lip0.085_44_120_10.npz' if col<2 else f'direct_{case}_0.52_36_88_10.npz')))
            n,m=int(a['n']),int(a['m']);j=jaw-1
            p=a['f'][j].reshape(n,m)/(.83*np.pi/2/n*a['dv'][j])
            dist=(a['end'][j]-a['b'][j]).reshape(n,m)*R
            x=a['lat'][j].reshape(n,m)
            b=ax[row,col]
            b.set_facecolor('#f3f5f6')
            im=b.pcolormesh(x,dist,np.ma.masked_less_equal(p,.01),shading='nearest',cmap='magma',norm=Normalize(0,3000))
            b.axhline(0,ls='--',color='teal',lw=1.6)
            b.set(xlim=(-4.2,4.2),ylim=(-.055,1.03))
            b.set_title(f"{['4a.3','Narrow','Wide'][col]}    /    {case}, jaw {jaw}    /    {p.max():,.0f} MPa",loc='left',fontsize=11)
            if not col:b.set_ylabel('From open arc end (mm)')
            if row:b.set_xlabel('Across lip (mm)')
    fig.colorbar(im,ax=ax,label='Pressure (MPa)',shrink=.86)
    fig.suptitle('PSC 40   /   Calculated pressure on the same jaws     •     Dashed line marks groove end',fontsize=14)
    fig.savefig(out/'contact.png',dpi=150)
if __name__=='__main__':
    assess()
    if list((out/'wide').glob('direct_20743*.npz')) and list((out/'fine0').glob('direct_18554*.npz')):plot()
