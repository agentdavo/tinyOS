# SPDX-License-Identifier: MIT OR Apache-2.0
"""All shape changes are initial normal gaps in micrometres. No geometry output."""
import c46_profile as orig
from c46_profile import np,targets,guards,batch,contact
from pathlib import Path
out=orig.out.parent/'4a7'
out.mkdir(exist_ok=True)
# Six shape variables. Last two entries encode ripple amplitude (um) and crest angle (deg).
def surface(p,g,v):
    a,b,c,s,d,e,w,h=p
    x=np.exp(-.5*((g-c)/s)**2)
    y=np.exp(-.5*((g-52)/4.8)**2)
    depth=(a+d*v*v)*x+(b+e*v*v)*y
    return orig.relief(orig.p,g,v)+.001*(depth-w*np.cos(2*np.pi*.83*np.deg2rad(g-h)/.30))
def bind(p):
    batch.out=out
    contact.profile=p
    batch.relief=contact.surface=surface
base=np.array([0.,0.,32.,6.,0.,0.,0.,0.])
bind(base)
def search():
    # Fixed lateral edge transition. Keep increasing transverse removal across each section.
    from scipy.stats import qmc
    pp=qmc.LatinHypercube(6,seed=470).random(192)
    pp=qmc.scale(pp,[.18,.00,29.,4.,-.15,-2.8],[1.15,.48,34.,8.,.22,1.0])
    pp=np.vstack([base,np.column_stack([pp,np.zeros((len(pp),2))]),
        [[a,b,32.,5.8,0.,-1.,0.,0.] for a in (.28,.44,.60,.8) for b in (.12,.24,.36)]])
    for step,(n,m,count) in enumerate([(31,24,18),(44,36,6)]):
        s=batch.Sweep(n,m,threads=7)
        v,j=s.run(pp,targets)
        peak=j[:,:,:,5].max(2)
        delta=peak-peak[0]
        corrected=delta+[2714,2461,2217,2505]
        end=j[:,:,:,6:8].max((2,3))
        gap=j[:,:,:,9].min(2)
        loss=corrected.max(1)+.25*corrected[:,[0,3]].mean(1)+.5*np.maximum(0,corrected[:,0]-2550)
        loss+=5000*np.maximum(0,.055-gap[:,2])+end.max(1)
        loss[(v[:,:,0]<=0).any(1)]=1e7
        order=loss.argsort()
        names=['a','b','centre','sigma','d','e','wave','crest','score']+[f'{name}{i}' for name in ['peak','change','edge','clear'] for i in targets]
        np.savetxt(out/f'search{step}.csv',np.column_stack([pp,loss,peak,delta,end,gap])[order],
                   delimiter=',',fmt='%.8g',header=','.join(names),comments='')
        print(step,peak[0],np.round(np.column_stack([pp[:,:6],corrected,gap[:,2]])[order[:count if step else 3]],3),flush=True)
        pp=np.vstack([base,pp[order[:count]]])
if __name__=='__main__':search()
