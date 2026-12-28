# SPDX-License-Identifier: MIT OR Apache-2.0
"""Form sensitivity. Re-equilibrate with the stored base point FE correction held fixed."""
from c46_audit import *
from c44_contact import jx
def error(mode,g,v,hot):
    x=np.radians(g-hot)*.83
    if mode=='quadratic':return v**2
    if mode=='bias':return v
    if mode=='slope':return (g-45)/45
    if mode=='waviness':return np.cos(2*np.pi*x/.30)
    if mode=='band':return np.cos(2*np.pi*x/.8)
    raise ValueError(mode)
def test(path,writer):
    a=dict(np.load(path))
    i=int(a['case']);own=int(a['own']);n=int(a['n']);m=int(a['m'])
    hot=(.5+np.unravel_index(a['f'].argmax(),a['f'].shape)[1]//m)*90/n
    for mode in ('quadratic','bias','slope','band','waviness'):
        for amp in ((0.,-.25,.25,-.5,.5) if mode in ('quadratic','bias','slope') else (-.02,.02,-.05,.05,-.10,.10)):
            contact.surface=lambda p,g,v:relief(p,g,v)+.001*amp*error(mode,g,v,hot)
            js=init(i,own,n,m);seed(js,a)
            state,_=equilibrate(js,data(own)['rows'][i])
            peak=edge=0.;dist=10000
            for g in js:
                f=g.f.reshape(n,m)
                allowed=g.allowed.reshape(n,m)
                inner=allowed.copy();inner[0]=False;inner[-1]=False;inner[:,[0,-1]]=False
                inner[1:]&=allowed[:-1];inner[:-1]&=allowed[1:]
                peak=max(peak,f.max()/g.area)
                edge+=sum(f[~inner])
                dist=min(dist,min((g.end-g.b)[g.f>1e-7])*1000*g.R)
            writer.writerow([i,path.parent.name,n,m,mode,amp,hot,peak,edge,dist,sum(g.P@g.f for g in js)])
    bind()
    print('done',i,flush=True)
def run():
    with open(out/'form.csv','w',newline='') as file:
        writer=csv.writer(file)
        writer.writerow('case source n m mode amplitude_um hot_deg peak edge_N open_um total_N'.split())
        for i in targets:
            path=out/'fine'/f'{i}_10_44_120.npz' if i==22572 else next((old/'refined').glob(f'direct_{i}_*.npz'))
            test(path,writer);file.flush()
if __name__=='__main__':run()
