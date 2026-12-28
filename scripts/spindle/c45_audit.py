# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent equilibrium and resolution checks, using the selected profile."""
from c45 import *
from pathlib import Path
import csv
import c44_balance as balance

def shoulder_metric():
    """Radius of the depth-versus-chord graph only, excluding blank curvature."""
    g=np.linspace(0.,90.,9001)
    w=contact.width(contact.jx+.83*np.cos(np.deg2rad(g)))/2
    with (out/'edge_shape.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['revision','min_slope','max_slope','min_graph_radius_mm','max_graph_radius_mm'])
        for label,p in [('4a.4',base),('4a.5',np.loadtxt(out/'refined.txt'))]:
            A=CubicSpline(knots,p[:6],bc_type='clamped')(np.clip(g,knots[0],knots[-1]))
            b,k=p[-2:]
            D=-np.log1p(-k)-k
            slope=(2*A+2*b*k*k/(D*(1-k)))/1000/w
            second=(2*A+2*b*k*k*(3-k)/(D*(1-k)**2))/1000/w**2
            r=(1+slope*slope)**1.5/second
            writer.writerow([label,slope.min(),slope.max(),r.min(),r.max()])
def controls():
    shoulder_metric()
    p=select(np.loadtxt(out/'refined.txt'))
    # Meridian invariance, symmetry and monotone convex crown for every angle.
    curve=CubicSpline(knots,p[:6],bc_type='clamped')
    x=np.r_[knots,curve.derivative().roots(extrapolate=False)]
    assert curve(x).min()>=0 and p[6]>0 and 0<p[7]<1
    g,v=np.meshgrid(np.linspace(0,90,361),np.linspace(-1,1,101))
    assert np.max(abs(relief(base,g,v)-prior.relief(narrow,g,v)))<1.e-12
    assert np.array_equal(relief(p,g,0.),prior.relief(narrow,g,0.))
    assert np.allclose(crown(p,g,v),crown(p,g,-v))
    np.savetxt(out/'crown.csv',np.column_stack([x,curve(x),*[crown(p,x,u) for u in [.25,.5,.75,.9,1]]]),delimiter=',',header='deg,A_um,v25_um,v50_um,v75_um,v90_um,v100_um',comments='',fmt='%.8g')
    ids=set(targets+guards)
    for own in (10,5):
        q=np.loadtxt(out/f'cases{own}.csv',delimiter=',',skiprows=1)
        flag=np.loadtxt(out/f'flags{own}.csv',delimiter=',',skiprows=1,ndmin=2)
        assert (flag[:,1]>0).all()
        ids.update(flag[np.argsort(-flag[:,6])[:6],0].astype(int))
        for group in (q[:,2]==1,np.ones(len(q),bool)):
            for mu in [True,False]:
                k=np.flatnonzero(group&(q[:,5]>=.95)&((q[:,3]<=.1)==mu))
                for c in (7,8,10):
                    if q[k,c].max()>0:ids.add(k[np.argmax(q[k,c])])
                ids.add(k[np.argmin(q[k,6])])
    ids=np.array(sorted(ids))
    test=Sweep(44,36,threads=5)
    allrows=[]
    for own in (10,5):
        v,j=test.run([base,p],ids,own)
        for k in range(2):
            for i,a,b in zip(ids,v[k],j[k]):
                allrows.append([own,k,i,a[0],a[1],b[:,0].sum(),*b[:,5:9].max(0),b[:,9].min()*1000,b[:,10].sum(),b[:,11].sum()])
    np.savetxt(out/'controls.csv',allrows,delimiter=',',comments='',fmt='%.9g',header='spread,revision,case,iterations,residual,pull_N,peak_MPa,open_MPa,floor_MPa,side_MPa,centre_um,open_N,last50_N')
    assert np.min(np.array(allrows)[:,3])>0
def direct():
    balance.out=out
    balance.check()
    q=np.load(out/'all_21_20_10.npz')['rows']
    with (out/'direct.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('label case spread ne n m peak jaw open floor side end_N last50_N centre_um pull cam_um tensile J1 J2 J3 J4 J5 J6 lateral_um first_um loaded_angle_deg'.split())
        for path in sorted(out.glob('*/direct_*.npz')):
            a=np.load(path);i=int(a['case'])
            h=a['hist'][-1]
            assert h[0] and max(h[1:3])<2e-6 and h[5]<1e-5 and h[6]<2e-6 and h[7]==0 and h[8]<.05
            r=a['results']
            clear=np.min((a['end']-a['b'])[a['f']>1.e-6])*q[i,6]*1000
            z=[i,a['own'],a['ne'],a['n'],a['m'],r[:,8].max(),1+r[:,8].argmax(),*r[:,10:13].max(0),*r[:,16:18].sum(0),clear,r[:,1].sum(),np.linalg.norm(a['state'][-2:])*1000,r[:,25].max(),*r[:,1]]
            # Distance along the blank chord arc to the side. Include half a cell.
            n,m=int(a['n']),int(a['m'])
            row=(a['f'].reshape(6,n,m)>1.e-6)
            pitch=2*abs(a['lat'].reshape(6,n,m)[:,:,-1])/(m-1)
            index=np.minimum(np.arange(m)+.5,m-.5-np.arange(m))
            z.extend([1000*np.min((pitch[:,:,None]*index)[row]),1000*q[i,6]*np.min(a['b'][a['f']>1e-6]),r[r[:,8].argmax(),15]])
            w.writerow([path.parent.name,*['%.8g'%x for x in z]])
if __name__=='__main__':controls();direct()
