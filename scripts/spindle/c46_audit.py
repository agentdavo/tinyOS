# SPDX-License-Identifier: MIT OR Apache-2.0
"""Rebuild each holder separately. Test released and newly accessible cells as well as contact."""
from c46_solve import *
from c44_contact import px,pz,jx,width
import csv
def inspect(path,case=None,legacy=False):
    a=dict(np.load(path))
    i=int(a['case']);own=int(a['own']);n=int(a['n']);m=int(a['m'])
    if case is None:case=i
    d=data(own);row=d['rows'][case];mu,spin,life=row[:3]
    assert np.array_equal(np.delete(row,7),np.delete(d['rows'][i],7))
    assert np.array_equal(d['fr'][case],d['fr'][i])
    state=a['state'];u,v,xx,yy=state[18:]
    B=state[2:18:3]
    js=init(case,own,n,m)
    gap=upper=lower=side=end50=delta=peak=0.
    dist=lateral=bottom=np.inf
    P=[];mom=[];err=[];widths=[]
    for j,g in enumerate(js):
        g.geometry(a['dr'][j],a['dz'][j])
        f=a['f'][j];active=f>1e-7
        rb=jx+.83*np.cos(np.repeat(g.g,m))
        vc=2*rb*np.sin(g.az)/width(rb)
        if legacy:delta=max(delta,abs(change(vc[active])).max())
        widths.append(abs(vc[active]).max())
        assert min(f)>-1e-7 and not (active&~g.allowed).any()
        true=g.free-a['dr'][j]*g.c-a['dz'][j]*g.s+g.holder(f)
        gap=max(gap,-true[g.allowed].min(),abs(true[active]).max())
        mask=g.allowed.reshape(n,m)
        l=mask.copy();l[1:]&=~mask[:-1]
        r=mask.copy();r[:-1]&=~mask[1:]
        lower+=f[l.ravel()].sum();upper+=f[r.ravel()].sum()
        side+=f.reshape(n,m)[:,[0,-1]].sum()
        di=1000*g.R*(g.end-g.b)
        dist=min(dist,di[active].min())
        bottom=min(bottom,1000*g.R*g.b[active].min())
        lateral=min(lateral,1000*g.dv*(.5+np.minimum(np.flatnonzero(active)%m,m-1-np.flatnonzero(active)%m).min()))
        end50+=sum(f[di<50])
        if max(f)/g.area>peak:
            peak=max(f)/g.area;hot=j+1;loc=f.argmax()
            ga=np.rad2deg(g.g[loc//m]);lat=vc[loc]
        P.append(f@g.P)
        pinx=f@g.H+12-114.15*spin-B[j]
        pinz=P[-1]-g.mc*B[j]
        T=1900+6500*(u-state[3*j]-g.own)
        err.append(pinz+g.mg*(1+4/21)*abs(pinx-349*spin)-T)
        mom.append(f@((pz-g.z)*g.H+(g.x-px)*g.P)+12*8.6-114.15*spin*7.26534446
                     +1.9*g.mp*np.hypot(pinx,pinz)-B[j]*(pz-14.5+(4.1-px)*g.mc))
    T=1900+6500*(u-state[:18:3]-np.array([g.own for g in js]))
    err=np.r_[err,T.sum()+1750*u-11700*life,B.sum()*js[0].mc+270*v-2300*life,
                B@U+(552-10*spin)*np.array([xx,yy])]
    eq=max(abs(err));torque=max(np.abs(mom))
    assert gap<2e-6 and eq<.05 and torque<1 and delta<1e-8,(case,gap,eq,torque,delta)
    tension=max(a['results'][:,25]) if legacy else (max(a['stress'][:,7]) if a['stress'].size else '')
    return dict(case=case,spread=own,leader=i,source=path.parent.name,n=n,m=m,
        ne=int(a['ne']) if 'ne' in a else 45661,peak=peak,jaw=hot,gamma=ga,v=lat,
        max_loaded_v=max(widths),open_um=dist,floor_um=bottom,side_um=lateral,
        edge_N=upper+lower+side,last50_N=end50,pull=sum(P),cam_um=1000*np.hypot(xx,yy),
        force_N=eq,torque_Nmm=torque,gap_nm=1e6*gap,direct_nm=1e6*a['hist'][-1,1],
        iterations=len(a['hist']),tension=tension,**{f'P{j+1}':x for j,x in enumerate(P)})
def write(name,rows):
    with (out/name).open('w',newline='') as file:
        w=csv.DictWriter(file,fieldnames=list(rows[0]))
        w.writeheader();w.writerows(rows)
def audit():
    rows=[]
    for i in targets:
        path=next((old/'refined').glob(f'direct_{i}_*.npz'))
        r=inspect(path,legacy=True)
        print('old',i,r['peak'],r['max_loaded_v'])
        rows.append(r)
    for folder in ('coarse','mid','fine','extra','check','deep'):
        for path in sorted((out/folder).glob('*.npz')):
            r=inspect(path);rows.append(r)
            print(path.name,folder,r['ne'],round(r['peak'],3),round(r['direct_nm'],3),r['tension'])
    write('direct.csv',rows)
    rows=[]
    for own,i,leader in np.loadtxt(out/'index.csv',delimiter=',',skiprows=1,dtype=int):
        folder='mid' if own==10 and leader==22572 else 'lobes'
        path=out/folder/f'{leader}_{own}_30_72.npz'
        if path.exists():rows.append(inspect(path,i))
    if rows:
        write('holders.csv',rows)
        print(len(rows),max(r['peak'] for r in rows),max(r['edge_N'] for r in rows))
    return rows
if __name__=='__main__':audit()

