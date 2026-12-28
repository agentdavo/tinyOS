# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent diagnostic calculations. Units mm, N, MPa, radians, labels in review."""
from c4_stress import *
from c4_test import face,brentq
def run():
    d=np.load(out/'seating.npz');q=d['q4'];valid=d['valid']
    for mu in [.06,.08,.1,.14]:
        m=q[:,0]==mu;z=valid&m
        print(mu,sum(m),sum(z),sum(m&(d['b']>d['end']).any(1)),sum(m&(d['end']>90).any(1)),d['P'][z].sum(1).min(),d['P'][z].sum(1).max(),np.linalg.norm(d['x'][z],axis=1).max())
    i=np.where(valid)[0]
    head='case mu spin_ratio_squared pack_fraction B_mm G_mm L_mm R_mm h_mm lobe phaseL_rad phaseG_rad phaseB_rad mask computed_arc_valid pull_N cam_x_mm cam_y_mm draw_mm'
    cols=[q,valid,d['P'].sum(1),d['x'],d['v']]
    for k in ['P','T','b','end','normal','q','th','N']:
        cols.append(d[k]);head+=' '+' '.join(k+str(i) for i in range(1,7))
    np.savetxt(out/'cases.csv',np.column_stack([np.arange(len(q)),*cols]),delimiter=',',header=head.replace(' ',','),fmt='%.8g',comments='')
    # C4 drawing width at the narrowest pitch diameter after the side cuts
    for x in [9.17,9.82]:
        print('width at',x,2*brentq(lambda y:y-.574*(np.sqrt(x*x-y*y)-1.6),0,5))
    for mu in (.10,.14):
        for R in (.9,1):
            m=valid&(q[:,0]<=mu)&(q[:,6]==R)
            for metric in [d['normal'],np.where(d['end']-d['b']<4,d['normal'],0)]:
                l,j=np.unravel_index(np.where(m[:,None],metric,-1).argmax(),metric.shape)
                N=d['normal'][l,j];b=np.deg2rad(d['b'][l,j]);e=np.deg2rad(d['end'][l,j])
                z=contact(N,R,b,e,d['fx'][l,j],w=7.4,r=r,n=48)
                print('patch',mu,l,j,np.round([N,R,b,e,*z],4),flush=True)
    for l in (15793,16953,2043,15140):
        F=d['F'][l,d['P'][l].argmax()]
        T=data['S'].transpose(1,0,2);x,y,z=data['coords']
        S=principal(T,F)
        print('FE case, lip, front blend, rear, pin, deflections mm',l,*[round(S[m].max(),2) for m in [z<19.4,(z>19.4)&(z<21),(z>23)&(z<27),z>33]],C[:4]@F)
    # Linearise around sampled rotating equilibria using a 1 N centred difference.
    a=q[valid&(q[:,1]==1)][::28]
    Y=np.stack([(solve(a,bias=u)['x']-solve(a,bias=-u)['x'])/2 for u in np.eye(2)],2)
    K=np.linalg.inv(Y)/1000
    print('min max symmetric lateral N/um',np.linalg.eigvalsh((K+K.transpose(0,2,1))/2).min(),np.linalg.eigvalsh((K+K.transpose(0,2,1))/2).max(),len(a))
    print('taper face conservative axial component only sensitivity')
    face(d['Ma'][valid].max())
    # Unbalance from eccentric jaws, ties assumed symmetric. Tilt variation estimated from CAD centroid.
    th=np.deg2rad(d['th'][valid]);P=d['P'][valid];pr=d['q'][valid]
    ej=(8.8551-px)*(np.cos(th)-1)-7.65*np.sin(th)
    uj=4.978*ej@U
    uc=.31286/.05*d['x'][valid]
    print('peak jaw, cam, combined gmm',*[np.linalg.norm(u,axis=1).max() for u in [uj,uc,uj+uc]])
    print('tie defl free and guided um')
    for L in (74,37):
        I=np.pi*2.6**4/64;w=88.655/74
        print(L,1000*5*w*L**4/(384*210000*I),w*L**2/8*1.3/I)
    # Independent pack wear and friction sensitivity over selected rows
    rows=q[::25].copy();rows[:,2]=1
    for a,b in [(1,.95),(.95,1),(.9,.9)]:
        g=solve(rows,pack=12100*a,draw=3640*b)
        m=(g['end']>=g['b']).all(1)&(g['end']<=90).all(1)
        print('pack and cam',a,b,g['P'][m].sum(1).min(),g['P'][m].sum(1).max())
if __name__=='__main__':run()


