# SPDX-License-Identifier: MIT OR Apache-2.0
"""Tolerance stack independent of arc seating, calculated outputs and direct regression checks."""
from c41_matrix import *
from scipy.optimize import brentq
def face(M):
    x,w=np.polynomial.legendre.leggauss(150)
    R=15.8+(x+1)*1.925;w=w*R
    def geom(a):
        T=np.arccos(np.clip(-a/R,-1,1))
        A=2*w@T;B=2*w@(R*np.sin(T));C=w@(R**2*(T+np.sin(T)*np.cos(T)))
        return (C+a*B)/(B+a*A),A/(2*np.pi*w.sum())
    e=geom(brentq(lambda a:geom(a)[1]-.90,0,19.65))[0]
    for L in [50,60,70]:
        g=brentq(lambda x:10000*x-1000*np.hypot(L,27+x)-M,0,19.65)
        print('face sensitivity',L,(10000*e-M)/np.hypot(L,27+e),geom(brentq(lambda a:geom(a)[0]-g,-19.64,200))[1])
def dump(k,d):
    q=d['rows'];n=len(q)
    head='case mu_groove spin_squared pack_fraction B_mm G_mm L_mm R_mm h_mm axial_order phaseL_rad phaseG_rad phaseB_rad mask'
    if q.shape[1]==15:head+=' G_order B_order'
    cols=[np.arange(n),q]
    if 'coefficients' in d:
        head+=' mu_cam mu_pin mu_guide mu_saddle'
        cols.append(d['coefficients'])
    head+=' centre_screen_only arc_over90 centre_exit P_N camX_mm camY_mm draw_mm yoke_mm stop_N'
    cols.extend([d['valid'],(d['end']>90).any(1),(d['b']>=d['end']).any(1),d['P'].sum(1),d['x'],d['v'],d['u'],d['stop']])
    for name,key in [('P_N','P'),('T_N','T'),('beta_deg','b'),('end_deg','end'),('normal_N','normal'),('rock_deg','gam'),('heel_mm','q')]:
        cols.append(d[key]);head+=' '+' '.join(name+'_'+str(j) for j in range(1,7))
    np.savetxt(out/f'{k}.csv',np.column_stack(cols),delimiter=',',fmt='%.9g',header=head.replace(' ',','),comments='')
def run():
    q=matrix()
    baseline=out.parent/'4a/seating.npz'
    if baseline.exists():
        assert np.array_equal(q[:17392,:13],np.load(baseline)['q4'])
        print('4a inputs match exactly')
    else:print('4a stored sweep unavailable for comparison')
    for key in ('rock','rib'):
        d=dict(np.load(out/f'{key}.npz'))
        assert np.array_equal(d['rows'],q)
        assert max(d['err'])<1.e-6 and max(d['local'])<1
        dump(key,d)
        dump(key+'_independent',dict(np.load(out/f'{key}_independent.npz')))
        valid=d['valid'];P=d['P']
        for band in (q[:,0]<=.1,q[:,0]>.1):
            ok=valid&band
            print(key,sum(ok),'lobe centres out',sum(band&(d['b']>=d['end']).any(1)),'stick',np.mean(abs(d['gam'][ok])<1e-7))
            print('Ma',d['Ma'][ok].max(),'cam xy um',np.linalg.norm(d['x'][ok],axis=1).max()*1000)
            print('cone window',np.min(d['zc'][ok]-d['v'][ok])-.55,np.max(d['zc'][ok]-d['v'][ok])+.55)
            for name in ('v','u','q','th','gam','b','T','P','normal','slip'):
                print(name, np.round([d[name][ok].min(),d[name][ok].max()],4))
            print('sum',P[ok].sum(1).min(),P[ok].sum(1).max())
            for lob in range(4):
                m=ok&(q[:,8]==lob)&(q[:,13]==lob)&(q[:,14]==lob)
                i=np.argmax(m*P.max(1))
                print('lobes',lob,i,np.round(P[i],1),np.round(1000*d['x'][i],1))
            face(d['Ma'][ok].max())
        # Check gauge ranges by independent diameter/station/runout endpoints.
        # 45-degree tool-side entry and conservative bore. Central meridian only.
        B,G,L,R,h=np.array(list(product([8.95,9.075],[9.95,10.05],[17.385,17.615],[.9,1],[.3,.5]))).T
        D,Z,end=groove(B,G,L,R,h)
        for l12 in (3.25,3.55):
            # Projection of pad circle envelope on tool-side tangent at the computed contact centre
            # Extrema of (x-z) on that circle give the minimum clearance to the 45 degree line.
            b=np.deg2rad(d['b'])
            def wave(order,phase):return np.cos(q[:,order,None]*t+q[:,phase,None])*(q[:,order,None]>0)
            bb=q[:,3,None]+.025*wave(14,11);gg=q[:,4,None]+.025*wave(13,10)
            ll=q[:,5,None]+.015*wave(8,9)
            dd,zz,_=groove(bb,gg,ll,q[:,6,None],q[:,7,None])
            X=dd+(q[:,6,None]-r0)*np.cos(b);Y=zz+(q[:,6,None]-r0)*np.sin(b)
            gap=(bb+Y-(ll+2-l12)-X)/np.sqrt(2)-r0
            print('l12',l12,'entry circle lower bound',gap[valid].min(),'floor length',np.min(Z-(L+2-l12+G-B)))
        print('smallest reach after l15',np.min(L+2+1.2-(Z+R*np.sin(end))))
        # Neck check at its root line before the rear fillet. Worst radial slope from pivot swing.
        fe=np.load(out/(key+'_new.npz'))
        print('straight neck radial room before flex',8.95-float(fe['neck'])-17*np.sin(np.max(abs(np.deg2rad(d['th'][valid])))))
        # A reset, unloaded circular lip rotates on the pivot. Include loss at full chord.
        alpha=np.deg2rad(4.35);rr=O[0]+r0
        x=np.sqrt(rr**2-(7.4/2)**2)
        xf=px+(x-px)*np.cos(alpha)+(O[1]-pz)*np.sin(alpha)+r0*(1-np.cos(alpha))
        print('folded lip at edge, radial balance',np.hypot(xf,3.7),8.95-np.hypot(xf,3.7))
        print('head centre pilot margin',8.95-7.8-np.linalg.norm(d['x'][valid],axis=1).max())
        rot=valid&(q[:,1]>0)
        dx=1000*np.linalg.norm(d['x'][rot],axis=1).max()
        print('rod g mm, lateral N',.31286*dx/50,.542*dx)
        # Include over-centre arcs as a continuation only and report them separately.
        u=(d['end']>90).any(1)
        print('over-centre',u.sum(),'end',d['end'][u].max(),'pull',P[u].sum(1).min(),P[u].sum(1).max())
if __name__=='__main__':run()


