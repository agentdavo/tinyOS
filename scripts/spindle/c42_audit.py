# SPDX-License-Identifier: MIT OR Apache-2.0
"""N, mm, MPa. Design inputs and service assumptions documented in spindle_4a2.md."""
from c42_solve import *
from scipy.optimize import brentq
def check():
    x,w=np.polynomial.legendre.leggauss(150)
    R=15.8+(x+1)*1.925;w=w*R
    def geom(a):
        T=np.arccos(np.clip(-a/R,-1,1))
        A=2*w@T;B=2*w@(R*np.sin(T));C=w@(R**2*(T+np.sin(T)*np.cos(T)))
        return (C+a*B)/(B+a*A),A/(2*np.pi*w.sum())
    e=geom(brentq(lambda a:geom(a)[1]-.90,0,19.65))[0]
    print('e90',e)
    for name in ['fine','tight']:
        d=dict(np.load(out/(name+'.npz')))
        rows=d['rows'];P=d['P'].sum(1);M=d['Ma']
        for mu in [.1,.14]:
            b=((rows[:,0]>.1)==(mu>.1))&(rows[:,2]>=.95)
            print(name,mu,b.sum())
            print('pull/10% pull',min(P[b]),min(P[(rows[:,2]==.90)&((rows[:,0]>.1)==(mu>.1))]))
            print('P T N pin normal min/max',[(d[k][b].min(),d[k][b].max()) for k in ('P','T','N','pin','normal')])
            print('q u v th',[(d[k][b].min(),d[k][b].max()) for k in ('q','u','v','th')])
            print('float',np.linalg.norm(d['x'][b],axis=1).max(),'pusher toe axial conservative',np.min(1.08+d['q'][b]-d['v'][b]+3.6*np.deg2rad(d['th'][b])))
            for speed in [0,1]:
                ok=b&(rows[:,1]==speed)
                cap=np.min(((P[ok]-4000)*e-M[ok]))
                print('speed',speed,'cap Nm',cap*.001,'70 force',cap/70)
                for l in [50,60,70]:
                    g=np.max((1000*l+M[ok])/(P[ok]-4000))
                    print(l,g,geom(brentq(lambda a:geom(a)[0]-g,-19.64,200))[1])
            for j in [19301,20743,18554]:
                if mu==.1:print('case',j,d['P'][j].round(2),d['b'][j].round(2),d['normal'][j].round(2),d['x'][j]*1000)
        for mu in [.06,.08,.10,.14]:
            # standstill, identical friction per interface, full life
            i=(rows[:,0]==mu)&(rows[:,2]==1)&(rows[:,1]==0)&(np.arange(len(rows))<22192)
            reverse=np.tan(np.arctan(mu)-a)
            start=2300-270*d['v'][i,0]+reverse*d['F'][i,:,0].sum(1)
            ramp=(4.1-1.16*np.tan(a)-2.385)/1.42
            slope=(ramp+mu)/(1-mu*ramp)
            # moment arm about the heel pin, pin friction applied against outward swing
            arm=21.5-8*slope-1.9*mu*np.hypot(1,slope)
            close=6*slope*(12*8.6+1.9*mu*12)/arm
            print('release',mu,'breakaway',start.max(),'return arm mm',arm,'closing draw needed',close)
    fe=mesh(14.5,.83,.52)
    A=np.pi*1.3**2;length=210000*A/6500;span=length/5
    load=7.85e-9*A*px*(15000*np.pi/30)**2
    I=np.pi*1.3**4/4
    print('tie',length,span,load,load*span**2/8*1.3/I,5*load*span**4/384/210000/I,'buckling',np.pi**2*210000*I/span**2)
    print('pin',2395/(2*np.pi*1.9**2),2395*7.74/4/(np.pi*3.8**3/32))
    print('raw contact width and gross metrics')
    from c42_contact import width
    print(width(d['fx']).min(),width(d['fx']).max())
    print('max solution errors',max(d['err']),max(d['local']))
    print('end>90',sum((rows[:,2]>=.95)&(d['end']>90).any(1)))
if __name__=='__main__':check()

