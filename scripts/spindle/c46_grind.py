# SPDX-License-Identifier: MIT OR Apache-2.0
"""Numerical path/access screen for one lip machined loose. No CAD or NC output."""
from c46_profile import *
from scipy.spatial import cKDTree
from c44_contact import jx,jz,width,top
def metrics():
    v=np.linspace(0,1,10001)
    u=k*v*v
    x=np.maximum(v-v0,0);t=np.minimum(1,x/ramp)
    R1=2*b*k*v*u/(1-u)
    R2=2*b*k*u*(3-u)/(1-u)**2
    D1=np.where(v<=v0,R1,s0+h0*x+(h1-h0)*(x-ramp*(t-t**3+.5*t**4)))
    D2=np.where(v<=v0,R2,h0+(h1-h0)*t*t*(3-2*t))
    print('z0,s0,h0,h1,change range',z0,s0,h0,h1,change(v).min(),change(v).max())
    assert change(v).min()>-2e-7 and abs(removal(1)-B)<1e-10 and min(D1)>=0
    rows=[]
    for g in np.linspace(0,90,361):
        W=width(jx+.83*np.cos(np.radians(g)))/2
        A=prior.crown(p,g,1.)-B
        def measure(d,h):
            slope=(2*A*v+d)/(1000*W)
            r=(1+slope**2)**1.5*1000*W**2/(h+2*A)
            return r.min(),np.degrees(np.arctan(slope[-1]))
        rows.append([g,W,A,*measure(R1,R2),*measure(D1,D2)])
    r=np.array(rows)
    np.savetxt(out/'curvature.csv',r,delimiter=',',header='deg,half_mm,A_um,old_min_mm,old_end_deg,new_min_mm,new_end_deg',comments='')
    print(r.min(0),r.max(0))
def X(g,v):
    a=np.deg2rad(g)
    rb=jx+.83*np.cos(a)
    az=np.arcsin(v*.5*width(rb)/rb)
    d=.83-relief(p,g,v)
    r=jx+d*np.cos(a)
    return np.stack([r*np.cos(az),r*np.sin(az),jz+d*np.sin(a)],axis=-1)
def unit(u):return u/np.linalg.norm(u,axis=-1,keepdims=True)
def access():
    # Smoothly continue the relief into the two run-outs for this geometric calculation.
    g,v=np.meshgrid(np.linspace(-18,np.degrees(top),465),np.linspace(-1,1,1001))
    cloud=X(g,v).reshape(-1,3)
    # Move the rear blend inwards along its normal by the same relief at tangency,
    # then fade to zero with zero slope and curvature over the first 65 degrees.
    zc=jz+np.sqrt(1.65**2-(8.98-jx)**2)
    d,vv=np.meshgrid(np.linspace(0,np.degrees(top),241),np.linspace(-1,1,801))
    phi=top-np.radians(d)
    x=np.minimum(d/65,1)
    rb=8.98-.82*np.cos(phi)
    D=relief(p,np.full_like(vv,np.degrees(top)),vv)*(1-x**3*(10-15*x+6*x*x))
    az=np.arcsin(vv*.5*width(rb)/rb)
    r=8.98-(.82+D)*np.cos(phi)
    arc=np.stack([r*np.cos(az),r*np.sin(az),zc-(.82+D)*np.sin(phi)],axis=-1)
    tree=cKDTree(np.vstack([cloud,arc.reshape(-1,3)]))
    g,v=np.meshgrid(np.linspace(0,90,181),np.unique(np.r_[np.linspace(0,1,101),np.linspace(.96,1,41)]))
    g=g.ravel();v=v.ravel()
    x=X(g,v)
    t=unit(X(g+.0001,v)-X(g-.0001,v))
    du=X(g,v+.000001)-X(g,v-.000001)
    n=unit(np.cross(du,t))
    assert np.min(n[:,0]*np.cos(np.radians(g))+n[:,2]*np.sin(np.radians(g)))>.75
    R=.5
    c=x+R*n
    # Normal offset regularity. Curvature sign chosen positive for concavity.
    h=.002;w=.00002
    u=(X(g+h,v)-X(g-h,v))/(2*h);y=du/.000002
    def dot(a,b):return np.sum(a*b,axis=1)
    e=dot(u,u);f=dot(u,y);l=dot(y,y)
    E=dot(n,(X(g+h,v)+X(g-h,v)-2*x)/h**2)
    L=dot(n,(X(g,v+w)+X(g,v-w)-2*x)/w**2)
    F=dot(n,(X(g+h,v+w)+X(g-h,v-w)-X(g-h,v+w)-X(g+h,v-w))/(4*h*w))
    K=(E*L-F*F)/(e*l-f*f);H=(e*L+l*E-2*f*F)/(2*(e*l-f*f))
    root=np.sqrt(np.maximum(H*H-K,0))
    print('principal extremes',min(H-root),max(H+root),'offset ratio',min(1-R*(H+root)))
    # Minimum sampled gap. Point set includes both sides of lip. No smoothing of overcuts.
    gap=tree.query(c,distance_upper_bound=R+.001)[0]-R
    print('min gap um',gap.min()*1000,'at',g[gap.argmin()],v[gap.argmin()])
    # Tilt toward the toe. Check a conservative axisymmetric envelope of the adjacent neck and body.
    a=np.deg2rad(48)
    axis=np.cos(a)*n-np.sin(a)*t
    print('min outward radial axis',min(dot(axis[:,:2],unit(x[:,:2]))))
    # Beyond top, continuations to the neck are behind the tangent fillet. Include shoulder.
    zc=jz+np.sqrt(1.65**2-(8.98-jx)**2)
    def line(r1,z1,r2,z2):return np.linspace([r1,z1],[r2,z2],601)
    ring=cKDTree(np.vstack([line(8.16,zc,8.16,23.55),line(8.16,23.55,11.1,23.55),
             line(11.1,23.55,11.1,33.8),line(11.1,33.8,14.65,33.8)]))
    def body(q):return ring.query(np.column_stack([np.hypot(q[:,0],q[:,1]),q[:,2]]))[0]
    print('adjacent blank at head mm',min(body(c))-R)
    # Shank/neck enveloped by overlapping spheres. Sample contact stations at coarser spacing.
    sel=np.where((np.abs(g-np.rint(g))<1e-6))[0][::3]
    for z1,z2,r,step in [(.25,1,.50,.05),(1,7.5,.50,.25),(7.5,44,1.50,.5)]:
        least=100
        for s in np.arange(z1,z2+.001,step):
            q=c[sel]+s*axis[sel]
            least=min(least,ring.query(np.column_stack([np.hypot(q[:,0],q[:,1]),q[:,2]]),distance_upper_bound=r+.2)[0].clip(max=r+.2).min(),tree.query(q,distance_upper_bound=r+.2)[0].clip(max=r+.2).min())
            if min(np.hypot(q[:,0],q[:,1]))>14.65+r+step:break
        print('axis stations',z1,z2,'sampled margin',least-r,'including axial sampling',least-np.hypot(r,.5*step))
    np.savetxt(out/'access.csv',np.column_stack([g,v,H-root,H+root,gap,body(c)-R]),delimiter=',',
        header='angle,v,kmin,kmax,lip_gap_mm,neck_gap_mm',comments='',fmt='%.9g')
if __name__=='__main__':metrics();access()




