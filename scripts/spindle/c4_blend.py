# SPDX-License-Identifier: MIT OR Apache-2.0
"""Isolate the blend behind the projected lip, in the minimum land condition."""
from c4_share import *
def run():
    d=np.load(out/'seating.npz')
    q=d['q4']
    best=99
    for batch in np.array_split(np.where(d['valid']&(q[:,7]==.3))[0],48):
        mu,w,life,B,G,L,R,h,lob,phi,psi,bore,mask=q[batch].T[:,:,None]
        def wave(ang):return np.cos(t*lob+ang)*(lob>0)
        B=B+.025*wave(bore);G=G+.025*wave(psi);L=L+.015*wave(phi)
        D,Z,end=groove(B,G,L,R,h)
        E=D+R*np.cos(end);tip=Z+R*np.sin(end)
        b=np.deg2rad(d['b'][batch]);X=D+(R-r)*np.cos(b);Y=Z+(R-r)*np.sin(b)
        fr=.82;alpha=np.arccos((8.16+fr-jx)/(fr+r))
        a=np.linspace(alpha,0,161)
        xx=8.16+fr-jx-fr*np.cos(a);zz=(r+fr)*np.sin(alpha)-fr*np.sin(a)
        theta=np.deg2rad(d['th'][batch])[:,:,None]
        x=X[:,:,None]+xx*np.cos(theta)+zz*np.sin(theta)
        z=Y[:,:,None]-xx*np.sin(theta)+zz*np.cos(theta)
        # Arc, straight run and bore cap. Radial differences, no roughness or elastic shape change.
        g=np.where(z<=tip[:,:,None],D[:,:,None]+np.sqrt(np.maximum(0,R[:,:,None]**2-(z-Z[:,:,None])**2)),
                    np.maximum(B[:,:,None],E[:,:,None]-(z-tip[:,:,None])/np.sqrt(3)))-x
        if g.min()<best:
            best=g.min();i,j,k=np.unravel_index(g.argmin(),g.shape)
            report=(batch[i],j,k,x[i,j,k],z[i,j,k])
    print('min h, meridian radial gap mm, case zero-based jaw point x z',best,report)
if __name__=='__main__':run()
