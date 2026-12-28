# SPDX-License-Identifier: MIT OR Apache-2.0
"""Same two ordinary-diameter witnesses on every search candidate."""
from c42_contact import *
def compare():
    q,f=cases()
    grid=np.loadtxt(out/'search.csv',delimiter=',',skiprows=1)
    with open(out/'witness.csv','w') as file:
        print('z,r,draw,pack,k,crown_um,peak19301,side19301,upper20743,lower20743',file=file)
        for z in np.unique(grid[:,0]):
            pars=grid[grid[:,0]==z,1:5]
            ids=np.tile([19301,20743],len(pars))
            r,d,p,k=np.repeat(pars,2,axis=0).T[:,:,None]
            a=solve(q[ids],mesh(z),z,r,p,d,k*1000)
            a['rows']=q[ids]
            for j,param in enumerate(pars):
                for c in (12,20,32):
                    b=patch(a,2*j,0,param[0],c*.001,16)
                    h=patch(a,2*j+1,2,param[0],c*.001,16)
                    print(z,*param,c,b[0],b[4],h[2],h[3],sep=',',file=file)
if __name__=='__main__':compare()
