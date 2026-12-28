# SPDX-License-Identifier: MIT OR Apache-2.0
from c42_solve import *
def run():
    for end in [78,85.5,93]:
        z=np.linspace(14.5,end,10000)
        r=np.interp(z,[14.5,15.66,17.08,37.,42],[4.1,4.1-1.16*np.tan(a),2.385,2.385,4.2])
        print('fixed at z, rod N/mm',end,1/np.trapezoid((z-14.5)**2/(210000*np.pi/4*(r**4-1.05**4)),z))
    q,f=cases()
    fe=mesh(14.5,.83,.52)
    params=dict(pack=11700,draw=2300,stiff=6500,rod=253.)
    d=batch(q,f,fe,14.5,**params)
    for v in [(q[:,0]<=.1),(q[:,0]>.1)]:
        print('low pull N, max lateral mm, N max, max err',d['P'][v].sum(1).min(),np.linalg.norm(d['x'][v],axis=1).max(),d['normal'][v].max(),max(d['err'][v]))
    z=q[22192::9].copy();z[:,1]=1
    def xy(u):
        return solve(z,fe,14.5,bias=u,frictions=f[22192::9].T[:,:,None],**params)['x']
    J=np.stack([(xy(u)-xy(-u))/2 for u in np.eye(2)],2)
    K=np.linalg.inv(J)/1000
    eig=np.linalg.eigvalsh((K+K.transpose(0,2,1))/2)
    print('perturbed',len(z),eig.min(),eig.max())
if __name__=='__main__':run()
