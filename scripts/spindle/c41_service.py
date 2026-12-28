# SPDX-License-Identifier: MIT OR Apache-2.0
"""Uncouple friction endpoints in a second, mid-size matrix. Extra assumed life and alignment states."""
from c41_matrix import *
def run():
    for style in ('rock','rib'):
        rows=[];coef=[]
        for mus in product([.06,.10],repeat=5):
            for spin,life,lob,R,h,m in product((0,1),(.95,1.),range(4),(.9,1.),(.3,.5),(7,21)):
                rows.append([mus[0],spin,life,9,10,17.5,R,h,lob,0,0,0,m])
                coef.append(mus[1:])
        q=np.array(rows);fr=np.array(coef)
        d=solve(q,style,frictions=fr.T[:,:,None])
        v=classify(q,d)
        print(style,len(v),sum(v),'failed eq',sum(d['err']>=1.e-6),'peak local',max(d['local']),'off',sum((d['b']>=d['end']).any(1)))
        for value in (-d['P'].sum(1),d['P'].sum(1),d['P'].max(1),d['normal'].max(1)):
            i=np.argmax(np.where(v,value,-np.inf))
            print(i,'metric',round(value[i],3),'params',q[i],fr[i],'P',np.round(d['P'][i],2))
        z=q[::9].copy();z[:,1]=1.
        # Small transverse perturbation includes bending of prestressed central rod.
        J=np.stack([(solve(z,style,bias=u)['x']-solve(z,style,bias=-u)['x'])/2 for u in np.eye(2)],2)
        K=np.linalg.inv(J)/1000
        eig=np.linalg.eigvalsh((K+K.transpose(0,2,1))/2)
        print('perturbed',len(z),eig.min(),eig.max())
        np.savez(out/f'{style}_independent.npz',rows=q,coefficients=fr,valid=v,**d)
if __name__=='__main__':run()
