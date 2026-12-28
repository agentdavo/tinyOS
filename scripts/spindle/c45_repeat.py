# SPDX-License-Identifier: MIT OR Apache-2.0
"""Recheck targets on the previous local grid. Revisit largest remaining tolerance risks."""
from c45_detail import *
def repeat():
    model=detail.direct.Full(.52)
    detail.out=out
    p=select(np.loadtxt(out/'refined.txt'))
    detail.detail('repeat',p,model,[22572,21210],36,88)
    a=np.loadtxt(out/'cases10.csv',delimiter=',',skiprows=1)
    ids=np.flatnonzero((a[:,2]>0)&(a[:,3]<=.1)&(a[:,5]>=.95)&~np.isin(a[:,0],targets))
    # Take the most severe remaining row on each resolution and the nearest open edge.
    ids2=[ids[a[ids,7].argmax()]]
    if (out/'flags10.csv').exists():
        f=np.loadtxt(out/'flags10.csv',delimiter=',',skiprows=1,ndmin=2)
        f=f[~np.isin(f[:,0],targets)]
        ids2.append(int(f[f[:,6].argmax(),0]))
    ids2.append(ids[a[ids,8].argmax()] if a[ids,8].max()>0 else ids[a[ids,11].argmin()])
    ids2=list(dict.fromkeys(ids2))
    np.savetxt(out/'risk.txt',ids2,fmt='%d')
    detail.detail('repeat',p,model,ids2,36,88)
if __name__=='__main__':repeat()
