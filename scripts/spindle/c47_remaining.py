# SPDX-License-Identifier: MIT OR Apache-2.0
"""Issue one fresh 3D solve per surviving pressure/edge flag on the bounded operating replay."""
from c47 import *
import json
def queue():
    todo=[]
    h=39.8863636364
    params=np.loadtxt(out/'selected.txt')
    params[-2:]=.10,h
    for own in (10,5):
        a=np.loadtxt(out/f'wave{h}'/f'flags{own}.csv',delimiter=',',skiprows=1)
        ids=a[(a[:,8]>2770)|(a[:,9:12].max(1)>0)]
        for r in sorted(ids,key=lambda r:-r[8]):
            i=int(r[0])
            src='guard/21210_10_44_120.npz'
            if own==5 and any(t[2]==i for t in todo):
                src=f'shift/{i}_10_30_72.npz'
            todo.append(['shift',params.tolist(),i,own,30,72,src,False])
    for i in (10,5):
        todo.append(['focus',params.tolist(),21218,i,44,120,'guard/21210_10_44_120.npz',False])
    print('direct repeats',len(todo),flush=True)
    f=out/'mid4.json'
    if not f.exists():
        temp=f.with_suffix('.tmp')
        temp.write_text(json.dumps(todo))
        temp.replace(f)
if __name__=='__main__':queue()
