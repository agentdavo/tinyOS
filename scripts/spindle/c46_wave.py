# SPDX-License-Identifier: MIT OR Apache-2.0
"""Direct check of adverse ripple with six new jaw solutions on the .085 mm volume."""
from c46_worker import detail
from c46_form import error,inspect,write
from c46_solve import *
def trial():
    full=detail.direct.Full(.52,.085)
    base=out/'mid'/'22572_10_44_120.npz'
    a=dict(np.load(base));n,m=44,120
    hot=(.5+np.unravel_index(a['f'].argmax(),a['f'].shape)[1]//m)*90/n
    results=[]
    for nm in (0,20,50,100):
        contact.surface=lambda p,g,v:relief(p,g,v)-nm*1e-6*error('waviness',g,v,hot)
        folder=out/f'ripple{nm}'
        folder.mkdir(exist_ok=True)
        if nm:
            path=solve(full,folder,22572,10,n,m,base)
        else:path=base
        row=inspect(path)
        results.append(dict(nm=nm,centre=hot,**row))
        write('ripple.csv',results)
    bind()
if __name__=='__main__':trial()
