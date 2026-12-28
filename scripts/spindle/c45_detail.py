# SPDX-License-Identifier: MIT OR Apache-2.0
"""Direct volume re-equilibration on the unchanged 4a.3 structural domain."""
from c45 import out,select,np,targets
# The structural domain needs only the legacy material register, spindle speed,
# path and the unused 3a pivot defaults at import. Avoid importing the historical
# tool changer study, which reads the live, unrelated simulator pocket list.
import sys
from types import SimpleNamespace
import inputs
def import_solver():
    key='front_data'
    previous=sys.modules.get(key)
    sys.modules[key]=SimpleNamespace(d=inputs,b=SimpleNamespace(root=out.parents[2]),
                                    rpm=15000,px=8.5,pz=28.)
    try:
        import c44_detail
        return c44_detail
    finally:
        if previous is None:del sys.modules[key]
        else:sys.modules[key]=previous
detail=import_solver()
import time
def solve(label,ids,n=36,m=88,local=None,wait=False):
    model=detail.direct.Full(.52,local)
    detail.out=out
    file=out/(label+'.txt')
    if wait:
        start=time.monotonic()
        while not file.exists() and time.monotonic()-start<600:time.sleep(1)
    p=select(np.loadtxt(file))
    detail.detail(label,p,model,ids,n,m)
if __name__=='__main__':solve('primary',targets)
