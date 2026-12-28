# SPDX-License-Identifier: MIT OR Apache-2.0
"""Numerical solves on the existing one-piece jaw specimen. Cache one factorization."""
from c45_detail import detail
from c45 import out as old, np
import time,json,sys
out=old.parent/'4a6'
out.mkdir(exist_ok=True,parents=True)
def worker(key,h,lip):
    start=time.monotonic()
    model=detail.direct.Full(h,lip)
    print(key,model.mesh.ne,model.V.ndof,time.monotonic()-start,flush=True)
    for seq in range(100):
        ticket=out/f'{key}_{seq}.json'
        begin=time.monotonic()
        while not ticket.exists():
            if time.monotonic()-begin>1200:return
            time.sleep(1)
        task=json.loads(ticket.read_text())
        if task=='exit':return
        from c46_solve import run
        run(model,**task)
        (out/f'{key}_{seq}.done').write_text(str(time.monotonic()-start))
if __name__=='__main__':worker(sys.argv[1],float(sys.argv[2]),float(sys.argv[3]))

