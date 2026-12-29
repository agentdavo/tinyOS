# SPDX-License-Identifier: MIT OR Apache-2.0
"""Resident factorization of the unchanged 4a jaw. No CAD writes."""
from c46_worker import detail
from c46_solve import out as previous
import json,time,sys
out=previous.parent/'4a7'
out.mkdir(exist_ok=True)
def work(name,local):
    model=detail.direct.Full(.52,local)
    (out/(name+'.ready')).write_text(str(model.mesh.ne))
    for k in range(100):
        ticket=out/f'{name}{k}.json'
        t=time.monotonic()
        while not ticket.exists():
            if time.monotonic()-t>3600:return
            time.sleep(3)
        jobs=json.loads(ticket.read_text())
        if jobs=='exit':return
        from c47_direct import run
        for job in jobs:run(model,*job)
        ticket.with_suffix('.done').write_text(str(time.monotonic()-t))
if __name__=='__main__':work(sys.argv[1],float(sys.argv[2]))
