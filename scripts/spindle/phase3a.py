# SPDX-License-Identifier: MIT OR Apache-2.0
"""One private workstation build. Overwrite only step 3a's own review outputs."""
from pathlib import Path
import subprocess
import os
import sys
import csv
import hashlib
import concurrent.futures as cf
root=Path(__file__).resolve().parent
out=root.parents[1]/'build/spindle/3a'
def job(name):
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    q=subprocess.run([sys.executable,'-B','-u',*name.split()],cwd=root,env=env,
                     stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    result=q.stdout.decode(errors='replace')
    print(name,result,sep='\n',flush=True)
    q.check_returncode()
    return result

def run():
    if '--inputs' in sys.argv:
        import front_data as f
        for name,row in f.d.TABLE.items():
            if name.startswith('3a'):print(name,*row,sep=' | ')
        print('PSC functional parameters from owner in psc_profile.py, provenance separate from drawing interpretation')
        return
    out.mkdir(parents=True,exist_ok=True)
    for command in ('psc_verify.py','psc_pressure.py','psc_float.py','psc_clearance.py','front_fem.py','front_load.py','front_review.py','front_solid.py','front_speed.py'):
        job(command)
    with cf.ThreadPoolExecutor(max_workers=3) as workers:
        list(workers.map(job,['front_check.py check','front_step.py','front_views.py',
                              'front_check.py motion access','front_teeth.py']))
    job("front_access.py")
    job("psc_reference.py")
    with (out/'readback.csv').open() as file:
        rows=list(csv.DictReader(file))
    assert all(r['passed']=='True' for r in rows)
    assert {str(s.relative_to(out).as_posix()) for s in out.rglob('*.step')}=={r['STEP'] for r in rows}
    print(len(rows),'STEP files verified. Engineering qualification is open.')
if __name__=='__main__':run()
