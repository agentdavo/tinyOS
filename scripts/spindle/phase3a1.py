# SPDX-License-Identifier: MIT OR Apache-2.0
"""Rebuild only the front correction. Launch from any directory with Python -B."""
import subprocess as sp
from pathlib import Path
import os,sys
src=Path(__file__).resolve().parent
out=src.parents[1]/'build/spindle/3a1'
out.mkdir(exist_ok=True,parents=True)
def run():
    jobs=[['c31_fe.py'],['-c','from c31_fe import model; model(0,.42); model(1,.42)'],
          ['c31_share.py'],['c31_peak.py'],['c31_stress.py'],['c31_fit.py'],['c31_lock.py'],
          ['c31_grind.py'],['c31_hardware.py'],['c31_rig.py'],['c31_review.py'],['c31_sheet.py']]
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
    with (out/'review.log').open('w',encoding='utf8') as log:
        for cmd in jobs:
            print(*cmd,flush=True)
            result=sp.run([sys.executable,'-B','-u',*cmd],cwd=src,env=env,stdout=sp.PIPE,stderr=sp.STDOUT)
            print(*cmd,file=log);log.write(result.stdout.decode(errors='replace'));log.flush()
            result.check_returncode()
    sp.run(['pdftoppm','-scale-to','950','-png',str(out/'C3_bench.pdf'),str(out/'sheet')],check=True)
    (out/'influence.npz').unlink(missing_ok=True)
    print('Computed review. Qualification remains open.')
if __name__=='__main__':run()
