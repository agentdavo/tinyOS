# SPDX-License-Identifier: MIT OR Apache-2.0
"""Calculation only. Python -B scripts/spindle/phase3a2.py. Reads prior STEP, writes only build/spindle/3a2."""
from pathlib import Path
import csv,os,subprocess,sys
src=Path(__file__).resolve().parent
dst=src.parents[1]/'build/spindle/3a2'
def run():
    dst.mkdir(exist_ok=True,parents=True)
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',PYTHONIOENCODING='utf-8')
    for step in ['fe','rod','share','stress','detail','lock','iso','bench','balance','annex']:
        print(step,flush=True)
        with (dst/(step+'.log')).open('w',encoding='utf-8') as f:
            subprocess.run([sys.executable,'-B','-u','c32_'+step+'.py'],cwd=src,env=env,stdout=f,check=True)
    keys={}
    with (dst/'patterns.csv').open() as f:
        for r in csv.DictReader(f):
            keys.setdefault((r['corner'],r['spread_um'],r['mode']),set()).add(int(r['mask']))
            assert min(float(r['J'+str(i)]) for i in range(1,7))>=0
    assert len(keys)==7*3*9 and all(m==set(range(1,63)) for m in keys.values())
    for name in ['base','fine','small','compound']:
        (dst/name/'influence.npz').unlink()
    print('62 masks in each of',len(keys),'pattern groups. Calculation complete. Design fails.')
if __name__=='__main__':run()
