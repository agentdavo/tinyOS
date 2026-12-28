# SPDX-License-Identifier: MIT OR Apache-2.0
"""Reproduce the calculation only. Requires the saved 4a.2 load and 4a.3 compliance arrays."""
from pathlib import Path
import os,subprocess,sys
here=Path(__file__).resolve().parent
out=here.parents[1]/'build/spindle/4a5'
def job(title,code):
    print(title,flush=True)
    with (out/(title+'.log')).open('w',encoding='utf8') as log:
        subprocess.run([sys.executable,'-B','-u','-c',code],cwd=here,stdout=log,check=True,
            env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUTF8='1'))
if __name__=='__main__':
    out.mkdir(parents=True,exist_ok=True)
    job('screen','from c45_search import search;search()')
    job('local','from c45_local import local;local()')
    job('fit','from c45_fit import fit;fit()')
    for tag,source in [('primary','search3'),('refined','opt2')]:
        params=(out/(source+'.csv')).read_text().splitlines()[1].split(',')[:8]
        (out/(tag+'.txt')).write_text('\n'.join(params)+'\n')
    job('primary',"from c45_detail import *;solve('primary',targets)")
    job('shoulder','from c45_shoulder import shoulder;shoulder()')
    job('matrix','from c45_sweep import matrix,refine;matrix();refine()')
    job('refined',"from c45_detail import *;solve('refined',targets,44,120,.085)")
    job('repeat','from c45_repeat import repeat;repeat()')
    job('confirm','from c45_confirm import confirm;confirm()')
    job('verify','from c45_audit import controls,direct;controls();direct()')
    job('plot','from c45_plot import plot;plot()')
