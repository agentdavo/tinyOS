# SPDX-License-Identifier: MIT OR Apache-2.0
"""Rebuild only the phase 4a.3 numerical study. Read the existing 4a.2 seating arrays."""
from pathlib import Path
import os,subprocess,sys
here=Path(__file__).resolve().parent
out=here.parents[1]/'build/spindle/4a3'
def job(label,code):
    print(label,flush=True)
    with (out/(label+'.txt')).open('w',encoding='utf8') as f:
        subprocess.run([sys.executable,'-B','-u','-c',code],cwd=here,stdout=f,check=True,
            env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUTF8='1'))
if __name__=='__main__':
    out.mkdir(parents=True,exist_ok=True)
    job('original','from c43_run import original;original()')
    job('basis','from c43_fe import reduce;reduce(.76,9,24);reduce(.52,13,34)')
    job('initial','''from c43_control import *
run(coarse,32,88)
run(coarse,44,120,ids=(19301,20743,18554))
run(coarse,32,88,own=5)
run(coarse,32,88,ids=(18554,15780,21606))
controls(coarse,32,88)
run(fine,32,88)
controls(fine,32,88)''')
    job('solve_coarse','''from c43_direct import *
model=Full(.76)
for i in (19301,20743):direct(model,coarse,32,88,i)''')
    job('solve_fine','''from c43_direct import *
model=Full(.52)
for n,m in [(32,88),(44,120)]:
    for i in (19301,20743):direct(model,coarse,n,m,i)
for i in (19301,20743):direct(model,coarse,32,88,i,5)
for i in (18554,15780,21606):direct(model,coarse,32,88,i)''')
    job('solve_local','''from c43_direct import *
model=Full(.52,.085)
for i in (19301,20743,18554):direct(model,coarse,44,120,i)
for i in (18554,15780):direct(model,coarse,32,88,i)''')
    job('audit','from c43_check import check;check()')
    job('figure','from c43_plot import plot;plot()')
    print('Numerical study only. Inspect checks.csv and the edge loads.')

