# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC40 calculation only. Serial runner to avoid storing several mesh factors at once."""
import os,sys,subprocess,json
from pathlib import Path
here=Path(__file__).resolve().parent
out=here.parents[1]/'build'/'spindle'/'4a6'
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
def execute(script,*args):
    subprocess.run([sys.executable,'-B','-u',str(here/(script+'.py')),*args],check=True,cwd=here)
if __name__=='__main__':
    execute('c46_plan')
    for key,h,count in [('mid','.085',2),('fine','.065',1),('coarse','.13',1)]:
        (out/f'{key}_{count}.json').write_text(json.dumps('exit'))
        execute('c46_worker',key,'.52',h)
    for script in ('c46_audit','c46_compare','c46_grind','c46_wave','c46_form','c46_profile','c46_flags','c46_plot'):
        execute(script)
    import csv
    with (out/'holders.csv').open() as file:
        rows=list(csv.DictReader(file))
    assert len(rows)==len(set((r['case'],r['spread']) for r in rows))==145
    print('All 145 previous flags accounted for.')

