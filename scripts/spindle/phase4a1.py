# SPDX-License-Identifier: MIT OR Apache-2.0
"""Gripper calculation only. Results under build/spindle/4a1, no CAD."""
from pathlib import Path
import os,subprocess,sys
here=Path(__file__).resolve().parent
out=here.parents[1]/'build/spindle/4a1'
def run():
    out.mkdir(exist_ok=True,parents=True)
    for job in ('section','matrix','stress','service','contact','move','audit','plot'):
        print(job,flush=True)
        with (out/(job+'.txt')).open('w',encoding='utf8') as f:
            subprocess.run([sys.executable,'-B','-u','c41_'+job+'.py'],cwd=here,stdout=f,check=True,
                env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUTF8='1'))
    print('Calculation complete. Both candidates fail. HOLD.')
if __name__=='__main__':run()
