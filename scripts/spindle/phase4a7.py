# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC40 4a.7 calculation only. Serial reproduction from 4a.6 and older results."""
import sys,os,subprocess,json,math
from pathlib import Path
here=Path(__file__).resolve().parent
out=here.parents[1]/'build'/'spindle'/'4a7'
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
params=[1.1,.1,31.2,6.1,-.1,-.7]
crest=31.7045454545
def execute(script,*args):
    subprocess.run([sys.executable,'-B','-u',str(here/(script+'.py')),*args],check=True,cwd=here)
def task(tag,i,h=None,ref='smooth',leader=None):
    src='ref' if ref=='ref' else f'{ref}/{leader or i}_10_44_120.npz'
    return [tag,params+[0 if h is None else .1,h or 0],i,10,44,120,src,False]
def plan():
    out.mkdir(exist_ok=True,parents=True)
    (out/'selected.txt').write_text('\n'.join(map(str,params+[0,0])))
    pair=[22572,18554]
    jobs=[[task('smooth',i,None,'ref') for i in pair]+[task('crest0',i,crest) for i in pair],
          [task('crest'+str(k),i,crest+k*(.30/.83*180/math.pi)/4) for k in [1,2,3] for i in pair],
          [task('guard',21210,0,'ref'),task('guard21216',21216,2.58866474,'guard',21210),
           task('guard21407',21407,.86288825,'guard',21210),task('guard20743',20743,2.58866474,'ref')]]
    for k,job in enumerate(jobs):(out/f'mid{k}.json').write_text(json.dumps(job))
def run():
    plan()
    for f in ('c47','c47_grind','c47_phase'):execute(f)
    tags=['nominal','wave31.7045454545','wave39.8863636364']
    execute('c47_population',*tags)
    execute('c47_flags',*tags)
    from c46_worker import detail
    import c47_direct,c47_peak,c47_remaining
    full=detail.direct.Full(.52,.085)
    for k in range(5):
        if k==3:c47_peak.queue()
        if k==4:c47_remaining.queue()
        for job in json.loads((out/f'mid{k}.json').read_text()):c47_direct.run(full,*job)
    execute('c47_check')
    execute('c47_plot')
if __name__=='__main__':run()
