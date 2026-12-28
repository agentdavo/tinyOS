# SPDX-License-Identifier: MIT OR Apache-2.0
"""Reproduce the calculation study. Uses read-only 4a.2 and 4a.3 solve data."""
from pathlib import Path
import os,subprocess,sys
here=Path(__file__).resolve().parent
out=here.parents[1]/'build/spindle/4a4'
def job(label,code):
    print(label,flush=True)
    with (out/(label+'.log')).open('w',encoding='utf8') as f:
        subprocess.run([sys.executable,'-B','-u','-c',code],cwd=here,stdout=f,check=True,
            env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUTF8='1'))
if __name__=='__main__':
    out.mkdir(parents=True,exist_ok=True)
    job('screen','from c44_search import search;search();from c44_focus import focus;focus()')
    job('trials','from c44_detail import trials;trials()')
    job('fine0',"from c44_detail import *;from c44_population import chosen;detail('fine0',chosen,direct.Full(.52,.085),[20743,18554,19301],44,120)")
    job('pop','from c44_population import population;population()')
    job('summary','from c44_stats import stats;stats(10);stats(5);from c44_check import check;check()')
    job('edges','from c44_edges import edges;edges()')
    job('audit',"from c44_detail import *;from c44_population import chosen;detail('audit',chosen,direct.Full(.52),[22572,21416,6847,21215],36,88)")
    job('guard','from c44_guard import guard;guard()')
    job('wide','from c44_wide import sweep;sweep()')
    job('wideFE','from c44_wide import full;full()')
    job('mixed',"from c44_detail import *;from c44_wide import wide;from c44_population import chosen;model=direct.Full(.52);detail('wide',wide,model,[21210],36,88);detail('audit',chosen,model,[21210],36,88)")
    job('flags','from c44_flags import flags;flags()')
    job('forces','from c44_verify import verify,out;verify(out);verify(out/"wide")')
    job('validation','from c44_balance import check;check();from c44_results import assess,plot;assess();plot()')
    print('Read checks.csv, equilibrium.csv, edges.csv and summary{10,5}.csv.')
