# SPDX-License-Identifier: MIT OR Apache-2.0
"""Rebuild the PSC40 gripper study only. Dependencies as for phase 4a."""
from pathlib import Path
import subprocess,os,sys
here=Path(__file__).resolve().parent
out=here.parents[1]/'build/spindle/4a2'
def run():
    out.mkdir(parents=True,exist_ok=True)
    def job(name,log,code=None):
        print(log,flush=True)
        args=['-c',code] if code else ['c42_'+name+'.py']
        with (out/log).open('w',encoding='utf8') as file:
            subprocess.run([sys.executable,'-B','-u',*args],stdout=file,cwd=here,check=True,
                     env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUTF8='1'))
    job('fe','stations_mesh.txt')
    job('fe','mesh.txt','from c42_fe import model; model(14.5,.76); model(14.5,.52); model(13.5,.94); model(14.5,.94); model(15.5,.94)')
    job('search','search.txt')
    job('full','finalists.csv')
    job('full','detail.csv',"""from c42_full import evaluate
for h,e,n in ((.52,10,'fine'),(.52,5,'tight'),(.76,10,'coarse')):
    evaluate(14.5,.83,6.5,11700,2300,h,e,n)""")
    for name in ['stress','contact','refine','witness','patchfe','float','audit','path','cad','export','figure']:
        job(name,{'patchfe':'patchfe.csv','cad':'clash.txt'}.get(name,name+'.txt'))
    print('Study complete. Hold. Inspect contact, stress and release evidence before further work.')
if __name__=='__main__':run()

