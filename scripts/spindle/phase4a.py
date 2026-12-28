# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC 40 only. Run each analysis in isolation. Status of calculations in spindle_4a.md."""
from pathlib import Path
import subprocess,os,sys
here=Path(__file__).resolve().parent
out=here.parents[1]/'build/spindle/4a'
jobs={'fe':'fe','test':'load','stress':'stress','review':'review','radius':'radius','blend':'blend','flank':'flank','rod':'rod',
      'motion':'motion','check':'pairs','export':'export','lock':'lock','support':'rows'}
def run():
    out.mkdir(parents=True,exist_ok=True)
    for module,name in jobs.items():
        print(module,flush=True)
        with (out/(name+'.txt')).open('w',encoding='utf8') as f:
            subprocess.run([sys.executable,'-B','-u','c4_'+module+'.py'],cwd=here,stdout=f,
               check=True,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONUTF8='1'))
    import csv
    with (out/'readback.csv').open() as f:
        records=list(csv.DictReader(f))
    assert len(records)==5 and all(q['passed']=='True' for q in records)
    print('Study complete. HOLD for groove edge, stress, life and support qualification.')
if __name__=='__main__':run()




