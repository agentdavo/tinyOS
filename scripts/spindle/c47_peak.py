# SPDX-License-Identifier: MIT OR Apache-2.0
"""Cellwise crest search. Confirm the estimated maximum by another direct equilibrium."""
from c47_phase import *
import json
def queue():
    rows=[];jobs=[]
    p=np.loadtxt(out/'selected.txt')
    for i in (22572,18554):
        tags=[f'crest{k}' for k in range(4)]
        row=envelope(i,tags)
        rows.append(row)
        h=row[2]
        name=f'hot{i}'
        jobs.append([name,[*p[:6],.1,h],i,10,44,120,f'smooth/{i}_10_44_120.npz',False])
        print(i,row,flush=True)
    with (out/'envelope.csv').open('w',newline='') as stream:
        w=csv.writer(stream)
        w.writerow('case peak crest_deg jaw gamma lateral_index max_fit_error_over2400'.split())
        w.writerows(rows)
    f=out/'mid3.json'
    if not f.exists():
        temp=f.with_suffix('.tmp')
        temp.write_text(json.dumps(jobs))
        temp.replace(f)
if __name__=='__main__':queue()
