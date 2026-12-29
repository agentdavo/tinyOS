# SPDX-License-Identifier: MIT OR Apache-2.0
"""Re-use the previous active set as a start only. Every accepted field has full volume feedback."""
from c46_solve import solve
from c46_audit import inspect
from c47 import *
import csv,json
def run(full,tag,params,i,own=10,n=44,m=120,start='ref',stress=False):
    folder=out/tag
    folder.mkdir(exist_ok=True,parents=True)
    if start=='ref':
        ref=next((orig.old/'refined').glob(f'direct_{i}_*.npz'))
    elif start=='pilot':
        ref=orig.out/'mid'/'22572_10_30_72.npz'
    elif start=='lobe':
        ref=orig.out/'lobes'/f'{i}_{own}_30_72.npz'
    else:ref=out/start
    bind(params)
    a=folder/'profile.txt'
    if a.exists():assert np.allclose(params,np.loadtxt(a),atol=1e-12,rtol=0)
    else:np.savetxt(a,params)
    path=solve(full,folder,i,own,n,m,ref,stress)
    row=inspect(path)
    print(tag,i,row['peak'],row['gamma'],row['edge_N'],row['open_um'],flush=True)
    with path.with_suffix('.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(row))
        w.writeheader();w.writerow(row)
def collect():
    rows=[]
    for path in sorted(out.glob('*/*_*_*_*.csv')):
        if not path.with_suffix('.npz').exists():continue
        row=next(csv.DictReader(path.open()))
        p=np.loadtxt(path.parent/'profile.txt')
        rows.append(dict(**row,amplitude=p[-2],crest=p[-1]))
    with (out/'direct.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader();w.writerows(rows)
if __name__=='__main__':collect()
