#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare equal masses rigidly mounted or suspended. Reuse the saved FE modes."""
import csv
import json
from pathlib import Path
import numpy as np

out = Path(__file__).resolve().parents[1]/'build'/'head_clearance'
result = json.loads((out/'spectrum_42.json').read_text(encoding='utf8'))
seat = 'ram, behind the spindle'
amount, own, cross = result['touch'][seat]
natural, damping = np.array([m[:2] for m in result['modes']]).T
hz = np.arange(0, .8*natural[-1], .05)
w, wn = 2*np.pi*hz, 2*np.pi*natural
swing = 1/(wn[:,None]**2 - w**2 + 2j*(damping*wn)[:,None]*w)
with (out/'damper.csv').open('w',newline='',encoding='utf8') as file:
    rows = csv.writer(file)
    rows.writerow(['axis','kg','no_mass_N_um','fixed_N_um','tuned_N_um','tuning_Hz','damping_ratio','spring_N_mm','viscous_Ns_mm'])
    for i,a in enumerate('xy'):
        p,t = np.array(amount)[:,i],np.array(result['participation'])[:,i]
        def transfer(products,dc):
            return dc + products @ (swing-1/wn[:,None]**2)
        tt = transfer(t*t,1/(result['stiffness'][a]*1000))
        pp = transfer(p*p,own[i])
        tp = transfer(t*p,cross[i])
        free=1/np.abs(tt).max()/1000
        for kg in (2,4,6,8,10):
            m=kg/1000
            inertia=m*w**2
            def minimum(load):
                return float(1/np.abs(tt + tp**2 * load/(1-load*pp)).max()/1000)
            fixed=minimum(inertia)
            best=(0.,)
            for f in np.geomspace(40,220,60):
                for z in (.05,.08,.12,.17,.24,.33,.45):
                    k,c=m*(2*np.pi*f)**2,2*z*m*2*np.pi*f
                    joint=k+1j*c*w
                    best=max(best,(minimum(inertia*joint/(joint-inertia)),f,z,k,c))
            row=[a,kg,*np.round([free,fixed,*best],5)]
            rows.writerow(row)
            print(*row,flush=True)
