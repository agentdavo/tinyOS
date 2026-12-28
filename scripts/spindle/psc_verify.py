# SPDX-License-Identifier: MIT OR Apache-2.0
"""Fresh Node read and analytic comparison, no changes to simulator or generator."""
from pathlib import Path
from math import pi
import json,subprocess,hashlib
import numpy as np
import psc_profile as iso
root=Path(__file__).resolve().parents[2]
def run():
    js=root/'machines/sim_tools.js'
    print('live JS sha256',hashlib.sha256(js.read_bytes()).hexdigest())
    p,layers=json.loads(subprocess.check_output(['node','-e',"""
const p=require('./machines/sim_tools.js').PSC;
console.log(JSON.stringify([p,[0,1,2.5,18.4,19].map(z=>[z,p.lobes(z,720)])]))
"""],cwd=root))
    assert p['gauge']==iso.gauge==2.5 and p['bore']==2*iso.bore and p['hook']['d']==2*iso.bottom
    assert p['hook']['from']==iso.station+2*iso.gauge_ball and p['hook']['to']==15-iso.entry_width
    assert p['hook']['r']==iso.groove_R and p['hollow']==iso.hollow
    assert (p['dm'],p['e'],p['shank'],p['bolt'],p['edge'])==(22,.7,19,12.3,.3)
    assert (p['hook']['lip'],p['hook']['lead'])==(iso.straight,iso.relief_start)
    assert (p['flange'],p['groove'],p['balls'],p['ball'],p['grooveBottom'])==(32,6,39,5,27.9)
    for z,points in layers:
        pred=np.array([iso.xy(i*pi/360-pi/2,z) for i in range(720)])
        err=np.max(np.linalg.norm(pred-np.array(points),axis=1))
        print('z, max difference mm',z,err)
        assert err<1e-11
    old=(root/'scripts/mill_spindle.py').read_text(encoding='utf8')
    print('phase 6 correction pending', '(z - 2.3)' in old,'diameter correction mm',(2.5-2.3)/20)
if __name__=='__main__':run()
