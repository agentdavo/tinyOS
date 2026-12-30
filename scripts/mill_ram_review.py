# SPDX-License-Identifier: MIT OR Apache-2.0
"""Verify candidate ram weldments and export per-plate review geometry."""
from itertools import combinations
from pathlib import Path
import json
from netgen.occ import OCCGeometry
import mill_structure as ms
import mill_plates as p
import mill_joints as joints


def review(t):
    d = dict(ms.R20T, ram=t, ram_head=12.)
    target = Path(__file__).resolve().parents[1]/"build"/("review_ram_"+str(t))
    target.mkdir(parents=True,exist_ok=True)
    body = p.Shop()
    p.ram(body,d)
    weld = p.welded([q for q in body.pieces if q.kind=="plate"],"ram")
    assert len(weld.solids)==1
    assert (weld*p.rod("z",(0,0),p.CARTRIDGE-.01,166,465)).mass < .001
    assert (weld*p.box(-49,-63,465,49,29,978)).mass < .001
    assert (weld*ms.spindle_envelope()).mass < .001
    weld.WriteStep(str(target/"weldment.step"))
    assert len(OCCGeometry(str(target/"weldment.step")).shape.solids)==1
    laser = p.Shop(joints=True)
    p.ram(laser,d)
    parts=[q for q in laser.pieces if q.kind=="plate"]
    joints.join(parts,p.seats(d),locating=True)
    for a,b in combinations(parts,2):
        assert (a.solid*b.solid).mass < 1e-4, (a.name,b.name)
    lines=[dict(name=a.name,t=a.t,flat=a.flat,slots=a.slots,holes=a.holes,folds=[],mark=None,
                id=f"R{i:02d}",part="ram",note=a.note) for i,a in enumerate(parts,1)]
    (target/"patterns.json").write_text(json.dumps(lines,indent=2), encoding="utf8")
    print(t,len(lines),weld.mass*p.STEEL,"kg",sum(len(q.slots) for q in parts),"slots")


if __name__=="__main__":
    for size in (12,15,16):
        review(size)
