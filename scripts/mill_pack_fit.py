# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC40 support stack envelopes. Axial dimensions from the gauge face.
The socket, drawbar, tooth lock and oil passages are excluded from this check.
"""
from itertools import combinations
import json
from pathlib import Path
from netgen.occ import Compound
import mill_plates as p
import mill_spindle as old

WEB=Path(__file__).resolve().parents[1]/"machines"


def stack():
    data=json.loads((WEB/"bearing_study.json").read_text())["spread"]
    rows=data["rows"]
    assert data["front"]=="ACE-B" and data["rear"]=="CE-B"
    parts=p.Shop()
    z=old.FACE
    def add(name,bore,od,start,end,note,kind="turned"):
        parts.turned("spindle",name,"z",(0,0),od/2,z+start,z+end,bore/2,note)
        parts.pieces[-1].kind=kind
    def tube(a,b,od,di):
        return p.rod("z",(0,0),od/2,z+a,z+b)-p.rod("z",(0,0),di/2,z+a-1,z+b+1)
    # Same stepped, hollow section as c4_lock.shaft, including the groove.
    shaft=tube(0,24,46,28)
    for args in [(24,30.1,76,32),(30.1,48.4,66,32),(48.4,106.4,60,32),
                 (106.4,116.4,56,32),(116.4,119,44,32),(119,122,44,34),
                 (122,278,44,32),(278,286,42,28.5),(286,336,40,28.5)]:
        shaft+=tube(*args)
    parts.pieces.append(p.Piece("spindle","PSC40 shaft envelope","turned",336,shaft,
        [(0,0),(76,0),(76,76),(0,76)],stock="Bearing layout only",
        note="Beam equivalent bore. Socket, locking teeth, drawbar and oilways omitted."))
    add("Nose housing envelope",77,100,24,30,"Reserve for face lock. Verify actuation separately.")
    add("Nose housing lip",77,115,30,36,"Retained 115 mm clearance diameter. No clamp parts shown.")
    for i,c in enumerate(rows):
        front=i<4
        di,od,w=(60,85,13) if front else (40,62,12)
        typ="SKF 71912 ACE/HCP4A" if front else "SKF 71908 CE/HCP4A"
        note="Matched QBC, B, 25 degrees, oil-air" if front else "Matched DB, B, 15 degrees, floating outer seat, oil-air"
        add(typ,di,od,c-w/2,c+w/2,note,"bought")
        if i in (3,5):
            continue
        a,b=c+w/2,rows[i+1]-w/2
        assert abs(b-a-(data["gaps"][i] if front else 2))<1e-6
        for label,lo,hi in (("Inner",di,di+7),("Outer",od-7,od)):
            add(label+" bearing spacer",lo,hi,a,b,"Match ground lengths. Confirm cage, shoulder and oil nozzle clearance.")
    add("Front bearing locknut",56,72,106.4,115.4,"Confirm M56 relief, preload and balance.")
    add("Rear bearing sleeve",40,55,312,332,"Retain rear pair and locate encoder. Check axial float hot.")
    add("Encoder ring, 75 mm",55,75,314,324,"Scale envelope only","bought")
    # Retain the rotor envelope and mount. The rear carrier extends 2 mm into
    # the sleeve region. Keep a radial opening for the readhead.
    add("Rear bearing carrier",62,88,282,314,"Envelope. Prove sliding fit and retention.")
    parts.pieces[-1].solid-=p.box(37,-12,z+310,50,12,z+315)
    for item in old.pieces():
        if item.name.startswith("Siemens") or item.name=="Cooling jacket of the motor":
            item.solid=item.solid.Move((0,0,6))
        elif item.name.startswith("Screw M8") or item.name in (
                "Front housing","Motor housing","Flange of the rear housing",
                "Readhead of the encoder","Lantern","Rotary union","Release cylinder","Release piston"):
            pass
        else:
            continue
        parts.pieces.append(item)
    return parts.pieces


def check():
    import mill_structure as ms
    pieces=stack()
    ram=p.Shop()
    p.ram(ram,ms.DESIGN)
    shell=p.welded([q for q in ram.pieces if q.name!="Nose"],"ram")
    nose=next(q.solid for q in ram.pieces if q.name=="Nose")
    for a,b in combinations(pieces,2):
        v=(a.solid*b.solid).mass
        assert v<1e-4,(a.name,b.name,v)
    for q in pieces:
        assert (q.solid*shell).mass<.001 and (q.solid*nose).mass<.001,q.name
    # 2 mm allowance on the rear outer seat versus uniform shaft growth.
    drift=(299-77.4)*11.5e-6*30
    assert drift<2
    print(len(pieces),"envelopes clear. 30 K axial growth screen",drift)
    Compound([q.solid for q in pieces]).WriteStep(str(WEB/"cad"/"spindle_pack.step"))


if __name__=="__main__":
    check()
