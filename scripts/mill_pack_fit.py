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
from mill_pack import SELECTED

WEB=Path(__file__).resolve().parents[1]/"machines"


def stack(case=SELECTED):
    data=json.loads((WEB/"bearing_study.json").read_text())[case]
    rows=data["rows"]
    assert data["front"] in ("ACE-B","CE-B") and data["rear"] in ("CE-B","CE-C")
    parts=p.Shop()
    z=old.FACE
    def add(name,bore,od,start,end,note,kind="turned"):
        parts.turned("spindle",name,"z",(0,0),od/2,z+start,z+end,bore/2,note)
        parts.pieces[-1].kind=kind
    def tube(a,b,od,di):
        return p.rod("z",(0,0),od/2,z+a,z+b)-p.rod("z",(0,0),di/2,z+a-1,z+b+1)
    # Same stepped, hollow section as c4_lock.shaft, including the groove.
    shaft=tube(0,24,52,28)
    for args in [(24,30.1,76,32),(30.1,48.4,66,32),(48.4,106.4,60,32),
                 (106.4,116.4,56,32),(116.4,119,44,32),(119,122,44,34),
                 (122,278,44,32),(278,286,42,28.5),(286,336,40,28.5)]:
        shaft+=tube(*args)
    parts.pieces.append(p.Piece("spindle","PSC40 shaft envelope","turned",336,shaft,
        [(0,0),(76,0),(76,76),(0,76)],stock="Bearing layout only",
        note="Beam equivalent bore. Socket, locking teeth, drawbar and oilways omitted."))
    add("Purge labyrinth",52.6,62,1,17,"Machine twin internal grooves to Ø56 and retain 0.30 mm nominal radial running gap.")
    add("Labyrinth shoulder",52.6,68,17,19.25,"Shown locked. Moves with the shoe.")
    add("Lock shoe envelope",54,112,19.5,24,"Shown locked. Retracts 0.25 mm toward the tool.")
    add("Nose housing envelope",77,112,24,30,"Reserve for face lock. Verify actuation separately.")
    add("Nose housing lip",77,115,30,36,"Retained 115 mm clearance diameter. No clamp parts shown.")
    for i,c in enumerate(rows):
        front=i<4
        di,od,w=(60,85,13) if front else (40,62,12)
        typ="SKF 71912 ACE/HCP4A" if front else "SKF 71908 CE/HCP4A"
        note="Matched QBC, B, 25 degrees. Confirm H1 direct oil feed, grooves and drains." if front else "Matched DB, B, 15 degrees, floating outer seat, oil-air"
        if front and data["front"]=="CE-B":
            typ, note = "SKF 71912 CE/HCP4A", "Matched QBC, B, 15 degrees. Verify axial duty."
        elif not front and data["rear"]=="CE-C":
            note = "Matched DB, C, 15 degrees. Verify hot preload."
        add(typ,di,od,c-w/2,c+w/2,note,"bought")
        if i in (3,5):
            continue
        a,b=c+w/2,rows[i+1]-w/2
        assert abs(b-a-(data["gaps"][i] if front else 2))<1e-6
        if abs(b-a)<1e-6:  # matched bearing faces are in direct contact
            continue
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
        elif item.name=="Front housing":
            # Cut the C4 cup clearance and leave a 3 mm integral shoulder.
            # The earlier housing had a Ø85 pocket starting at station 46.
            bore=lambda radius,a,b:p.rod("z",(0,0),radius,z+a,z+b)
            item.solid=(p.box(-80,-82,z+36,80,62,z+52)+bore(p.CARTRIDGE,51,107)
                        -bore(56.74,35,45.4)-bore(36.9,45,49)-bore(42.5,48.4,108))
            for xy in p.FLANGE_BOLTS:
                item.solid-=p.rod("z",xy,4.5,z+35,z+53)
            item.note="C4 lock cavity to 45.4, bearing seat from 48.4. Confirm abutment diameters and H1 feed routing."
        elif item.name.startswith("Screw M8") or item.name in (
                "Motor housing","Flange of the rear housing",
                "Readhead of the encoder","Lantern","Rotary union","Release cylinder","Release piston"):
            pass
        else:
            continue
        parts.pieces.append(item)
    return parts.pieces


def check(case=SELECTED):
    import mill_structure as ms
    pieces=stack(case)
    # Nominal lock keepout from spindle/front_cad.shell. The bearing
    # shoulder must survive the lock cavity in the detailed housing.
    rows=json.loads((WEB/"bearing_study.json").read_text())[case]["rows"]
    assert rows[0]-6.5-45.4>=3-1e-6 and abs(rows[3]+6.5-106.4)<1e-6
    assert sum("bearing spacer" in q.name for q in pieces)==4
    face=old.FACE+rows[0]-6.5
    block=next(q.solid for q in pieces if q.name=="Front housing")
    # Check the abutment itself, not just the nominal bearing location.
    shoulder=p.rod("z",(0,0),42.5,face-3,face)-p.rod("z",(0,0),36.9,face-4,face+1)
    assert (shoulder-block).mass<1e-4
    assert (block*p.rod("z",(0,0),56.74,old.FACE+35,face-3)).mass<1e-4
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
    drift=(sum(rows[4:])/2-sum(rows[:4])/4)*11.5e-6*30
    assert drift<2
    print(len(pieces),"envelopes clear. 30 K axial growth screen",drift)
    if case == SELECTED:
        Compound([q.solid for q in pieces]).WriteStep(str(WEB/"cad"/"spindle_pack.step"))


if __name__=="__main__":
    for case in (SELECTED,"neck_radial","neck_rear_c"):
        check(case)
