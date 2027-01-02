# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare PSC40 shaft support stacks on the same Timoshenko model."""
import contextlib
import io
import json
import math
from pathlib import Path
import sys
import numpy as np

# SKU, contact angle, pair axial stiffness in N/um, single oil-air rpm, set factor.
FRONT = {"ACE-B": (25,173,36000,.53), "ACE-C": (25,228,36000,.32),
         "CE-B": (15,73,40000,.53)}
REAR = {"ACE-A": (25,78,52000,.80), "ACE-B": (25,117,52000,.65),
        "CE-B": (15,49,58000,.65), "CE-C": (15,67,58000,.40)}


SELECTED="neck"


def shaft_rate(case="neck"):
    rows=json.loads((Path(__file__).resolve().parents[1]/"machines"/"bearing_study.json").read_text())
    row=rows[{"span":SELECTED,"neck":SELECTED,"pair":"toward_face","deep":"toward_face","precision":"spread"}.get(case,"baseline")]
    return {k:row[k] for k in ("side","along")}


def study():
    sys.path.insert(0,str(Path(__file__).resolve().parent/"spindle"))
    import c4_lock as lock
    with contextlib.redirect_stdout(io.StringIO()):
        lock.shaft(neck=46)  # original comparison stack
    s, layout = lock.sh, lock.beam.L
    original = layout.front[:]
    sections = lock.beam.new[:]
    out = {}
    def radial(data):
        angle,pair,*_=data
        return pair*s.d.hybrid/(4*math.tan(math.radians(angle))**2)
    try:
        for tag,front,rear,gaps in [
                ("baseline","ACE-B","ACE-A",[2,2,2]),
                ("spaced","ACE-B","ACE-A",[1,4,1]),
                ("aft","ACE-B","ACE-B",[2,2,2]),
                ("balanced","ACE-B","CE-B",[2,2,2]),
                ("spread","ACE-B","CE-B",[1,4,1]),
                ("flush","ACE-B","CE-B",[0,0,0]),
                ("tandem","ACE-B","CE-B",[0,6,0]),
                ("toward_face","ACE-B","CE-B",[0,0,6]),
                ("neck50","ACE-B","CE-B",[0,0,6]),
                ("neck","ACE-B","CE-B",[0,0,6]),
                ("neck54","ACE-B","CE-B",[0,0,6]),
                ("toward_motor","ACE-B","CE-B",[6,0,0]),
                ("large_nose","ACE-B","CE-B",[1,4,1]),
                ("small_bore","ACE-B","CE-B",[1,4,1]),
                ("tie_groove","ACE-B","CE-B",[1,4,1]),
                ("compact","ACE-B","CE-B",[1,1,1]),
                ("neck_radial","CE-B","CE-B",[0,0,6]),
                ("neck_rear_c","ACE-B","CE-C",[0,0,6]),
                ("radial_close","CE-B","CE-B",[0,0,6]),
                ("radial","CE-B","CE-B",[2,2,2]),
                ("heavy","ACE-C","CE-B",[2,2,2])]:
            # Bounds only. A larger nose needs a new arm sweep. A smaller bore
            # fouls the C4 cage. Check the alternative tie groove in c4_cad.
            shaft=lock.beam.new=sections[:]
            if tag in ("neck","neck54","neck_radial","neck_rear_c"):
                shaft[0]=(24,54 if tag=="neck54" else 52,28)
            if tag in ("large_nose","neck50"):
                shaft[0]=(24,50,28)
            if tag=="small_bore":
                for i in (1,2,3,4):
                    shaft[i]=(*shaft[i][:2],28)
            if tag=="tie_groove":
                shaft[5]=(24.6,44,32)
                shaft[7]=(sections[7][0]-22,44,32)
            f,r=FRONT[front],REAR[rear]
            rows=[lock.p.seat+6.5]
            for g in gaps:
                rows.append(rows[-1]+13+g)
            layout.front[:]=s.rows[:4]=rows
            pack=round(lock.p.end-rows[-1]-6.5,6)
            assert pack>=0 and rows[0]-6.5>=lock.p.seat-1e-6
            with lock.beam.installed(1):
                s.kr[:4],s.kr[4:]=radial(f),radial(r)
                s.d.ka=2*f[1]*s.d.hybrid
                tool=(.65,28,.00036,.00015)
                m=s.fe(tool)
                y,ka,loads=s.stat(m)
                a=s.stat(m,arm=60)[0]
                # Full point compliance (force and moment) for a rigid
                # extension. This screens overhang without crediting tool stiffness.
                def at_length(length):
                    w=s.stat(m,arm=length)[0]
                    return float(1/(w[0]-length*w[1]))
                soft=s.fe(tool,.75)
                out[tag]=dict(front=front,rear=rear,gaps=gaps,tailSpacer=pack,rows=s.rows[:],
                    side=float(1/y[0]),along=float(ka),side75=float(1/s.stat(soft)[0][0]),
                    oilAir=round(min(f[2]*f[3],r[2]*r[3])),loadFractions=loads.tolist(),
                    rigid30=at_length(30),rigid90=at_length(90),rigid60=float(1/(a[0]-60*a[1])),modeHz=float(lock.beam.crossing(m[1:4],0)/30))
    finally:
        lock.beam.new=sections
        layout.front[:]=s.rows[:4]=original
    return out


if __name__=="__main__":
    rows=study()
    for tag,row in rows.items():
        print(tag,*[round(row[k],3) for k in ["side","along","side75","rigid60","modeHz","oilAir"]])
    print(rows["balanced"]["rows"])
    np.testing.assert_allclose(rows["baseline"]["side"],86.358274,rtol=1e-6)
    selected=rows[SELECTED]
    for tag in ("toward_face","neck50","spread","tandem","flush","toward_motor"):
        for key in ("side","rigid60"):
            assert selected[key]>rows[tag][key]
    np.testing.assert_allclose(selected["rows"][:4],[54.9,67.9,80.9,99.9])
    assert selected["side"]>rows["baseline"]["side"] and selected["along"]>=rows["baseline"]["along"]
    assert rows["heavy"]["oilAir"]<15000<selected["oilAir"]
    for tag in ("neck_rear_c","neck_radial"):
        assert rows[tag]["rows"]==selected["rows"] and rows[tag]["oilAir"]>=15000
        assert rows[tag]["side"]>selected["side"]
    assert selected["tailSpacer"]==0 and selected["rows"][-2:]==[292,306]
    Path("machines/bearing_study.json").write_text(json.dumps(rows,indent=2)+"\n")
