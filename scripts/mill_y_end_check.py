# SPDX-License-Identifier: MIT OR Apache-2.0
"""Nominal CAD checks on both Y servo mounts. Run from repository root."""
import math
from pathlib import Path
from netgen.occ import Compound
import mill_plates as p
import mill_nine
from mill_structure import DESIGN


def clear(a,b,label):
    lo,hi=a.bounding_box
    m,n=b.bounding_box
    if min(min(hi[i],n[i])-max(lo[i],m[i]) for i in range(3))>1e-5:
        overlap=(a*b).mass
        assert overlap<1e-4,(label,overlap)


def check(flag):
    d=dict(DESIGN,y_outboard=flag,carrier="spread36")
    shop=p.Shop(joints=True)
    p.walls(shop,d)
    foot=p.Shop(joints=True)
    mill_nine.feet(foot,True,d['carrier'])
    bought=p.bought(d)
    fixed=[q for q in bought if q.name in ("Servo motor, Y","Fixed bearing of the screw, Y",
           "Locknut, Y","Coupling, Y","Ballscrew, Y")]
    end=p.y_thread(d)[1]
    seat=end+p.SEAT["y"]
    top=p.TOP
    z=p.Y_HIGH
    for side in (-1,1):
        x=side*p.Y_SCREW
        def part(name):
            return next(q.solid for q in shop.pieces if q.name==name and q.solid.center.x*side>0)
        mount=part("Mount of the Y motor")
        cover=part("Cover of the Y bearing")
        pad=part("Rail pad")
        assert len(mount.solids)==1
        if flag=='rib':
            clear(p.rod("y",(x,z),17.25+1.5,seat-10,seat),mount,"Y inner ring")
        # An intact 1.5 mm annular test strip immediately around the 52 mm bore.
        # The modelled M5 cover taps lie outside this strip.
        def cylinder(radius):
            return p.rod("y",(x,z),radius,seat,seat+p.FIXED["y"][1])
        strip=cylinder(27.5)-cylinder(26)
        missing=(strip-mount).mass
        print(flag,side,"missing bore strip mm3",round(missing,2))
        if not flag:
            assert missing>1
            continue
        assert missing<1e-4
        clear(mount,pad,"mount pad")
        clear(mount,cover,"cover")
        end_parts=[q for q in fixed if q.solid.center.x*side>0]
        assert len(end_parts)==5
        for q in end_parts:
            for piece in (mount,cover,pad):
                clear(q.solid,piece,q.name)
        # A full-height driver and the installed screw in every position.
        screws=[]
        anchors=[q.solid for q in bought if q.name=="Motor anchor, Y" and q.solid.center.x*side>0]
        assert len(anchors)==4
        for at,screw in zip(p.y_anchors(d,side),anchors):
            tool=p.rod("z",at,7,top+10,z+120)
            screws.append(screw)
            for s in [mount,cover,pad]+[q.solid for q in end_parts]:
                clear(tool,s,"driver")
                clear(screw,s,"screw")
            land=p.rod("z",at,9,top-20,top)-p.rod("z",at,3.4,top-21,top+1)
            assert (land-pad).mass<1e-4
        # Sweep of the rear guide carriage. The feet and the attached Y
        # nut and screws attain their nearest Y position at +240.
        x0=side*p.Y_RAIL
        block=p.box(x0-36,p.Y_BLOCKS[0]-200-p.LY["L"]/2,top+4.5,
                    x0+36,p.Y_BLOCKS[-1]+240+p.LY["L"]/2,top+p.LY["M"])
        for s in [mount,cover]+screws:
            clear(s,block,"Y carriage")
            for q in foot.pieces+bought:
                if q.name in ("Foot","Carrier pad","Nut housing","Housing screw","Nut, Y","Nut screw, Y"):
                    clear(s,q.solid.Move((0,240,0)),q.name)
        # Full coupling OD plus 5 mm radial envelope for overhead access.
        clear(p.box(x-20,end+p.MOTOR["y"]-47,z,x+20,end+p.MOTOR["y"]-17,z+100),
              mount,"coupling overhead access")
        if side>0:
            # Chain in sim_mill.js runs from Y-60 with a 34 mm fold.
            # Half-diagonal of a 9 x 12.5 link is <8 in the YZ plane.
            # Bound every position including the turn at maximum rear travel.
            ymax=-60+(780-math.pi*34+240+330)/2+34+8
            # At full travel the centre of the turn lies inside the pad
            # length at Z322. A link at the old X434 cuts into the ear.
            y=ymax-8
            hit=(p.box(417,y-3,319,451,y+3,325)*pad).mass
            assert hit>0
            cx=p.HALF+46+10
            chain=p.box(cx-17,-68,280,cx+17,ymax,364)
            assert cx-17-(p.Y_SCREW+48)>=6
            assert cx+17<=p.HALF+75
            assert cx+17<=p.cabin(d)["right"]-2-5
            for piece in [pad,mount,cover]+screws+[q.solid for q in end_parts]:
                clear(chain,piece,"chain")
            for q in foot.pieces+bought:
                if q.name in ("Foot","Carrier pad","Nut housing","Housing screw","Nut, Y","Nut screw, Y"):
                    assert q.solid.bounding_box[1].x<=cx-17-5,q.name
            print("Y cable chain centre",cx,"mm, pad side clearance",cx-17-p.Y_SCREW-48)
            export=[pad,mount,cover]+screws+[q.solid for q in end_parts]
            Compound(export).WriteStep("build/y_end_"+str(flag)+".step")
    if flag:
        print("Driver, seat, plate, guide, rear limit and coupling checks passed")
        print("Motor to recessed pad",z-p.SERVO["half"]-(top-5),"mm")


if __name__=="__main__":
    Path("build").mkdir(exist_ok=True)
    for case in (False,True,"rib"):
        check(case)
