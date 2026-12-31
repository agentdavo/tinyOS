# SPDX-License-Identifier: MIT OR Apache-2.0
"""C cartridge packaging. Nominal interfaces in mm, table datum Z0.
The internal bearing contour and motor are clearance envelopes. Do not machine
from this model. Match index, shoulder reliefs and fits to the purchased rings.
"""
import math
import mill_plates as p

SEATS = [(s*x,t*y) for x,y in ((85,36),(27,48)) for s in (-1,1) for t in (-1,1)]


def pitch(radius, count, phase=0):
    for i in range(count):
        a = 2*math.pi*(i+phase)/count
        yield radius*math.cos(a), radius*math.sin(a)


def floor_bores(pieces):
    for item in pieces:
        if item.name not in ("Floor, outside", "Floor, inside", "C seat compression bar"):
            continue
        for x,y in SEATS:
            a,b=item.solid.bounding_box
            if a[0]<x<b[0]:
                item.solid -= p.rod("z",(x,y),9.5 if item.name=="Floor, outside" else 5.5,-176,-108)


def parts(radius=p.TABLE):
    if radius not in (125,130,p.TABLE):
        raise ValueError("Expected a 250, 260 or 340 mm platen")
    items = []
    def add(name, solid, stock, note, rotating=False):
        lo,hi=solid.bounding_box
        size=[round(hi[i]-lo[i],2) for i in range(3)]
        q=p.Piece("cstage",name,"bought",size[2],solid,[(0,0),(size[0],0),(0,size[1])],
                  stock=stock,note=note)
        q.role="rotating" if rotating else "stationary"
        items.append(q)

    def ann(ro,ri,z,end):
        s=p.rod("z",(0,0),ro,z,end)
        return s-p.rod("z",(0,0),ri,z-1,end+1) if ri else s

    # The bolted frame and STEP use thread major-diameter envelopes.
    base=ann(105,0,-109,-92)+ann(105,91,-92,-71)+ann(105,93,-71,-56)+ann(108,105,-62,-50)
    base -= ann(105.05,0,-56,-49)  # clear static OD, indicate concentric before tightening
    for xy in SEATS:
        base-=p.rod("z",xy,5,-110,-94)
        add("Seat tie, C",p.rod("z",xy,5,-163,-98)+p.rod("z",xy,8,-173,-163),
            "M10 × 65 socket head","Insert from below through Ø19 access. Head bears on the bar. Check 11 mm engagement.")
    # Envelope split at R80. Separate by 0.5 mm for kinematics only.
    inner=ann(79.5,60,-70,-30)
    outer=ann(90.5,80,-70,-30)+ann(105,90.5,-56,-36.2)
    hub=ann(24,0,-91,-69)+ann(59.995,0,-69,-30)+ann(79,0,-30,-16)+ann(50,0,-16,-12)
    # Plate underside relieved for access and running clearance above stationary bolt heads.
    plate=ann(radius,0,-16,0)+ann(radius,80,-24,-16)+ann(radius,111,-30,-24)
    plate-=ann(50,0,-17,-11.5)
    for i,xy in enumerate(pitch(67.5,24)):
        if i%12==0:   # retain both factory screws
            continue
        inner-=p.rod("z",xy,3.5,-71,-29)+p.rod("z",xy,5.5,-71,-63.8)
        hub-=p.rod("z",xy,3,-31,-17)
        add("Inner ring screw, C",p.rod("z",xy,3,-63.8,-18.8)+p.rod("z",xy,5,-69.8,-63.8),
            "M6 × 45, 10.9","Ø135 PCD. Bench fit to hub from below. Verify factory screw positions.",True)
    for i,xy in enumerate(pitch(97.5,24,0.5)):
        if i%8==0:
            outer-=p.rod("z",xy,4,-57,-35)
            continue
        outer-=p.rod("z",xy,3.5,-57,-35)
        base-=p.rod("z",xy,3,-69,-55)
        add("Outer ring screw, C",p.rod("z",xy,3,-66.2,-36.2)+p.rod("z",xy,5,-36.2,-30.2),
            "M6 × 30, 10.9","Ø195 PCD. From above before platen. Leave the three M8 extraction positions accessible.")
    for xy in pitch(38,8,0.5):
        plate-=p.rod("z",xy,4.5,-17,1)+p.rod("z",xy,7,-8.5,1)
        hub-=p.rod("z",xy,4,-31,-11)
        add("Platen screw, C",p.rod("z",xy,4,-28.5,-8.5)+p.rod("z",xy,6.5,-8.5,-.5),
            "M8 × 20","Ø76 PCD. Check usable thread and pilot ligament before release.",True)
    add("Locating body, C",base,"Normalised C45, Ø216 lip","Machine both register and shoulder in one setup. Check wall at the taps.")
    add("ZKLDF120 outer, C",outer,"Schaeffler, Ø210","Stationary. Simplified internal contour. Confirm ring clocking.")
    add("ZKLDF120 inner, C",inner,"Schaeffler, Ø120","Rotates with hub. Factory retainers omitted.",True)
    add("Drive hub, C",hub,"42CrMo4 QT","Match Ø120 h5 to the smaller measured bore. Confirm undercuts. Integral rotor attachment pending.",True)
    if radius!=p.TABLE:
        # Major-diameter keep-outs only. M3 screw depth and clocking provisional.
        for xy in pitch(122.5,12,.5):
            plate -= p.rod("z",xy,1.5,-31,-21)
    add("Platen, C",plate,f"Normalised C45, Ø{2*radius:g}","Balance with hub, workholding and encoder. Face slots and plugs omitted.",True)
    add("Encoder envelope, C",ann(127.5,119,-42,-30),"RESA30 Ø255 envelope","Provide stationary readhead and check runout.",True)
    add("Torque motor reserve, C",ann(89,25,-91,-72),"Ø178 × 19 annular reserve","No motor selection or speed approval. Rotor interface and cooling unresolved.")
    return items
