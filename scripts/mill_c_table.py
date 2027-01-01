# SPDX-License-Identifier: MIT OR Apache-2.0
"""C cartridge packaging. Nominal interfaces in mm, table datum Z0.
The internal bearing contour and motor are clearance envelopes. Do not machine
from this model. Match index, shoulder reliefs and fits to the purchased rings.
"""
import math
from netgen.occ import Axis, Pnt, Vec
import mill_plates as p

SEATS = [(s*x,t*y) for x,y in ((85,36),(27,42)) for s in (-1,1) for t in (-1,1)]


def pitch(radius, count, phase=0):
    for i in range(count):
        a = 2*math.pi*(i+phase)/count
        yield radius*math.cos(a), radius*math.sin(a)


# QTR-A-160-25Z. Internal magnetic split is illustrative. Tecnotion
# specifies the two installation registers, not a user-machined air gap.
MOTOR_KG = {"QTR stator, C": .875, "QTR rotor, C": .269}
ROTOR_R = 62
MOTOR_BOTTOM = -97
MOTOR_TOP = MOTOR_BOTTOM + 25.5
CENTRE = (MOTOR_TOP + MOTOR_BOTTOM)/2
ROTOR_BOTTOM, ROTOR_TOP = CENTRE-8.3, CENTRE+8.3

FIXTURE = [(64,8,13),(96,12,17)]
DATUM = [(-84,0),(84,0)]
PEDESTAL = [(131,-28),(131,28)]
GUIDES = list(pitch(124,8,.5))
CLAMP_GAP = .4
TRACK = (111.5,116.5)
PISTON = (108,120)


def floor_bores(pieces):
    for item in pieces:
        if item.name not in ("Floor, outside", "Floor, inside", "C seat compression bar"):
            continue
        if item.name == "Floor, inside":
            for xy in PEDESTAL + [(-x,-y) for x,y in PEDESTAL]:
                item.solid -= p.rod("z",xy,2.5,-119,-108)
        for x,y in SEATS:
            a,b=item.solid.bounding_box
            if a[0]<x<b[0]:
                item.solid -= p.rod("z",(x,y),9.5 if item.name=="Floor, outside" else 5.5,-176,-108)


def parts(radius=p.TABLE):
    if radius not in (125,130,170):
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
    base=ann(105,0,-109,-92)+ann(105,90.5,-92,-71)+ann(105,93,-71,-56)+ann(108,105,-62,-50)
    base -= ann(105.05,0,-56,-49)  # clear static OD, indicate concentric before tightening
    # A stepped, top-open pocket preserves the eight seat pads and the
    # underside datum. Finish both pilots after joining the jacket sleeve.
    base -= ann(62.5,0,-94,-91) + ann(80.03,62.5,-97.5,-91)
    sleeve = ann(90.5,80.03,-92,-71.5)
    # Mill on the OD before fitting the sleeve. A solid land separates ports.
    channel = ann(91,83,-89,-75) - p.box(-93,-3,-90,-80,3,-74)
    sleeve -= channel
    for y in (-12,12):
        base -= p.rod("x",(y,-82),3,-106,-89)
        base -= p.rod("x",(y,-82),5,-106,-102)
        add("Water tail, C",p.rod("x",(y,-82),4.5,-133,-102)-
            p.rod("x",(y,-82),3,-134,-101), "6 mm ID stub envelope",
            "Spotface and join before final grinding. Flush and leak test.")
    # Two axial lead exits turn out below the motor. Open underside
    # cable way closes on the cradle floor, clear of the seat fasteners.
    base -= p.box(-16,-106,-110,16,-65,-96)
    for xy in SEATS:
        base-=p.rod("z",xy,5,-110,-96)
        add("Seat tie, C",p.rod("z",xy,5,-163,-98)+p.rod("z",xy,8,-173,-163),
            "M10 × 65 socket head","Insert from below through Ø19 access. Head bears on the bar. Check 11 mm engagement.")
    # Envelope split at R80. Separate by 0.5 mm for kinematics only.
    inner=ann(79.5,60,-70,-30)
    outer=ann(90.5,80,-70,-30)+ann(105,90.5,-56,-36.2)
    hub=ann(55.49,0,ROTOR_BOTTOM,ROTOR_TOP)+ann(58.5,0,ROTOR_TOP,-69)+ann(59.995,0,-69,-30)+ann(79,0,-30,-16)+ann(50,0,-16,-12)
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
    # Hydraulic index lock. Single-acting annulus integral to the housing.
    # Springs, seals and pressure port shown as installation envelopes only.
    ri,ro = PISTON
    base += ann(128,105,-73,-59) - ann(ro,ri,-70,-58)
    base -= p.rod("y",(0,-68),1.5,118,130)
    base -= p.rod("y",(0,-68),3,123,130)
    piston = ann(ro-.05,ri+.05,-66,-58.5) + ann(127.5,108.05,-58.5,-55)
    for i,xy in enumerate(GUIDES):
        piston -= p.rod("z",xy,2.05 if i%4 else 2.005,-60,-54)
        base -= p.rod("z",xy,2,-70,-58)
        add("Lock guide screw, C",p.rod("z",xy,2,-68,-51)+p.rod("z",xy,3.8,-51,-48),
            "M4 custom ground shoulder stud","8 smooth grip above housing, 9 threaded engagement. Check reversal and thread runout.")
        if not i%4:
            add("Lock travel stop, C",p.rod("z",xy,3.5,-54.35,-51)-p.rod("z",xy,2.1,-55,-50),
                "Matched hardened collar","0.65 mm stroke limit on the fitted pair. Check residual lift after lining wear.")
            continue
        add("Lock return, C",p.rod("z",xy,3.5,-55,-51)-p.rod("z",xy,2.15,-56,-50),
            "Disc spring stack envelope","Specify and proof test stack at 4 to 3.6 mm installed height.")
    add("Lock piston, C",piston,"Ground steel piston","Two dynamic seals required. Match two opposing drive shoulders, relieve other six bores. Inspect lost motion.")
    add("Lock facing, C",ann(TRACK[1],TRACK[0],-55,-51-CLAMP_GAP),
        "Replaceable friction lining","Keep dry. Qualify adhesive, wear, oil exclusion and hot release gap.")
    add("Locating body, C",base,"Normalised C45, Ø256 lock flange","Machine both register and shoulder in one setup. Check wall at the taps.")
    add("ZKLDF120 outer, C",outer,"Schaeffler, Ø210","Stationary. Simplified internal contour. Confirm ring clocking.")
    add("ZKLDF120 inner, C",inner,"Schaeffler, Ø120","Rotates with hub. Factory retainers omitted.",True)
    # Workholding holes are major-diameter keepouts including flat bottom reserve.
    for r,n,depth in FIXTURE:
        for xy in pitch(r,n):
            plate -= p.rod("z",xy,4,-depth,1)
    for xy in DATUM:
        plate -= p.rod("z",xy,4,-10,1)
    plate -= ann(12,0,-2.5,1)+ann(4.5,0,-13,1)
    plate -= p.rod("z",(p.HOB_MANDREL["pin"],0),2,-6,1)
    hub -= ann(4,0,-30,-11)
    add("Drive hub, C",hub,"42CrMo4 QT","Match Ø120 h5 to measured bore. Central M8 for fixture. Match rotor on 111 h7. Bond after installing inner screws.",True)
    # RESA30 A, section represented by its cylindrical keepout. Match the pilot
    # to the measured ring. Use a common nominal boundary for the press fit.
    plate += ann(min(127.4,radius),111,-36,-30)+ann(117.5,111,-44,-36)
    ring=ann(127.3,117.5,-46,-36)
    for xy in pitch(122.5,12,.5):
        plate -= p.rod("z",xy,1.5,-37,-27)
        ring -= p.rod("z",xy,1.75,-47,-35)+p.rod("z",xy,3,-47,-43)
        add("Scale screw, C",p.rod("z",xy,1.5,-43,-30)+p.rod("z",xy,2.75,-46,-43),
            "M3 × 13","Install from below before fitting platen. 6 mm engagement.",True)
    for xy in pitch(122.5,12):
        ring -= p.rod("z",xy,1.5,-47,-35)+p.rod("z",xy,1.75,-40,-35)
    # Integral skirt fits through the scale bore. Finish track after heat treatment.
    plate += ann(117,111,-51,-44)
    add("Platen, C",plate,f"Normalised C45, Ø{2*radius:g}","M8 on Ø128 and Ø192. Round and diamond fixture pins on Ø168. Central Ø24 register. Balance assembled.",True)
    add("Scale, C",ring,"Renishaw RESA30 A Ø255","Ø245 PCD, 12 fixings alternating with 12 extraction holes. Match Ø235 pilot. Verify TIR and scale zero.",True)
    # Readhead optical centre Z-41. Shelf is slotted radially for gap setting.
    # Open underneath the shelf so both screws can be fitted on the bench.
    first_reader = len(items)
    foot=p.box(123,-36,-109,139,36,-101)
    stand=p.box(136,-20,-101,142,20,-49.6)+p.box(128,-20,-55.6,136,20,-49.6)
    eye=p.box(128.1,-18,-49.6,146.1,18,-33.1)
    for xy in PEDESTAL:
        foot -= p.rod("z",xy,2.75,-110,-100)
        add("Reader base screw, C",p.rod("z",xy,2.5,-117,-101)+p.rod("z",xy,4.25,-101,-96),
            "M5 × 16","Fit from above into cradle before platter.")
    for y in (-12,14):
        # Through-access for upward adjustment of each M3 with the
        # pedestal on the bench. Preserve the two M5 lands.
        foot-=p.rod("z",(131.1,y),4,-110,-100)
        xy=(131.1,y)
        slot=p.box(130.1,y-1.7,-56,132.1,y+1.7,-49)
        for x in (130.1,132.1):
            slot += p.rod("z",(x,y),1.7,-56,-49)
        stand -= slot
        eye -= p.rod("z",xy,1.5,-50,-33)
        add("Reader screw, C",p.rod("z",xy,1.5,-55.6,-41.6)+p.rod("z",xy,2.75,-58.6,-55.6),
            "M3 × 14","Set rideheight before locking. Allow 3 mm head counterbore in reader and 5 mm engagement.")
    add("Reader pedestal, C",foot+stand,"One-piece milled steel angle","Inboard foot, X123 to 139. Two radial slots. Mount on inside floor, cable exits toward −Y.")
    add("Readhead, C",eye,"RESOLUTE BiSS C for Ø255","Set gap 0.8 ±0.15 mm at actual ring OD. Fix cable to cradle before A service loop.")
    # Second independent BiSS master at -X. Machine coolant windows in
    # this stand before installing the removable hose ends.
    axis = Axis(Pnt(0,0,0),Vec(0,0,1))
    for item in items[first_reader:]:
        solid = item.solid.Rotate(axis,180)
        note = item.note
        if item.name == "Reader pedestal, C":
            solid += p.box(-142,-23,-101,-136,23,-56)
            for y in (-12,12):
                solid -= p.rod("x",(y,-82),6.5,-144,-134)
            note = "Drive head at -X. Thread both bare hoses through the windows before terminating. Verify bend and access."
        if item.name == "Readhead, C":
            note = "Dedicated AX8540 feedback at -X. Set rideheight independently and calibrate electrical zero."
        add(item.name,solid,item.stock+" (drive)" if item.name=="Readhead, C" else item.stock,note)
    add("Jacket sleeve, C",sleeve,"Steel, machined OD channel",
        "Seal both lands to housing, including divider. Finish bore to 160 H9.")
    add("QTR stator, C",ann(80,ROTOR_R+.5,MOTOR_BOTTOM,MOTOR_TOP),
        "Tecnotion QTR-A-160-25Z", "Thermally bond full stack. Leads down toward -Y.")
    add("QTR rotor, C",ann(ROTOR_R,55.5,ROTOR_BOTTOM,ROTOR_TOP),
        "Tecnotion QTR-A-160-25Z", "Bond to ground pilot, align stack centres.",True)
    return items
