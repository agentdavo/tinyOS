# SPDX-License-Identifier: MIT OR Apache-2.0
"""Finish-machining only. Drill after stress relief. Dimensions in mm; see Z_ACCESS.md."""
import mill_plates as p


def bores(pieces, projecting=False, apart=112):
    shift = apart - 112
    nine = any(q.name == "X nut boss" for q in pieces)
    rear = 154 if nine else 149
    for item in pieces:
        if item.part != "carriage":
            continue
        if projecting and item.name == "Tie":
            # Z694 socket heads. Scallop the top of the tie 5 mm deep
            # after welding and keep the weld toes out of the tool paths.
            for x in (-84,-44,44,84):
                item.solid -= p.rod("y",(x,694),10,153,231)
        plate = item.name == "Main plate"
        rail = item.name == "Z saddle backing rail"
        spacer = item.name == "Spacer of the X block"
        if not (plate or rail or spacer):
            continue
        lo, hi = item.solid.bounding_box
        if projecting and spacer and lo[2]>590:
            # Integral lug on the inboard end. Cut from oversize stock.
            side = 1 if lo[0]>0 else -1
            start,end = sorted((12*side,(34+shift)*side))
            item.solid += p.box(start,154,642,end,178,669)
            lo,hi = item.solid.bounding_box
        def drill(x, z, r, a, b):
            if lo[0] < x < hi[0] and lo[2] < z < hi[2]:
                item.solid -= p.rod("y", (x,z), r, a,b)
        if rail:
            side = 1 if lo[0]>0 else -1
            notch = [(side*x,y) for x,y in ((97.5,89),(100,89),(100,125),(90.5,125),(97.5,118))]
            item.solid -= p.poly(notch,"z",500,440)
            item.note += ". Cheek side skim 0.5, relieve 6 × 6 for weld. Match drill Ø6.6."
        if plate:
            item.note += ". Finish bore 24 Z screws from rear and 30 X spacer ties from front. See Z_ACCESS.md."
        if spacer:
            item.note += ". Preassemble 8 M8 × 20 per X block before saddle. Match tap spacer ties."
        for sign in (-1,1):
            if plate or rail:
                for x in (44,84):
                    for z0,seat in ((649 if projecting else 573,132),(861,142)):
                        for dz in (-45,0,45):
                            drill(sign*x,z0+dz,3.3,89,rear+1)
                            if plate:
                                drill(sign*x,z0+dz,6,seat,rear+1)
            if spacer or plate:
                for z0 in (459,633):
                    if spacer:
                        for offset in (-60,-20,20,60):
                            x = apart + offset
                            for dz in (-23.5,23.5):
                                end = 244 if nine and z0 == 633 else 174
                                drill(sign*x,z0+dz,4.5,rear-1,end+1)
                                drill(sign*x,z0+dz,7.5,rear-1,end-11 if nine else 158)
                    ties = [(x,z0+dz) for x in (128,178) for dz in (-10,10)]
                    ties.extend([(152,z0-17),(152,z0+17)])
                    ties.extend([(68,443),(68,475)] if z0==459 else [(22,654) if projecting else (68,658)])
                    for x,z in ties:
                        if x != 22:
                            x += shift
                        if plate:
                            seat = 143 if x==22 else 133
                            drill(sign*x,z,4.5,123,rear+1)
                            drill(sign*x,z,7.5,123,seat)
                        else:
                            drill(sign*x,z,3.4,rear-1,rear+19)
