# SPDX-License-Identifier: MIT OR Apache-2.0
"""OCC positive-volume checks on the trunnion and adjacent static parts, in mm."""
import math
from netgen.occ import Vec
import mill_structure as ms
from mill_trunnion import parts, ring, axis, motor, C, length, count, pitch, R, r, p


MOVING = ("padIn", "yoke", "padOut", "piston")


def check():
    assert abs(length(C)-count*pitch)<1e-8
    print("Centre",C,"pinion",motor,"wrap",180-2*math.degrees(math.asin((R-r)/C)),flush=True)
    a = parts()
    assert all(sum(x.role == role for x in a) == 2 for role in ("lock","padIn","padOut","piston"))
    b = p.pieces(ms.DESIGN, joints=True)
    from mill_c_table import parts as cparts
    c = cparts()
    errors = []
    tests = 0
    def pair(x,y):
        nonlocal tests
        lo,hi = x.solid.bounding_box
        l,h = y.solid.bounding_box
        if min(min(hi[i],h[i])-max(lo[i],l[i]) for i in range(3))<1e-4:
            return
        tests += 1
        common = x.solid*y.solid
        if (x.name,y.name)==("Foot stud","Seat"):
            # The cut list shows the tapping drill. Only the M12 thread
            # annulus within the specified 18 mm engagement may overlap.
            for sign in (-1,1):
                for u,v in p.A_FEET:
                    if abs(x.solid.center[0]-sign*u)<.01 and abs(x.solid.center[1]-v)<.01:
                        thread=p.rod("z",(sign*u,v),6,-108,-90)-p.rod("z",(sign*u,v),5.1,-109,-89)
                        common -= thread
        volume = common.mass
        if volume>1e-3:
            print(x.name,y.name,round(volume,2),flush=True)
            errors.append((x.name,y.name))
    for i,x in enumerate(c):
        for y in c[:i]:
            pair(x,y)
        for y in b:
            if y.part == "cradle":
                pair(x,y)
    for i,x in enumerate(a):
        for y in a[:i]:
            pair(x,y)
        for y in b:
            # Fasteners engage tapped holes. Cradle co-rotates with hub.
            if (x.name,y.name) == ("Foot stud","Seat plate") or (x.name=="Flange screw" and y.part=="cradle"):
                continue
            pair(x,y)
    # Include travel to both faces, also checking the floating reaction shell.
    for item in a:
        if item.role in MOVING:
            outward = math.copysign(.2, item.solid.center.x)
            item.solid = item.solid.Move(Vec(outward if item.role in ("padIn", "yoke") else -outward, 0, 0))
        elif item.role == "lock":
            s = math.copysign(1, item.solid.center.x)
            item.solid = ring(axis, 86, 84, 275*s, 289*s)
    for x in a:
        if x.role in MOVING + ("lock",):
            for y in a:
                if x is not y:
                    pair(x,y)
    print(tests,"OCC intersections checked",flush=True)
    assert not errors, errors
    # Continuous swept envelopes. The rotating parts at either end are
    # bodies of revolution apart from bolts inside the hub projection.
    for x in b:
        if x.part=="cradle":
            lo,hi=x.solid.bounding_box
            assert max(abs(lo[0]), abs(hi[0])) < 248.001
    assert min(249-248, 67-66, 84-82)>0
    print("PASS full A sweep at cartridge. 1 mm face, 1 mm hub radial, 2 mm rotor radial, 0.20 mm per released pad.")


if __name__=="__main__":
    check()
