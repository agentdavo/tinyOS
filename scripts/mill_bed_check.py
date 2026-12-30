# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check revised lower bed blanks, slots, mounting points and chip passage."""
from collections import Counter
import math
import mill_structure as ms
import mill_plates as p
import mill_joints as joints


def cut(d):
    shop = p.Shop(joints=True)
    p.base(shop, d)
    parts = shop.pieces
    joints.join(parts, p.seats(d), locating=d.get("locating", False))
    print(len(parts), "blanks,", sum(len(q.slots) for q in parts), "internal contours,",
          sum(len(q.holes) for q in parts), "circles")
    return parts


def check():
    old = cut(ms.PRE_BED)
    new = cut(ms.DESIGN)
    assert Counter(t.name for t in old) + Counter({'A seat return':2}) == Counter(t.name for t in new) + Counter({"Wall rib": 2})
    web = [q for q in new if q.name == "Ledge rib"]
    wall = [q for q in new if q.name == "Wall rib"]
    assert len(web) == 2 and len(wall) == 6
    assert all(q.t == 20 and abs(q.at0+q.t/2+49) < .01 for q in web)
    assert sorted(q.at0+q.t/2 for q in wall) == [136,136,397,397,608,608]
    for q in web + wall:
        radii = sorted(r for u, v, r in q.holes)
        assert radii == ([35]*3 if q in web else [24,36,36])
        # All three circles must have an unbroken ring of steel around them.
        for u, v, r in q.holes:
            section = p.rod("y", (u,v), r+12, q.at0, q.at0+q.t)
            area = (q.solid * section).mass/q.t
            assert abs(area - math.pi*((r+12)**2-r**2)) < .01, (q.name, u, v, area)
        for other in new:
            if q is other:
                continue
            lo, hi = q.solid.bounding_box
            a, b = other.solid.bounding_box
            if all(min(hi[j],b[j])-max(lo[j],a[j]) > 1e-4 for j in range(3)):
                assert (q.solid * other.solid).mass < .01, (q.name,other.name)
    for q in [q for q in new if q.name == "A seat return"]:
        assert q.t == 12
        for other in new:
            if q is not other:
                assert (q.solid * other.solid).mass < .01
    for sign in (-1, 1):
        seat = next(q for q in new if q.name == "Seat plate" and q.solid.center.x*sign > 0)
        assert seat.t == 30 and len(seat.holes) == 26
        for x, y in p.A_FEET:
            assert (sign*x, y, 5.1) in seat.holes
        assert all((sign*x,y,5.1) in seat.holes for x in p.BOLT_X for y in p.BOLT_Y)
        assert all((sign*p.PIN_X,y,5.9) in seat.holes for y in p.PIN_Y)
    # Check as-welded solid separately from the tabbed laser patterns.
    shop = p.Shop()
    p.base(shop, ms.DESIGN)
    steel = p.welded(shop.pieces, "base")
    assert len(steel.solids) == 1
    assert abs(steel.mass*p.STEEL-704.927) < .01
    tunnel = p.box(-134,-315,-580,134,700,-424)
    assert (steel*tunnel).mass < .001
    print("Nominal base", round(steel.mass*p.STEEL, 3), "kg. Eight A studs, 40 wall screws, four dowels.")
    print("Conveyor opening 268 x 156. Bare trough 256 x 145. Gaps 6 each side, 3 below, 8 above.")


if __name__ == "__main__":
    check()
