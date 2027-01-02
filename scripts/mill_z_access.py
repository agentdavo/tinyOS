# SPDX-License-Identifier: MIT OR Apache-2.0
"""Nominal rear Z and front X assembly access. See machines/Z_ACCESS.md.

Run with Netgen and NGSolve. Uses joined, drilled CAD. The checks deliberately
require bench assembly and model retained Z blocks on individual transfer jigs.
"""
from math import dist
from itertools import combinations

import mill_joints as j
import mill_plates as p
import mill_saddle
from mill_structure import DESIGN


def cyl(at, radius, start, end):
    return p.rod("y", at, radius, start, end)


def hits(subject, parts):
    """Return all solid interferences. Coincident seating faces are allowed."""
    a, b = subject.bounding_box
    for q in parts:
        c, d = q.solid.bounding_box
        if all(min(b[i], d[i])-max(a[i], c[i]) > 1e-5 for i in range(3)):
            if (subject*q.solid).mass > 1e-4:
                yield q.name


def seat(solid, at, r, R, a, b):
    """Check for a complete annulus below each head, including slot edges."""
    ring = cyl(at, R, a, b) - cyl(at, r, a-1, b+1)
    assert (ring-solid).mass < 1e-4, ("unsupported seat", at)


def check(projecting=False):
    d = dict(DESIGN, projecting=projecting)
    lm, xr, rows, (lo, hi), _ = p.z_layout(d)
    assert lm is p.LM and d["guide"] == "SPS20LR" and hi-lo == (760 if projecting else 820)
    margin = min(rows[0]-lm["L"]/2-lo-326, hi-44-rows[1]-lm["L"]/2)
    assert margin == 5.75 and rows[1]-rows[0] > lm["L"]
    shop = p.Shop(joints=True)
    p.carriage(shop, d)
    import mill_nine
    mill_nine.saddle(shop,d.get("feed_v2"),d.get("dik"),d.get("access_boss"),d["apart"])
    parts = shop.pieces
    mill_saddle.bores(parts,projecting,d["apart"])
    j.join(parts, p.seats(d), locating=d["locating"])
    plate, = [q for q in parts if q.name == "Main plate"]
    spacers = [q for q in parts if q.name == "Spacer of the X block"]
    bare = [q for q in parts if q not in spacers]
    assert len(spacers) == 4
    # Full-length protective sleeves assumed flush with each SPS20LR end.
    blocks = []
    rear_blocked = []
    zholes = []
    for xc in (-xr, xr):
        for zc, length, y in zip(rows, (50, 60), (132, 142)):
            assert y-length == 82 and 62+lm["M"] == 90
            blocks.append(p.box(xc-30, 62, zc-lm["L"]/2, xc+30, 90, zc+lm["L"]/2))
            for dx in (-lm["B"]/2, lm["B"]/2):
                for dz in (-lm["C"]/2, 0, lm["C"]/2):
                    at = (xc+dx, zc+dz)
                    zholes.append(at)
                    # Shank and head insertion swept from the back. Driver
                    # extension clears every rib before the wrench at Y270.
                    assert not list(hits(cyl(at, 3.29, 90, y), bare)), at
                    path = cyl(at, 5.99, y, 270)
                    assert not list(hits(path, bare)), (at,list(hits(path,bare)))
                    seat(plate.solid, at, 3.31, 5.0, y-5, y)
                    if list(hits(path, spacers)):
                        rear_blocked.append(at)
                    if zc == rows[1]:
                        # Allow 4 mm of weld toe either side of the rib.
                        assert abs(dx)-7.5-4-6 >= 2.5
    assert len(set(zholes)) == 24
    assert set(rear_blocked) == {(x,z) for x in (-84,-44,44,84) for z in ((604,649) if projecting else (618,))}, rear_blocked
    print("24 Z positions clear before X installation. Later blocked by spacers:", rear_blocked)

    xholes, ties = [], []
    for spacer in spacers:
        a, b = spacer.solid.bounding_box
        xc, zc = (round((a[i]+b[i])/2) for i in (0,2))
        if projecting and zc==633:
            xc = d["apart"] if xc>0 else -d["apart"]
        assert abs(xc) == d["apart"] and abs(zc-546) == d["rails"]
        for dx in (-p.LY["C"]/2, -p.LY["C1"]/2, p.LY["C1"]/2, p.LY["C"]/2):
            for dz in (-p.LY["B"]/2, p.LY["B"]/2):
                at = (xc+dx, zc+dz)
                xholes.append(at)
                end = 244 if zc == 633 else 174
                head = end-11
                assert 20-(end-head)==9
                assert not list(hits(cyl(at, 7.49, -30, head), spacers)), at
                assert not list(hits(cyl(at, 4.49, head, end), spacers)), at
                seat(spacer.solid, at, 4.51, 6.5, head, head+6)
        pattern = [(x, zc+h) for x, dz in ((128,10), (152,17), (178,10)) for h in (-dz,dz)]
        pattern += [(68,443), (68,475)] if zc == 459 else [(22,654) if projecting else (68,658)]
        for x, z in pattern:
            if x != 22:
                x += d["apart"]-112
            at = (x if xc > 0 else -x, z)
            ties.append(at)
            land = 143 if x==22 else 133
            path = cyl(at, 7.49, -30, land)
            assert not list(hits(path, bare)), (at,list(hits(path,bare)))
            assert all((path*block).mass < 1e-4 for block in blocks), at
            assert not list(hits(cyl(at, 4.49, land, 154), bare)), at
            assert not list(hits(cyl(at, 3.39, 154, 173), [spacer])), at
            seat(plate.solid, at, 4.51, 6.5, land, land+6)
            seat(spacer.solid, at, 4.01, 6, 154, 168)
    assert len(set(xholes)) == 32 and len(set(ties)) == 30
    assert min(dist(a,b) for a,b in combinations(ties,2)) >= 20
    web = min(dist(a,b) for a in ties for b in xholes)-7.5-4
    assert web > 2.5
    assert sum(abs(abs(x)-xr) < lm["W1"]/2 for x,z in ties) == (4 if projecting else 6)
    print(f"32 X-block screws and 30 spacer ties clear in sequence. Minimum tap-to-recess web {web:.2f} mm.")
    print(f"Z travel 370 mm, rail margins {margin} mm. Inner ties need separate retained-block jigs.")


if __name__ == "__main__":
    check()
    check(True)
