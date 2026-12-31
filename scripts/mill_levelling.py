# SPDX-License-Identifier: MIT OR Apache-2.0
"""Six levelling feet. Check CAD access and static, compression-only reactions.

Run python scripts/mill_levelling.py from the repository root. No FE solve.
This is a rigid-body sensitivity screen, not an anchor or slab design.
"""
import argparse
from itertools import product
import math

import numpy as np

import mill_joints
import mill_plates as plates
import mill_structure as ms


def geometry(d):
    if d.get("stock_bed") == "pad500":
        import mill_fork_bed as bed
        shop = plates.Shop()
        bed.make(shop)
        rails = [q for q in shop.pieces if q.name == "Foot rail"]
        assert sorted((x,y) for q in rails for x,y,r in q.holes if r == 13) == bed.FEET
        for x,y in bed.FEET:
            disc = plates.rod("z", (x,y), 45, -601, -599)
            area = sum((disc*q.solid).mass for q in rails)
            assert math.isclose(area, math.pi*(45**2-13**2), rel_tol=1e-6)
        return np.array(bed.FEET)
    shop = plates.Shop()
    plates.base(shop, d)
    bottom, *panels = shop.pieces
    assert bottom.name == "Bottom" and bottom.t == 20
    holes = sorted((x, y) for x, y, r in bottom.holes if r == 13)
    assert holes == list(product((-315, 315), (-285, 185, 655)))
    assert all(min(plates.HALF-abs(x), y+330, 700-y) >= 45 for x, y in holes)
    assert all(math.hypot(x-u, y-v) >= 45+r for x, y in holes
               for u, v, r in bottom.holes if (x, y) != (u, v))
    # The probe is wholly inside a foot hole. Include its radius in the distance.
    # Inspect the first 40 mm above the top of the bottom plate before filling.
    for x, y in holes:
        probe = plates.rod("z", (x, y), 1, -580, -540)
        gap, part = min((probe.Distance(p.solid)+1, p.name) for p in panels)
        print(f"X {x:4} Y {y:4}   centre to steel {gap:5.1f} mm   {part}")
        assert gap > 13
    # Check the actual tabbed laser pattern against a 1 mm slice of each seat.
    laser = plates.Shop(joints=True)
    plates.base(laser, d)
    mill_joints.join(laser.pieces, plates.seats(d), locating=d.get("locating", False))
    for x, y in holes:
        disc = plates.rod("z", (x, y), 45, -601, -599)
        area = (disc * laser.pieces[0].solid).mass
        assert math.isclose(area, math.pi*(45**2-13**2), rel_tol=1e-6)
    return np.array(holes)


def structure(d):
    parts, layers = ms.build(d)
    # Same mass densities as mill_structure.solve, including its interface layers.
    items = [(s, mat[2], name) for name, (solids, mat) in parts.items() for s in solids]
    items.extend((layer[0], 1e-9, name) for name, layer in layers.items())
    moving = {"bridge", "carriage", "ram", "zmotor", "spindle"}
    weight = np.zeros(3)
    inertia = 0.
    for solid, density, name in items:
        kg = solid.mass*density*1000
        c = solid.center
        weight += kg*9.81*np.array([1., c.x, c.y])
        if name in moving or (name in layers and name[0] in "xyz"):
            inertia += kg*(c.z+600)  # N mm for 1 m/s² in Y, reacted at Z=-600
    return weight, inertia


def reactions(holes, load, k, heights):
    # Displacement at each foot in µm is a plane plus its mounting height error.
    # Solve force and first moments in N and N mm for compression-only contact.
    A = np.column_stack((np.ones(len(holes)), holes))
    for mask in product((True, False), repeat=len(holes)):
        active = np.array(mask) & (k > 0)
        if np.linalg.matrix_rank(A[active]) < 3:
            continue
        K = k*active
        plane = np.linalg.solve(A.T @ (K[:, None]*A), load - A.T @ (K*heights))
        compression = A @ plane + heights
        if np.any(compression[active] < -1e-8) or np.any(compression[~active & (k > 0)] > 1e-8):
            continue
        forces = K*np.maximum(0., compression)
        np.testing.assert_allclose(A.T @ forces, load, atol=1e-6)
        return forces
    raise ValueError("No stable set of compressive supports")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--previous", action="store_true", help="Check PRE_BED instead")
    design = ms.PRE_BED if parser.parse_args().previous else ms.DESIGN
    holes = geometry(design)
    weight, inertia = structure(design)
    middle = holes[:, 1] == 185
    k = ms.FOOT*(1-(13/45)**2)
    print(f"Structural model {weight[0]/9.81:.1f} kg, horizontal CG {weight[1:]/weight[0]} mm")
    print(f"Nominal annular stiffness {k:.2f} N/µm, Y inertia moment {inertia/1000:.1f} Nm per m/s²")
    print("Reactions in N, left front/middle/rear then right front/middle/rear")
    for case, factor, height, accel in [
        ("All level", 1., 0., 0.), ("Middle pair at 10% stiffness", .1, 0., 0.),
        ("Middle pair 5 µm low", 1., -5., 0.), ("Corners only", 0., 0., 0.),
        ("Y accelerates at +1 m/s²", 1., 0., 1.), ("Y accelerates at -1 m/s²", 1., 0., -1.),
    ]:
        load = weight - np.array([0., 0., inertia*accel])
        forces = reactions(holes, load, np.where(middle, k*factor, k), height*middle)
        print(f"{case:30}", np.rint(forces).astype(int))


if __name__ == "__main__":
    main()
