# SPDX-License-Identifier: MIT OR Apache-2.0
"""CAD regression for both Y seats, the carousel enclosure and service path (mm)."""
from netgen.occ import Vec
import mill_structure as ms
import mill_plates as p


def overlap(a, b):
    lo, hi = a.bounding_box
    left, right = b.bounding_box
    if any(hi[k] <= left[k] or right[k] <= lo[k] for k in range(3)):
        return 0
    return (a * b).mass


def clear(solid, parts, label):
    for q in parts:
        volume = overlap(solid, q.solid)
        assert volume < .001, (label, q.part, q.name, volume)


def sweep(q, dx, dy=0, offset=0):
    # Rectangular inserts. Filling the screw holes gives a conservative prism.
    a, b = q.solid.bounding_box
    bounds = [round(v[k], 4) for v in (a, b) for k in range(3)]
    bounds[0] += min(dx, 0)
    bounds[3] += max(dx, 0)
    bounds[1] += offset + min(dy, 0)
    bounds[4] += offset + max(dy, 0)
    return p.box(*bounds)


def main():
    import mill_trunnion
    parts = p.pieces(ms.DESIGN, joints=True) + p.bought(ms.DESIGN) + mill_trunnion.parts()
    cover = [q for q in parts if q.part == "magazine cover"]
    rest = [q for q in parts if q.part != "magazine cover"]
    for i, q in enumerate(cover):
        clear(q.solid, rest + cover[:i], q.name)
    floor = next(q.solid for q in cover if q.name == "Floor of the magazine")
    roof = min(floor.Distance(q.solid) for q in rest if q.part in ("cabinet", "door left", "door right"))
    # Circumscribed cutter at the low row and at the outermost straight,
    # including 10 mm outward travel of the left tensioner.
    low = p.rod("y", (0, p.CHAIN_LOW), 40, 888, 900).Distance(floor)
    left = p.rod("y", (-p.CHAIN_X-p.WHEEL-10, 320), 40, 888, 900)
    side = min(left.Distance(q.solid) for q in cover)
    print(f"Floor to electrics {roof:.3f}, diameter 80 to floor {low:.3f}, to left {side:.3f}")
    assert roof > 10 and low > 7 and side > 6.8
    fixed = [q for q in cover if not q.name.startswith("Y service")]
    # The enclosure side panel and fasteners have been removed. Retain rear wall.
    surroundings = [q for q in rest if q.part not in ("cabin left", "cabin right")]
    for sign in (-1, 1):
        def on_side(name):
            return next(q.solid for q in parts if q.name == name and sign*q.solid.center.x > 0)

        pad = on_side("Rail pad")
        for name in ("Housing of the front Y bearing", "Mount of the Y motor"):
            # Translate a thin slice of the ACTUAL underside into the supporting steel.
            foot = (on_side(name) * p.box(-430,-160,p.TOP,430,710,p.TOP+.2)).Move(Vec(0,0,-.3))
            assert foot.mass > 400 and (foot - pad).mass < .001, (sign, name, foot.mass)
        assert overlap(pad, p.box(-430,0,p.TOP-3, -324,494,335) if sign < 0 else
                       p.box(324,0,p.TOP-3,430,494,335)) < .001
        x = sign*p.Y_SCREW
        motor = on_side("Servo motor, Y")
        slab = sorted((sign*p.HALF, sign*430))
        extension = pad * p.box(slab[0], -160, 300, slab[1], 710, 335)
        assert extension.mass > 300000
        clear(extension, [q for q in parts if q.name != "Rail pad"], "new pad steel")
        assert abs(motor.Distance(pad) - .57) < .001
        gap = min(motor.Distance(q.solid) for q in cover)
        assert gap > 5.5, gap
        # Access with a 12 mm diameter driver and check both aligned M4 holes.
        for y in (739, 753):
            for z in (320, 460):
                clear(p.rod("x", (y,z), 2, *sorted((sign*359,sign*365))), cover, "M4")
                clear(p.rod("x", (y,z), 6, *sorted((sign*364,sign*490))),
                      surroundings + cover, "driver")
        moving = [q for q in cover if q.name.startswith("Y service") and sign*q.solid.center.x > 0]
        rear = [q for q in moving if q.name.endswith("rear")]
        assert len(moving) == 5 and len(rear) == 2
        for q in moving:
            if q in rear:
                clear(sweep(q, 0, -10), fixed + surroundings, q.name)
                clear(sweep(q, sign*105, offset=-10), fixed + surroundings, q.name)
            else:
                clear(sweep(q, sign*105), fixed + surroundings + rear, q.name)
        # Axial uncoupling only. Body and top connector swept to +37 mm.
        h, s = p.SERVO["half"], p.SERVO
        start = p.y_thread(ms.DESIGN)[1] + p.MOTOR["y"]
        end = start + s["long"]
        z = p.Y_HIGH
        swept = (p.box(x-h,start,z-h,x+h,end+37,z+h) +
                 p.box(x-35,end-50,z,x+35,end-8+37,z+s["plug"]))
        assert (motor - swept).mass < .001
        adjacent = fixed + [q for q in surroundings if q.part in
                            ("rack", "cabinet", "cabin back", "walls")]
        # The bought roller track obstructs a motor well before shaft disengagement.
        # Show both the assembled limit and the conditional strip-down check.
        guide = next(q for q in adjacent if q.name == "Guide of the rollers")
        assert min(guide.solid.Distance(q.solid) for q in moving) >= 2.999
        limit = guide.solid.bounding_box[0][1] - end
        assert limit > 11.7 and overlap(swept, guide.solid) > 0
        print(f"Roller guide limits installed withdrawal to {limit:.2f} before contact")
        clear(swept, [q for q in adjacent if q is not guide], "after removing chain and roller guide")
        back = min(swept.Distance(q.solid) for q in adjacent if q.part == "cabin back")
        assert back > 1.79
        # With the inserts, guide, chain and side panel removed, test a
        # 35 mm axial stroke and then carry the motor out to |X|=1190.
        # Include its 31.7 mm shaft and a full pilot envelope.
        def lateral(half, y0, y1, lo, hi):
            a, b = sorted((sign*(p.Y_SCREW-half), sign*(1190+half)))
            return p.box(a, y0+35, lo, b, y1+35, hi)

        radius, length = s["shaft"]
        for prism in (lateral(h, start, end, z-h, z+h),
                      lateral(35, end-50, end-8, z, z+s["plug"]),
                      lateral(radius, start-length, start, z-radius, z+radius),
                      lateral(s["pilot"], start-3, start, z-s["pilot"], z+s["pilot"])):
            clear(prism, fixed + [q for q in surroundings if q is not guide and q.solid is not motor],
                  "lateral removal after strip-down")
        print(f"X{x:+g} both seats supported, motor gap {gap:.2f}, back after 37 mm {back:.2f}")


if __name__ == "__main__":
    main()
