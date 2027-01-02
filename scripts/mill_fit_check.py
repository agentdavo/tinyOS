# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent bench checks. Test tool envelopes, not fastener strength or preload."""
from collections import Counter
from math import hypot, pi, cos, sin
import mill_plates as p
import mill_structure as ms
import mill_trunnion as tr
import mill_c_table as ct


def check(radius=p.TABLE):
    a, c = tr.parts(), ct.parts(radius)
    plate, = (part.solid for part in c if part.name=="Platen, C")
    print("Platen diameter, kg, polar kg m^2",2*radius,plate.mass*7.85e-6,plate.inertia[2,2]*7.85e-12)
    shop = p.Shop(True, True)
    p.cradle(shop, ms.DESIGN)
    ct.floor_bores(shop.pieces)
    # A Ø19 counterbore must stay clear of the thicker cheek weld.
    assert 80-ms.DESIGN['yside']-max(abs(y) for x,y in ct.SEATS)-9.5>=4
    land = ms.DESIGN.get("floor_land", p.ARM_OUT - 1.6 * ms.DESIGN["cradle"])
    assert land - max(abs(x) for x,y in ct.PEDESTAL) - 2.5 >= 4
    counts = Counter()
    def clear(label, tool, parts):
        counts[label] += 1
        lo, hi = tool.bounding_box
        for item in parts:
            l, h = item.solid.bounding_box
            if any(min(hi[j], h[j])-max(lo[j], l[j]) < 1e-5 for j in range(3)):
                continue
            clash = (tool * item.solid).mass
            assert clash < 1e-3, (label, item.name, clash)

    # Test insertion up to the back of each head and a straight bit extension.
    # The housing is absent for the flange screws. Tie rods go in before rear gear.
    for s in (-1, 1):
        shaft = [q for q in a if q.name.endswith("flanged journal")]
        housings = [q for q in a if q.name in ("Left cartridge", "Right cartridge", "Inner locknut")]
        for yz in p.flange_holes():
            clear("A flange Ø17", tr.ring(yz, 8.5, 0, s*259, s*525), shaft)
        for i in range(8):
            yz = (67.25*cos(i*pi/4), p.PIVOT+67.25*sin(i*pi/4))
            clear("A retainer Ø8.6", tr.ring(yz, 4.3, 0, s*375, s*500), housings)
        # Pre-installed studs end at -51. Nut and washer pass sideways over them.
        for x,y in p.A_FEET:
            low, high = sorted((y-13 if y>0 else y+13, 90 if y>0 else -90))
            clear("A foot side entry 26 × 30", p.box(s*x-13, low, -65, s*x+13, high, -35), housings)
            assert -51+10 < -34
    def pick(*names):
        return [q for q in c if q.name in names]
    rings = pick("ZKLDF120 inner, C", "ZKLDF120 outer, C", "Drive hub, C")
    for i, xy in enumerate(ct.pitch(67.5, 24)):
        if i%12:
            clear("C inner Ø10.4", p.rod("z",xy,5.2,-150,-63.8),rings)
    for i, xy in enumerate(ct.pitch(97.5, 24, .5)):
        if i%8:
            clear("C outer Ø10.4",p.rod("z",xy,5.2,-36.2,45),rings+pick("Locating body, C"))
    for xy in ct.pitch(38, 8, .5):
        clear("C face Ø13.4",p.rod("z",xy,6.7,-8.5,50),pick("Platen, C"))
    for xy in ct.SEATS:
        clear("C seat Ø17",p.rod("z",xy,8.5,-260,-163),shop.pieces)
    assert list(counts.values()) == [16,16,8,22,21,8,8]
    print("Tool paths (mm)",counts)

    for xy in ct.pitch(122.5,12,.5):
        clear("Scale bench driver",p.rod("z",xy,2.9,-90,-43),pick("Platen, C","Scale, C"))
    for xy in ct.PEDESTAL:
        clear("Reader base",p.rod("z",xy,4.5,-101,20),pick("Reader pedestal, C")+shop.pieces)
    for y in (-12,14):
        clear("Reader bit",p.rod("z",(131.1,y),3,-110,-55.6),pick("Reader pedestal, C"))
    for x,y in ct.PEDESTAL:
        clear("Drive reader base",p.rod("z",(-x,-y),4.5,-101,20),pick("Reader pedestal, C")+shop.pieces)
    for y in (12,-14):
        clear("Drive reader bit",p.rod("z",(-131.1,y),3,-110,-55.6),pick("Reader pedestal, C"))
    for xy in ct.GUIDES:
        clear("Lock stud before face",p.rod("z",xy,4,-48,25),pick("Locating body, C","Reader pedestal, C"))
    assert sum(counts.values())==127
    print("Driver checks including scale, both heads and lock",sum(counts.values()))
    for r,n,depth in ct.FIXTURE:
        for xy in ct.pitch(r,n):
            clear("Fixture threads",p.rod("z",xy,4,-depth,20),c)
    for xy in ct.DATUM:
        clear("Fixture pin",p.rod("z",xy,4,-10,20),c)
    # Example fixture stack for the 4 mm gear. Full Ø22 cap within nose envelope.
    axis=(0,0)
    blank=p.rod("z",axis,22,114,118)-p.rod("z",axis,8,113,119)
    half=p.HOB_MANDREL["flat"]/2
    for x in (-half-5,half):
        blank += p.rod("z",axis,8,114,118)*p.box(x,-10,113,x+5,10,119)
    mandrel,pin,cap,draw=p.hob_stack()
    clear("Torque pin",pin.solid,c+[mandrel])
    washer,screw=cap.solid,draw.solid
    clear("Mandrel",mandrel.solid,c)
    clear("Blank",blank,[mandrel])
    clear("Clamp",screw,[mandrel]+c)
    assert (screw*washer).mass<1e-4 and (screw*blank).mass<1e-4
    print("Platen outer edge / radial ring cover / nominal ride",radius-124,radius-127.4,128.1-127.3)
    # Smallest pass-throughs on the bench, with no bearing or nut in place.
    for s in (-1,1):
        shoulder = 47.1 if s<0 else 45
        for name in ("Outer retainer","Clamp bridge"):
            clear(name+" shoulder passage",tr.ring(tr.axis,shoulder,0,s*271,s*295),
                  [q for q in a if q.name == name])

    # Rotational union of moving C components. Fill the fastener holes and include
    # bolt heads. All moving features lie inside these bodies of revolution.
    zones = [(0,ct.ROTOR_R,ct.ROTOR_BOTTOM,ct.ROTOR_TOP),
             (0,58.5,ct.ROTOR_TOP,-69),(0,59.995,-69,-30),(60,79.5,-70,-30),
             (0,79,-30,-16),(0,radius,-16,0),(80,radius,-24,-16),
             (111,radius,-30,-24),(111,127.4,-46,-30),(111,117,-51,-44)]
    for ri,ro,z0,z1 in zones:
        sweep = p.rod("z",(0,0),ro,z0,z1)
        if ri:
            sweep -= p.rod("z",(0,0),ri,z0-1,z1+1)
        clear("C full turn",sweep,[q for q in c if q.role=="stationary"]+shop.pieces)
    print("C full turn, zones clear",len(zones))
    # Space for straight lead and hose runs up to the service loop.
    clear("C cable", p.box(-14,-138,-107,14,-67,-98), c+shop.pieces)
    for y in (-12,12):
        # Pass the straight tails through the pedestal. Turn up inside the
        # knee instead of passing through its inclined inner plate.
        clear("C hose",p.rod("x",(y,-82),6,-147.5,-133),c+shop.pieces)
        clear("C rise",p.rod("z",(-147.5,y),5,-82,-60),c+shop.pieces)
        # End spheres bound the mitres for a compact OD10 rigid offset.
        # Keep the stock Ø12 service envelope along the straight sections.
        from netgen.occ import Sphere,Pnt
        for z in (-82,-60):
            clear("C elbow",Sphere(Pnt(-147.5,y,z),5),c+shop.pieces)
        clear("C exit",p.rod("x",(y,-60),6,-160,-147.5),c+shop.pieces)
    clear("Lock feed",p.rod("y",(0,-68),4,128,154),c+shop.pieces)
    # Translation of constant-section annuli. Test sliding fits and stop
    # at both endpoints. Compressible spring stack envelopes are excluded.
    from netgen.occ import Vec
    moving=pick("Lock piston, C","Lock facing, C")
    fixed=[q for q in c if q not in moving and q.name!="Lock return, C"]
    for lift in (0,ct.CLAMP_GAP,.65):
        for item in moving:
            clear("Lock lift",item.solid.Move(Vec(0,0,lift)),
                  fixed if lift<=ct.CLAMP_GAP else [q for q in fixed if q.role=="stationary"])
    facing,=pick("Lock facing, C")
    assert abs(plate.bounding_box[0][2]-facing.solid.bounding_box[1][2]-ct.CLAMP_GAP)<1e-5
    assert len(pick("Lock return, C"))==6 and len(pick("Lock travel stop, C"))==2
    # Lower-bound radius. P in bar, area in mm2, return plus seal allowance in N.
    area=pi*(ct.PISTON[1]**2-ct.PISTON[0]**2)
    net=12*.1*area-1000
    dry=net*.10*ct.TRACK[0]/1000
    assert dry>2*300*.13 and dry*.3<300*.13
    print("Lock area mm2, thrust N, dry / contaminated Nm",area,net,dry,dry*.3)
    assert ct.ROTOR_BOTTOM - (-94) > 1.4 and -70 - ct.MOTOR_TOP >= 1.5
    assert max(hypot(*xy) for xy in ct.SEATS if abs(xy[0])==27)+5 < 62.5
    def kg(q):
        return ct.MOTOR_KG.get(q.name,q.solid.mass*7.85e-6)
    inertia = .00092 + sum((q.solid.inertia[2,2]+q.solid.mass*hypot(
        q.solid.center[0],q.solid.center[1])**2)*7.85e-12
        for q in c if q.role=="rotating" and q.name not in ct.MOTOR_KG)
    assert inertia + .036 <= .18
    print("C polar estimate excluding fixture, kg m^2",inertia)
    items = shop.pieces + c
    mass = sum(kg(q) for q in items)
    g = [sum(kg(q)*.00981*(q.solid.center[i]-origin)
             for q in items) for i,origin in ((1,0),(2,p.PIVOT))]
    moment=sum(kg(q)*1e-6*(q.solid.inertia[0,0]/q.solid.mass+
               q.solid.center.y**2+(q.solid.center.z-p.PIVOT)**2) for q in items)
    print("A load excluding symmetric shafts, kg and N m",mass,hypot(*g),"kg m2",moment)
    assert moment<1.55
    assert hypot(*g) < 71
    # Cold nominal, unsigned grip in tapped material and bottom allowance in mm.
    for joint, length, stack, depth in [
        ("A flange",25,259-248,19),("A cap through",90,375-290,6),
        ("Scale",13,7,9),("Reader base",16,8,10),("Mandrel",150,134,18),
        ("C seat",65,163-109,13),("C platen",20,12-8.5,19),
        ("C inner",45,63.8-30,13),("C outer",30,56-36.2,13)]:
        engaged = length-stack
        print(joint, "overlap / reserve", round(engaged,2),round(depth-engaged,2))
        assert 0 < engaged < depth
    print("Nominal checks only. See machines/FITS.md for unresolved release gates.")


if __name__ == "__main__":
    for radius in (p.TABLE,):
        check(radius)
