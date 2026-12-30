# SPDX-License-Identifier: MIT OR Apache-2.0
"""A-axis design envelopes, mm. X measured from the centre of the table."""
import math

import mill_plates as p

P = p.PIVOT
pitch, count, width = 8, 150, 50
teeth, gear = (108, 18), 6
R, r = (n*pitch/(2*math.pi) for n in teeth)


def length(c):
    a = math.asin((R-r)/c)
    return 2*c*math.cos(a) + math.pi*(R+r) + 2*a*(R-r)


def centres():
    low, high = R+r, count*pitch/2
    for _ in range(60):
        c = (low+high)/2
        if length(c) < count*pitch:
            low = c
        else:
            high = c
    return c


C = centres()
motor = math.sqrt(C*C-270**2), P-270
# Convex guard around the wheel and the tension-adjustable pinion carrier.
def outline(offset):
    points = [(offset*math.cos(i*math.pi/24), P+offset*math.sin(i*math.pi/24)) for i in range(48)]
    points.extend((motor[0]+u*(offset-92),motor[1]+v*(offset-92)) for u in (-1,1) for v in (-1,1))
    def hull(pts):
        path = []
        for x,y in pts:
            while len(path)>=2:
                (a,b),(c,d) = path[-2:]
                if (c-a)*(y-b) > (d-b)*(x-a):
                    break
                path.pop()
            path.append((x,y))
        return path[:-1]
    return hull(sorted(points))+hull(sorted(points,reverse=True))


plate = outline(149)
axis = (0,P)


def ring(at, ro, ri, x, end):
    a,b = sorted((x,end))
    out = p.rod("x", at, ro, a,b)
    if ri:
        out -= p.rod("x",at,ri,a-1,b+1)
    return out


def belt(extra):
    # External common tangents, including both wrap arcs.
    phi = math.atan2(motor[1]-P,motor[0])
    theta = math.acos((R-r)/C)
    path = []
    for (y,z),radius,a,b in ((axis,R,theta,2*math.pi-theta),(motor,r,-theta,theta)):
        for i in range(49):
            t = phi+a+(b-a)*i/48
            path.append((y+(radius+extra)*math.cos(t),z+(radius+extra)*math.sin(t)))
    return path


def block(side, detailed=True):
    # Integral 35 mm foot. Wrench pockets open through the front and back.
    a,b = p.A_RIGHT if side>0 else p.A_LEFT
    part = p.box(a,-80,-55,b,80,105) + p.box(a,-60,-90,b,60,-55)
    if not detailed:
        return part
    end = 338 if side>0 else 316
    part -= ring(axis,62.5,0,side*289,side*end)
    part -= ring(axis,53,0,side*end,side*386)
    for sign in (-1,1):
        for x in (309,366):
            lo,hi = sorted((sign*36,sign*81))
            part -= p.box(side*x-15,lo,-67,side*x+15,hi,-34)
            part -= p.rod("z",(side*x,sign*49),6.75,-91,-66)
    return part


def parts():
    """One solid per BOM entry, shared by both viewers and the STEP export."""
    out = []
    def add(name, body, spec, note="", role="fixed", kind="bought"):
        lo,hi = body.bounding_box
        a,b,c = [round(hi[i]-lo[i],2) for i in range(3)]
        item = p.Piece("trunnion",name,kind,a,body,[(0,0),(b,0),(b,c),(0,c)],stock=spec,note=note)
        item.role = role
        out.append(item)

    for s, label in ((1,"Right"),(-1,"Left")):
        def ann(ro,ri,a,b):
            return ring(axis,ro,ri,a*s,b*s)
        end = 338 if s>0 else 316
        bore = 0
        body = block(s)
        clear_bore = 49 if s < 0 else 46
        cap = ann(62.5,54,290,294)+ann(72,clear_bore,284,290)
        # Rear service access bypasses the rotor and the clamp track.
        for j in range(8):
            a = j*math.pi/4
            yz = (67.25*math.cos(a),P+67.25*math.sin(a))
            body -= ring(yz,2.75,0,s*289,s*386)+ring(yz,4.5,0,s*375,s*386)
            cap -= ring(yz,2.5,0,s*283,s*291)
            add("Retainer tie",ring(yz,2.5,0,s*285,s*375)+ring(yz,4.25,0,s*375,s*380),
                "M5 × 90, Ø134.5 PCD","From rear before labyrinth and encoder. Verify 5 mm effective engagement and preload.","tie")
        add(label+" cartridge", body, "Normalised C45, 160 × 195 incl. foot",
            "Finish bore and sole together. Four M12 side-access seats. Align both cartridges before pinning.",kind="milled")
        for x,y in p.A_FEET:
            at = (s*x, y)
            add("Foot stud", p.rod("z",at,6,-107,-51), "M12 × 56 stud",
                "Pre-fit to bed. Lower supported assembly over studs. Confirm 17 mm engagement.")
            add("Foot washer",p.rod("z",at,11,-67,-65)-p.rod("z",at,6.5,-68,-64),
                "Hardened Ø22/13 × 2","Check washer bearing pressure and edge.")
            hexagon = [(s*x+6*math.sqrt(3)*math.cos(j*math.pi/3),
                        y+6*math.sqrt(3)*math.sin(j*math.pi/3)) for j in range(6)]
            add("Foot nut",p.poly(hexagon,"z",-65,10)-p.rod("z",at,6,-66,-54),
                "M12, 18 AF × 10","Side entry above stud. Use calibrated offset tool before covers.")
        shaft = ann(40,bore,244,248)+ann(66,bore,248,270)+ann(45,bore,270,294)+ann(40,bore,294,end)+ann(35,bore,end,end+32)
        shaft += ann(82,66,260,270)
        if s>0:
            shaft += ann(27.5,0,370,478)
        else:
            shaft += ann(47.1,45,289,294)  # NU 1016 db >= 94, pass through cap and yoke
            shaft += ann(27.5,0,348,478)
            shaft -= ann(20,0,243,479)
        for y,z in p.flange_holes():
            shaft -= ring((y,z),5.5,0,s*247,s*271)
            shaft -= ring((y,z),9,0,s*259,s*271)
            add("Flange screw",ring((y,z),5,0,s*234,s*259)+ring((y,z),8,0,s*259,s*269),
                "M10 × 25 socket head","Ø112 PCD. Fit from the outside before installing bearing and housing.","bolt")
        add(label+" flanged journal",shaft,"42CrMo4 QT, ground seats",
            "Integral Ø164 × 10 dry rotor" if s>0 else "Integral Ø164 × 10 dry rotor, Ø40 service passage for the C motor and cooling", "shaft","turned")
        if s>0:
            for i in (294,316):
                add("Locating bearing",ann(62.5,40,i,i+22),"SKF 7016 ACD · 25° · P4A","Order a matched DB pair. Preload class A for screening.","bearing")
        else:
            add("Floating bearing",ann(62.5,40,294,316),"SKF NU 1016","Centre the internal axial travel at assembly. Qualify hot and cold radial play.","bearing")
        add("Ground abutment",ann(44 if s<0 else 46,35,end,end+4),
            "Ø88 × Ø70 × 4" if s<0 else "Ø92 × Ø70 × 4","Check ring land and locknut face contact.","shaft","turned")
        add("Inner locknut",ann(50,35,end+4,end+32),"SKF KMT 14 · M70×2","Lock on the bench before inserting the cartridge in the bed.","shaft")
        add("Rear labyrinth",ann(53,28.5,375,385),"Ø106 × 10 seal envelope","Provide drain and a ground running land.","seal","turned")
        add("Outer retainer",cap,"Steel, stepped",
            "Seat against the outer ring. Set cap depth from measured stack.","seal","turned")
        if s<0:
            add("Output encoder",ann(57.5,27.5,389,399),"RESA30 Ø115 envelope","Independent output position. Reserve a separate receiver.","encoder")
            add("Readhead",p.box(-402,-16,84,-386,16,97),"BiSS-C head envelope","Final read gap from supplier drawing.","seal")
        # Annular, opposed, dry friction faces. Floating reaction shell is
        # torque keyed to the fixed cartridge and self-centres on the rotor.
        add("Split reaction cheek",ann(89,67,249,257),"Steel, two halves","Fit after bolting the shaft.","yoke","turned")
        bridge = (ann(89,84,257,271) + ann(89,82,271,273) + ann(84,82,273,274)
                  + ann(84,80,274,282) + ann(84,clear_bore,282,283.6) + ann(84,73,283.6,289.6))
        add("Clamp bridge",bridge,
            "Steel annular yoke","Axial float and torque keys required. Seal, drain and monitor release.","yoke","turned")
        for x,role in ((257,"padIn"),(270.2,"padOut")):
            add("Dry friction ring",ann(81,67,x,x+2.8),"Ø162/134 × 2.8","Replaceable lining. Verify dry friction, wear and shear stiffness.",role)
        add("Apply piston",ann(78,64,273,279),"Ø156/128 annular piston","35 bar applied, spring return. Hydraulic ports and seals omitted.","piston","turned")
        # Independent contraction sleeve grips the centred yoke OD after pad seating.
        # Released clearance shown. Seals, torque keys and pressure feed omitted.
        add("Axial lock sleeve",ann(86,84.05,275,289),"Split sleeve, Ø168.10 released",
            "Contract onto the seated bridge. Vent before pad release. Verify thrust and slip.","lock","turned")
        add("Axial lock housing",ann(90,86,274,290),"Cartridge-mounted pressure collar",
            "Anchor to cartridge corners. Detail split, pressure chamber and mounting before manufacture.","collar","turned")
    # Twin mirrored pinion cartridges. X increases outboard in this loop.
    for s in (-1,1):
        def slab(a,b):
            return min(s*a,s*b)
        def cyl(at,ro,ri,a,b):
            return ring(at,ro,ri,s*a,s*b)
        def prism(path,a,b):
            return p.poly(path,"x",slab(a,b),b-a)
        def rect(a,b,y0,z0,y1,z1):
            x = slab(a,b)
            return p.box(x,y0,z0,x+b-a,y1,z1)
        y,z = motor
        shop = p.Shop()
        shop.plate("trunnion","Belt backplate",12,"x",slab(405,417),plate,[(0,P,34),(y,z,32)],
                   "S355. Finish bearing cartridge slots and rail fixings after welding.")
        shop.pieces[-1].role = "fixed"
        out.extend(shop.pieces)
        for cy,cz in ((39,-141),(120,-163)):
            add("Backplate stand-off",rect(388,405,cy,cz-24,cy+36,cz+24),"S355, bed mounting rail",
                "Bolt through to a backing plate before fitting the covers.","fixed","milled")
        # Recess both cheeks to leave a 12 mm web. Teeth represented by
        # smooth pitch envelopes. Middle plane common to the two pulleys.
        wheel = cyl(axis,R-2.2,27.5,421,475)
        for a,b in ((420,442),(454,476)):
            wheel -= cyl(axis,R-14,48,a,b)
        add("108T wheel",wheel,"6082-T6, 8 mm pitch, 50 mm belt",
            "High-friction hub. Confirm bidirectional capacity, rim and tooth profile.","wheel")
        add("18T pinion",cyl(motor,r-2.2,12.5,421,475),"Integral or interference-fit steel pinion",
            "Ø25 journal. Fit flanges and check minimum tooth count for the selected belt.","pinion")
        for at,rad,role in ((axis,R,"wheel"),(motor,r,"pinion")):
            add("Pulley index",cyl((at[0],at[1]+rad-8),2,0,475,476),"Index marker",role=role)
        add("Synchronous belt",prism(belt(4),423,473)-prism(belt(-2),422,474),
            "Gates 1200-8MGT-50","150 teeth. Nominal centre %.2f mm. Paired eccentric take-up."%C,"belt")
        add("Pinion spindle",cyl(motor,12.5,0,402,519),"Ø25 bearing seats","No belt tension through servo bearings.","pinion","turned")
        for a in (402,479):
            add("Pinion support",cyl(motor,26,12.5,a,a+15),"6205 size, 25 × 52 × 15","Select fit and life at full belt tension.","bearing")
            add("Take-up cartridge",cyl(motor,32,26,a,a+15),"Eccentric adjuster envelope","Clock both ends together. Realign coupling after setting tension.","seal","turned")
        add("Outer carrier",prism(plate,479,491)-cyl(motor,32,0,478,492)-cyl(axis,34,0,478,492),
            "S355, removable","Dowel both cheeks in one setup. Provide stiff cross ties.","guard","milled")
        add("End cap",cyl(axis,45,24 if s<0 else 0,491,496),"Ø90 × 5","Left side needs a service gland.","seal","turned")
        add("Belt guard",prism(plate,417,479)-prism(outline(145),416,480),
            "Perimeter shroud, 4 mm","Close before enabling. Service with the axis supported.","guard")
        add("Motor coupling",cyl(motor,36,0,497,564)-cyl(motor,12.5,0,496,519)-cyl(motor,14.01,0,542,565),
            "Zero-backlash disc coupling","Specify ≥40 Nm peak and ≥40 kNm/rad, verify bores.","pinion")
        add("Motor shaft",cyl(motor,14.01,0,542,580),"Ø28.02 shaft envelope","Check extension and shoulder from motor STEP.","pinion")
        add("Adapter bell",cyl(motor,56,40,491,568)+cyl(motor,89,40,568,580),
            "Steel, mounting envelope","Pilot to actual motor. Support outboard weight from bed.","fixed","turned")
        # Remove the shelf before withdrawing the coupled motor axially.
        shelf = p.Shop()
        shelf.rect("trunnion","Motor shelf",10,"z",-346,slab(388,806),y-65,slab(388,806)+418,y+65,
                   note="Bolt to bed through the two gussets. Shim under the motor feet without preloading the coupling.")
        for v in (y-64,y+54):
            shelf.plate("trunnion","Shelf gusset",10,"y",v,[(s*x,h) for x,h in ((388,-346),(806,-346),(388,-506))],
                        note="S355. Weld to shelf on bench. Drill the bed interface after trial alignment.")
        for piece in shelf.pieces:
            piece.role="fixed"
            out.append(piece)
        add("Servo and fan",rect(580,923,y-91,z-91,y+91,z+91),
            "D100 · 182 square × 343 reserved","Teknic IPHP fan motor used for sizing only. Require compatible EtherCAT servos and independent holding brakes.","servo")
    return out
