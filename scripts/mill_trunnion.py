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
        item.unit_mass = {"QTR stator":1.212, "QTR rotor":.401, "Wheel support":.386}.get(name)
        if name in ("108T wheel","A cooling jacket","Motor rear lid"):
            item.density = 2.7e-6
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
            shaft += ann(32.5,0,370,418)+ann(27.5,0,418,498)
        else:
            shaft += ann(47.1,45,289,294)  # NU 1016 db >= 94, pass through cap and yoke
            shaft += ann(32.5,0,348,418)+ann(27.5,0,418,498)
            shaft -= ann(20,0,243,499)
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
        add("Rear labyrinth",ann(53,33.5,375,385),"Ø106 × 10 seal envelope","Provide drain and a ground running land.","seal","turned")
        add("Outer retainer",cap,"Steel, stepped",
            "Seat against the outer ring. Set cap depth from measured stack.","seal","turned")
        if s<0:
            add("Output encoder",ann(57.5,32.5,389,399),"RESA30 Ø115 envelope","Independent output position. Reserve a separate receiver.","encoder")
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
        # Outboard bearing cups are removable so the sliding outer rings can
        # be aligned to the assembled main journals with the belt unloaded.
        add("Belt backplate",(prism(plate,425,437)+rect(425,437,-68,-198,80,-64))-cyl(motor,90,0,424,438)-cyl(axis,56,0,424,438),
            "S355, 12 mm","Finish the pilot after bedding both side pads.","fixed","milled")
        add("Bearing bridge pad",rect(388,425,95,-8,115,26),"Steel, ground",
            "Fit to reinforced wall land beside service window.","fixed","milled")
        for cy in (-44,56):
            add("Backplate stand-off",rect(388,425,cy-16,-190,cy+16,-146),"Steel, ground",
                "Through bolt to the lower side wall.","fixed","milled")
        add("Wheel bearing cup",cyl(axis,56,45,412,437)+cyl(axis,56,40,410,412)
            +cyl(axis,45,40,412,416)+cyl(axis,62,56,412,425),
            "Steel, sliding Ø90 seat","Align to main journals. Check radial play after fitting.","fixed","turned")
        add("Wheel bearing lid",cyl(axis,56,45,437,438)+cyl(axis,56,40,438,440),
            "Steel, relieved","Retain outer ring with ±2 mm axial float.","fixed","turned")
        add("Wheel support",cyl(axis,45,27.5,418,436),"SKF 6011-2RS1 · 55 × 90 × 18",
            "Sliding outer ring. No additional axial datum.","bearing")
        add("Wheel spacer",cyl(axis,32.5,27.5,436,441),"Ground steel",
            "Trap inner ring against Ø65 shoulder via clamped hub.","shaft","turned")
        # Recess both cheeks to leave a 12 mm web. Teeth represented by
        # smooth pitch envelopes. Middle plane common to the two pulleys.
        wheel = cyl(axis,R-2.2,27.5,441,495)
        for a,b in ((440,462),(474,496)):
            wheel -= cyl(axis,R-14,48,a,b)
        add("108T wheel",wheel,"6082-T6, 8 mm pitch, 50 mm belt",
            "High-friction hub. Confirm bidirectional capacity, rim and tooth profile.","wheel")
        add("18T pinion",cyl(motor,r-2.2,12.5,441,495),"Integral or interference-fit steel pinion",
            "Ø25 journal. Fit flanges and check minimum tooth count for the selected belt.","pinion")
        for at,rad,role in ((axis,R,"wheel"),(motor,r,"pinion")):
            add("Pulley index",cyl((at[0],at[1]+rad-8),2,0,495,496),"Index marker",role=role)
        add("Synchronous belt",prism(belt(4),443,493)-prism(belt(-2),442,494),
            "Gates 1200-8MGT-50","150 teeth. Nominal centre %.2f mm. Translate both pinion carriers and motor together."%C,"belt")
        add("Pinion spindle",cyl(motor,12.5,0,399,558),"Ø25 bearing seats",
            "Common shaft for rotor, pinion and brake.","pinion","turned")
        for a in (422,499):
            add("Pinion support",cyl(motor,26,12.5,a,a+15),"6205 size, 25 × 52 × 15",
                "Locate one ring set axially. Float opposite end.","bearing")
            add("Take-up cartridge",cyl(motor,32,26,a,a+15),"Piloted bearing insert",
                "Translate shells and motor as one. Dowel after alignment.","seal","turned")
        carrier = prism(plate,499,511)-cyl(motor,32,0,498,512)-cyl(axis,34,0,498,512)
        add("Outer carrier",carrier-rect(505,512,-170,142,170,182),
            "S355, removable","6 mm crown rebate for enclosure. Tie both cheeks together.","guard","milled")
        add("End cap",cyl(axis,45,24 if s<0 else 0,511,516),"Ø90 × 5","Left side needs a service gland.","seal","turned")
        add("Belt guard",prism(plate,437,499)-prism(outline(145),436,500),
            "Perimeter shroud, 4 mm","Close before enabling. Service with the axis supported.","guard")
        # Liquid-cooled sleeve, single circumferential pass with a solid dam.
        channel = cyl(motor,87,83,401,429)-rect(400,430,y+80,z-3,y+91,z+3)
        jacket = cyl(motor,90,80.03,393,437)-channel
        for dz in (-10,10):
            jacket -= p.rod("y",(s*405,z+dz),3,y+85,y+92)
        add("A cooling jacket",jacket,"Ø180 aluminium jacket, 2 × Ø6 ports",
            "Seal grooved liner to outer sleeve. Pressure and flow test independently.","fixed","turned")
        add("Motor rear lid",cyl(motor,80.03,0,393,397),"Aluminium","Provide sealed lead exit.","fixed","turned")
        add("QTR stator",cyl(motor,80,62.5,398.5,433),"Tecnotion QTR-A-160-34Z",
            "Ø160 envelope. Confirm actual gap, leads and bond line with OEM.","servo")
        add("QTR rotor",cyl(motor,62,55.5,403.5,428),"QTR-A-160-34Z, Ø111 bore",
            "Illustrative magnetic split. Use vendor paired geometry.","pinion")
        add("Rotor cup",cyl(motor,55.49,47,400,429)+cyl(motor,47,12.5,400,409),
            "Steel, ground","Balance with spindle and register rotor concentrically.","pinion","turned")
        add("Motor bearing cover",cyl(motor,80.03,32,434,437)+cyl(motor,45,32,422,434),
            "Steel, piloted","Check runout and rotor clearance under belt pull.","fixed","turned")
        add("Brake and feedback reserve",cyl(motor,61,12.5,516,570),"Ø122 × 54 allowance",
            "Independent brake and commutation encoder required. Envelope only.","servo")
        add("Motor bridge",rect(409,425,84,-351,288,-118)-cyl(motor,90,0,408,426),
            "S355, 16 mm","Translate motor module on bed pads to set belt tension.","fixed","milled")
        for cy,cz in ((105,-132),(265,-132),(105,-335),(265,-335)):
            add("Motor pad",rect(388,409,cy-14,cz-12,cy+14,cz+12),"Steel, ground",
                "Clamp to backed side wall.","fixed","milled")
    return out
