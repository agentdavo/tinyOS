# SPDX-License-Identifier: MIT OR Apache-2.0
"""Alternative steel structural ties below an independently supported liner."""
import math
import mill_plates as p
from netgen.occ import Cylinder, Pnt, Vec

def ties(layout):
    if layout=='open':return []
    shop=p.Shop()
    cs,sn=math.cos(p.SLOPE),math.sin(p.SLOPE)
    # The underside stays on the original web edges. Preserve 5 mm normal
    # clearance to the flow surface for the sheet and isolating gap.
    if layout=='caps':
        strips=[(-74,42,244),(156,272,231),(332,432,231)]
    elif layout in ('diaphragm','g50'):
        strips=[(-118,78,244),(110,432,231)]
    elif layout in ('flat','brace'):
        strips=[(-118,78,244),(110,222,231)]
    elif layout=='boxed':
        strips=[(-168,82,244),(106,432,231)]
    else:raise ValueError(layout)
    # Keep the underside and the in-plane cut pattern identical when the
    # sheet gauge changes. Translate the top surface along the plate normal.
    thickness=9.525 if layout=='g50' else 10
    def top(y):
        return y+(10-thickness)*sn, p.fall(y)-5/cs-(10-thickness)*cs
    for a,b,half in strips:
        shop.slant('base','Independent cross tie',thickness,'x',top(a),top(b),-half,half)
        piece=shop.pieces[-1]
        if layout in ('diaphragm','g50','boxed','flat','brace'):
            openings=[(-75,34),(38,34)] if layout!='boxed' else [(-108,36),(-8,40)]
            for station,r in (openings if a<0 else [(157,36),(311,58)]):
                if station>=b:continue
                for x in (-64,64):
                    y=station
                    z=p.fall(y)-5/cs
                    piece.solid-=Cylinder(Pnt(x,y-sn,z+cs),Vec(0,sn,-cs),r,12)
                    piece.holes.append((x+half,(y-a)/cs,r))
        assert len(piece.solid.solids)==1
    if layout in ('flat','brace'):
        shop.rect('base','Low rear deck',10,'z',DECK,-231,256,231,700,
                  [(x,y,52) for x in (-64,64) for y in (334,550)],
                  'Structural tie under the removable liner. Keep the top below the machined plane.')
    if layout=='boxed':
        # Tie the tall box walls across the back, below the shallow return.
        rear=math.radians(10)
        def face(y):return p.fall(450)+(y-450)*math.tan(rear)-5/math.cos(rear)
        shop.slant('base','Rear cross tie',10,'x',(478,face(478)),(674,face(674)),-231,231)
    if layout=='brace':
        # 45 degree shear plates in plan beside the tunnel. Miter both ends
        # for full contact in the ideal weld model. Access from above.
        for sign in (-1,1):
            w=10*math.sqrt(2)
            shop.plate('base','Diagonal shear web',274,'z',-580,
                       [(sign*x,y) for x,y in [(146,-8),(146+w,-8),(244,90-w),(244,90)]],
                       note='10 mm in plan with 45 degree end mitres. FE volume only.')
    return shop.pieces

# Heights relative to the finished A and side-wall seats. The deck bears
# directly on the tunnel webs and rear wall. No coolant hardware in this part.
DECK=p.JOINT-24

def flat_bed(shop):
    # Rebuild the cut outlines as well as the solids so laser patterns agree.
    for item in shop.pieces[:]:
        if item.part!='base':continue
        name=item.name
        if name=='Centre side':
            outline=[(101,-580),(700,-580),(700,p.JOINT-12),(92,p.JOINT-12),
                     (92,p.fall(92)),(101,p.fall(92)-12)]
        elif name=='Floor rib, long':
            top=p.fall(p.LIP)-15/math.cos(p.SLOPE)
            knee=p.LIP+(DECK-top)/math.tan(p.SLOPE)
            outline=[(-315,-580),(685,-580),(685,DECK),(knee,DECK),
                     (p.LIP,top),(p.LIP,p.CEILING-8),(-315,p.CEILING-8)]
        elif name in ('Back','Floor rib, cross'):
            if max(z for _,z in item.flat)<=DECK:continue
            outline=[(x,min(z,DECK)) for x,z in item.flat]
        else:continue
        shop.pieces.remove(item)
        shop.plate('base',name,item.t,'x' if name in ('Centre side','Floor rib, long') else 'y',
                   item.at0,outline,item.holes,note='Low profile for face machining. '+item.note)
