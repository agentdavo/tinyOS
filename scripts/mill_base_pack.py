# SPDX-License-Identifier: MIT OR Apache-2.0
"""Number the low-bed study blanks. Millimetres, laser engraving on a separate layer."""
import csv
import json
from itertools import combinations
from netgen.occ import Compound
from pathlib import Path
import math
import mill_plates as p
import mill_structure as ms
import mill_joints as joints
from mill_bed_ties import flat_bed, ties

OUT=Path('build/low-bed')
# One continuous open centreline per digit. No islands or closed cut paths.
DIGITS=[
 [(3,10),(1,10),(0,9),(0,1),(1,0),(5,0),(6,1),(6,9),(5,10),(4,10)],
 [(0,7),(3,10),(3,0)],
 [(0,8),(1,10),(5,10),(6,9),(6,7),(0,0),(6,0)],
 [(0,10),(6,10),(3,5.5),(5,5.5),(6,4.5),(6,1),(5,0),(0,0)],
 [(6,3),(0,3),(4,10),(4,0)],
 [(6,10),(0,10),(0,5.5),(5,5.5),(6,4.5),(6,1),(5,0),(0,0)],
 [(5,10),(2,10),(0,7),(0,1),(1,0),(5,0),(6,1),(6,4),(5,5),(1,5)],
 [(0,10),(6,10),(2,0)],
 [(3,5),(0,7),(0,9),(1,10),(5,10),(6,9),(6,7),(4,5.5),(0,3),(0,1),(1,0),(5,0),(6,1),(6,3),(4,4.5)],
 [(1,0),(4,0),(6,3),(6,9),(5,10),(1,10),(0,9),(0,6),(1,5),(5,5)]]
# The ledger is deliberately fixed. Appending blanks must never renumber a side.
ORDER=('Bottom|Outer side|Outer side|Ledge side|Ledge side|'
       'Wall back|Wall rib|Wall rib|Wall rib|Ledge slope|Ledge back|Ledge rib|Seat plate|A seat return|'
       'Wall back|Wall rib|Wall rib|Wall rib|Ledge slope|Ledge back|Ledge rib|Seat plate|A seat return|'
       'Front|Floor rib, cross|Floor rib, cross|Centre side|Centre side|Back|Floor rib, long|'
       'Floor rib, long|Floor rib, cross|Independent cross tie|Independent cross tie|Low rear deck').split('|')

def parts():
    shop=p.Shop(joints=True)
    d=dict(ms.DESIGN,independent_floor='flat')
    p.base(shop,d)
    flat_bed(shop)
    items=[q for q in shop.pieces if q.name not in ('Floor, front','Floor, rear','Back shelf')]+ties('flat')
    joints.join(items,p.seats(d),locating=d.get('locating',False))
    assert [q.name for q in items]==ORDER
    return items

def dxf(q,n,out=OUT,mark=None):
    u,v,h=mark or joints.mark(q,str(n))
    ox=min(x for x,y in q.flat)
    oy=min(y for x,y in q.flat)
    codes=[]
    def emit(*args):
        codes.extend(str(x) if not isinstance(x,float) else f'{x:.5f}' for x in args)
    emit(0,'SECTION',2,'HEADER',9,'$ACADVER',1,'AC1009',9,'$INSUNITS',70,4,0,'ENDSEC')
    emit(0,'SECTION',2,'TABLES',0,'TABLE',2,'LAYER',70,2)
    for layer,colour in [('CUT',7),('ENGRAVE',1)]:
        emit(0,'LAYER',2,layer,70,0,62,colour,6,'CONTINUOUS')
    emit(0,'ENDTAB',0,'ENDSEC',0,'SECTION',2,'ENTITIES')
    def lines(path,layer):
        for a,b in zip(path,path[1:]):
            if math.dist(a,b)<1e-5:continue
            emit(0,'LINE',8,layer,10,a[0]-ox,20,a[1]-oy,11,b[0]-ox,21,b[1]-oy)
    for loop in [q.flat,*q.slots]:
        lines(loop+loop[:1],'CUT')
    # Seat holes are drilled and reamed at final machining, after welding.
    holes=[] if q.name=='Seat plate' else q.holes
    for x,y,r in holes:emit(0,'CIRCLE',8,'CUT',10,x-ox,20,y-oy,40,r)
    for i,c in enumerate(str(n) if h else ""):
        path=[(u+(8*i+x)*h/10,v+y*h/10) for x,y in DIGITS[int(c)]]
        assert path[0]!=path[-1] and all(joints.inside(pt,q.flat) for pt in path)
        lines(path,'ENGRAVE')
    emit(0,'ENDSEC',0,'EOF')
    (out/f'{n}.dxf').write_text('\n'.join(codes)+'\n',encoding='ascii')
    return [round(u-ox,2),round(v-oy,2),h,len(holes),len(q.slots)]

def verify(items):
    # Finished geometry only. Check the actual tabbed solids, including the
    # cross-halves, instead of assuming the merged FEA volume proves fit.
    numbered=list(enumerate(items,101))
    corridor=p.box(-p.TUNNEL,-330,-580,p.TUNNEL,700,p.CEILING)
    for n,item in numbered:
        q=item.solid
        assert len(q.solids)==1,n
        high=q.bounding_box[1].z
        if n in (113,122):
            assert abs(high-p.JOINT)<1e-4,n
        else:
            assert high<p.JOINT-2,n
        if item.name not in ('Front','Bottom'):
            assert (q*corridor).mass<.01,(n,'conveyor')
    for (n,left),(m,right) in combinations(numbered,2):
        a,b=left.solid.bounding_box
        c,d=right.solid.bounding_box
        if any(min(h,k)-max(l,j)<.001 for l,h,j,k in zip(a,b,c,d)):continue
        assert (left.solid*right.solid).mass<.01,(n,m)
    Compound([q.solid for q in items]).WriteStep(str(OUT/'Low-bed.step'))

def viewer(blanks,offset=101,out=OUT,customize=lambda s:s):
    data=[]
    for n,q in enumerate(blanks,offset):
        x,y,h=joints.mark(q,str(n))
        strokes=[[(x+(8*i+u)*h/10,y+v*h/10) for u,v in DIGITS[int(c)]]
                 for i,c in enumerate(str(n))]
        data.append(dict(id=n,name=q.name,t=q.t,flat=q.flat,slots=q.slots,
                         holes=[] if q.name=='Seat plate' else q.holes,
                         strokes=strokes,mesh=ms.triangles(q.solid)))
    template=Path(__file__).with_name('mill_base_view.html')
    html=customize(template.read_text(encoding='utf8'))
    for n in ['three.min.js','OrbitControls.js']:
        html=html.replace('/*'+n+'*/',(Path('machines/vendor')/n).read_text(encoding='utf8').replace('</script>',r'<\/script>'))
    (out/'Base.html').write_text(html.replace('/*BLANKS*/',json.dumps(data)),encoding='utf8')

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    blanks=parts()
    verify(blanks)
    viewer(blanks)
    with (OUT/'parts.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['ID','Name','X centre','Y centre','Z centre','Finished mm','DXF width','DXF height','Mark X','Mark Y','Digit height','Laser circles','Slots','Quote sheet','Quote mm'])
        for n,q in enumerate(blanks,101):
            size=[round(max(z)-min(z),4) for z in zip(*q.flat)]
            centre=[round(x,2) for x in q.solid.center]
            quote={10:[301,9.525],12:[302,12.7],15:[393,15.875],20:[236,25.4],30:['','']}[q.t]
            w.writerow([n,q.name,*centre,q.t,*size,*dxf(q,n),*quote])
if __name__=='__main__':main()
