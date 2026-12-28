# SPDX-License-Identifier: MIT OR Apache-2.0
"""Write only new 3a files. STEP exchange, edge-incidence and geometric comparison."""
from front_check import states,bbox
from front_cad import *
from pathlib import Path
import re,csv
import numpy as np
from collections import Counter

dest=p.b.root/'build/spindle/3a'
def bounds(q):
    # OCCT Bnd_Box may include whole untrimmed support surfaces. Use evaluated trimmed edges.
    # Uniform sampling with 96 subdivisions includes quarter points of complete circles.
    values=[]
    for e in q.edges:
        a,b=e.parameter_interval
        if not b>a:continue
        pts=[np.array(list(e.Value(t))) for t in (a,(a+b)/2,b)]
        values.extend(pts)
        if max(abs(pts[0]+pts[2]-2*pts[1]))>1e-9:
            values.extend(list(e.Value(a+(b-a)*i/96)) for i in range(1,96))
    v=np.array(values)
    return np.r_[v.min(0),v.max(0)]

def exchange(q,file,labels):
    file.parent.mkdir(exist_ok=True,parents=True)
    q.WriteStep(str(file))
    data=file.read_text(encoding='latin1')
    data=re.sub(r"('Open CASCADE Shape Model',')[-0-9T:]+",r"\g<1>2000-01-01T00:00:00",data,count=1)
    # Give each STEP solid a stable instance label in addition to its assembly manifest.
    count=data.count('MANIFOLD_SOLID_BREP(')
    assert count==len(labels),(file,count,len(labels))
    ids=iter(labels)
    data=re.sub(r"MANIFOLD_SOLID_BREP\('[^']*'",lambda m:"MANIFOLD_SOLID_BREP('"+next(ids)+"'",data)
    file.write_bytes(data.encode('latin1'))
    back=o.OCCGeometry(str(file)).shape
    assert len(back.solids)==count==len(q.solids),(file,len(back.solids),count)
    v=abs(q.mass-back.mass)/q.mass
    # Whole assembly outermost faces are planar. For parts also compare trimmed edge samples.
    diff=(np.max(abs(bbox(back)-bbox(q))) if count>1 else max(abs(bounds(back)-bounds(q))))
    orient=re.findall(r"ORIENTED_EDGE\s*\([^,]*,\s*\*,\s*\*,\s*#(\d+),\s*\.(T|F)\.",data)
    # STEP FACE_BOUND with orientation F reverses the complete loop, including every use.
    loops=dict(re.findall(r"#(\d+)\s*=\s*EDGE_LOOP\('[^']*',\(([^)]*)\)",data))
    rev={e for i in re.findall(r"FACE_(?:OUTER_)?BOUND\('[^']*',\s*#(\d+),\s*\.F\.",data)
         for e in re.findall(r"#(\d+)",loops[i])}
    uses=re.findall(r"#(\d+)\s*=\s*ORIENTED_EDGE\s*\([^,]*,\s*\*,\s*\*,\s*#(\d+),\s*\.(T|F)\.",data)
    assert len(uses)==len(orient)
    edges=Counter((idx,'T' if (sign=='T')!=(eid in rev) else 'F') for eid,idx,sign in uses)
    bad=sum(1 for (idx,sign),n in edges.items() if n!=1 or (idx,'F' if sign=='T' else 'T') not in edges)
    good=(bad==0 and len(edges)>0 and data.count('CLOSED_SHELL(')==count and
          len(back.shells)==count and v<1e-5 and diff<.01 and all(s.mass>0 for s in back.solids))
    print(file.name,count,round(v,9),round(diff,7),len(edges),bad,good,flush=True)
    return (file.relative_to(dest).as_posix(),count,q.mass,back.mass,v,diff,len(edges),bad,good)

def write():
    parts=set()
    result=[]
    manifest=[]
    for state in states:
        a=assembly(state)
        for name,label,c,k,s in a:
            tag=name+('_'+state if name in ('return_spring','garter','reaction_pack') and state!='milling' else '')
            if tag not in parts:
                result.append(exchange(s,dest/'parts'/(tag+'.step'),[label]))
                parts.add(tag)
            manifest.append((state,label,tag,k,palette[c],*list(s.center),s.mass))
        result.append(exchange(Compound([u[-1] for u in a]),dest/(state+'.step'),[u[1] for u in a]))
    for file,head,items in [
        ('readback.csv','STEP solids volume_mm3 reread_mm3 relative_error sampled_box_max_mm edge_uses bad_uses passed',result),
        ('instances.csv','state label file material_or_type colour_hex centroid_x_mm centroid_y_mm centroid_z_mm volume_mm3',manifest)]:
        with (dest/file).open('w',encoding='utf8',newline='') as f:
            w=csv.writer(f)
            w.writerow(head.split())
            w.writerows(items)
    print('parts',len(parts),'failures',[x[0] for x in result if not x[-1]])
    assert all(x[-1] for x in result)
if __name__=='__main__':write()
