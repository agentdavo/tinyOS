# SPDX-License-Identifier: MIT OR Apache-2.0
"""Sensitivity checks at 120 mm. Spring multipliers are hypotheses, never CAD changes."""
import argparse
import json
import numpy as np
import ngsolve as ng
import mill_structure as ms
from mill_clamp_study import study
from mill_assembly import BUILD, group

# Travel shear for X and Y, annular C layer, non-travel Z guide stiffness.
COMBINED = dict(x=2, y=2, c=2, z=2)


def drive_trial():
    # Equivalent stiffness screen only. No claim of radial or motor clearance.
    def ratio(axis, extra, ear):
        a=1/ms.screw_stiffness(ms.FEED_REFERENCE["screw"],axis,extra)
        b=1/ms.screw_stiffness(40.,axis,extra)
        return (a+ear)/(b+ear/2)
    return dict(x=ratio("x",216-ms.SPAN["x"],0.),
                y=ratio("y",24,ms.FEED_REFERENCE["ear_um"]/1000),c=4.,z=1.)


def trial(parts, layers):
    for name, (body, across, travel, rates, drive) in layers.items():
        key = name[0]
        if key in ('x','y'):
            drive *= COMBINED[key]
        if key in ('z','c'):
            rates = tuple(k*COMBINED[key] for k in rates)
        layers[name] = body, across, travel, rates, drive


def screen(mesh,V,a,m,inv,law,kg,energy,strain,C,lam,rho,alpha,form,answer,ask,v,foot_term):
    # Use the identical linear mesh and loads as the mounted modal solve.
    ds = ng.ds('face')
    loads = []
    for i,coord in enumerate((ng.x,ng.y)):
        arm = coord-ng.Integrate(coord*ds,mesh)/ng.Integrate(ng.CF(1)*ds,mesh)
        moment = form(120*arm*v[2]/ng.Integrate(arm*arm*ds,mesh)*ds)
        f = ask[i].CreateVector()
        f.data = ask[i]+moment
        loads.append(f)

    def motion(inverse):
        g = ng.GridFunction(V)
        out = []
        for f in loads:
            g.vec.data = inverse*f
            out.append(ng.InnerProduct(f,g.vec)*1e6)
        return np.array(out)

    base = motion(inv)
    print("Linear baseline",base,flush=True)
    shaft = json.loads((BUILD.parent/'machines/trunnion_results.json').read_text())['psc40']['side']
    out = {}
    def record(name,values):
        assert np.all(values > 0) and np.all(values <= base+1e-4)
        out[name] = dict(frame=(1000/values).tolist(), withPSC=(1000/(values+1000/shaft)).tolist(),
                         saved=(base-values).tolist())
        print(name,out[name],flush=True)
    record('baseline',base)
    u = V.TrialFunction()
    eu,ev = strain(u),strain(v)
    tags = mesh.GetMaterials()

    # xx yy zz yz xz xy. Z travel is yz and is deliberately left unchanged.
    def addition(changes):
        def gain(n,j):
            if group(n)=='X slides' and j==5: return changes.get('x',1)-1
            if group(n)=='Y slides' and j==3: return changes.get('y',1)-1
            if group(n)=='Z slides' and j!=3: return changes.get('z',1)-1
            if n=='c': return changes.get('c',1)-1
            return 0.
        return sum(mesh.MaterialCF({n:gain(n,j) for n in tags})*C[j]*eu[j]*ev[j] for j in range(6))

    # Hypothetical series stiffness of a Y carrier half as compliant as today.
    screw = ms.screw_stiffness(ms.FEED_REFERENCE['screw'],'y',24)
    ear = ms.FEED_REFERENCE['ear_um']/1000
    half = (1/screw+ear)/(1/screw+ear/2)
    cases = [(key,{key:factor}) for key,factor in COMBINED.items()]
    cases.extend([('halfHousing',dict(y=half)),('combined',COMBINED)])
    for name,changes in cases:
        b = ng.BilinearForm(V,symmetric=True)
        b += addition(changes)*ng.dx
        b.Assemble()
        b.mat.AsVector().data += a.mat.AsVector()
        record(name,motion(b.mat.Inverse(V.FreeDofs(),inverse='sparsecholesky')))
        (BUILD/'fork_linear.json').write_text(json.dumps(out,indent=2))


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('order',choices=['linear','quadratic','cheeks','drives','carrier','feed','feed_free','lateral','lateral_free','precision','precision_free','deep','deep_free','pair','pair_free','neck','neck_free','span','span_free'])
    order = ap.parse_args().order
    BUILD.mkdir(exist_ok=True)
    ng.SetNumThreads(4)
    with ng.TaskManager():
        if order in ('feed','feed_free','lateral','lateral_free','precision','precision_free','deep','deep_free','pair','pair_free','neck','neck_free','span','span_free'):
            design={'precision':ms.PRECISION,'deep':ms.DEEP,'pair':ms.PAIR,'neck':ms.NECK,'span':ms.DESIGN,'lateral':ms.LATERAL,'feed':ms.FEED}[order.split('_')[0]]
            result=ms.solve(dict(design,indexed=not order.endswith('_free')),size=42,quiet=True,static_study=study)
            (BUILD/f'fork_{order}.json').write_text(json.dumps(result,indent=2))
        elif order=='cheeks':
            # Change only the thickness of both U profiles within the same envelope.
            def mass(parts, layers):
                print("Cradle including housings kg", sum(s.mass for s in parts['cradle'][0])*7.85e-6)
            result = ms.solve(dict(ms.FEED_REFERENCE,yside=20.),size=42,quiet=True,study_support=mass,static_study=study)
            (BUILD/'fork_cheeks.json').write_text(json.dumps(result,indent=2))
        elif order in ('quadratic','drives','carrier'):
            if order=='carrier':
                from mill_coupled import carrier_trial
                COMBINED=dict(x=1.,y=carrier_trial()['scale'],c=1.,z=1.)
                print('Trial stiffness ratios',COMBINED,flush=True)
            if order=='drives':
                COMBINED=drive_trial()
                print('Trial stiffness ratios',COMBINED,flush=True)
            result = ms.solve(ms.FEED_REFERENCE,size=42,quiet=True,study_support=trial,static_study=study)
            if order=='carrier': result['carrier']=carrier_trial()
            (BUILD/f'fork_{order}.json').write_text(json.dumps(result,indent=2))
        else:
            # Split the fill exactly as mill_assembly does, including material names.
            def support(parts,layers):
                solids, material = parts.pop('filling')
                for high,key in enumerate(('lower','upper')):
                    parts[key] = ([s for s in solids if (s.center.z>0)==bool(high)],material)
            ms.solve(ms.FEED_REFERENCE,size=48,quiet=True,study_support=support,assembly=screen)
