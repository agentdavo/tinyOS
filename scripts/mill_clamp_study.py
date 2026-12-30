# SPDX-License-Identifier: MIT OR Apache-2.0
"""Centred A-axis stiffness and strain energy by part. No changes to production CAD."""
import json
from pathlib import Path

import ngsolve as ng
import mill_structure as ms
from mill_stiffness import compliance


def study(mesh, v, form, answer, ask, contributions):
    # 1 N at Z120, counterforce on the table transferred to Z120 by a couple.
    C = compliance(mesh, v, form, answer, ask)
    result = {"compliance": C.tolist(), "um_per_kN": {}}
    for i, axis in enumerate((ng.x, ng.y)):
        f = ask[i].CreateVector()
        f.data = ask[i]
        area = ng.Integrate(axis * axis * ng.ds("face"), mesh)
        f.data += form(120 * axis * v[2] / area * ng.ds("face"))
        g = answer(f)
        total = float(ng.InnerProduct(g.vec, f)) * 1e6
        parts = contributions(g)
        parts["feet_and_residual"] = total - sum(parts.values())
        result["um_per_kN"]["xy"[i]] = parts
        print("Frame", "XY"[i], 1000/total, "N/um", flush=True)
    return result


def haunches(parts, layers):
    # Four 15 mm infills in the existing side plate planes. Preserve the
    # top and bottom edges. Keep 5 mm to the C housing and 12.6 to the table.
    solids, _ = parts["cradle"]
    body = solids[0]
    before = body.mass
    for sign in (-1, 1):
        profile = [(sign*x, z) for x,z in ((182,-42.6),(165,-42.6),(110,-93),(110,-109),(154.4,-109))]
        for y in (-80, 65):
            body += ms.plates.poly(profile, "y", y, 15)
    solids[0] = body.UnifySameDomain()
    print("Infill kg", (body.mass-before)*ms.plates.STEEL, flush=True)


def axial_lock(parts, layers):
    # Illustrative independently supported axial stops engaged after indexing.
    # A floating yoke cannot be credited with this stiffness.
    for name in ("aL", "aR"):
        solid, axis, travel, (normal, shear), drive = layers[name]
        layers[name] = (solid, axis, travel, (normal+500, shear), drive)


def rigid_table(parts, layers):
    # Artificial sensitivity limit. Leave the bed, housings and head unchanged.
    for name in ("table", "cradle"):
        solids, material = parts[name]
        parts[name] = (solids, (material[0]*1000,) + material[1:])
    for name in ("aL", "aR", "c"):
        solid, axis, travel, _, drive = layers[name]
        layers[name] = (solid, axis, travel, (1e6, 1e6), drive)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("state", choices=["single", "dual", "short", "haunch", "axial", "limit", "previous", "reference", "pre_pad", "pre_bed", "combined", "unlocked", "solid", "even"])
    state = parser.parse_args().state
    Path("build").mkdir(exist_ok=True)
    cfg = dict(ms.PRE_SUPPORT, reinforced=False, twin_index=False, box_saddle=False, tower=20.)
    support = None
    if state == "combined":
        cfg = dict(ms.DESIGN)
    elif state == "unlocked":
        cfg = dict(ms.DESIGN,indexed=False)
    elif state == "even":
        cfg = dict(ms.R20T,ram=16.,ram_head=12.)
    elif state == "solid":
        cfg = dict(ms.R20T,ram=15.,ram_head=12.)
    elif state == "pre_bed":
        cfg = dict(ms.PRE_BED)
    elif state == "pre_pad":
        cfg = dict(ms.PRE_PAD)
    elif state in ("reference", "previous"):
        cfg = dict(ms.PRE_SUPPORT, c_annulus=state == "reference")
    elif state == "limit":
        cfg.update(a_left_torsion=1e9, a_torsion=1e9)
        support = rigid_table
    elif state == "haunch":
        support = haunches
    elif state == "axial":
        cfg["a_left_torsion"] = 5e6
        support = axial_lock
    elif state == "short":
        cfg.update(a_left_torsion=5e6, lower_drop=150.)
    elif state == "dual":
        cfg["a_left_torsion"] = 5e6
    ng.SetNumThreads(4)
    with ng.TaskManager():
        result = ms.solve(cfg, size=42, quiet=True, static_study=study, study_support=support)
    Path("build/clamp_" + state + ".json").write_text(json.dumps(result, indent=2), encoding="utf-8")
