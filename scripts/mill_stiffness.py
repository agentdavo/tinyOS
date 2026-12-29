#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Static checks in the mill_structure pose. Run with Python, NGSolve and Node.

python scripts/mill_stiffness.py --size 42

X/Y centred, nose 120 mm above level table. Same ideal joints and distributed
face tractions as the frame study. Compare the published load case to a force
pair acting at a common cutting point. PSC 40 phase 4a, at rest, lock released.
"""
import argparse
import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import ngsolve as ng
import mill_structure as frame


def compliance(mesh, v, form, answer, forces):
    """Relative translations and separate face tilts. Loads N, Nm. Results um, urad."""
    loads = list(forces)
    for face in ("nose", "face"):
        # Fit an affine pressure for each pure moment. Include the constant
        # term to avoid spurious thrust even on an asymmetric surface mesh.
        ds = ng.ds(face)
        basis = [ng.CoefficientFunction(1), ng.y, -ng.x]
        gram = np.array([[ng.Integrate(a * b * ds, mesh) for b in basis] for a in basis])
        for coeff in np.linalg.solve(gram, 1000 * np.eye(3))[:, 1:].T:
            pressure = sum(float(c) * b for c, b in zip(coeff, basis))
            loads.append(form(pressure * v[2] * ds))
    C = np.empty((len(loads), len(loads)))
    for i, f in enumerate(loads):
        u = answer(f)
        C[i] = [1e3 * float(ng.InnerProduct(u.vec, q)) for q in loads]
    if not np.allclose(C, C.T, rtol=1e-6, atol=1e-8) or np.min(np.linalg.eigvalsh(C)) <= 0:
        raise ArithmeticError("Frame compliance failed reciprocity or positive energy")
    return C


def spindle():
    """Cross-check the phase 4a shaft by transfer and axial spring reduction."""
    sys.path.insert(0, str(Path(__file__).resolve().parent / "spindle"))
    import c4_lock as lock
    with contextlib.redirect_stdout(io.StringIO()):
        face = lock.shaft()[:2, :2]
    s = lock.sh
    with lock.beam.installed(1):
        tool = s.d.tools[0]
        radial = s.transfer(tool, 1, static=True)
        y, axial, _ = s.stat(s.fe(tool))
        # Work back to the face, adding each front row in parallel and
        # shaft spans in series. The floating rear is free axially.
        k = 0.0
        for a, b in reversed(list(zip(s.points, s.points[1:]))):
            if b in s.L.front:
                k += s.d.ka / 4
            ea = s.fields((a + b) / 2)[4]
            k /= 1 + k * 1000 * (b - a) / ea
        np.testing.assert_allclose([1 / face[0, 0], 1 / y[0], axial], [radial, radial, k], rtol=1e-6)
    return face, axial


def mills():
    # Use actual pocket extensions and the same stepped tool beam as the simulator.
    return json.loads(subprocess.check_output(["node", "-e", """
const tools = require('./machines/sim_tools.js'), physics = require('./machines/sim_physics.js');
const rows = [];
tools.pockets.forEach((p, i) => {
    if (!p) return;
    const item = tools.library.find(t => t.id === p.id), gauge = item.length + p.ext;
    if (item.kind !== 'mill' || gauge > 120) return;
    const solids = tools.solids(item, p.ext);
    rows.push([i+1, item.name, gauge, 1000 * physics.beam({gauge, solids}).flex]);
});
console.log(JSON.stringify(rows));
"""], cwd=Path(__file__).resolve().parents[1]))


def static_result(C):
    """Static results for the page. Keep the old dynamic calibration separate."""
    face, axial = spindle()
    baseline = json.loads(Path(__file__).with_name("mill_baseline.json").read_text(encoding="utf8"))
    return {"stiffness": dict(zip("xyz",1/C.diagonal()[:3])),
            "psc40": {"side": 1/face[0,0], "along": axial},
            "baseline": {"dynamic": baseline["dynamic"]}}


def report(C):
    face, axial = spindle()
    nose = np.array([1 / face[0, 0], 1 / face[0, 0], axial])
    print("PSC 40 shaft and bearings N/um", nose)
    print("Face + frame N/um", 1 / (C.diagonal()[:3] + 1 / nose))
    # Equal and opposite bending moments. Angular displacement is relative
    # face tilt, including shaft rotation under a pure couple, free to translate.
    tilt = np.eye(7)[3:5] - np.eye(7)[5:7]
    print("Frame tilt X/Y Nm/urad", 1 / (tilt @ C @ tilt.T).diagonal())
    print("With shaft X/Y Nm/urad", 1 / ((tilt @ C @ tilt.T).diagonal() + 1e6 * face[1, 1]))
    print("Pocket / mill / reach mm | compliance um/N (frame X Y, shaft, tool) | tip X Y N/um | X Y um per 100 N")
    for pocket, name, reach, flex in mills():
        # Moment r cross F at the two faces. The table reaction acts at
        # height h above the table. Tool and work are centred on the axis.
        l, h = reach / 1000, (120 - reach) / 1000
        load = np.array([[1, 0, 0, 0, -l, 0, -h], [0, 1, 0, l, 0, h, 0]])
        cf = (load @ C @ load.T).diagonal()
        arm = np.array([1, -reach])  # shaft compliance uses N and N mm
        cs = arm @ face @ arm
        total = cf + cs + flex
        print(f"{pocket:2} {name:16} {reach:3} | {cf[0]:.5f} {cf[1]:.5f} {cs:.5f} {flex:.5f}"
              f" | {1/total[0]:.3f} {1/total[1]:.3f} | {100*total[0]:.2f} {100*total[1]:.2f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=42)
    parser.add_argument("--page", help="Write the parts page data with the new static calculation")
    parser.add_argument("--save", help="Save the 7 by 7 compliance matrix as a NumPy file")
    heads = parser.add_mutually_exclusive_group()
    heads.add_argument("--head-trial", action="store_true", help="Use the SPS25LR trial ram and three-plate legs")
    heads.add_argument("--clear5", action="store_true", help="SPS20LR revision with screw clearances")
    heads.add_argument("--baseline", action="store_true", help="Original 690 mm Z rails and five-piece feet")
    parser.add_argument("--serial", action="store_true", help="Avoid worker contention on a busy host")
    args = parser.parse_args()
    design = frame.BASELINE if args.baseline else frame.DESIGN
    if args.head_trial:
        from mill_head_study import TRIAL
        design = TRIAL
    if args.clear5:
        from mill_head_study import CLEAR
        design = CLEAR
    ng.SetNumThreads(1 if args.serial else 4)
    with contextlib.nullcontext() if args.serial else ng.TaskManager():
        C = frame.solve(design, size=args.size, static_check=compliance)
    if args.save:
        np.save(args.save,C)
    if args.page:
        frame.write_page(design,static_result(C),args.page)
    print("Frame compliance [X Y Z nose_rx nose_ry table_rx table_ry]")
    print(C, flush=True)
    print("Frame N/um", 1 / C.diagonal()[:3])
    report(C)


if __name__ == "__main__":
    main()
