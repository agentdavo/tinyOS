# SPDX-License-Identifier: MIT OR Apache-2.0
"""Centred linear screening at the spindle face. Run from the repository root."""
import json
import sys
import ngsolve as ng
import mill_structure as ms


def check(mesh, v, form, answer, ask):
    # Same face-to-face loads as the historical head study. Also transfer
    # each table reaction to a stated height by a couple on the table.
    def compliance(f):
        return float(ng.InnerProduct(answer(f).vec, f)) * 1e3
    out = {}
    for height in (0, 70, 120):
        c = []
        for i, axis in enumerate((ng.x, ng.y, ng.z)):
            force = ask[i].CreateVector()
            force.data = ask[i]
            if i < 2 and height:
                area = ng.Integrate(axis*axis*ng.ds("face"), mesh)
                force.data += form(height * axis * v[2] / area * ng.ds("face"))
            c.append(compliance(force))
        out[str(height)] = [round(1/k, 3) for k in c]
    return out


if __name__ == "__main__":
    ng.SetNumThreads(4)
    with ng.TaskManager():
        for state, k in (("released", 120000), ("clamped", 5000000)):
            if len(sys.argv)>2 and state != sys.argv[2]:
                continue
            size = float(sys.argv[1]) if len(sys.argv)>1 else 42.
            print(state, size, flush=True)
            def both(mesh, v, form, answer, ask, contributions):
                if state == "clamped":
                    from mill_clamp_study import study, Path
                    data = study(mesh, v, form, answer, ask, contributions)
                    Path("build").mkdir(exist_ok=True)
                    Path("build/clamp_combined.json").write_text(json.dumps(data, indent=2), encoding="utf8")
                return check(mesh, v, form, answer, ask)
            result = ms.solve(dict(ms.DESIGN, a_torsion=k, indexed=state == "clamped"), size=size, quiet=True, static_study=both)
            print(json.dumps(result), flush=True)
